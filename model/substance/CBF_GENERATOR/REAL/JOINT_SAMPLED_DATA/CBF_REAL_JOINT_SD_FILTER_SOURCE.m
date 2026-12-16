function varargout=CBF_REAL_JOINT_SD_FILTER_SOURCE(action,varargin)
% Joint sampled-data CBF with common ZOH certificate and physical input optimization.
% Source-template generator: analytic bounds and residual DAG derived from
% validated REV063. No test trajectory, HLC recomputation or plant integration
% on the registered production path. Simulation research; conditional proof.
switch char(action)
 case 'prepare',varargout={prepareFilter(varargin{:})};
 case 'observed_scene',[varargout{1:2}]=readObservedEllipsoids(varargin{:}); % read-only diagnostic
 case 'step',[varargout{1:3}]=filterStep(varargin{:});
 case 'runtime_regression',varargout={testExactRuntimeReuse(varargin{:})};
 case 'direct_admission_regression',varargout={testDirectAdmission(varargin{:})};
 case 'jump_regression',varargout={testTerminalJumpBounds(varargin{:})};
 case 'pair_regression',varargout={testPairedPlaneBatch()};
 case 'residual_regression',varargout={testSparseResidualBasis(varargin{:})};
 case 'admission_batch_regression',varargout={testAdmissionTailReuse(varargin{:})};
 case 'audit_transition',varargout={auditCommittedTransition(varargin{:})};
 case 'robust_terminal_membership',varargout={auditRobustTerminalMembership(varargin{:})};
 case 'robust_terminal_hold',varargout={auditRobustTerminalHold(varargin{:})};
 case 'unknown_mass_terminal',varargout={auditUnknownMassTerminal(varargin{:})};
 case 'common_mass_terminal',varargout={commonMassTerminal(varargin{:})};
 case 'common_mass_translation_information',varargout={commonMassTranslationInformation(varargin{:})};
 case 'fixed_input_regression',varargout={fixedInputRegression(varargin{:})};
 otherwise,error('CBFJointSD:Action','Unknown action.');
end
end

function context=prepareFilter(physicalParameters,settings)
% Flight-constant numerical data only; no obstacle or route information.
validateattributes(physicalParameters,{'numeric'},{'vector','numel',9,'finite','real'});
physicalParameters=double(physicalParameters(:));
assert(all(physicalParameters(8:9)==0),'CBFJointSD:IdealModel','The joint certificate requires zero model disturbance terms.');
assert(physicalParameters(6)>0,'CBFJointSD:PositiveLoadMass','Load mass must be positive.');
if settings.inputSelectionMethod==4,assert(isequal(settings.hlcGains.F2,settings.hlcGains.F3),'CBFJointSD:SymmetricHorizontalGains','D1 residual is derived for identical x/y HLC gains.');end
G=CBF_COMMON_GEOMETRY(struct('cableL',physicalParameters(7)),settings.geometryOptions);
assert(G.includeGround&&G.groundZ==0,'CBFJointSD:Ground','The analytic source uses ground z=0.');
lo=settings.inputLowerBound(:);hi=settings.inputUpperBound(:);
assert(all(lo(2:4)==-hi(2:4))&&lo(1)>=0&&hi(1)>lo(1)&&all(hi(2:4)>0),'CBFJointSD:InputBox','The physical input box is invalid or unsupported.');
p=struct('m',physicalParameters(1),'ml',physicalParameters(6),'L',physicalParameters(7),'J',physicalParameters(2:4),'g',physicalParameters(5), ...
 'Tmin',lo(1),'Tmax',hi(1),'tauMax',hi(2:4),'vz6Max',1000,'rQ',G.droneRadius,'rL',G.loadRadius,'rC',G.cableRadius,'clear',G.safetyMargin, ...
 'sensor',settings.sensorRadiusM,'bodyDeg',settings.bodyTiltLimitDeg,'cableDeg',settings.cableTiltLimitDeg, ...
 'lambda',4,'gamma',1,'angleFactorQ',.5,'angleFactorC',.5,'brakeFactorQ',.5,'brakeFactorC',.5,'rectFactor',1,'energyFactorC',1,'recoveryTime',.50,'recoveryKP',36,'recoveryKD',10,'recoveryCableTilt',30);
validatePhysicalParameters(p);
assert(p.bodyDeg>0&&p.bodyDeg<90&&p.cableDeg>0&&p.cableDeg<90&&settings.samplePeriod==.025,'CBFJointSD:Configuration','Unsupported angle limits or sample period.');
gain={settings.hlcGains.F1,settings.hlcGains.F2,settings.hlcGains.F4};
assert(isequal(size(gain{1}),[1 2])&&isequal(size(gain{2}),[1 6])&&isequal(size(gain{3}),[1 2])&&all(isfinite([gain{:}])),'CBFJointSD:HlcGains','Invalid HLC gain dimensions or values.');
C=prepareJointSafetyContext(p,settings.samplePeriod,gain,true,true);
C.certificateThrust=initialCertificateThrust(p);C.angularCertificate.active=false;
% Dimensionless terminal obstacle successor reserve preference (not a hard
% constraint or an EKF error bound). Never lower an existing reserve just
% to obtain a smaller proof thrust. No physical input is changed by it.
C.obstacleSuccessorReservePreference=1e-3;
% Terminal successor sensitivity preference; units [m; m/s; m/s^2].
% Not a calibrated error bound and not a robust invariance claim.
C.terminalReserveError=[1e-3;1e-3;1e-3];
if isfield(settings,'terminalReserveError'),C.terminalReserveError=settings.terminalReserveError(:);end
validateattributes(C.terminalReserveError,{'numeric'},{'real','finite','nonnegative','numel',3});
% Externally justified per-sample rigid translation/velocity jumps, NOT EKF covariance.
% Zero retains the nominal certificate. Nonzero applies to terminal families only.
C.terminalJumpBounds=zeros(2,1);
if isfield(settings,'terminalJumpBounds'),C.terminalJumpBounds=double(settings.terminalJumpBounds(:));end
validateattributes(C.terminalJumpBounds,{'numeric'},{'real','finite','nonnegative','numel',2});
% Time allowance for OPTIONAL objective refinement only. Never skip the
% final analytic gate; no worst-case execution-time guarantee is implied.
C.optionalOptimizationBudgetSeconds=.8*C.H;
C.reserveSelectionOutsideBudget=true; % historical default when old settings are replayed
C.fixedInputProofRefinement=true;C.directTerminalAdmissionEnabled=false;
for field={'fixedInputProofRefinement','directTerminalAdmissionEnabled'}
 key=field{1};if isfield(settings,key),C.(key)=settings.(key);end
 validateattributes(C.(key),{'logical'},{'scalar'});
end
if isfield(settings,'reserveSelectionOutsideBudget'),C.reserveSelectionOutsideBudget=settings.reserveSelectionOutsideBudget;end
validateattributes(C.reserveSelectionOutsideBudget,{'logical'},{'scalar'});
% Limit expensive objective improvements only after finding a fully feasible
% incumbent. Restoration, admission and final analytic gate are not truncated.
C.feasibleRefinementLimit=2;C.feasibleRefinementBudgetSeconds=.4*C.H;
if isfield(settings,'feasibleRefinementLimit'),C.feasibleRefinementLimit=settings.feasibleRefinementLimit;end
if isfield(settings,'feasibleRefinementBudgetSeconds'),C.feasibleRefinementBudgetSeconds=settings.feasibleRefinementBudgetSeconds;end
validateattributes(C.feasibleRefinementLimit,{'numeric'},{'scalar','integer','>=',0,'<=',4});
validateattributes(C.feasibleRefinementBudgetSeconds,{'numeric'},{'scalar','real','finite','nonnegative','<=',C.H});
% Prewarm the generated coefficient DAG once on an analytic hover state,
% outside the flight loop. No actual obstacle or desired trajectory is used.
% Warm the COMPLETE lazy objective path, not just a single coefficient call.
% Analytic synthetic configurations only; no sensor, trajectory or certificate
% is used or advanced here. JIT warming is best effort, not a time theorem.
warmupPasses=8;if isfield(settings,'runtimeWarmupPasses'),warmupPasses=settings.runtimeWarmupPasses;end
validateattributes(warmupPasses,{'numeric'},{'scalar','integer','>=',0,'<=',32});
if warmupPasses>0
 if settings.inputSelectionMethod==4
  warmNominal=[min(p.Tmax,max(p.Tmin,(p.m+p.ml)*p.g));zeros(3,1)];
  warmE=struct('C',C,'raw',warmNominal,'up',warmNominal,'rawOK',true,'setupError','', ...
   'center',[(p.Tmin+p.Tmax)/2;zeros(3,1)],'scale',[(p.Tmax-p.Tmin)/2;p.tauMax],'DOK',false);
  for warmIndex=1:warmupPasses
   % Nondegenerate synthetic states exercise arithmetic as well as the
   % hover branch. The generated objective has no flight-state side effect.
   angle=.01*sin(warmIndex);q=[sin(angle);0;-cos(angle)];w=[0;.02*cos(warmIndex);0];
   warmState=zeros(24,1);warmState(4:6)=[angle;-angle;angle];warmState(10:12)=w;
   warmState(13:15)=[0;0;3];warmState(19:21)=q;warmState(22:24)=w;
   warmState(1:3)=warmState(13:15)-p.L*q;warmState(7:9)=-p.L*cross(w,q);
   warmE.x=warmState;warmE.rr=zeros(4,7);warmE.rr(3,1)=3;warmE.rr(1,2)=angle;
   warmE=prepareVirtualObjective(warmE);
   assert(warmE.DOK&&all(isfinite(warmE.residualPolynomial(:))),'CBFJointSD:CoefficientPreflight','Generated residual objective preflight failed.');
   [~,warmJacobian]=evaluateInputResidual(warmE,warmNominal);assert(all(isfinite(warmJacobian(:))),'CBFJointSD:CoefficientPreflight','Generated residual Jacobian preflight failed.');
  end
 end
 % Exercise the same active-set solver on synthetic bounded strictly convex
 % subproblems. No real input is selected, no flight context is modified.
 for warmDimension=4:6
  warmA=[eye(warmDimension);-eye(warmDimension)];warmB=.5*ones(2*warmDimension,1);
  [warmQp,~,warmFlag]=quadprog(eye(warmDimension),-ones(warmDimension,1),warmA,warmB,[],[], ...
   -ones(warmDimension,1),ones(warmDimension,1),zeros(warmDimension,1),C.qpOptions);
  assert(warmFlag>0&&all(isfinite(warmQp)),'CBFJointSD:SolverPreflight','Active-set solver preflight failed.');
 end
end
context=struct('C',C,'physicalParameters',physicalParameters,'observedKeys',{{}},'cycle',0,'mode',settings.inputSelectionMethod,'geometry',settings.geometryMode);
if warmupPasses>0&&isfield(settings,'fullRuntimeWarmup')&&settings.fullRuntimeWarmup
 warmRuntimePaths(context,settings);
end
end

function [selectedInput,candidateContext,info]=filterStep(stateVector,nominalInput,physicalParameters,observedWorld,sensorReport,settings,previousContext,previousInput)
% All times below cover the CBF only. The observed snapshot is already acquired.
clockStart=tic;selectedInput=[];candidateContext=[];
info=struct('success',false,'status','UNKNOWN_CURRENT_CERTIFICATE','nominal',nominalInput(:),'nominalRaw',nominalInput(:),'modified',false, ...
 'nominalFeasible',false,'maxViolation',NaN,'stageValues',[],'barrierResiduals',[],'observedParts',0,'elapsedMs',NaN,'admissionMs',0,'inputSelectionMs',0, ...
 'admissionAttempted',false,'admissionCertified',false,'sampledDataObstacleCertified',false,'recursiveFeasibilityCertified',false, ...
 'futureSensorAdmissionGuaranteed',false,'wallClockDelayCertified',false,'sensorSweepCertified',false,'appliedWithoutCertificate',false, ...
 'proofScope','Ideal taut-cable model at reconstructed state, fixed parameters, synchronous 25 ms ZOH, conditional observed-set admission; no estimation-error, robust numerical or wall-clock theorem');
failureStage='CONTEXT';
try
 assert(~isempty(previousContext),'CBFJointSD:NotPrepared','The joint certificate context has not been prepared.');
 % Certificate constants cannot silently change between holds.
 assert(isequal(previousContext.physicalParameters,double(physicalParameters(:))),'CBFJointSD:ParametersChanged','Restart the flight after changing physical parameters.');
 failureStage='STATE_AND_NOMINAL';
 C=previousContext.C;p=C.p;stateVector=double(stateVector(:));nominalInput=double(nominalInput(:));
 assert(numel(nominalInput)==4&&all(isfinite(nominalInput))&&isreal(nominalInput),'CBFJointSD:Nominal','The nominal input must contain four finite real values.');
 failureStage='STATE_RECONSTRUCTION';
 [x,manifoldResidual]=reconstructState(stateVector,p);info.manifoldResidual=manifoldResidual;
 failureStage='REFERENCE_AND_PREVIOUS_INPUT';
 rr=reshape(settings.referenceJet,4,7);assert(all(isfinite(rr(:)))&&isreal(rr),'CBFJointSD:Reference','The reference jet must contain 28 finite real values.');
 previousInput=double(previousInput(:));if isempty(previousInput),previousInput=[p.Tmin;zeros(3,1)];end
 assert(numel(previousInput)==4&&all(isfinite(previousInput))&&all(physicalInputMargins(previousInput,p)>=0),'CBFJointSD:PreviousInput','The previously applied input is outside the physical input box.');
 failureStage='SENSOR_REPORT';
 assert(isstruct(sensorReport)&&all(isfield(sensorReport,{'centerTrue','radiusM','currentOnly'}))&&isequal(sensorReport.currentOnly,true),'CBFJointSD:Sensor','A current-only sensor report is required.');
 sensorCenter=double(sensorReport.centerTrue(:));assert(numel(sensorCenter)==3&&all(isfinite(sensorCenter))&&isequal(double(sensorReport.radiusM),p.sensor),'CBFJointSD:SensorRadius','The sensor center or radius does not match the configured model.');
 C.sensorCenterOffset=norm(sensorCenter-x(1:3));
 failureStage='OBSERVED_GEOMETRY';
 [O,keys]=readObservedEllipsoids(observedWorld);info.observedParts=numel(O);
 % Stable numeric indices derived from observed shape keys, not array order.
 % No persistent world map: union is only previous and current observations.
 allKeys=unique([previousContext.observedKeys,keys],'stable');[~,oldIDs]=ismember(previousContext.observedKeys,allKeys);[~,ids]=ismember(keys,allKeys);
 failureStage='CERTIFICATE_ADMISSION';
 admissionStart=tic;[C,O,~,admission]=updateObservedCertificate(C,x,rr,O,ids,oldIDs,previousContext.geometry,nominalInput);info.admissionMs=1000*toc(admissionStart);
 info.admissionAttempted=admission.attempt;info.admissionCertified=admission.ok;info.admissionStatus=admission.reason;
 info.admissionDirectAttempted=admission.directAttempt;info.admissionDirectCertified=admission.directCertified;
 info.admissionDirectMs=admission.directMs;info.admissionLibraryStatistics=admission.ranked53;
 info.fixedInputProofRefinementEnabled=~isfield(C,'fixedInputProofRefinement')||C.fixedInputProofRefinement;
 if isfield(admission,'unobservedHoldAudit'),info.sensorSweepCertified=admission.unobservedHoldAudit(3)>=0;info.unseenHoldLowerBound=admission.unobservedHoldAudit(3);end
 if ~admission.ok,info.failureStage=failureStage;info.status=admission.reason;info.elapsedMs=1000*toc(clockStart);return;end
 % Reuse the current membership calculation in the input problem. If the
 % estimated state has left the old certificate but is still physically
 % safe, one current-state certificate transaction may restore membership.
 % This is not a proof across an EKF jump and never ignores a negative row.
 membershipStart=tic;
 if isfield(admission,'terminalMembership')&&~isempty(admission.terminalMembership)
  membership=admission.terminalMembership;
 else
  membership=readCurrentMembership(C,x,previousContext.geometry);
 end
 info.previousMembershipValid=membership.valid;
 info.recertificationAttempted=false;info.recertificationCertified=false;
 if ~membership.valid&&~admission.attempt&&hasObstacleCertificate(C)&&~isempty(O)&&~any(terminalJumpBounds(C)>0)
  [physicalRows,~,~,physicalScale]=physicalBarrierValues(x,C,O,previousContext.geometry);
  if all(isfinite(physicalRows))&&all(physicalRows./physicalScale>=0)
   info.recertificationAttempted=true;
   [freshCertificate,found,reason,~,rebuildStats]=constructCommonCertificate(x,C,O,previousContext.geometry,rr,Inf);
   info.recertificationStatus=reason;info.recertificationStatistics=rebuildStats;
   if found
    rebuilt=C;rebuilt.angularCertificate.active=true;rebuilt.angularCertificate.hasPrefix=true;
    rebuilt.angularCertificate.obstacleCertificate=freshCertificate;rebuilt.angularCertificate.prefixIndex=1;
    rebuilt.angularCertificate.T=freshCertificate.T;
    freshMembership=readCurrentMembership(rebuilt,x,previousContext.geometry);
    if freshMembership.valid,C=rebuilt;membership=freshMembership;info.recertificationCertified=true;end
   end
  end
 end
 info.membershipMs=1000*toc(membershipStart);info.currentCertificateMargins=membership.margins;
 info.terminalJumpBounds=terminalJumpBounds(C);info.terminalJumpGuardActive=any(info.terminalJumpBounds>0);
 info.terminalJumpConditionalOnly=info.terminalJumpGuardActive;
 if info.terminalJumpGuardActive
  info.proofScope=[info.proofScope,'; terminal rigid translation/velocity jump guard only (externally justified per-hold bounds, exact angular dynamics)'];
 end
 if info.terminalJumpGuardActive&&hasObstacleCertificate(C)&&C.angularCertificate.prefixIndex<=C.angularCertificate.obstacleCertificate.N
  info.status='TRANSLATION_JUMP_PREFIX_UNSUPPORTED';info.failureStage='CERTIFICATE_ADMISSION';info.elapsedMs=1000*toc(clockStart);return;
 end
 selectionStart=tic;
 externalNominal=struct('u',nominalInput,'ok',true,'err','','ms',0,'stage55',[NaN NaN]);
 task=struct('name','JOINT_SAMPLED_DATA','geo',previousContext.geometry,'idx',1:(5+3*numel(O)));
 failureStage='INPUT_PROBLEM_PREPARATION';
 % A zero-cost exact nominal, already certified by the admission transaction,
 % needs no new schedule proposals or optimization. Recheck physical rows as
 % in solveJointSafetyInput; reuse only this tick's identical fixed certificate.
 fast=false;info.admissionNominalGateReused=false;
 if isfield(admission,'nominalGate')&&~isempty(admission.nominalGate)
  [decision,summary,fast]=admittedNominalDecision(C,x,O,previousContext.geometry,nominalInput,membership,admission.nominalGate);
 end
 if ~fast
 problem=prepareCurrentInputProblem(C,x,previousInput,rr,O,'JOINT_SAMPLED_DATA',0,'CURRENT_SAMPLE',previousContext.mode,32,previousContext.geometry,externalNominal,membership);
 % For a true-state comparison, change the constraint state only. D1's
 % residual objective still uses the estimator's state and the selected model.
 if isfield(settings,'objectiveStateVector')&&previousContext.mode==4
  [problem.objectiveState,~]=reconstructState(double(settings.objectiveStateVector(:)),p);
 end
 problem.runtimeClock=clockStart;
 failureStage='INPUT_OPTIMIZATION_AND_GATE';
 [decision,summary,~]=solveJointSafetyInput(problem,task,32,previousContext.mode,1);
 else
  info.admissionNominalGateReused=true;
 end
 info.inputSelectionMs=1000*toc(selectionStart);info.status=summary{9};
 info.virtualObjectivePrepared=isfield(decision,'virtualObjectivePrepared')&&decision.virtualObjectivePrepared;
 info.objectiveSkippedForBudget=isfield(decision,'objectiveSkippedForBudget')&&decision.objectiveSkippedForBudget;
 info.optionalRefinementStopped=isfield(decision,'optionalRefinementStopped')&&decision.optionalRefinementStopped;
 if isfield(decision,'optimizerStatistics'),info.optimizerStatistics=decision.optimizerStatistics;end
 if isfield(decision,'reserveSelectionAttempted'),info.reserveSelectionAttempted=decision.reserveSelectionAttempted;info.reserveSelectionRequired=decision.reserveSelectionRequired;info.reserveSelectionMs=decision.reserveSelectionMs;info.reserveSelectionImproved=decision.reserveSelectionImproved;info.reserveSelectionChanged=decision.reserveSelectionChanged;end
 info.residualSetupMs=decision.residualSetupMs;info.qpSolveMs=decision.qpSolveMs;info.qpMaxMs=decision.qpMaxMs;info.qpCalls=decision.qpCalls;info.feasibleRefinementCount=decision.feasibleRefinementCount;
 if isfield(decision,'candidateCacheHits'),info.candidateCacheHits=decision.candidateCacheHits;end
 if ~strcmp(info.status,'SAMPLED_IN_K_WITNESS')||~isfield(decision,'u'),info.failureStage=failureStage;if isfield(decision,'verifyError'),info.errorDetail=decision.verifyError;elseif isfield(decision,'lastEvaluationError'),info.errorDetail=decision.lastEvaluationError;end;info.elapsedMs=1000*toc(clockStart);return;end
 failureStage='SELECTED_PHYSICAL_INPUT';
 selectedInput=decision.u(:);assert(all(isfinite(selectedInput))&&all(physicalInputMargins(selectedInput,p)>=0),'CBFJointSD:SelectedInput','The selected physical input is invalid or outside the input box.');
 failureStage='CERTIFICATE_ADVANCE';
 C=advanceJointCertificate(C,decision);if hasObstacleCertificate(C),C.angularCertificate.prefixIndex=min(C.angularCertificate.obstacleCertificate.N+1,C.angularCertificate.prefixIndex+1);end
 candidateContext=previousContext;candidateContext.C=C;candidateContext.observedKeys=keys;candidateContext.cycle=previousContext.cycle+1;
 failureStage='OUTPUT_PACKET';
 info.success=true;info.status='CERTIFIED_CURRENT_ZOH';info.input=selectedInput;info.modified=any(abs(selectedInput-nominalInput)>1e-8);info.nominalFeasible=decision.nominalFeasible;
 % Log the sensitivity of the selected terminal obstacle certificate only.
 % A negative value is a preference deficit, not a safety violation.
 info.terminalReserveEvaluated=isfield(decision,'terminalReserveScore')&&~isempty(decision.terminalReserveScore)&&all(isfinite(decision.terminalReserveScore(:)));
 info.terminalReserveMinimum=NaN;
 if info.terminalReserveEvaluated,info.terminalReserveMinimum=min(decision.terminalReserveScore(:));end
 info.terminalReserveError=C.terminalReserveError;info.robustForwardInvarianceCertified=false;
 info.stageValues=decision.stageValues;info.holdLowerBounds=decision.holdLowerBounds;info.successorRows=decision.successorRows;info.maxViolation=max([0;-decision.stageValues]);
 info.sampledDataObstacleCertified=true;info.recursiveFeasibilityCertified=true;info.objective=decision.cost;
catch ME
 selectedInput=[];candidateContext=[];info.success=false;info.status='JOINT_SD_UNCERTIFIED';info.failureStage=failureStage;
 info.errorIdentifier=ME.identifier;info.errorMessage=ME.message;
 info.errorDetail=ME.message;
 % Failure-only diagnostics, including rejected manifold states.
 if isnumeric(stateVector)&&numel(stateVector)==19
  rawState=stateVector(:);info.manifoldResidual=[abs(norm(rawState(1:4))-1);abs(norm(rawState(14:16))-1);abs(rawState(14:16)'*rawState(17:19))];
 end
end
info.elapsedMs=1000*toc(clockStart);
end

function [state,manifoldResidual]=reconstructState(hlcState,p)
assert(numel(hlcState)==19&&all(isfinite(hlcState))&&isreal(hlcState),'CBFJointSD:State','The HLC state must contain 19 finite real values.');
quaternion=hlcState(1:4);cableDirection=hlcState(14:16);cableAngularVelocity=hlcState(17:19);
quaternionNorm=norm(quaternion);cableDirectionNorm=norm(cableDirection);
manifoldResidual=[abs(quaternionNorm-1);abs(cableDirectionNorm-1);abs(cableDirection'*cableAngularVelocity)];
% EKF supplies ambient coordinates, not an exactly unit-length state.
% Interpret nondegenerate directions on S^3 and S^2 before evaluating the
% ideal-model certificate. This is not an estimation-error robustness bound.
assert(isfinite(quaternionNorm)&&isfinite(cableDirectionNorm)&& ...
 quaternionNorm>sqrt(eps)&&cableDirectionNorm>sqrt(eps), ...
 'CBFJointSD:StateManifold','Quaternion and cable direction must be finite and nondegenerate.');
quaternion=quaternion/quaternionNorm;cableDirection=cableDirection/cableDirectionNorm;
vectorPart=quaternion(2:4);rotation=(quaternion(1)^2-vectorPart'*vectorPart)*eye(3)+2*(vectorPart*vectorPart')+2*quaternion(1)*[0,-vectorPart(3),vectorPart(2);vectorPart(3),0,-vectorPart(1);-vectorPart(2),vectorPart(1),0];
assert(rotation(3,3)>0,'CBFJointSD:EulerDomain','The state is outside the supported upright Euler domain.');
euler=[atan2(rotation(3,2),rotation(3,3));atan2(-rotation(3,1),hypot(rotation(3,2),rotation(3,3)));atan2(rotation(2,1),rotation(1,1))];
% Remove the unphysical component parallel to the normalized cable direction.
cableDirectionRate=cross(cableAngularVelocity,cableDirection);cableAngularVelocity=cross(cableDirection,cableDirectionRate);
loadPosition=hlcState(8:10);loadVelocity=hlcState(11:13);dronePosition=loadPosition-p.L*cableDirection;droneVelocity=loadVelocity-p.L*cableDirectionRate;
state=[dronePosition;euler;droneVelocity;hlcState(5:7);loadPosition;loadVelocity;cableDirection;cableAngularVelocity];
end

function [O,keys]=readObservedEllipsoids(world)
assert(isstruct(world)&&isfield(world,'parts')&&isstruct(world.parts),'CBFJointSD:Snapshot','The observed world snapshot is invalid.');
if isfield(world,'dynamicIndices'),assert(isempty(world.dynamicIndices),'CBFJointSD:StaticOnly','The joint certificate supports static obstacles only.');end
assert(isfield(world,'ground')&&isstruct(world.ground)&&strcmp(world.ground.kind,'halfspace')&&norm(world.ground.normal(:)-[0;0;1])<1e-10&&world.ground.point(3)==0,'CBFJointSD:Ground','The ground must be the z=0 halfspace.');
O=emptyObstacleArray();keys=cell(1,numel(world.parts));
for j=1:numel(world.parts)
 part=world.parts(j);center=double(part.center(:));
 if strcmp(part.kind,'sphere'),axes=repmat(double(part.params.radius),3,1);orientation=eye(3);else,assert(strcmp(part.kind,'ellipsoid'),'CBFJointSD:Shape','An observed obstacle shape or orientation is unsupported.');axes=double(part.params.axes(:));orientation=double(part.R);end
 assert(numel(axes)==3&&all(isfinite(axes)&axes>0)&&isequal(size(orientation),[3 3])&&norm(orientation'*orientation-eye(3),'fro')<1e-6&&det(orientation)>0,'CBFJointSD:Shape','An observed obstacle shape or orientation is unsupported.');
 shape=orientation*diag(axes.^2)*orientation';shape=(shape+shape')/2;
 % Geometry signature is stable under partial detection and order changes.
 keys{j}=[char(part.obstacleName),'|',sprintf('%.17g,',[center;shape(:)])];
 O(end+1)=ellipsoidObstacle(center,shape,keys{j}); %#ok<AGROW>
end
[keys,order]=sort(keys);O=O(order);[keys,uniqueOrder]=unique(keys,'stable');O=O(uniqueOrder);
end

function [D,delta,lower]=unobservedHoldBound(C,x)
% Static unseen object at current sample: distance to its solid > R.
% Exact taut unit-q dynamics and actual input box, no validated state-error enclosure.
% Bound body displacement over one hold, and enclose all three parts about pQ.
p=C.p;H=C.H;M=p.m+p.ml;D=max([p.rQ,p.L+p.rL,p.L+p.rC]);
w=norm(cross(x(22:24),x(19:21)))+p.Tmax*H/(p.m*p.L);
A=p.g+p.Tmax/p.m+p.L*p.ml/M*w^2;delta=norm(x(7:9))*H+.5*A*H^2;
lower=p.sensor-D-p.clear-delta;
if isfield(C,'sensorCenterOffset'),lower=lower-C.sensorCenterOffset;end
end

function g=qpRows(V,E,mode) %#ok<INUSD>
g=V.g; % constant actual u: only 8 algebraic input margins
end
function [z,ok]=boundedInputSeed(E,mode,lo,hi)
assert(ismember(mode,[1 4]),'CBFJointSD:Method','Unsupported joint sampled-data optimization method.');z=(E.up-E.center)./E.scale;ok=all(isfinite(z))&&all(z>=lo-1e-12)&&all(z<=hi+1e-12);if ok,z=min(hi,max(lo,z));end
end

function v=minimumOrNaN(x)
if isempty(x),v=NaN;else,v=min(x);end
end
function mu=reducedCableMass(p)
% Characteristic acceleration at physical tilt boundary, NOT uniform bound.
aQ=min(p.tauMax./p.J)*sind(p.bodyDeg);
aC=p.Tmax/(p.m*p.L)*sind(p.cableDeg)*sind(p.cableDeg-p.bodyDeg);
% When body cone cannot furnish this positive geometric bound, use a
% positive scaling only and report the lost assumption in capacity audit.
if aC<=0,aC=p.Tmax/(p.m*p.L)*sind(p.cableDeg);end
mu=[p.brakeFactorQ*aQ;p.brakeFactorC*aC];
end
function membership=readCurrentMembership(C,x,geo)
j=1;if hasObstacleCertificate(C),j=C.angularCertificate.prefixIndex;end
% Reuse the exact current-state terminal pack in the same control cycle.
% No reuse across an observation transaction, recertification or next tick.
terminalPack=[];
if usesGeneratedRows(C)&&(~hasObstacleCertificate(C)||j>C.angularCertificate.obstacleCertificate.N)
 [B,ok,seed,~,terminalPack]=terminalEvalMember(x,C);
else
 [B,ok,seed,~]=generalCertificateMembership(x,C,j);
end
scale=.1*ones(size(B));if geo==2,scale(6:end)=1;end
membership=struct('margins',B,'valid',ok&&all(isfinite(B))&&all(B./scale>=-1e-10),'seed',seed,'terminalPack',terminalPack);
if any(terminalJumpBounds(C)>0),membership.valid=membership.valid&&all(B>=0);end
end

function E=prepareCurrentInputProblem(C,x,up,rr,obs,lab,ic,tag,mode,policy,geo,externalNominal,membership)
assert(policy==32&&ismember(mode,[1 4]),'CBFJointSD:Method','Unsupported joint sampled-data optimization method.');p=C.p;H=C.H;
E=struct('x',x,'up',up,'rr',rr,'obs',obs,'tag',tag,'Param',lab,'Case',ic,'C',C,'center',[(p.Tmin+p.Tmax)/2;zeros(3,1)],'scale',[(p.Tmax-p.Tmin)/2;p.tauMax],'raw',externalNominal.u,'rawOK',externalNominal.ok,'DOK',false,'setupError',externalNominal.err,'inputObjectiveMode',mode);
E.currentCertificateMargins=membership.margins;E.currentCertificateValid=repmat(membership.valid,4,1);E.certificateInputSeed=membership.seed;
% D1 objective coefficients are prepared lazily only if the exact nominal
% physical input fails the common safety gate. The zero-cost nominal needs
% neither a residual interpolation nor a QP.
if ~hasObstacleCertificate(C)||C.angularCertificate.prefixIndex>C.angularCertificate.obstacleCertificate.N
 E.terminalContext=terminalEvalPrepare(E,true,membership.terminalPack);
else
 E.prefixContext=preparePrefixEvaluation(E);
 sg=norm(sqrt(p.J).*x(10:12));
 if sg<=terminalMomentumRadius(C.angularCertificate)+H*norm(p.tauMax./sqrt(p.J)),E.directTerminalContext=directTerminalContext(E);end
end
end

function E=prepareVirtualObjective(E)
p=E.C.p;up=E.up;
 try
  assert(E.rawOK,'Raw HLC unavailable');E.seed=min(E.center+E.scale,max(E.center-E.scale,E.raw));
  if E.seed(1)<=p.Tmin,E.seed(1)=(p.Tmin+min(p.Tmax,max(p.Tmin,up(1))))/2;end
  if ~all(isfinite(E.seed))||E.seed(1)<=p.Tmin||E.seed(1)>p.Tmax,E.seed(1)=E.center(1);end
  % The coefficient DAG represents the SAME residual polynomial. Compute
  % the nominal residual from that polynomial, not a second derivative DAG.
  % The mathematical D1 objective/scaling is unchanged; roundoff can differ.
  E.residualPolynomial=constructResidualPolynomial(E);
  E.rt=evaluateInputResidual(E,E.raw);[~,J]=evaluateInputResidual(E,E.seed);
  E.rs=max([sqrt(sum(J.^2,2)),abs(E.rt),1e-8*ones(4,1)],[],2);E.DOK=all(isfinite([E.rt;E.rs]));
 catch ME,E.setupError=[E.setupError,' joint:',ME.message];end
end

function [z0,zref,lo,hi]=inputCoordinates(E,mode)
assert(ismember(mode,[1 4]),'CBFJointSD:Method','Unsupported joint sampled-data optimization method.');lo=-ones(4,1);hi=-lo;zref=(E.raw-E.center)./E.scale;z0=min(hi,max(lo,zref));
end

function [d,row,margin]=solveJointSafetyInput(E,S,pol,mode,solver)
selectionStartTime=tic;
assert(pol==32&&solver==1&&ismember(mode,[1 4]),'CBFJointSD:Method','Unsupported joint sampled-data optimization method.');
if all(S.idx<=5),E.obs=[];end
p=E.C.p;I=S.idx(:);[h,hd,~,sc]=physicalBarrierValues(E.x,E.C,E.obs,S.geo,I);h=h(I);hd=hd(I);sc=sc(I);
inK=all(h./sc>=-1e-10)&&all(E.currentCertificateValid)&&all(E.currentCertificateMargins./sc>=-1e-10);
outRate=any(abs(h./sc)<1e-9&hd./sc< -1e-8);
row=cell(1,44);row(:)={NaN};row{9}='NOT_RUN';d=struct('inK',inK,'rawInput',E.raw,'previousInput',E.up,'virtualObjectivePrepared',false,'optionalRefinementStopped',false,'residualSetupMs',0,'qpSolveMs',0,'qpMaxMs',0,'qpCalls',0,'feasibleRefinementCount',0);margin=cell(0,17);bms=0;
if any(h./sc< -1e-9),row{9}='INITIAL_PHYSICAL_OUTSIDE';return;end
if ~inK,row{9}='JOINT_INITIAL_SET_OUTSIDE';return;end
if outRate,row{9}='BOUNDARY_OUTWARD_RATE_IMPOSSIBLE';return;end
if ~E.rawOK,row{9}='HLC_UNAVAILABLE';return;end
[z0,zref,lo,hi]=inputCoordinates(E,mode);freeCertificateThrust=pol==32&&usesGeneralCertificate(E.C)&&ismember(mode,[1 4])&&(~hasObstacleCertificate(E.C)||E.C.angularCertificate.prefixIndex>E.C.angularCertificate.obstacleCertificate.N||isfield(E,'directTerminalContext'));lo4=lo;hi4=hi;currentProofThrust=NaN;
% Exact coordinate change on terminal branch only. Prefix continuation keeps its original mapping.
useProofThrustFloor=freeCertificateThrust&&isfield(E,'terminalContext')&&(~hasObstacleCertificate(E.C)||E.C.angularCertificate.prefixIndex>E.C.angularCertificate.obstacleCertificate.N);
proofFloorInputs=zeros(4,0);proofFloorValues=zeros(1,0);
if freeCertificateThrust
 currentProofThrust=E.C.certificateThrust;if hasObstacleCertificate(E.C),currentProofThrust=E.C.angularCertificate.obstacleCertificate.T;end
 if useProofThrustFloor
  u0=E.center+E.scale.*z0;z0=[z0;max(0,(currentProofThrust-memoizedProofThrustFloor(u0))/E.scale(1))];zref=[zref;max(0,(currentProofThrust-memoizedProofThrustFloor(E.raw))/E.scale(1))];lo=[lo;0];hi=[hi;2];
 else
  z0=[z0;(currentProofThrust-E.center(1)-E.scale(1)*z0(1))/E.scale(1)];zref=[zref;(currentProofThrust-E.raw(1))/E.scale(1)];lo=[lo;-2];hi=[hi;2];
 end
 

end
nd=numel(z0);ns=4;nv=4;ng=2*numel(I)+8;cache=[];cached=[];cachedCoordinates=zeros(nd,0);cachedEvaluations={};candidateCacheHits=0;boxProjectionOptimal=false;generatedJointProblem=pol==32&&usesGeneratedRows(E.C)&&ismember(mode,[1 4]);evals=0;bad=0;badReason='';best=[];bestU=[];bv=Inf;br=Inf;bc=Inf;ef=0;t=tic;optimizerStatistics=[0 0 0 0 0 0 0 0 0];
sharedFeasibleOptimizer=generatedJointProblem&&isfield(E.C,'sharedOptimizerEnabled')&&E.C.sharedOptimizerEnabled&&solver==1;
nominalResidualBasis=[];
objectiveSkippedForBudget=false;
% Always test raw nominal if coordinates can represent it. No clipping of objective.
d.nominalInBounds=all(zref(1:4)>=lo4)&&all(zref(1:4)<=hi4);if d.nominalInBounds,[V,ok]=evaluateCandidate(zref,true);else,V=struct();ok=false;end;d.nominal=V;d.nominalOK=ok;d.zref=zref;if freeCertificateThrust&&d.nominalInBounds&& (isempty(best)||bv>1e-9)
 nominalProofCoordinate=zref;nominalProofCoordinate(5)=0;[V37,ok37]=evaluateCandidate(nominalProofCoordinate,true);if ok37&&~isempty(best)&&isequal(best,nominalProofCoordinate)&&bv<=1e-9,ok=true;end
end
% Only when both existing nominal proof coordinates fail, try Tstar=u(1)
% projected onto the analytic proof interval. This changes NO actual input.
if generatedJointProblem&&useProofThrustFloor&&d.nominalInBounds&&(isempty(best)||bv>1e-9)
 zz48=zref;tf48=memoizedProofThrustFloor(E.raw);zz48(5)=max(0,(E.raw(1)-tf48)/E.scale(1));
 if zz48(5)>0&&~isequal(zz48,zref)&&tf48+E.scale(1)*zz48(5)<=p.Tmax
  [v48,o48]=evaluateCandidate(zz48,false);if o48&&all(v48.g>=0)&&all(v48.hm>=0),evaluateCandidate(zz48,true);ok=true;end
 end
end
if generatedJointProblem&&mode==1&&~d.nominalInBounds
 % The orthogonal projection in the actual scaled coordinates is the
 % unique minimizer of the A objective on the input box. It is globally
 % optimal on ANY subset of that box if independently hard-certified.
 [vp44,op44]=evaluateCandidate(z0,false);
 if op44&&all(vp44.g>=0)&&all(vp44.hm>=0),evaluateCandidate(z0,true);boxProjectionOptimal=~isempty(best)&&isequal(best,z0);end
 if ~boxProjectionOptimal&&freeCertificateThrust
  zz44=z0;zz44(5)=0;[vp44,op44]=evaluateCandidate(zz44,false);
  if op44&&all(vp44.g>=0)&&all(vp44.hm>=0),evaluateCandidate(zz44,true);boxProjectionOptimal=~isempty(best)&&isequal(best,zz44);end
 end
 if ~boxProjectionOptimal&&useProofThrustFloor
  zz48=z0;uu48=E.center+E.scale.*z0(1:4);tf48=memoizedProofThrustFloor(uu48);zz48(5)=max(0,(uu48(1)-tf48)/E.scale(1));
  if zz48(5)>0&&~isequal(zz48,z0)&&tf48+E.scale(1)*zz48(5)<=p.Tmax
   [v48,o48]=evaluateCandidate(zz48,false);if o48&&all(v48.g>=0)&&all(v48.hm>=0),evaluateCandidate(zz48,true);boxProjectionOptimal=~isempty(best)&&isequal(best,zz48);end
  end
 end
end
if boxProjectionOptimal,z=best;ef=1;
elseif d.nominalInBounds&&~isempty(best)&&isequal(best(1:4),zref(1:4))&&(bv==0||(~sharedFeasibleOptimizer&&bv<=1e-9))&&br<=1e-10&&all(best>=lo)&&all(best<=hi),z=best;ef=1;
else
 % All preceding evaluations used exact nominal coordinates for D1. Only
 % now is the nonzero residual objective needed. Preserve its original scaling.
 % Test the existing certificate witness before the expensive D1 objective.
 % This is the same four-input witness previously evaluated below. The exact
 % row cache is reused; no additional candidate search or relaxed gate.
 if mode==4&&sharedFeasibleOptimizer
  [zw,wOK]=certificateInputSeed(E,mode,lo4,hi4);
  if wOK
   zw=expandProofCoordinate(zw);[vw,wOK]=evaluateCandidate(zw,false);
   if wOK&&all(zw>=lo)&&all(zw<=hi)&&all(isfinite(vw.g))&&all(isfinite(vw.hm))&&all(vw.g>=0)&&all(vw.hm>=0)&&vw.inputMin>=0
    proofOK=true;
    if freeCertificateThrust,tw=decodeProofThrust(zw,vw.u0);proofOK=isfinite(tw)&&tw>0&&tw>=p.Tmin&&tw<=p.Tmax;end
    if proofOK&&(feasibleRefinementBudgetReached(E)||optionalBudgetReached(E))
     best=zw;bestU=vw.u0;bv=0;br=0;bc=NaN;z=best;ef=1;
     objectiveSkippedForBudget=true;d.optionalRefinementStopped=true;
    end
   end
  end
 end
 if ~objectiveSkippedForBudget
 if mode==4
  residualClock=tic;E=prepareVirtualObjective(E);d.residualSetupMs=1000*toc(residualClock);d.virtualObjectivePrepared=true;
  if ~E.DOK,row{9}='INPUT_RESIDUAL_UNAVAILABLE';d.verifyError=E.setupError;return;end
  nominalResidualBasis=generatedResidualBasis(zref(1:4));
 end
 z=z0;evaluateCandidate(z,true);
 [zs,seedOK]=boundedInputSeed(E,mode,lo4,hi4);if seedOK,evaluateCandidate(zs,true);if ~isempty(best),z=best;end;end
 [zs,seedOK]=certificateInputSeed(E,mode,lo4,hi4);if seedOK,evaluateCandidate(zs,true);if ~isempty(best),z=best;end;end
 if freeCertificateThrust
  seedProofCoordinate=z0;seedProofCoordinate(5)=0;evaluateCandidate(seedProofCoordinate,true);if ~isempty(best),z=best;end
 end
  op=E.C.qpOptions;
  maxit=4; % fixed bounded SQP budget; no second solver/policy after failure
  feasibleRefinements=0;
  for it=1:maxit
   if ~isempty(best)&&bv==0
    if feasibleRefinements>=E.C.feasibleRefinementLimit||feasibleRefinementBudgetReached(E)||optionalBudgetReached(E)
     d.optionalRefinementStopped=true;break;
    end
    feasibleRefinements=feasibleRefinements+1;d.feasibleRefinementCount=feasibleRefinements;
   end
   optimizerStatistics(1)=optimizerStatistics(1)+1;
   [V,ok]=evaluateCandidate(z,true);if ~ok,ef=-8;break;end
   rr=objectiveResidual(z);vg=qpRows(V,E,mode);
   % The eight actual-input margins are exactly 1+z_i and 1-z_i.
   % The same inequalities are already imposed by lo-z <= dz <= hi-z.
   % Remove only these redundant QP rows, never any physical/hold/successor
   % row. The complete original gate still checks all eight input margins.
   assert(numel(vg)==2*numel(I)+8,'CBFJointSD:QpRowLayout','Unexpected joint QP row layout.');
   sel=[1:numel(I),numel(I)+9:numel(vg)];vg=vg(sel);J=zeros(numel(rr),numel(z));G=zeros(numel(vg),numel(z));good=true;
   try
    step=1e-5*ones(nd,1);step(z+step>hi)=-1e-5;
    UP=V.u0+diag(E.scale.*step(1:4));J=eye(4);
    if mode==4,[~,Jd]=evaluateInputResidual(E,V.u0);J=[diag(1./E.rs)*Jd;1e-3*eye(4)];end
    if freeCertificateThrust,J=[J,zeros(size(J,1),nd-4)];end
    if freeCertificateThrust
     Z37=repmat(z,1,nd)+diag(step);UP37=E.center+E.scale.*Z37(1:4,:);Ec37=E;Ec37.nextCertificateThrust=decodeProofThrust(Z37,UP37);GG=evaluateSafetyRows(Ec37,S,pol,UP37,ns);
    else,GG=evaluateSafetyRows(E,S,pol,UP,ns);end;G=(GG(sel,:)-vg)./step';
   catch ME,good=false;badReason=getReport(ME,'extended','hyperlinks','off');end
   if ~good,ef=-8;break;end
   % The gradient computation may itself have consumed the optional budget.
   % Do not launch another QP when a fully certified incumbent is available.
   if ~isempty(best)&&bv==0&&(optionalBudgetReached(E)||feasibleRefinementBudgetReached(E))
    d.optionalRefinementStopped=true;break;
   end
   qpClock=tic;d.qpCalls=d.qpCalls+1;
   try
    if ismember(pol,[21 22 23 24 25 26 27 28 32])&&min(vg)<-1e-9
     % Elastic restoration is an INTERNAL search direction only. A signed
     % residual variable permits seeking a small interior margin. No slack
     % survives into the actual physical/terminal rows or output gate.
     % The linearized real input box remains hard even in restoration.
     slackMask=ones(numel(vg),1); % actual input box remains hard via lo-z and hi-z
     [zz,~,ef]=quadprog(diag([1e-4*ones(1,nd),2]),[zeros(nd,1);1],[-G,-slackMask],vg,[],[],[lo-z;-1e-4],[hi-z;Inf],[zeros(nd,1);max(0,-min(vg))],op);
     if isempty(zz),dz=[];else,dz=zz(1:nd);end
    else
     Jq=J;rq=rr;
     if generatedJointProblem&&mode==4,cs50=max(norm(J(:,1:4),'fro'),1e-12);Jq=J/cs50;rq=rr/cs50;end
     [dz,~,ef]=quadprog(2*(Jq'*Jq)+1e-9*eye(numel(z)),2*Jq'*rq,-G,vg,[],[],lo-z,hi-z,zeros(numel(z),1),op);
    end
   catch ME,qpMs=1000*toc(qpClock);d.qpSolveMs=d.qpSolveMs+qpMs;d.qpMaxMs=max(d.qpMaxMs,qpMs);d.solverError=ME.message;ef=-999;break;end
   qpMs=1000*toc(qpClock);d.qpSolveMs=d.qpSolveMs+qpMs;d.qpMaxMs=max(d.qpMaxMs,qpMs);
   % A solver call is not interruptible here. Avoid subsequent optional
   % candidate work if it has consumed the budget. Final gate is mandatory.
   if ~isempty(best)&&bv==0&&(optionalBudgetReached(E)||feasibleRefinementBudgetReached(E))
    d.optionalRefinementStopped=true;break;
   end
   if sharedFeasibleOptimizer&&~isempty(best)&&bv==0&&isequal(best,z)
    prev62=z;cost62=bc;
    if isempty(dz)||ef<=0||any(~isfinite(dz)),dz=[];optimizerStatistics(8)=optimizerStatistics(8)+1;end
    % One exact candidate batch, same objective and hard rows, no second QP.
    % Both modes get the same globalization. Coordinate directions come from
    % their own gradient, not a different physical objective.
    Z62=zeros(nd,0);if ~isempty(dz),Z62=prev62+dz*2.^(-(1:7));end
    jc62=J(:,1:4);gc62=jc62'*rr;L62=sum(jc62(:).^2);
    if isfinite(L62)&&L62>0&&all(isfinite(gc62))
     dc62=min(hi4,max(lo4,prev62(1:4)-gc62/L62))-prev62(1:4);
     dd62=[dc62;zeros(nd-4,1)];Z62=[Z62,prev62+dd62*[1 .25 .0625]];
     for ii62=1:4,dc1=zeros(nd,1);dc1(ii62)=dc62(ii62);if dc1(ii62)~=0,Z62=[Z62,prev62+dc1*.125];end;end
    end
    % First try the SQP full step; if it passes there is no extra batch.
    if ~isempty(dz),evaluateCandidate(prev62+dz,true);end
    if ~isequal(best,prev62),optimizerStatistics(2)=optimizerStatistics(2)+1;
    elseif optimizerStatistics(3)==0
     if optionalBudgetReached(E)||feasibleRefinementBudgetReached(E),d.optionalRefinementStopped=true;else,evaluateFeasibleDescentBatch(Z62);end
    end
    if isequal(best,prev62),optimizerStatistics(7)=optimizerStatistics(7)+1;break;end
    optimizerStatistics(9)=optimizerStatistics(9)+max(0,cost62-bc);z=best;if norm(z-prev62,inf)<1e-7,break;end;continue;
   end
   if isempty(dz)||ef<=0,break;end
   % Line-search evaluates exact nonlinear candidates, never relaxes hard constraints.
   prev=z;for ls=0:2,zz=prev+2^-ls*dz;evaluateCandidate(zz,true);if ~isempty(best)&&~isequal(best,prev),break;end,end
   if isempty(best)||isequal(best,prev),break;end;z=best;
   if norm(dz,inf)<1e-7,break;end
  end
 end % objective preparation/refinement is optional only with a strict witness
end
d.objectiveSkippedForBudget=objectiveSkippedForBudget;
d.optimizerStatistics=optimizerStatistics;d.candidateCacheHits=candidateCacheHits;d.boxProjectionOptimal=boxProjectionOptimal;ms=1000*toc(t)+bms;row(31:34)={ms,NaN,ef,evals};row{41}=bad;d.lastEvaluationError=badReason;if isempty(best),row{9}='NO_VALID_CANDIDATE';return;end;z=best;
% At an almost nominal optimizer result, test the exact raw input with the
% same proof coordinate. Never infer nominal feasibility from a tolerance.
if d.nominalInBounds&&~isequal(z(1:4),zref(1:4))&&norm(z(1:4)-zref(1:4),inf)<=1e-7
 exactNominal=z;exactNominal(1:4)=zref(1:4);
 if freeCertificateThrust
  proofThrust=decodeProofThrust(z,bestU);
  if useProofThrustFloor,exactNominal(5)=(proofThrust-memoizedProofThrustFloor(E.raw))/E.scale(1);
  else,exactNominal(5)=(proofThrust-E.raw(1))/E.scale(1);end
 end
 [nominalRows,nominalHold]=evaluateCandidateRows(exactNominal,E.raw,nv);
 proofCoordinateValid=true;
 if freeCertificateThrust
  exactProofThrust=decodeProofThrust(exactNominal,E.raw);
  proofCoordinateValid=isfinite(exactProofThrust)&&exactProofThrust>0&&exactProofThrust>=p.Tmin&&exactProofThrust<=p.Tmax;
 end
 if proofCoordinateValid&&all(exactNominal>=lo)&&all(exactNominal<=hi)&&all(isfinite(nominalRows))&&all(isfinite(nominalHold))&&all(nominalRows>=0)&&all(nominalHold>=0)
  z=exactNominal;bestU=E.raw;
 end
end
if objectiveSkippedForBudget,bc=NaN;else,bc=norm(objectiveResidual(z))^2;end;d.z=z;d.cost=bc;tt=tic;
try
 U=bestU;
 if ~all(isfinite(U))||min(physicalInputMargins(U,p))<-1e-8,row{9}='OUT_OF_INPUT_BOX';d.u=U;row{32}=1000*toc(tt);return;end
 % Online final gate: actual output, same generated evaluator and fine grid.
 if freeCertificateThrust,E.nextCertificateThrust=decodeProofThrust(z,U);d.nextCertificateThrust=E.nextCertificateThrust;end
 E.rankTerminalReserve=true; % same physical input; choose among certified schedules only
 d.terminalReserveScore=[];
 if pol==32&&isfield(E,'directTerminalContext')&&hasObstacleCertificate(E.C)&&E.C.angularCertificate.prefixIndex<=E.C.angularCertificate.obstacleCertificate.N
  [go,ho,~,early,sch,score]=evaluatePrefixOrTerminalRows(E,U,true);d.useDirectTerminal=early;
  if early,E.useDirectTerminal=true;d.nextPlaneSchedules=sch;E.nextPlaneSchedules=sch;d.terminalReserveScore=score;
  else,if isfield(E,'nextCertificateThrust'),E=rmfield(E,'nextCertificateThrust');d=rmfield(d,'nextCertificateThrust');end;end
 elseif usesGeneratedRows(E.C)&&freeCertificateThrust&&hasObstacleCertificate(E.C),[go,ho,~,d.nextPlaneSchedules,d.terminalReserveScore]=evaluateTerminalCertificate('rows',E,U);E.nextPlaneSchedules=d.nextPlaneSchedules;
 else,[go,ho]=evaluateSafetyRows(E,S,pol,U,nv);end
 % Secondary certificate selection at EXACTLY the already selected physical input.
 % The primary cost and four real input coordinates do not change.
 % A negative trial reserve must not be ignored merely because a wall-clock
 % deadline for OPTIONAL cost improvement has elapsed. Same actual input,
 % finite existing proof-thrust candidates, no new SQP or physical constraint.
 d.reserveSelectionRequired=~isempty(d.terminalReserveScore)&&any(d.terminalReserveScore(:)<0);
 d.reserveSelectionAttempted=false;d.reserveSelectionMs=0;d.reserveSelectionImproved=false;d.reserveSelectionChanged=false;
 if (~isfield(E.C,'fixedInputProofRefinement')||E.C.fixedInputProofRefinement)&&generatedJointProblem&&freeCertificateThrust&&isfield(d,'nextCertificateThrust')&&(useProofThrustFloor||(isfield(d,'useDirectTerminal')&&d.useDirectTerminal))&&((d.reserveSelectionRequired&&E.C.reserveSelectionOutsideBudget)||~optionalBudgetReached(E))
  reserveClock=tic;d.reserveSelectionAttempted=true;
  Et49=E;if ~useProofThrustFloor,Et49.terminalContext=E.directTerminalContext;end
  [tn49,g49,h49,sch49,a49,score49]=selectCertificateThrustAtFixedInput(Et49,U,d.nextCertificateThrust,go,ho,d.terminalReserveScore);d.proofThrustSelectionStatistics=a49;
  if tn49~=d.nextCertificateThrust
   d.reserveSelectionImproved=~isempty(d.terminalReserveScore)&&~isempty(score49)&&min(score49(:))>min(d.terminalReserveScore(:));
   E.nextCertificateThrust=tn49;d.nextCertificateThrust=tn49;go=g49;ho=h49;d.terminalReserveScore=score49;
   if hasObstacleCertificate(E.C),E.nextPlaneSchedules=sch49;d.nextPlaneSchedules=sch49;end
   if useProofThrustFloor,z(5)=(tn49-memoizedProofThrustFloor(U))/E.scale(1);else,z(5)=(tn49-U(1))/E.scale(1);end
   d.z=z; % same primary coordinates; only auxiliary coordinate changed
   d.reserveSelectionChanged=true;
  end
  d.reserveSelectionMs=1000*toc(reserveClock);
 end
 d.minimumSuccessorRow=min(go);d.minimumHoldRow=minimumOrNaN(ho);gateOK=all(go>=-1e-8)&&all(ho>=-1e-9)&&min(physicalInputMargins(U,p))>=-1e-8;if sharedFeasibleOptimizer,gateOK=all(isfinite(go))&&all(isfinite(ho))&&all(go>=0)&&all(ho>=0)&&all(physicalInputMargins(U,p)>=0);end;row{32}=1000*toc(tt);
 % The online input selection ends here. Plant propagation and numerical audits are separate.
 d.inputSelectionElapsedMs=1000*toc(selectionStartTime);
 % Runtime ends with the analytic hold and successor gate. The original
 % plant integrates the selected ZOH input; no duplicate integration here.
 d.u=U;d.stageValues=[go(:);ho(:)];d.holdLowerBounds=ho(:);d.successorRows=go(:);
 d.nominalFeasible=isequal(U,E.raw)&&gateOK;d.nominalOK=d.nominalFeasible;
 if gateOK&&inK,row{9}='SAMPLED_IN_K_WITNESS';else,row{9}='NO_SAMPLED_WITNESS';end

catch ME,d.verifyError=getReport(ME,'extended','hyperlinks','off');row{9}='OUTPUT_OR_VERIFY_UNRESOLVED';if contains(lower(ME.message),'singular'),row{9}='OUTPUT_CHART_SINGULAR';end;end
if ~isfinite(row{32}),row{32}=1000*toc(tt);end
 function evaluateFeasibleDescentBatch(Z)
  if isempty(Z),return;end
  tb50=tic;optimizerStatistics(3)=optimizerStatistics(3)+1;
  valid=all(isfinite(Z),1)&all(Z>=lo,1)&all(Z<=hi,1);Z=Z(:,valid);
  % Coordinate directions and geometric backtracking can generate the same
  % exact candidate. Preserve first occurrence and cost ordering.
  if size(Z,2)>1,[~,keep]=unique(Z.','rows','stable');Z=Z(:,keep);end
  if isempty(Z),optimizerStatistics(6)=optimizerStatistics(6)+1000*toc(tb50);return;end
  % Exact same cost, vectorized polynomial evaluation. Remove candidates
  % which cannot improve the accepted cost before any safety computation.
  UP=E.center+E.scale.*Z(1:4,:);
  if mode==4,if sharedFeasibleOptimizer,RR=centeredVirtualResidual(Z(1:4,:));else,RR=[(evaluateInputResidual(E,UP)-E.rt)./E.rs;1e-3*(Z(1:4,:)-zref(1:4))];end;else,RR=Z(1:4,:)-zref(1:4);end
  cc=sum(RR.^2,1);valid=isfinite(cc)&cc<bc;
  if sharedFeasibleOptimizer&&mode==1&&~isempty(best),dd=Z(1:4,:)-best(1:4);cc=sum(dd.^2+2*(best(1:4)-zref(1:4)).*dd,1);valid=isfinite(cc)&cc<0;end
  TT=[];if freeCertificateThrust,TT=decodeProofThrust(Z,UP);valid=valid&isfinite(TT)&TT>0&TT>=p.Tmin&TT<=p.Tmax;TT=TT(valid);end
  Z=Z(:,valid);UP=UP(:,valid);cc=cc(valid);
  if isempty(Z),optimizerStatistics(6)=optimizerStatistics(6)+1000*toc(tb50);return;end
  try
   % Reuse exact scalar evaluations from THIS optimization only. No
   % rounded keys, no reuse across a state/geometry/certificate transaction.
   cachedGood=false(1,size(Z,2));uncached=true(1,size(Z,2));
   for candidateIndex=1:size(Z,2)
    cacheIndex=find(all(cachedCoordinates==Z(:,candidateIndex),1),1);
    if ~isempty(cacheIndex)
     cv=cachedEvaluations{cacheIndex};uncached(candidateIndex)=false;
     cachedGood(candidateIndex)=cv.ok&&all(isfinite(cv.g))&&all(isfinite(cv.hm))&&all(cv.g>=0)&&all(cv.hm>=0);
     candidateCacheHits=candidateCacheHits+1;
    end
   end
   good=cachedGood;
   if any(uncached)
    optimizerStatistics(4)=optimizerStatistics(4)+nnz(uncached);evals=evals+nnz(uncached);
    % Exact same batch proof coordinate, no repeated angular envelope.
    if freeCertificateThrust,Ec=E;Ec.nextCertificateThrust=TT(uncached);[gg,hh]=evaluateSafetyRows(Ec,S,pol,UP(:,uncached),nv);
    else,[gg,hh]=evaluateCandidateRows(Z(:,uncached),UP(:,uncached),nv);end
    good(uncached)=all(isfinite(gg),1)&all(isfinite(hh),1)&all(gg>=0,1)&all(hh>=0,1);
   end
   [~,ord]=sort(cc,'ascend');oldBest=best;
   for ii50=ord
    if ~good(ii50),continue;end
    % Scalar recheck uses the incumbent candidate-selection and final
    % gate path. No relaxation, no candidate is applied by this helper.
    [v50,ok50]=evaluateCandidate(Z(:,ii50),false);
    if ok50&&all(v50.g>=0)&&all(v50.hm>=0)
     evaluateCandidate(Z(:,ii50),true);
     if ~isequal(best,oldBest),optimizerStatistics(5)=optimizerStatistics(5)+1;break;end
    end
   end
  catch ME50,bad=bad+1;badReason=['REV050 batch descent: ',ME50.message];end
  optimizerStatistics(6)=optimizerStatistics(6)+1000*toc(tb50);
 end
 function r=centeredVirtualResidual(Z)
  % Same D1 polynomial residual difference; subtract basis before multiply.
  % The nominal coordinate has EXACTLY zero objective, including roundoff.
  B=generatedResidualBasis(Z)-nominalResidualBasis;
  r=[(E.residualPolynomial*B)./E.rs;1e-3*(Z-zref(1:4))];
 end
 function r=objectiveResidual(z)
  if mode==4
   if isequal(z(1:4),zref(1:4)),r=zeros(8,1);else,r=centeredVirtualResidual(z(1:4));end
  else,r=z(1:4)-zref(1:4);end
 end
 function f=obj(z)
  try,r=objectiveResidual(z);f=r'*r;if ~isfinite(f),f=1e30;end;catch,f=1e30;end
 end
 function rc=recoveryDeficit(~),rc=0;end
 function yes=betterCandidate(vv,rc,cc,z)
  if sharedFeasibleOptimizer
   if vv==0&&bv>0,yes=true;return;elseif vv>0&&bv==0,yes=false;return;elseif vv==0&&bv==0
    if mode==1&&~isempty(best),dd=z(1:4)-best(1:4);yes=dd'*(dd+2*(best(1:4)-zref(1:4)))<0;else,yes=cc<bc;end;return;
   end
  end
  yes=vv<bv-1e-10||(abs(vv-bv)<=1e-10&&(rc<br-1e-10||(abs(rc-br)<=1e-10&&cc<bc)));
 end
 function f= memoizedProofThrustFloor(u)
  % Per-trial exact scalar memo. No rounding, no cross-tick reuse, no
  % approximation of hard rows; batch evaluations keep their original path.
  if size(u,2)~=1||~all(isfinite(u)),f=minimumProofThrust(E,u);return;end
  ix=find(all(proofFloorInputs==u,1),1);if ~isempty(ix),f=proofFloorValues(ix);return;end
  f=minimumProofThrust(E,u);if isfinite(f)&&size(proofFloorInputs,2)<64,proofFloorInputs(:,end+1)=u;proofFloorValues(end+1)=f;end
 end
 function tn=decodeProofThrust(z,u)
  if useProofThrustFloor,tn=memoizedProofThrustFloor(u)+E.scale(1)*z(5,:);else,tn=u(1,:)+E.scale(1)*z(5,:);end
 end
 function [gg,hh]=evaluateCandidateRows(z,u,n)
  Ec=E;if freeCertificateThrust,Ec.nextCertificateThrust=decodeProofThrust(z,u);end
  [gg,hh]=evaluateSafetyRows(Ec,S,pol,u,n);
 end
 function z=expandProofCoordinate(z)
  if freeCertificateThrust&&numel(z)==4
   if useProofThrustFloor,u4=E.center+E.scale.*z;z5=max(0,(currentProofThrust-memoizedProofThrustFloor(u4))/E.scale(1));else,z5=(currentProofThrust-E.center(1)-E.scale(1)*z(1))/E.scale(1);end
   z=[z;z5];
  end
 end
 function [V,ok]=evaluateCandidate(z,track)
  z=expandProofCoordinate(z);
  idx44=[];if generatedJointProblem&&~isempty(cachedCoordinates),idx44=find(all(cachedCoordinates==z,1),1);end
  if ~isempty(idx44),V=cachedEvaluations{idx44};ok=V.ok;candidateCacheHits=candidateCacheHits+1;
  elseif ~isempty(cache)&&isequal(z,cache),V=cached;ok=V.ok;candidateCacheHits=candidateCacheHits+1;else
   evals=evals+1;try
    if isempty(I)
     uu=decodeCandidateInput(z);m=physicalInputMargins(uu,p);V=struct('g',m./[E.scale(1);E.scale(1);p.tauMax;p.tauMax],'hm',zeros(0,1),'inputMin',min(m),'u0',uu);
    else,uu=decodeCandidateInput(z);[gg,hm]=evaluateCandidateRows(z,uu,ns);V=struct('g',gg,'hm',hm,'inputMin',min(physicalInputMargins(uu,p)),'u0',uu);end;ok=true;catch ME,V=struct('g',-1e3*ones(ng,1),'ok',false);ok=false;bad=bad+1;badReason=getReport(ME,'extended','hyperlinks','off');end;V.ok=ok;cache=z;cached=V;
   if generatedJointProblem&&ok&&size(cachedCoordinates,2)<64,cachedCoordinates(:,end+1)=z;cachedEvaluations{end+1}=V;end
  end
  if track&&ok&&all(z>=lo-1e-10)&&all(z<=hi+1e-10)
   if freeCertificateThrust,tc=decodeProofThrust(z,V.u0);if ~isfinite(tc)||tc<p.Tmin||tc>p.Tmax||tc<=0,return;end;end
   vv=max(0,-min(V.g));if sharedFeasibleOptimizer,vv=max(vv,max(0,-V.inputMin));if any(~isfinite(V.g))||any(~isfinite(V.hm)),vv=Inf;end;end;if ismember(pol,[21 22 23 24 25 26 27 28 32])&&~isempty(I),vv=max(vv,max(0,-min(V.hm)/.1));end;cc=obj(z);rc=recoveryDeficit(V);
   if betterCandidate(vv,rc,cc,z),best=z;bestU=V.u0;bv=vv;br=rc;bc=cc;end
  end
 end
 function u=decodeCandidateInput(z)
  if isequal(z(1:4),zref(1:4)),u=E.raw;else,u=E.center+E.scale.*z(1:4);end
 end
end

function reached=optionalBudgetReached(E)
reached=~(isfield(E.C,'offlineFixedWorkReplay')&&E.C.offlineFixedWorkReplay)&&isfield(E,'runtimeClock')&&toc(E.runtimeClock)>=E.C.optionalOptimizationBudgetSeconds;
end

function reached=feasibleRefinementBudgetReached(E)
% The elapsed-time budget is a voluntary work limit, never a WCET claim.
reached=~(isfield(E.C,'offlineFixedWorkReplay')&&E.C.offlineFixedWorkReplay)&&isfield(E,'runtimeClock')&&toc(E.runtimeClock)>=E.C.feasibleRefinementBudgetSeconds;
end

function [h,hd,names,scale]=physicalBarrierValues(x,C,obs,geo,selected)
if nargin<5,selected=1:(5+3*numel(obs));end
if isempty(obs)&&isfield(C,'physicalBarrierConstants'),[h,hd]=physicalBarrierRows(x,C.physicalBarrierConstants);names={'BODY_ANGLE','CABLE_ANGLE','GROUND_1','GROUND_2','GROUND_3'};scale=.1*ones(5,1);return;end
% Geometry and state-only rate shared by all 4 input modes; no acos.
p=C.p;q=x(19:21);qd=cross(x(22:24),q);pl=x(13:15);v=x(16:18);R=rotationFromEulerZYX(x(4:6));b=R(:,3);bd=R*cross(x(10:12),[0;0;1]);h=[b(3)-cosd(p.bodyDeg);-q(3)-cosd(p.cableDeg)];hd=[bd(3);-qd(3)];names={'BODY_ANGLE','CABLE_ANGLE'};scale=[.1;.1];
for k=1:3,g=C.parts(k);Q=g.base+g.d*q*q';a=sqrt(Q(3,3));h(end+1,1)=pl(3)-g.s*q(3)-a;hd(end+1,1)=v(3)-g.s*qd(3)-g.d*q(3)*qd(3)/a;names{end+1}=sprintf('GROUND_%d',k);scale(end+1,1)=.1;end
for j=1:numel(obs),for k=1:3,ii=5+3*(j-1)+k;try,[a,dp,dq]=ellipsoidBarrierGeometry(pl,q,C.parts(k),obs(j),geo,C);rate=dp*v+dq*qd;catch ME,if ismember(ii,selected),rethrow(ME);end;a=NaN;rate=NaN;end;h(end+1,1)=a;hd(end+1,1)=rate;names{end+1}=sprintf('OBSTACLE_%d_PART_%d',j,k);if geo==1,scale(end+1,1)=.1;else,scale(end+1,1)=1;end,end,end
end
function C=preparePhysicalModel(p,H)
C=struct('p',p,'H',H,'pwTol',2e-13);
a=p.L/2+p.rC;b=sqrt(a*p.rC);C.parts=[struct('s',p.L,'base',p.rQ^2*eye(3),'d',0,'amin',p.rQ),struct('s',p.L/2,'base',b^2*eye(3),'d',a^2-b^2,'amin',b),struct('s',0,'base',p.rL^2*eye(3),'d',0,'amin',p.rL)];
end

function A=skewMatrix(w)
A=[0,-w(3),w(2);w(3),0,-w(1);-w(2),w(1),0];
end

function R=rotationFromEulerZYX(e)
a=e(1);b=e(2);c=e(3);R=[cos(c),-sin(c),0;sin(c),cos(c),0;0,0,1]*[cos(b),0,sin(b);0,1,0;-sin(b),0,cos(b)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
end


function validatePhysicalParameters(p)
assert(all(isfinite([p.m;p.ml;p.L;p.J;p.g;p.Tmin;p.Tmax;p.tauMax;p.vz6Max;p.rQ;p.rL;p.rC;p.clear;p.sensor]))&&numel(p.J)==3&&numel(p.tauMax)==3&&min([p.m;p.ml;p.L;p.J;p.g;p.tauMax;p.vz6Max;p.rQ;p.rL;p.rC;p.clear;p.sensor])>0&&p.Tmin>=0&&p.Tmax>p.Tmin);
end


function [h,dp,dq]=ellipsoidBarrierGeometry(P,q,g,O,geo,C)
% Original-centre body/load spheres and cable outer ellipsoid. H01 exterior
% support distance using original KKT; H06 original PW root and margin.
r=P-g.s*q-O.p;Q=g.base+g.d*(q*q');[hp,s,res,~]=perramWertheimContact(r,Q,O.Q,C);assert(res<=1e-8,'PW residual');
K=(1-s)*O.Q+s*Q;y=K\r;
if geo==1
 n=unitDirectionOrDefault(y,[1;0;0]);
 if hp>0
  [n,d,~,~,stat]=separatingNormalOptimization(r,Q,O.Q,n,C);assert(strcmp(stat,'EXTERIOR_KKT_OK'),'H01 exterior KKT unresolved');
 else
  % Intersecting sets: negative witness only; not signed-distance claim.
  d=gapfun(r,Q,O.Q,n);
 end
 h=d-C.p.clear;dp=n';dq=-g.s*n'-g.d*(n'*q)*n'/support(Q,n);
else
 h=hp-((1+C.p.clear/(g.amin+O.amin))^2-1);dp=2*s*(1-s)*y';dq=-g.s*dp-2*s^2*(1-s)*g.d*(y'*q)*y';
end
end


function [h,s,res,it]=perramWertheimContact(r,Qs,Qo,C)
if norm(r)==0, h=-1; s=.5; res=0; it=0; return; end
% whiten then diagonalize, strictly concave scalar F. Scaling r avoids
% root criterion becoming meaningless for near-concentric centers.
L=chol(Qo,'lower'); D=L\Qs/L'; D=(D+D')/2; [V,d]=eig(D,'vector'); z=V'*(L\r); zz=z.^2; sc=sum(zz); a=zz/sc;
lo=0; hi=1; s=.5;
for it=1:100
    den=1+(d-1)*s; fp=sum(a.*((1-2*s)-(d-1)*s^2)./den.^2);
    fpp=-2*sum(a.*d./den.^3);
    if fp>0, lo=s; else, hi=s; end
    if abs(fp)<=C.pwTol || hi-lo<=2e-15, break; end
    sn=s-fp/fpp; if ~isfinite(sn)||sn<=lo||sn>=hi, sn=(lo+hi)/2; end
    s=sn;
end
A=(1-s)*Qo+s*Qs; y=A\r; h=s*(1-s)*(r'*y)-1;
res=abs((1-2*s)*(r'*y)-s*(1-s)*(y'*(Qs-Qo)*y))/max(sc,realmin);
end




function [n,d,res,it,status]=separatingNormalOptimization(r,Qs,Qo,seed,C)
% For exterior, solve KKT: r-supportpoints=d*n, ||n||=1. Positive d
% plus support witness gives global distance (primal and dual coincide).
% For interior, use multi-start ascent on sphere, explicitly approximate.
n=seed; d=gapfun(r,Qs,Qo,n); it=0;
if d>0
    for it=1:40
        [f,J]=separatingNormalResidual(r,Qs,Qo,n,d); res=norm(f);
        if res<2e-12*(1+norm(r)), break; end
        step=-J\f; a=1; accepted=false;
        for ls=1:25
            nn=n+a*step(1:3); dd=d+a*step(4);
            if norm(nn)>1e-9 && dd>0
                fn=separatingNormalResidual(r,Qs,Qo,nn,dd);
                if norm(fn)<res, n=nn; d=dd; accepted=true; break; end
            end
            a=a/2;
        end
        if ~accepted, break; end
    end
    n=n/norm(n); d=gapfun(r,Qs,Qo,n); e=r-supportpoint(Qs,n)-supportpoint(Qo,n); res=norm(e-d*n);
    if d>0 && res<=1e-9*(1+norm(r)), status='EXTERIOR_KKT_OK'; else, status='EXTERIOR_KKT_UNRESOLVED'; end
else
    % No global interior signed distance certificate from local search.
    seeds=[seed, -seed, eye(3),-eye(3),unitDirectionOrDefault(r,seed)]; best=-inf;
    for j=1:size(seeds,2)
        nn=seeds(:,j); val=gapfun(r,Qs,Qo,nn);
        for k=1:100
            grad=r-supportpoint(Qs,nn)-supportpoint(Qo,nn); grad=grad-nn*(nn'*grad);
            if norm(grad)<1e-10, break; end
            a=1/max(1,norm(r)+sqrt(norm(Qs))+sqrt(norm(Qo))); accepted=false;
            for ls=1:20
                nt=unitDirectionOrDefault(nn+a*grad,nn); vt=gapfun(r,Qs,Qo,nt);
                if vt>val+1e-4*a*(grad'*grad), nn=nt; val=vt; accepted=true; break; end
                a=a/2;
            end
            if ~accepted, break; end
        end
        it=it+k;
        if val>best, best=val; n=nn; end
    end
    d=best; res=norm(r-supportpoint(Qs,n)-supportpoint(Qo,n)-d*n); status='INTERIOR_OR_CONTACT_MULTISTART_NOT_GLOBAL';
end
end




function [f,J]=separatingNormalResidual(r,Qs,Qo,n,d)
a=support(Qs,n); b=support(Qo,n); ys=Qs*n/a; yo=Qo*n/b;
f=[r-ys-yo-d*n; n'*n-1];
if nargout>1, J=[-Qs/a+ys*ys'/a-Qo/b+yo*yo'/b-d*eye(3),-n;2*n',0]; end
end




function v=support(Q,n), v=sqrt(max(0,n'*Q*n)); end




function p=supportpoint(Q,n), p=Q*n/support(Q,n); end




function d=gapfun(r,Qs,Qo,n), d=n'*r-support(Qs,n)-support(Qo,n); end




function q=unitDirectionOrDefault(x,f), if norm(x)>0, q=x/norm(x); else, q=f/norm(f); end, end


% Original HLC generated functions and plant RHS (embedded).



function m=physicalInputMargins(u,p)
m=[u(1)-p.Tmin;p.Tmax-u(1);p.tauMax-u(2:4);p.tauMax+u(2:4)];
end

function R=rotArc(n,t)
K=skewMatrix(n);R=eye(3)+sin(t)*K+(1-cos(t))*(K*K);
end
function G=preparePhysicalBarrierConstants(C)
% Generate/prepare-time constants only. No obstacle/reference/trajectory data.
p=C.p;G=struct('cosQ',cosd(p.bodyDeg),'cosC',cosd(p.cableDeg),'s',[p.L;p.L/2;0],'b2',[p.rQ^2;C.parts(2).base(3,3);p.rL^2],'d',[0;C.parts(2).d;0]);
end
function [h,hd]=physicalBarrierRows(X,G)
% Fixed generated-style vectorized h and Lie derivative; 5 x N.
q=X(19:21,:);v=cross(X(22:24,:),q);z=q(3,:);zd=v(3,:);ph=X(4,:);th=X(5,:);w=X(10:12,:);
bz=cos(ph).*cos(th);bzd=-sin(th).*w(2,:)-cos(th).*sin(ph).*w(1,:); % check via R third row dot (w cross e3)
% R third row [-sin(th),cos(th)*sin(ph),cos(th)*cos(ph)].
rad=sqrt(G.b2+G.d.*z.^2);
h=[bz-G.cosQ;-z-G.cosC;X(15,:)-G.s.*z-rad];
hd=[bzd;-zd;X(18,:)-G.s.*zd-G.d.*z.*zd./rad];
end
function [g,hm]=evaluateSafetyRows(E,S,pol,U,n) %#ok<INUSD>
assert(pol==32&&~isempty(S.idx),'CBFJointSD:Rows','The joint certificate row selection is invalid.');[g,hm]=evaluateJointCertificateRows(E,U);
end

function z=cross(a,b)
z=[a(2,:).*b(3,:)-a(3,:).*b(2,:);a(3,:).*b(1,:)-a(1,:).*b(3,:);a(1,:).*b(2,:)-a(2,:).*b(1,:)];
end
function z=dot(a,b)
z=sum(a.*b,1);
end
function D=prepareResidualInterpolation(p)
% Fixed tensor interpolation basis; parameter-only. Degree <=3 in T,
% total degree <=2 in torque. Not a fitted surrogate: exact polynomial space.
A=[zeros(3,1),eye(3),-eye(3),[1;1;0],[1;0;1],[0;1;1]];
% The emitted HLC DAG has no T^3*tau or T^2*tau^2 term. Affine
% normalization preserves the nested degree sets (2,2,1,0) in torque.
% Two full torque sections, one affine section, one constant section.
z=[repelem([-1,1,-.5,.5],[10,10,4,1]);A,A,A(:,1:4),A(:,1)];V=residualPolynomialBasis(z);
assert(rcond(V)>1e-5,'D polynomial basis ill-conditioned');
D=struct('z',z,'V',V,'invV',V\eye(size(V,1)),'cond',cond(V),'center',[(p.Tmax+p.Tmin)/2;zeros(3,1)],'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);
D.physicalNodes=D.center+D.scale.*D.z; % flight-constant interpolation nodes
% Binomial affine change of basis: u=center+scale.*z. The torque center is
% zero. The fixed 25 x 25 matrix maps physical monomials to normalized ones.
% Retain interpolation only for the explicit offline regression.
qExp=[0 0 0;eye(3);2*eye(3);1 1 0;1 0 1;0 1 1];
exponents=[zeros(10,1),qExp;ones(10,1),qExp;2*ones(4,1),qExp(1:4,:);3,0,0,0];
D.physicalToNormalized=zeros(25);
for j=1:25
 exponent=exponents(j,:);torqueScale=prod(D.scale(2:4).'.^exponent(2:4));
 for k=0:exponent(1)
  i=find(all(exponents==[k,exponent(2:4)],2),1);
  D.physicalToNormalized(j,i)=nchoosek(exponent(1),k)*D.center(1)^(exponent(1)-k)*D.scale(1)^k*torqueScale;
 end
end
end
function [V,dV]=residualPolynomialBasis(z)
% Exact sparse polynomial space of the current ZOH residual DAG.
t=z(1,:);a=z(2,:);b=z(3,:);c=z(4,:);o=ones(size(t));n=zeros(size(t));
Q=[o;a;b;c;a.^2;b.^2;c.^2;a.*b;a.*c;b.*c];
V=[Q;t.*Q;t.^2.*Q(1:4,:);t.^3];
if nargout>1
 assert(size(z,2)==1,'D polynomial Jacobian expects one point');dV=zeros(25,4);
 dV(:,1)=[zeros(10,1);Q;2*t*Q(1:4);3*t^2];
 dQ=[n,n,n;o,n,n;n,o,n;n,n,o;2*a,n,n;n,2*b,n;n,n,2*c;b,a,n;c,n,a;n,c,b];
 dV(:,2:4)=[dQ;t*dQ;t^2*dQ(1:4,:);zeros(1,3)];
end
end
function P=constructResidualPolynomial(E)
D=E.C.residualInterpolation;
% Direct generated coefficients, no online interpolation or residual grid.
x=E.x;if isfield(E,'objectiveState'),x=E.objectiveState;end
if isfield(E.C,'offlineCoefficientMex')&&E.C.offlineCoefficientMex
 assert(isfield(E.C,'offlineFixedWorkReplay')&&E.C.offlineFixedWorkReplay,'CBFJointSD:MexOfflineOnly');
 K=CBF_REAL_JOINT_SD_HLC_COEFFICIENTS_MEX(x,E.C.p,E.rr,E.C.gain{:});
else
 K=CBF_REAL_JOINT_SD_HLC_COEFFICIENTS(x,E.C.p,E.rr,E.C.gain{:});
end
P=K*D.physicalToNormalized;assert(all(isfinite(P(:))),'D polynomial nonfinite');
end

function [r,J]=evaluateInputResidual(E,U)
if nargout>1,[r,J]=evaluateResidualPolynomial(E,U);else,r=evaluateResidualPolynomial(E,U);end
end

function [z,ok]=certificateInputSeed(E,mode,lo,hi)
assert(ismember(mode,[1 4]),'CBFJointSD:Method','Unsupported joint sampled-data optimization method.');u=E.certificateInputSeed;z=[];ok=false;if isempty(u),return;end
z=(u-E.center)./E.scale;ok=all(isfinite(z))&&all(z>=lo-1e-12)&&all(z<=hi+1e-12);
end

function G=prepareOriginalAngularCertificate(p,H)
% Exact-model SD terminal set. Torque held at -J*w_k/H; proof constants.
jmin=min(p.J);jmax=max(p.J);c=(jmax-jmin)/(2*jmin^(3/2));k=1/H;
% E=||sqrt(J)w||. s(t)<=s0*(1+t/H), contraction rho<=c*(7/3)*H*smax.
sbox=min(p.tauMax./(k*sqrt(p.J)));smax=sbox;if c>0,smax=min(smax,0.5/(c*(7/3)*H));end
rho=c*(7/3)*H*smax;D=(1.5*H/sqrt(jmin))/(1-rho);
G=struct('k',k,'c',c,'smax',smax,'rho',rho,'D',D);
end
function m=quadMin(h,v,a,H)
m=min(h,h+v*H+.5*a*H^2);if a>0,t=min(H,max(0,-v/a));m=min(m,h+v*t+.5*a*t^2);end
end
function r=legacyDiagnosticGuard(action,varargin)
% Record causes, not warnings suppression. Bounded storage, count all events.
persistent G;if isempty(G)||strcmp(action,'reset'),G=struct('box',0,'invalid',0,'jac',0,'events',{{}});end
if ismember(action,{'box','invalid','jac'}),G.(action)=G.(action)+1;if numel(G.events)<12,G.events{end+1}=struct('kind',action,'data',{varargin});end;end;r=G;
end

function yes=usesSampledDataCertificate(C)
yes=isfield(C,'angularCertificate')&&isfield(C.angularCertificate,'active')&&C.angularCertificate.active;
end
function yes=hasObstacleCertificate(C)
yes=usesSampledDataCertificate(C)&&isfield(C.angularCertificate,'hasPrefix')&&C.angularCertificate.hasPrefix;
end
function B=suffix(pos,v,P,j,H)
% Scalar lower trajectories for the suffix; the acceleration and geometry
% bounds are fixed certificate data, independent of actual future inputs.
% For j=N+1 this is the terminal brake reserve with Aend.
if j<=P.N
 t=(0:P.N-j)*H;vv=v+P.dv(j:P.N)-P.dv(j);pp=pos+v*t+P.dp(j:P.N)-P.dp(j)-P.dv(j)*t;
 aa=P.a(j:P.N);mn=min(pp,pp+H*vv+.5*H^2*aa);ii=aa>0;tr=zeros(size(aa));tr(ii)=min(H,max(0,-vv(ii)./aa(ii)));mn(ii)=min(mn(ii),pp(ii)+tr(ii).*vv(ii)+.5*aa(ii).*tr(ii).^2);
 t=(P.N-j+1)*H;pe=pos+v*t+P.dp(end)-P.dp(j)-P.dv(j)*t;ve=v+P.dv(end)-P.dv(j);
 B=min(mn-P.cap(:,j:P.N),[],2);
else,pe=pos;ve=v;B=inf(3,1);end
B=min(B,pe-P.capEnd-.5*min(ve,0)^2/P.Aend);
end
function t=initialCertificateThrust(p)
t=min(p.Tmax,max(p.Tmin,1.15*(p.m+p.ml)*p.g));
end
function [q,qd,R,y,pg,vg]=centerOfMassState(x,C)
p=C.p;k=p.m*p.L/(p.m+p.ml);q=x(19:21);qd=cross(x(22:24),q);R=rotationFromEulerZYX(x(4:6));y=sqrt(p.J).*x(10:12);pg=x(13:15)-k*q;vg=x(16:18)-k*qd;
end
function r=cableEnergyRadius(q,qd,R,T,p)
r=sqrt(max(0,1+q'*R(:,3)+p.m*p.L*(qd'*qd)/(2*T)));
end
function a=bodyTiltAngle(R)
a=atan2(norm(R(1:2,3)),R(3,3));
end
function a=energyToCableAngle(r)
% saturation at pi is conservative; membership also checks r<=sqrt(2).
a=acos(max(-1,min(1,1-r^2)));
end
function a=chordToAngle(d)
a=2*asin(min(1,max(0,d/2)));
end
function cap=groundSupportBounds(C)
p=C.p;k=p.m*p.L/(p.m+p.ml);z=[-1,-cosd(p.cableDeg)];cap=zeros(3,1);
for i=1:3,g=C.parts(i);cap(i)=max((g.s-k)*z+sqrt(g.base(1,1)+g.d*z.^2));end
end
function B=directionalBrakingReserve(h,v,A)
if A>0,B=h-.5*min(v,0)^2/A;else,B=-1e3-abs(h);end
end
function z=minimumRotationArcProjection(R,n,axis,l,r)
if isstruct(axis),z=minimumAnchoredArcProjection(n,axis,l,r);return;end
% Batched exact arc projection minimum, including all interior stationary minima.
e=[0;0;1];cc=(n'*R*axis)*(axis'*e);aa=n'*R*e-cc;bb=n'*R*cross(axis,e);z=min(cc+aa*cos(l)+bb*sin(l),cc+aa*cos(r)+bb*sin(r));t=mod(atan2(bb,aa)+pi-l,2*pi)+l;ii=t<=r;z(ii)=min(z(ii),cc-hypot(aa,bb));
end
function yes=usesGeneralCertificate(C)
yes=isfield(C,'generalCertificateEnabled')&&C.generalCertificateEnabled;
end
function [P,ok,why,pruned44,rank53]=constructCommonCertificate(x,C,obs,geo,rr,limit44)
if nargin<6,limit44=Inf;end;pruned44=0;rank53=[0 0 NaN NaN 0 0];tbuild54=tic;
% Direction-neutral common prefix + terminal certificate, for any number of
% static objects. Candidate generation is finite, hence admission incomplete.
p=C.p;H=C.H;G=C.angularCertificate;M=p.m+p.ml;[q,qd,R,y,pg,vg]=centerOfMassState(x,C);
P=struct('N',0,'dwell',0,'T',NaN,'Aend',NaN,'eEnd',NaN,'dEnd',NaN,'B0',NaN,'axisIndex',0,'score',Inf);ok=false;why='NO_COMMON_CERTIFICATE_IN_LIBRARY';
% The only reference information used is the current desired position/rate.
vref=rr(1:3,2);f=vref(1:2);if norm(f)<1e-8,f=rr(1:2,1)-x(13:14);end;if norm(f)<1e-8,f=R(1:2,1);end;if norm(f)<1e-8,f=[1;0];end;f=f/norm(f);F=[f,[-f(2);f(1)]];
% Uniform headings in a basis formed from current reference; no world-axis
% special cases. Tilt levels are certificate-library choices, not limits.
% For near-vertical requests choose a geometry-aligned horizontal basis;
% no additional headings or case-specific world axes are introduced.
if ~isempty(obs)&&norm(vref(1:2))<.2*abs(vref(3))
 shapeSum=zeros(2);for obstacleIndex=1:numel(obs),shapeSum=shapeSum+obs(obstacleIndex).Q(1:2,1:2);end
 [basisVectors,basisValues]=eig(shapeSum);[~,shortAxis]=min(diag(basisValues));
 f=basisVectors(:,shortAxis);if f'*F(:,1)<0,f=-f;end;F=[f,[-f(2);f(1)]];
end
angles=deg2rad(min(p.bodyDeg,p.cableDeg/2))*[.55,.90];bs=[R(:,3),[0;0;1]];
for bta=angles,for ih57=1:8,z=F*C.admissionScoreData.headings(:,ih57);bs(:,end+1)=[sin(bta)*z;cos(bta)];end;end
cg=groundSupportBounds(C);
% Constant-acceleration minimizer of the existing local tracking score.
tref=1.5;vr=rr(1:3,2);pr=rr(1:3,1)+p.m*p.L/M*[0;0;1]+tref*vr;
ades=(.5*tref^2*(pr-pg-tref*vg)+.2*tref*(vr-vg))/(.25*tref^4+.2*tref^2);
fdes=M*(ades+p.g*[0;0;1]);
if fdes(3)>0&&norm(fdes)>1e-10
 btarg=atan2(norm(fdes(1:2)),fdes(3));btarg=min(btarg,deg2rad(min(p.bodyDeg,p.cableDeg/2)));
 if norm(fdes(1:2))>1e-10,bs(:,end+1)=[sin(btarg)*fdes(1:2)/norm(fdes(1:2));cos(btarg)];end
end
% REV056: branch-and-bound on the ORIGINAL finite library. Only the
% inexpensive affine representative-motion score is evaluated for all
% descriptors. Tube, ground and obstacle geometry are built lazily.
% For the state-derived thrust, relax its value to the physical interval
% to obtain a lower bound; the actual original thrust is computed below.
% Production: rank cheap constant-acceleration descriptors, not a bound
% on the detailed prefix score. Build each detailed prefix only if visited.
% No candidate is eliminated by this heuristic ordering.
D56={};desc56=zeros(0,6);ord56=0;new62=true;
headingPriority=shapeAwareHeadingPriority(bs,pg,vg,rr,obs,C,x);
for ii=1:size(bs,2)
 bf=bs(:,ii);if bf(3)<=0,continue;end
 dw=unique([0,round(.4/H)]);indices=zeros(1,numel(dw));
 [aaScore,bbScore,ccScore]=admissionScoreQuadratic(pg,vg,C,rr,zeros(3,0),bf);
 for id=1:numel(dw)
  D56{end+1}=struct('heading',ii,'dwell',dw(id),'bf',bf,'built',false);indices(id)=numel(D56);
 end
 for margin=[0,1.08,1.15]
  for id=1:numel(dw)
   ord56=ord56+1;T=min(p.Tmax,max(p.Tmin,max(margin,1)*M*p.g/bf(3)));
   if margin==0&&aaScore>0,Ts=min(p.Tmax,max(p.Tmin,-bbScore/(2*aaScore)));else,Ts=T;end
   rankScore=(aaScore*Ts+bbScore)*Ts+ccScore;
   desc56(end+1,:)=[rankScore,ord56,indices(id),margin,T,headingPriority(ii)];
  end
 end
end
first61=isfield(C,'eventDrivenAdmissionEnabled')&&C.eventDrivenAdmissionEnabled;
rank53(1)=size(desc56,1);rank53(3)=1000*toc(tbuild54);rank53(4)=0;
[~,order56]=sortrows(desc56,[6 1 2]);cache56=cell(size(D56));state56=zeros(size(D56));best56=Inf;bestID56=Inf;
for kkord56=1:numel(order56)
 kk56=order56(kkord56);d56=desc56(kk56,:);
 tb56=tic;id=d56(3);margin=d56(4);T=d56(5);D=D56{id};
 if ~isfield(D,'N')
  D=measuredRateAttitudePrefix(R,x(10:12),D.bf,p,H,D.dwell,D.heading);D56{id}=D;
 end
 N=D.N;axis=D.axis;l=D.l;r=D.r;
 if state56(id)<0,rank53(3)=rank53(3)+1000*toc(tb56);continue;end
 if state56(id)>0,Q=cache56{id};rank53(6)=rank53(6)+1;
 else
  if new62
   Q=struct('O',obs,'T',T,'N',N,'dwell',D.dwell,'axisIndex',D.heading,'geo',geo,'joint33',true,'arc',D.arc,'Y',D.Y,'sep',{{}},'angle33',D.ang,'tau',D.tau,'defect',D.defect);
  else
   Q=struct('O',obs,'T',T,'N',N,'dwell',D.dwell,'axisIndex',D.heading,'geo',geo,'joint33',true,'arc',abs(diff(D.pos)),'Y',(sqrt(p.J).*axis)*D.rate,'sep',{{}},'angle33',D.ang);
   gy=cross(axis,p.J.*axis);w2lo=min(D.rate(1:end-1).^2,D.rate(2:end).^2);w2hi=max(D.rate(1:end-1).^2,D.rate(2:end).^2);Q.tau=(p.J.*axis)*D.aa+gy*((w2lo+w2hi)/2);Q.defect=norm(gy./sqrt(p.J))*(w2hi-w2lo)/2;
  end
  rank53(5)=rank53(5)+1;
  if any(any(abs(Q.tau)>p.tauMax+1e-12)),state56(id)=-1;rank53(3)=rank53(3)+1000*toc(tb56);continue;end
  yn=vecnorm(Q.Y,2,1);Q.e=zeros(1,N+1);Q.e(1)=norm(y)+.0001;if new62,Q.e(1)=norm(y-Q.Y(:,1))+.0001;end;Q.d=zeros(1,N+1);Q.d(1)=.0001;Q.en=zeros(1,N+1);
  for j=1:N,Q.e(j+1)=exp(2*G.c*H*max(yn(j),yn(j+1)))*(Q.e(j)+H*Q.defect(j));Q.d(j+1)=Q.d(j)+H*Q.e(j+1)/sqrt(min(p.J));end
  Q.zmin=minimumRotationArcProjection(R,[0;0;1],axis,l,r);Q.betaMax=acos(max(-1,min(1,Q.zmin)))+chordToAngle(Q.d(2:end));Q.eEnd=Q.e(end);Q.dEnd=Q.d(end);
  if new62,Q.R=D.Rall;else,Q.R=cat(3,R,D.Rf);Q.pos55=D.pos;end;Q.coneAxis=-D.ba;cache56{id}=Q;state56(id)=1;
 end
 Q.T=T;bf=D.bf;
 if margin==0
  den=bf(3)-Q.d(end)-G.D*Q.e(end);if den<=0,rank53(3)=rank53(3)+1000*toc(tb56);continue;end
  areq=max(1e-6,.5*min(vg(3),0)^2/max(1e-6,min(pg(3)-cg)));
  T=max([p.Tmin,M*(p.g+areq)/den,bf'*fdes]);if T>p.Tmax,rank53(3)=rank53(3)+1000*toc(tb56);continue;end;Q.T=T;
 end
 if T<=0,rank53(3)=rank53(3)+1000*toc(tb56);continue;end
 Q.en(1)=cableEnergyRadius(q,qd,R,T,p)+.0001;Q.en(2:end)=Q.en(1)+cumsum((Q.arc+H*Q.e(2:end)/sqrt(min(p.J)))/sqrt(2));
 tail=G.D*Q.eEnd;Rf=Q.R(:,:,end);bf=Rf(:,3);bt=bodyTiltAngle(Rf)+chordToAngle(Q.dEnd)+tail;en=Q.en(end)+tail/sqrt(2);ag=T/M*(bf(3)-Q.dEnd-tail)-p.g;
 if Q.eEnd>G.smax||ag<1e-9||bt>deg2rad(p.bodyDeg)||en>sqrt(2)||bt+energyToCableAngle(en)>deg2rad(p.cableDeg)||any(Q.betaMax>deg2rad(p.bodyDeg))||any(Q.betaMax+acos(max(-1,min(1,1-Q.en(2:end).^2)))>deg2rad(p.cableDeg)),rank53(3)=rank53(3)+1000*toc(tb56);continue;end
 Q.pa=T/M*(-Q.coneAxis(:,1:N))-p.g*[0;0;1];Q.coneRadius=zeros(1,N+1);Q.at=T/M*bf-p.g*[0;0;1];at55=Q.at;if N==0,at55=T/M*R(:,3)-p.g*[0;0;1];end
 Q.score=certificateReferenceScore(pg,vg,C,Q,1,rr,at55);
 % Descriptor rank is heuristic; no lower-bound pruning is permitted.
 if ~(Q.score+.10<limit44)||~isfinite(Q.score)||Q.score>best56||(Q.score==best56&&d56(2)>=bestID56),pruned44=pruned44+1;rank53(3)=rank53(3)+1000*toc(tb56);continue;end
 Q.coneRadius(1:N)=min(pi,Q.arc/2+chordToAngle(Q.d(2:end))+acos(max(-1,min(1,1-Q.en(2:end).^2))));Q.coneAxis(:,end)=-bf;Q.coneRadius(end)=min(pi,chordToAngle(Q.dEnd)+tail+energyToCableAngle(en));Q.axis35=axis;Q.l35=l;Q.r35=r;
 rank53(3)=rank53(3)+1000*toc(tb56);tg56=tic;
 az=T/M*max(-1,Q.zmin-Q.d(2:end))-p.g;caps=directionalShapeSupport(C,[],[0;0;1],Q.coneAxis,Q.coneRadius);
 Q.Ground=completeScalarPrefixPlan(scalarPrefixPlan(N,az,caps(:,end),ag),H);Q.Ground.cap=caps(:,1:N);B0=min(suffix(pg(3),vg(3),Q.Ground,1,H));if B0<1e-6,rank53(4)=rank53(4)+1000*toc(tg56);continue;end
 rank53(2)=rank53(2)+1;[pp,vv]=prefixPositionVelocity(pg,vg,Q,1,H);good=true;Q.Aend=ag;
 for o=1:numel(obs)
  O=obs(o);[Z,bb,found]=constructLegacySeparation(C,Q,O,R,axis,l,r,pg,vg,pp,vv,geo,rr);if ~found,good=false;break;end;Q.sep{o}=Z;B0=min(B0,bb);Q.Aend=min(Q.Aend,Z.Aend);
 end
 if good
  if ~new62,Q.R=rotationMatrixBatch(R,axis,Q.pos55);Q=rmfield(Q,'pos55');end;Q.B0=B0;
  % A constructed tube is not yet an admitted common witness. Check the
  % actual shared input and full hold/successor rows before stopping.
  if ~first61||checkCommonWitness(C,x,rr,Q,1)
   P=Q;ok=true;why='COMMON_CERTIFICATE_ADMITTED';best56=Q.score;bestID56=d56(2);
  end
 end
 rank53(4)=rank53(4)+1000*toc(tg56);
 if first61&&ok,break;end
end
tgeom54=tic;
if ok
 % Optimize continuous normals once, only for the best admitted common motion.
 % No alteration of the common motion, energy budget or input cost.
 P.plane35=zeros(numel(obs),9);P.B0=min(suffix(pg(3),vg(3),P.Ground,1,H));P.Aend=P.Ground.Aend;
 for oo=1:numel(obs)
  if usesGeneratedRows(C)&&(isfield(P.sep{oo},'nearPlaneOptions')||(isfield(C,'boundedOptimizationEnabled')&&C.boundedOptimizationEnabled))
   W=P.sep{oo};if isfield(W,'partwiseCertificate'),B=min(prefixObstacleMembership(W,pg,vg,1,H));elseif isfield(W,'nearPlaneOptions'),B=min(evaluatePrefixReserve(W,pg,vg,1,H));else,B=min(suffix(W.n'*(pg-W.O.p),W.n'*vg,W,1,H));end
   log35=[B,B,0,0,0,NaN,W.Aend,W.Aend];
  else,[W,B,log35]=refineSeparationPlane(C,P,obs(oo),pg,vg,P.sep{oo});end;P.sep{oo}=W;P.B0=min(P.B0,B);P.Aend=min(P.Aend,W.Aend);P.plane35(oo,:)=[oo,log35];
 end
end
rank53(4)=rank53(4)+1000*toc(tgeom54);
end
function priority=shapeAwareHeadingPriority(directions,pg,vg,rr,obs,C,x)
% Rank only. Project each detected ellipsoid onto the plane transverse to
% the current requested motion. The support distance along a candidate
% heading estimates the displacement needed to clear all relevant shapes.
% Never use this heuristic to certify or exclude a physical input.
priority=zeros(1,size(directions,2));if isempty(obs),return;end
v=rr(1:3,2);if norm(v)<1e-8,v=rr(1:3,1)-x(13:15);end
if norm(v)<1e-8,v=vg;end;if norm(v)<1e-8,return;end
v=v/norm(v);B=null(v');p=C.p;
% Ranking envelope only; exact per-part support is used by the hard gate.
radius=max([p.rQ,p.rL,p.rC])+p.clear;active=false(1,numel(obs));
for i=1:numel(obs)
 relative=obs(i).p-pg;Q=B'*obs(i).Q*B;offset=B'*relative;
 % Outer bounding circle is conservative for selecting relevant obstacles.
 active(i)=norm(offset)<=sqrt(max(eig(Q)))+radius&&v'*relative+sqrt(v'*obs(i).Q*v)+p.L+radius>=0;
end
if ~any(active),return;end
for j=1:size(directions,2)
 heading=directions(:,j);heading(3)=0;
 if norm(heading)<1e-10,priority(j)=0;continue;end % try straight witness first
 transverse=B*(B'*heading);effect=norm(transverse)/norm(heading);
 if effect<1e-8,priority(j)=1e6;continue;end
 n=transverse/norm(transverse);distance=0;
 for i=find(active)
  distance=max(distance,n'*(obs(i).p-pg)+sqrt(n'*obs(i).Q*n)+radius);
 end
 priority(j)=1+max(0,distance)/effect;
end
end

function P=scalarPrefixPlan(N,a,cap,A)
P=struct('N',N,'a',a,'cap',repmat(cap,1,N),'capEnd',cap,'Aend',A);P.dv=zeros(1,N+1); % assigned in completeScalarPrefixPlan with explicit H.
end
function P=completeScalarPrefixPlan(P,H)
P.dv=[0,cumsum(H*P.a)];P.dp=[0,cumsum(H*P.dv(1:end-1)+.5*H^2*P.a)];
end
function [pp,vv]=prefixPositionVelocity(p,v,P,j,H)
if j>P.N,pp=p;vv=v;return;end;A=P.pa(:,j:P.N);N=size(A,2);vv=[v,v+H*cumsum(A,2)];pp=[p,p+cumsum(H*vv(:,1:N)+.5*H^2*A,2)];
end
function [Z,B,ok]=constructLegacySeparation(C,Q,O,R,axis,l,r,pg,vg,pp,vv,geo,rr,j0)
if nargin<14,j0=1;end
if isfield(C,'sharedOptimizerEnabled')&&C.sharedOptimizerEnabled,[Z,B,ok]=constructPartwiseSeparation(C,Q,O,R,axis,l,r,pg,vg,pp,vv,geo,rr,j0);return;end
% Each object gets its own separating direction, but all share Q's input.
H=C.H;p=C.p;M=p.m+p.ml;Z=[];B=-Inf;ok=false;at=Q.at;tail=C.angularCertificate.D*Q.eEnd;bf=Q.R(:,3,end);
% Closest points on representative path and a bounded set of tail times.
% These are candidate generators only; analytic suffix below is decisive.
pts=pp-O.p;t=[.25,.5,1,1.5,2,3,4];pts=[pts,pp(:,end)-O.p+vv(:,end)*t+.5*at*t.^2];
[~,ord]=sort(sum(pts.^2,1));ord=ord(1:min(5,numel(ord)));base=[pg-O.p,pts(:,ord),at];
if norm(at)>1e-9,a=at/norm(at);pr=base(:,1)-a*(a'*base(:,1));base=[base,pr+.1*norm(pr)*a,pr+.4*norm(pr)*a,pr+norm(pr)*a];end
% Try nearest path normals and their positive-acceleration perturbations.
if usesGeneratedRows(C)&&isfield(C,'boundedOptimizationEnabled')&&C.boundedOptimizationEnabled
 % Batched evaluation of the SAME single-plane library. Materialize only
 % the selected complete plane, with the original scalar evaluator.
 nb=sqrt(sum(base.^2,1));N55=base(:,nb>=1e-10)./nb(nb>=1e-10);
 b55=batchPlaneReserve(C,Q,O,R,axis,l,r,pg,vg,geo,N55,j0);
 ii55=find(b55>=1e-6-1e-10);[~,order55]=sortrows([-b55(ii55),ii55],[1 2]);
 for k55=reshape(ii55(order55),1,[])
  [W0,b]=evaluatePlaneCandidate(C,Q,O,R,axis,l,r,pg,vg,geo,N55(:,k55),j0);
  if isfinite(b)&&b>=1e-6,Z=W0;B=b;ok=true;break;end
 end
else
 for i=1:size(base,2)
  n=base(:,i);if norm(n)<1e-10,continue;end;n=n/norm(n);A=Q.T/M*(n'*bf-Q.dEnd-tail)-p.g*n(3);if A<=1e-9,continue;end
  [W0,b]=evaluatePlaneCandidate(C,Q,O,R,axis,l,r,pg,vg,geo,n,j0);if b>B&&b>=1e-6,B=b;Z=W0;ok=true;end
 end
end
if usesGeneratedRows(C)
 [W39,b39]=constructPrefixPlane(C,Q,O,R,axis,l,r,pg,vg,geo,rr,j0);
 if ~isempty(W39)&&b39>=1e-6&&b39>B,Z=W39;B=b39;ok=true;end
end
end
function [lo,hi]=cableProjectionRange(n,deg)
% Exact extrema of n'q over unit q with angle(q,-e3)<=deg.
a=acos(max(-1,min(1,-n(3))));th=deg2rad(deg);hi=cos(max(0,a-th));lo=cos(min(pi,a+th));
end
function ss=contactPlaneParameter(C,O,n)
% Valid fixed PW scalar; maximizes projected bound at worst shape support.
[lo,hi]=cableProjectionRange(n,C.p.cableDeg);o=sqrt(n'*O.Q*n);ss=zeros(3,1);for k=1:3,g=C.parts(k);ri=sqrt(g.base(1,1)+g.d*max(lo^2,hi^2));ss(k)=o/(o+ri);end
end
function [B,ok,seed,meta]=generalCertificateMembership(x,C,j)
% Common exact-model family: angles, ground and every admitted object.
if usesGeneratedRows(C)&&(~hasObstacleCertificate(C)||j>C.angularCertificate.obstacleCertificate.N),[B,ok,seed,meta]=evaluateTerminalCertificate('member',x,C);return;end
p=C.p;G=C.angularCertificate;H=C.H;M=p.m+p.ml;[q,qd,R,y,pg,vg]=centerOfMassState(x,C);s=norm(y);beta=bodyTiltAngle(R);cg=groundSupportBounds(C);P=[];if hasObstacleCertificate(C),P=G.obstacleCertificate;T=P.T;else,T=C.certificateThrust;end
if T<=0,B=-ones(5,1);if ~isempty(P),B=-ones(5+3*numel(P.O),1);end;ok=false;seed=[];meta=zeros(0,6);return;end
r=cableEnergyRadius(q,qd,R,T,p);bo=zeros(0,1);meta=zeros(0,6);
if ~isempty(P)&&j<=P.N
 ee=norm(y-P.Y(:,j));dd=norm(R-P.R(:,:,j),'fro')/sqrt(2);bb=P.betaMax(j);cc=bb+energyToCableAngle(P.en(j+1));bq=deg2rad(p.bodyDeg)-bb;bc=deg2rad(p.cableDeg)-cc;bg=suffix(pg(3),vg(3),P.Ground,j,H);okTube=ee<=P.e(j)+1e-10&&dd<=P.d(j)+1e-10&&r<=P.en(j)+1e-10;seed=[T;P.tau(:,j)];
 for i=1:numel(P.sep),W=P.sep{i};if isfield(W,'partwiseCertificate'),b=prefixObstacleMembership(W,pg,vg,j,H);elseif usesGeneratedRows(C)&&isfield(W,'nearPlaneOptions'),b=evaluatePrefixReserve(W,pg,vg,j,H);else,b=suffix(W.n'*(pg-W.O.p),W.n'*vg,W,j,H);end;bo=[bo;b];meta=[meta;W.n'*(pg-W.O.p)-W.capEnd,b,repmat([W.Aend,ee,dd,T],3,1)];end
else
 delta=G.D*s;bb=beta+delta;er=r+delta/sqrt(2);bq=deg2rad(p.bodyDeg)-bb;bc=deg2rad(p.cableDeg)-bb-energyToCableAngle(er);ag=T/M*(R(3,3)-delta)-p.g;cg=directionalShapeSupport(C,[],[0;0;1],-R(:,3),delta+energyToCableAngle(er));bg=directionalBrakingReserve(pg(3)-cg,vg(3),ag);okTube=s<=G.smax+1e-10&&er<=sqrt(2)&&ag>=1e-9;seed=[T;-p.J.*x(10:12)/H];
 if ~isempty(P),for i=1:numel(P.sep),W=P.sep{i};A=T/M*(W.n'*R(:,3)-delta)-p.g*W.n(3);ce=directionalShapeSupport(C,W,W.n,-R(:,3),delta+energyToCableAngle(er));h=W.n'*(pg-W.O.p)-ce;b=directionalBrakingReserve(h,W.n'*vg,A);bo=[bo;b];meta=[meta;h,b,repmat([A,s,0,T],3,1)];okTube=okTube&&A>=1e-9;end;end
end
B=[bq;bc;bg;bo];ok=okTube&&all(isfinite(B))&&all(B>=-1e-9)&&T>=p.Tmin&&T<=p.Tmax;
end
function [g,hm,diagRows]=evaluateJointCertificateRows(E,U)
if usesGeneratedRows(E.C)
 if hasObstacleCertificate(E.C)&&E.C.angularCertificate.prefixIndex<=E.C.angularCertificate.obstacleCertificate.N
  if nargout<3,[g,hm]=evaluatePrefixOrTerminalRows(E,U,false);else,[g,hm,diagRows]=evaluatePrefixOrTerminalRows(E,U,false);end
 else
  if nargout<3,[g,hm]=evaluateTerminalCertificate('rows',E,U);else,[g,hm,diagRows]=evaluateTerminalCertificate('rows',E,U);end
 end;return;end
C=E.C;p=C.p;G=C.angularCertificate;H=C.H;M=p.m+p.ml;[q,qd,R,y,pg,vg]=centerOfMassState(E.x,C);s=norm(y);beta=bodyTiltAngle(R);cg=groundSupportBounds(C);P=[];j=1;no=0;if hasObstacleCertificate(C),P=G.obstacleCertificate;T=P.T;j=G.prefixIndex;no=3*numel(P.sep);else,T=C.certificateThrust;end
ni=5+no;N=size(U,2);g=-1e6*ones(2*ni+8,N);hm=-1e6*ones(ni,N);diagRows=nan(4,2,N);
flex=isfield(E,'nextCertificateThrust')&&(isempty(P)||j>P.N);if flex,Ts=E.nextCertificateThrust;assert(numel(Ts)==N,'Certificate parameter/candidate size');else,Ts=repmat(T,1,N);end
for l=1:N
 T=Ts(l);if ~isfinite(T)||T<=0,continue;end;r0=cableEnergyRadius(q,qd,R,T,p);
 u=U(:,l);m=physicalInputMargins(u,p)./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];if any(~isfinite(u))||any(m<-1e-3),legacyDiagnosticGuard('box',u,E.x);if all(isfinite(m)),g(ni+(1:8),l)=m;end;continue;end
 if u(1)<0,continue;end;ho=zeros(0,1);ro=ho;
 if ~isempty(P)&&j<=P.N
  ee=norm(y-P.Y(:,j));dd=norm(R-P.R(:,:,j),'fro')/sqrt(2);f=exp(2*G.c*H*max(norm(P.Y(:,j)),norm(P.Y(:,j+1))));ep=f*(ee+H*(norm((u(2:4)-P.tau(:,j))./sqrt(p.J))+P.defect(j)));dp=dd+H*ep/sqrt(min(p.J));en=successorCableEnergy(r0,P.arc(j)+H*ep/sqrt(min(p.J)),H,u(1),T,p);
  betaH=acos(max(-1,min(1,P.zmin(j))))+chordToAngle(dp);aZ=u(1)/M*max(-1,P.zmin(j)-dp)-p.g;rq=min((P.e(j+1)-ep)/G.smax,(P.d(j+1)-dp)/.1);rc=(P.en(j+1)-en)/.1;hg=quadMin(pg(3),vg(3),aZ,H)-P.Ground.cap(:,j);rg=suffix(pg(3)+vg(3)*H+.5*aZ*H^2,vg(3)+aZ*H,P.Ground,j+1,H)/.1;
  for i=1:numel(P.sep),W=P.sep{i};aN=u(1)/M*max(-1,W.bmin(j)-dp)-p.g*W.n(3);pn=W.n'*(pg-W.O.p);vn=W.n'*vg;ho=[ho;quadMin(pn,vn,aN,H)-W.cap(:,j)];ro=[ro;suffix(pn+vn*H+.5*aN*H^2,vn+aN*H,W,j+1,H)/.1];end
 else
  Uj=u(2:4)./sqrt(p.J);ur=norm(Uj);sp=norm(y+H*Uj)+G.c*H*(s*s+s*ur*H+ur*ur*H^2/3);delta=(s*H+.5*ur*H^2)/sqrt(min(p.J));betaH=beta+delta;en=successorCableEnergy(r0,delta,H,u(1),T,p);bt=betaH+G.D*sp;et=en+G.D*sp/sqrt(2);rq=min((G.smax-sp)/G.smax,(deg2rad(p.bodyDeg)-bt)/.1);rc=min((sqrt(2)-et)/.1,(deg2rad(p.cableDeg)-bt-energyToCableAngle(et))/.1);
  if flex,rq=min([rq,(T-max(p.Tmin,M*p.g))/E.scale(1),(p.Tmax-T)/E.scale(1)]);end
  [hg,rg]=directionalHoldAndSuccessor(C,[],[0;0;1],pg(3),vg(3),R(:,3),delta,sp,en,et,u(1),T);
  if ~isempty(P),for i=1:numel(P.sep),W=P.sep{i};if flex&&isfield(E,'nextPlaneNormals'),W.n=E.nextPlaneNormals(:,i,l);end;[hh,rr]=directionalHoldAndSuccessor(C,W,W.n,W.n'*(pg-W.O.p),W.n'*vg,R(:,3),delta,sp,en,et,u(1),T);ho=[ho;hh];ro=[ro;rr];end;end
 end
 hq=cos(min(pi,betaH))-cosd(p.bodyDeg);hc=cos(min(pi,betaH+energyToCableAngle(en)))-cosd(p.cableDeg);hm(:,l)=[hq;hc;hg;ho];g(:,l)=[hm(:,l)/.1;m;rq;rc;rg;ro];diagRows(:,:,l)=[hq,rq;hc,rc;min(hg),min(rg);minimumOrNaN(ho),minimumOrNaN(ro)];
end
end
function [W,B]=evaluatePlaneCandidate(C,Q,O,R,axis,l,r,pg,vg,geo,n,j0)
if nargin<12,j0=1;end
% Unit normal from caller; direct exact arc/support/PW projection certificate.
p=C.p;M=p.m+p.ml;H=C.H;W=[];B=-Inf;
if any(~isfinite(n))||abs(norm(n)-1)>1e-10,return;end
A=Q.T/M*(n'*Q.R(:,3,end)-Q.dEnd-C.angularCertificate.D*Q.eEnd)-p.g*n(3);
if ~isfinite(A)||A<=1e-9,return;end
ss=contactPlaneParameter(C,O,n);W=struct('n',n,'O',O,'ss',ss,'geo',geo);caps=directionalShapeSupport(C,W,n,Q.coneAxis,Q.coneRadius);bm=minimumRotationArcProjection(R,n,axis,l,r);a=Q.T/M*max(-1,bm-Q.d(2:end))-p.g*n(3);
W=completeScalarPrefixPlan(scalarPrefixPlan(Q.N,a,caps(:,end),A),H);W.cap=caps(:,1:Q.N);W.n=n;W.O=O;W.ss=ss;W.geo=geo;W.bmin=bm;
B=min(suffix(n'*(pg-O.p),n'*vg,W,j0,H));if ~isfinite(B),B=-Inf;end
end
function [W,B,log35]=refineSeparationPlane(C,Q,O,pg,vg,W0)
% Continuous 2D local optimization on S^2. No discrete normal quantization.
% The original admitted normal is the feasible incumbent of this optimization.
% Candidate normals are certificate parameters, NOT applied control inputs.
% All candidate plane margins are recomputed analytically for the SAME motion.
tt=tic;n0=W0.n;[~,ix]=min(abs(n0));a=zeros(3,1);a(ix)=1;a=a-n0*(n0'*a);a=a/norm(a);V=[a,cross(n0,a)];
W=W0;B=min(suffix(n0'*(pg-O.p),n0'*vg,W0,1,C.H));before=B;count=0;ef=0;
% fminsearch starts with a useful simplex at z=[1;1]. The chart scale 0.5
% is only numerical conditioning; every finite tangent vector is permitted.
% Hard certificate acceptance is independent of the search objective.
opt=optimset('Display','off','MaxIter',12,'MaxFunEvals',26,'TolX',1e-3,'TolFun',1e-5);
try,[~,~,ef]=fminsearch(@objective,[1;1],opt);catch,ef=-99;end
% Recompute final incumbent with the same certificate evaluator before use.
[WW,BB]=evaluatePlaneCandidate(C,Q,O,Q.R(:,:,1),Q.axis35,Q.l35,Q.r35,pg,vg,W0.geo,W.n);
if ~isempty(WW)&&isfinite(BB)&&BB>=1e-6&&BB>=before-1e-12,W=WW;B=BB;else,W=W0;B=before;end
ang=acosd(max(-1,min(1,W.n'*n0)));log35=[before,B,ang,count,1000*toc(tt),ef,W0.Aend,W.Aend];
 function val=objective(z)
  count=count+1;w=n0+V*(.5*(z(:)-1));n=w/norm(w);
  [ww,bb]=evaluatePlaneCandidate(C,Q,O,Q.R(:,:,1),Q.axis35,Q.l35,Q.r35,pg,vg,W0.geo,n);
  if isempty(ww)||~isfinite(bb),val=1e6;return;end
  val=-bb;
  if bb>=1e-6&&bb>B+1e-12,W=ww;B=bb;end
 end
end


function cap=directionalShapeSupport(C,W,n,axis,radius)
% Project exact sphere/cable-ellipsoid shapes through a certified cable cone.
% axis is the unit CENTER of the cone for q (negative thrust direction).
% Intersect scalar extrema with the physical cable cone. No shape shrinkage.
% H06 uses one fixed valid PW scalar per part for every stage of this certificate.
p=C.p;k=p.m*p.L/(p.m+p.ml);[lo0,hi0]=cableProjectionRange(n,p.cableDeg);
rad=min(pi,max(0,radius));a=acos(max(-1,min(1,n'*axis)));
lo=max(lo0,cos(min(pi,a+rad)));hi=min(hi0,cos(max(0,a-rad)));
% Empty projected intersection is inconsistent with physical membership.
% Use the larger physical cone for numerical extension, never a smaller cap.
bad=lo>hi;lo(bad)=lo0;hi(bad)=hi0;cap=zeros(3,numel(rad));
if ~isempty(W),o=n'*W.O.Q*n;end
for i=1:3
 g=C.parts(i);z=[lo;hi];r2=g.base(1,1)+g.d*z.^2;
 if isempty(W),off=sqrt(r2);
 elseif W.geo==1,off=sqrt(r2)+sqrt(o)+p.clear;
 else,ss=W.ss(i);sig=1+p.clear/(g.amin+W.O.amin);off=sig*sqrt(((1-ss)*o+ss*r2)/(ss*(1-ss)));end
 % convex support-plus-centre on scalar interval: maximum at an endpoint.
 cap(i,:)=max((g.s-k)*z+off,[],1)+1e-6;
end
end
function [hh,rr]=directionalHoldAndSuccessor(C,W,n,pos,v,b,delta,sp,en,et,U,T)
% Dynamic terminal shape cap: use actual b at tick start, not a fixed
% additional cone constraint. Under the existence input the next cable
% cone is contained in the present cone by the angular budget contraction.
p=C.p;H=C.H;M=p.m+p.ml;D=C.angularCertificate.D;bl=max(-1,n'*b-delta);
a=U/M*bl-p.g*n(3);A=T/M*(bl-D*sp)-p.g*n(3);
ch=directionalShapeSupport(C,W,n,-b,delta+energyToCableAngle(en));
cn=directionalShapeSupport(C,W,n,-b,delta+D*sp+energyToCableAngle(et));
h1=pos+v*H+.5*a*H^2-cn;v1=v+a*H;hh=quadMin(pos,v,a,H)-ch;
if A>0,bd=h1-.5*min(v1,0)^2/A;else,bd=-1e6*ones(3,1);end
% Distance-form residual avoids accepting a large distance error merely
% because A is small. Exact feasible set is unchanged for positive A.
rr=min([repmat((A-1e-9)/p.g,3,1),h1/.1,(A*h1-.5*min(v1,0)^2)/(.1*p.g),bd/.1],[],2);
end

function r=successorCableEnergy(r0,ell,H,U,T,p)
% For a=q+b, a'qdot=b'qdot. |b'qdot| <= sqrt(T/(mL))*r^2.
% rdot <= ||bdot||/sqrt(2)+|1-U/T|*sqrt(T/(mL))*r/2.
% Both bounds hold at every t in [0,H]; use the tighter bound. At U=T
% they coincide exactly with the existing certificate existence proof.
v=r0+ell/sqrt(2);d=abs(U-T)*H/sqrt(2*p.m*p.L*T);a=abs(U-T)*H/(2*sqrt(p.m*p.L*T));
r=min(v+d,v*exp(min(a,700)));
% exp overflow cannot create a falsely small bound; if a>700 use additive.
if a>700,r=v+d;end
end
function C=commitCertificateThrust(C,T)
% Commit ONLY the certified parameter, not an actual future input.
% Stored prefix data are no longer used in the terminal phase.
if hasObstacleCertificate(C)
 assert(C.angularCertificate.prefixIndex>C.angularCertificate.obstacleCertificate.N,'Cannot modify prefix certificate thrust');C.angularCertificate.obstacleCertificate.T=T;
else,C.certificateThrust=T;end
end
function C=commitSeparationNormals(C,N)
% Only a terminal certificate parameter changes. Prefix data no longer used.
assert(hasObstacleCertificate(C)&&C.angularCertificate.prefixIndex>C.angularCertificate.obstacleCertificate.N,'Cannot change a prefix normal');
P=C.angularCertificate.obstacleCertificate;assert(size(N,2)==numel(P.sep)&&all(isfinite(N(:))));
for i=1:numel(P.sep),assert(abs(norm(N(:,i))-1)<1e-10);P.sep{i}.n=N(:,i);end
C.angularCertificate.obstacleCertificate=P;
end
function yes=usesGeneratedRows(C)
yes=isfield(C,'generatedRowsEnabled')&&C.generatedRowsEnabled;
end
function C=commitPlaneSchedules(C,W)
assert(hasObstacleCertificate(C)&&C.angularCertificate.prefixIndex>C.angularCertificate.obstacleCertificate.N);assert(numel(W)==numel(C.angularCertificate.obstacleCertificate.sep));C.angularCertificate.obstacleCertificate.sep=W;
end
function [W,B]=constructPrefixPlane(C,Q,O,R,axis,l,r,pg,vg,geo,rr,j0)
if nargin<12,j0=1;end
% One geometric near/tail pair. All inputs, including prefix and tail,
% are common to every obstacle. Only certificate parameters are different.
W=[];B=-Inf;p=C.p;M=p.m+p.ml;H=C.H;bf=Q.R(:,3,end);rad=chordToAngle(Q.dEnd)+C.angularCertificate.D*Q.eEnd;
% Near normal from current relative COM; actual part geometry in all bounds.
n0=pg-O.p;if norm(n0)<1e-9,return;end;n0=n0/norm(n0);
n1=rr(1:3,2);if norm(n1)<1e-9,n1=vg;end;if norm(n1)<1e-9,n1=Q.at;end;if norm(n1)<1e-9,return;end;n1=n1/norm(n1);
if norm(n1-n0)<1e-5,return;end
V1=direction(n1);A=V1.Aend;if A<0,return;end;V0=direction(n0);
% No time schedule: evaluate the projected prefix endpoint in the
% state-dependent pair set. The same formula is used at every subsequent tick.
V1.nearPlaneOptions=V0;V1.ticks39=0;BB=evaluatePrefixReserve(V1,pg,vg,j0,H);B=min(BB);if all(isfinite(BB))&&B>=1e-6,W=V1;end
 function V=direction(n)
  z=max(-1,min(1,n'*bf));az=acos(z);bl=z*cos(rad)-sqrt(max(0,1-z*z))*sin(rad);if az+rad>=pi,bl=-1;end
  aend=Q.T/M*bl-p.g*n(3); % exact spherical bound for terminal
  bm=minimumRotationArcProjection(R,n,axis,l,r);aa=Q.T/M*max(-1,bm-Q.d(2:end))-p.g*n(3);G=struct('n',n,'O',O,'ss',contactPlaneParameter(C,O,n),'geo',geo);caps=directionalShapeSupport(C,G,n,Q.coneAxis,Q.coneRadius);
  V=completeScalarPrefixPlan(scalarPrefixPlan(Q.N,aa,caps(:,end),aend),H);V.cap=caps(:,1:Q.N);V.n=n;V.O=O;V.ss=G.ss;V.geo=geo;V.bmin=bm;
 end
end

function [r,J]=evaluateResidualPolynomial(E,U)
z=(U-E.center)./E.scale;
if nargout>1,[V,dV]=generatedResidualBasis(z);r=E.residualPolynomial*V;J=E.residualPolynomial*dV;else,r=E.residualPolynomial*generatedResidualBasis(z);end
end

function [V,dV]=generatedResidualBasis(z)
% Single authoritative basis for interpolation, objective and Jacobian.
if nargout>1,[V,dV]=residualPolynomialBasis(z);else,V=residualPolynomialBasis(z);end
end


function [g,hm,diagRows]=evaluatePrefixRows(E,U)
C=E.C;p=C.p;G=C.angularCertificate;H=C.H;M=p.m+p.ml;P=G.obstacleCertificate;T=P.T;j=G.prefixIndex;no=3*numel(P.sep);
if isfield(E,'prefixContext'),K=E.prefixContext;else,K=preparePrefixEvaluation(E);end;pg=K.pg;vg=K.vg;
assert(~isempty(P)&&j<=P.N,'Prefix evaluator domain');ni=5+no;N=size(U,2);g=-1e6*ones(2*ni+8,N);hm=-1e6*ones(ni,N);if nargout>=3,diagRows=nan(4,2,N);end
flex=isfield(E,'nextCertificateThrust')&&(isempty(P)||j>P.N);if flex,Ts=E.nextCertificateThrust;assert(numel(Ts)==N,'Certificate parameter/candidate size');else,Ts=repmat(T,1,N);end
for l=1:N
 T=Ts(l);if ~isfinite(T)||T<=0,continue;end;r0=K.r0;
 u=U(:,l);m=prefixEvalInputMargin(u,p)./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];if any(~isfinite(u))||any(m<-1e-3),if all(isfinite(m)),g(ni+(1:8),l)=m;end;continue;end
 if u(1)<0,continue;end;ho=zeros(0,1);ro=ho;
 if ~isempty(P)&&j<=P.N
  ee=K.ee;dd=K.dd;f=K.f;ep=f*(ee+H*(norm((u(2:4)-P.tau(:,j))./sqrt(p.J))+P.defect(j)));dp=dd+H*ep/sqrt(min(p.J));en=prefixEvalEnergyBound(r0,P.arc(j)+H*ep/sqrt(min(p.J)),H,u(1),T,p);
  betaH=acos(max(-1,min(1,P.zmin(j))))+prefixEvalChord(dp);aZ=u(1)/M*max(-1,P.zmin(j)-dp)-p.g;rq=min((P.e(j+1)-ep)/G.smax,(P.d(j+1)-dp)/.1);rc=(P.en(j+1)-en)/.1;hg=prefixEvalQuadMin(pg(3),vg(3),aZ,H)-P.Ground.cap(:,j);rg=prefixEvalSuffix(pg(3)+vg(3)*H+.5*aZ*H^2,vg(3)+aZ*H,P.Ground,j+1,H)/.1;
  for i=1:numel(P.sep)
   W=P.sep{i};if isfield(W,'partwiseCertificate'),[hh62,rr62]=prefixObstacleHoldRows(W,pg,vg,j,H,u(1),M,p.g,dp);ho=[ho;hh62];ro=[ro;rr62];continue;end;aN=u(1)/M*max(-1,W.bmin(j)-dp)-p.g*W.n(3);pn=K.pn(i);vn=K.vn(i);pt=pn+vn*H+.5*aN*H^2;vt=vn+aN*H;
   if isfield(W,'nearPlaneOptions')
    V=W.nearPlaneOptions;an=u(1)/M*max(-1,V.bmin(j)-dp)-p.g*V.n(3);p0=K.p0(i);v0=K.v0(i);
    ho=[ho;prefixEvalQuadMin(p0,v0,an,H)-V.cap(:,j)];ro=[ro;evaluatePrefixReserve(W,[],[],j+1,H,[p0+v0*H+.5*an*H^2;v0+an*H;pt;vt])/.1];
   else,ho=[ho;prefixEvalQuadMin(pn,vn,aN,H)-W.cap(:,j)];ro=[ro;prefixEvalSuffix(pt,vt,W,j+1,H)/.1];end
  end

 end
 hq=cos(min(pi,betaH))-cosd(p.bodyDeg);hc=cos(min(pi,betaH+prefixEvalAngleEnergy(en)))-cosd(p.cableDeg);hm(:,l)=[hq;hc;hg;ho];g(:,l)=[hm(:,l)/.1;m;rq;rc;rg;ro];if nargout>=3,diagRows(:,:,l)=[hq,rq;hc,rc;min(hg),min(rg);prefixEvalMn(ho),prefixEvalMn(ro)];end
end
end

function [q,qd,R,y,pg,vg]=prefixEvalState(x,C)
p=C.p;k=p.m*p.L/(p.m+p.ml);q=x(19:21);qd=prefixEvalCross(x(22:24),q);R=prefixEvalRotation(x(4:6));y=sqrt(p.J).*x(10:12);pg=x(13:15)-k*q;vg=x(16:18)-k*qd;
end

function R=prefixEvalRotation(e)
a=e(1);b=e(2);c=e(3);R=[cos(c),-sin(c),0;sin(c),cos(c),0;0,0,1]*[cos(b),0,sin(b);0,1,0;-sin(b),0,cos(b)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
end

function z=prefixEvalCross(a,b)
z=[a(2,:).*b(3,:)-a(3,:).*b(2,:);a(3,:).*b(1,:)-a(1,:).*b(3,:);a(1,:).*b(2,:)-a(2,:).*b(1,:)];
end

function r=prefixEvalEnergy(q,qd,R,T,p)
r=sqrt(max(0,1+q'*R(:,3)+p.m*p.L*(qd'*qd)/(2*T)));
end

function m=prefixEvalInputMargin(u,p)
m=[u(1)-p.Tmin;p.Tmax-u(1);p.tauMax-u(2:4);p.tauMax+u(2:4)];
end

function r=prefixEvalEnergyBound(r0,ell,H,U,T,p)
% For a=q+b, a'qdot=b'qdot. |b'qdot| <= sqrt(T/(mL))*r^2.
% rdot <= ||bdot||/sqrt(2)+|1-U/T|*sqrt(T/(mL))*r/2.
% Both bounds hold at every t in [0,H]; use the tighter bound. At U=T
% they coincide exactly with the existing certificate existence proof.
v=r0+ell/sqrt(2);d=abs(U-T)*H/sqrt(2*p.m*p.L*T);a=abs(U-T)*H/(2*sqrt(p.m*p.L*T));
r=min(v+d,v*exp(min(a,700)));
% exp overflow cannot create a falsely small bound; if a>700 use additive.
if a>700,r=v+d;end
end

function a=prefixEvalChord(d)
a=2*asin(min(1,max(0,d/2)));
end

function m=prefixEvalQuadMin(h,v,a,H)
m=min(h,h+v*H+.5*a*H^2);if a>0,t=min(H,max(0,-v/a));m=min(m,h+v*t+.5*a*t^2);end
end

function B=prefixEvalSuffix(pos,v,P,j,H)
% Scalar lower trajectories for the suffix; the acceleration and geometry
% bounds are fixed certificate data, independent of actual future inputs.
% For j=N+1 this is the terminal brake reserve with Aend.
if j<=P.N
 t=(0:P.N-j)*H;vv=v+P.dv(j:P.N)-P.dv(j);pp=pos+v*t+P.dp(j:P.N)-P.dp(j)-P.dv(j)*t;
 aa=P.a(j:P.N);mn=min(pp,pp+H*vv+.5*H^2*aa);ii=aa>0;tr=zeros(size(aa));tr(ii)=min(H,max(0,-vv(ii)./aa(ii)));mn(ii)=min(mn(ii),pp(ii)+tr(ii).*vv(ii)+.5*aa(ii).*tr(ii).^2);
 t=(P.N-j+1)*H;pe=pos+v*t+P.dp(end)-P.dp(j)-P.dv(j)*t;ve=v+P.dv(end)-P.dv(j);
 B=min(mn-P.cap(:,j:P.N),[],2);
else,pe=pos;ve=v;B=inf(3,1);end
B=min(B,pe-P.capEnd-.5*min(ve,0)^2/P.Aend);
end

function a=prefixEvalAngleEnergy(r)
% saturation at pi is conservative; membership also checks r<=sqrt(2).
a=acos(max(-1,min(1,1-r^2)));
end

function v=prefixEvalMn(x)
if isempty(x),v=NaN;else,v=min(x);end
end


function B=evaluatePrefixReserve(W,pg,vg,j,H,lower)
% Prefix remains an admission certificate, not a scheduled tail. Its endpoint
% belongs to the state-dependent two-plane set. Monotone in position/velocity.
V=W.nearPlaneOptions;if nargin<6,lower=[V.n'*(pg-V.O.p);V.n'*vg;W.n'*(pg-W.O.p);W.n'*vg];end
[bn,pn,vn]=prefixReserveFinitePrefix(lower(1),lower(2),V,j,H);[~,pt,vt]=prefixReserveFinitePrefix(lower(3),lower(4),W,j,H);
b=pairedPlaneReserve(pn-max(V.capEnd),vn,V.Aend,pt-max(W.capEnd),vt,W.Aend);
B=min(bn,repmat(b,3,1));
end

function [B,pe,ve]=prefixReserveFinitePrefix(pos,v,P,j,H)
B=inf(3,1);pe=pos;ve=v;if j>P.N,return;end
t=(0:P.N-j)*H;vv=v+P.dv(j:P.N)-P.dv(j);pp=pos+v*t+P.dp(j:P.N)-P.dp(j)-P.dv(j)*t;aa=P.a(j:P.N);
mn=min(pp,pp+H*vv+.5*H^2*aa);ii=aa>0;tr=zeros(size(aa));tr(ii)=min(H,max(0,-vv(ii)./aa(ii)));mn(ii)=min(mn(ii),pp(ii)+tr(ii).*vv(ii)+.5*aa(ii).*tr(ii).^2);B=min(mn-P.cap(:,j:P.N),[],2);
t=(P.N-j+1)*H;pe=pos+v*t+P.dp(end)-P.dp(j)-P.dv(j)*t;ve=v+P.dv(end)-P.dv(j);
end
function varargout=evaluateTerminalCertificate(op,varargin)
% Generated numeric common ZOH evaluator. Runtime arguments contain current
% state, parameters, and admitted static geometry only. No plant rollout.
switch op
 case 'prepare',varargout{1}=terminalEvalPrepare(varargin{1},true);
 case 'member',[varargout{1:nargout}]=terminalEvalMember(varargin{:});
 case 'rows',[varargout{1:nargout}]=terminalEvalRows(varargin{:});
 otherwise,error('Unknown REV039 kernel operation');
end
end
function K=terminalEvalPrepare(E,propose,incumbentPack)
% Optional pack is produced by membership for this exact C and x only.
if nargin<3,incumbentPack=[];end
C=E.C;p=C.p;x=E.x;G=C.angularCertificate;reusePack=~isempty(incumbentPack);
if reusePack,K=incumbentPack;else
k=p.m*p.L/(p.m+p.ml);q=x(19:21);qd=cross(x(22:24),q);R=terminalEvalRot(x(4:6));b=R(:,3);y=sqrt(p.J).*x(10:12);
K=struct('p',p,'H',C.H,'M',p.m+p.ml,'G',G,'b',b,'beta',atan2(norm(b(1:2)),b(3)),'y',y,'s',norm(y),'pG',x(13:15)-k*q,'vG',x(16:18)-k*qd,'q',q,'qd2',qd'*qd,'R48',R,'w48',x(10:12),'T',C.certificateThrust,'options',{{}});
% State-dependent coefficients of the quadratic attitude enclosure are
% shared across all candidates and every observed shape in this cycle.
w=K.w48;v=cross(w,[0;0;1]);al=-cross(w,p.J.*w)./p.J;
K.bdot48=R*v;K.bddBias48=R*(cross(al,[0;0;1])+cross(w,v));
K.bddMap48=R*[0,1/p.J(2),0;-1/p.J(1),0,0;0,0,0];
K.qSpeed48=sqrt(max(0,K.qd2));K.qAngle48=acos(max(-1,min(1,-q'*b)));
K.ground=terminalEvalPack(C,K,[],[0;0;1]);
end
if isfield(G,'active')&&G.active&&isfield(G,'hasPrefix')&&G.hasPrefix
 P=G.obstacleCertificate;K.T=P.T;
 if ~reusePack,K.options=cell(1,numel(P.sep));K.incumbent45=cell(1,numel(P.sep));end
 for i=1:numel(P.sep)
  W=P.sep{i};leaves=partCertificateLeaves(W);
  % Keep every incumbent leaf. Equal geometric certificates are evaluated only once.
  if reusePack,opts=K.options{i};inc=K.incumbent45{i};else
   opts={};inc=zeros(3,1);
   for part=1:3,[opts,inc(part)]=appendCertificateOption(C,K,opts,leaves{part});end
  end
  % Same two direction proposals as REV044; do not grow a search per part.
  if propose
   W=leaves{1};
   if isfield(W,'nearPlaneOptions'),W2=rmfield(W,'nearPlaneOptions');W2.ticks39=0;else,W2=terminalEvalProposal(C,K,W,E.rr);end
   W3=geometryNormalProposal(C,K,W);
   if isfield(C,'sharedOptimizerEnabled')&&C.sharedOptimizerEnabled&&~isfield(W,'nearPlaneOptions')
    r62=K.pG-W.O.p;at62=K.T/K.M*K.b-C.p.g*[0;0;1];err62=K.T/K.M*2*sin(min(pi,K.G.D*K.s)/2)+1e-10;
    if r62'*K.vG>0,n62=reserveNormalProposal(r62,at62,err62);if ~isempty(n62),W2=terminalEvalWithNormal(C,W,n62);end;end
   end
   if ~isempty(W2),[opts,~]=appendCertificateOption(C,K,opts,W2);end
   if ~isempty(W3),[opts,~]=appendCertificateOption(C,K,opts,W3);end
  end
  K.options{i}=opts;K.incumbent45{i}=inc;
 end
end
% Pack all planes per obstacle once for batched optimization evaluations.
% Membership and the final scalar gate keep their original evaluation path.
if propose
 K.batchOptions=cell(size(K.options));
 for i=1:numel(K.options),K.batchOptions{i}=packTerminalScheduleBatch(K.options{i});end
end
end
function R=terminalEvalRot(e)
a=e(1);b=e(2);c=e(3);R=[cos(c),-sin(c),0;sin(c),cos(c),0;0,0,1]*[cos(b),0,sin(b);0,1,0;-sin(b),0,cos(b)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
end
function P=terminalEvalPack(C,K,W,n)
p=C.p;k=p.m*p.L/K.M;P.n=n;P.dot=max(-1,min(1,n'*K.b));P.az=acos(P.dot);P.aq=acos(max(-1,min(1,-n'*K.b)));az=acos(max(-1,min(1,-n(3))));th=deg2rad(p.cableDeg);P.lo0=cos(min(pi,az+th));P.hi0=cos(max(0,az-th));
P.off=zeros(3,1);P.base=zeros(3,1);P.d=zeros(3,1);P.s=zeros(3,1);P.factor=ones(3,1);P.pos=n'*K.pG;
% Effective velocity and acceleration: a per-tick translation jump is
% paid once through H*v; velocity jumps through H*a. These are lower
% bounds for the whole hold and the sampled endpoint, not physical forces.
jump=terminalJumpBounds(C);P.v=n'*K.vG-jump(1)/K.H;P.grav=p.g*n(3)+jump(2)/K.H;
if ~isempty(W),P.pos=n'*(K.pG-W.O.p);o=n'*W.O.Q*n;end
for i=1:3
 g=C.parts(i);P.s(i)=g.s-k;P.base(i)=g.base(1,1);P.d(i)=g.d;
 if ~isempty(W)
  if W.geo==1,P.off(i)=sqrt(o)+p.clear;
  else,ss=W.ss(i);P.base(i)=((1-ss)*o+ss*P.base(i))/(ss*(1-ss));P.d(i)=P.d(i)/(1-ss);P.factor(i)=1+p.clear/(g.amin+W.O.amin);end
 end
end
end
function S=terminalEvalPackSchedule(C,K,W)
S.W=W;S.m=0;S.pair42=isfield(W,'nearPlaneOptions');S.tail=terminalEvalPack(C,K,W,W.n);S.near=S.tail;
if S.pair42,S.near=terminalEvalPack(C,K,W.nearPlaneOptions,W.nearPlaneOptions.n);end
end

function W=terminalEvalWithNormal(C,W,n)
W.n=n;az=acos(max(-1,min(1,-n(3))));th=deg2rad(C.p.cableDeg);lo=cos(min(pi,az+th));hi=cos(max(0,az-th));o=sqrt(n'*W.O.Q*n);
for i=1:3,g=C.parts(i);ri=sqrt(g.base(1,1)+g.d*max(lo^2,hi^2));W.ss(i)=o/(o+ri);end
if isfield(W,'ticks39'),W=rmfield(W,'ticks39');end;if isfield(W,'nearPlaneOptions'),W=rmfield(W,'nearPlaneOptions');end
end
function W2=terminalEvalProposal(C,K,W,rr)
% One geometric direction from current requested motion; no planned switch time.
W2=[];n=rr(1:3,2);if norm(n)<1e-9,n=K.vG;end;if norm(n)<1e-9,n=rr(1:3,1)-(K.pG+C.p.m*C.p.L/K.M*K.q);end
if norm(n)<1e-9,return;end;n=n/norm(n);if norm(n-W.n)<1e-5,return;end
W2=terminalEvalWithNormal(C,W,n);W2.ticks39=0;W2.nearPlaneOptions=terminalEvalWithNormal(C,W,W.n);
end

function r=terminalEvalEnergy(K,T)
r=sqrt(max(0,1+K.q'*K.b+K.p.m*K.p.L*K.qd2./(2*T)));
end
function a=terminalEvalAngleE(r)
a=acos(max(-1,min(1,1-r.^2)));
end
function A=terminalEvalAcc(P,T,M,rad)
% Exact extremum of n'b over a spherical angular cap, not n'b-radius.
z=P.dot.*cos(rad)-sqrt(max(0,1-P.dot^2)).*sin(rad);z(P.az+rad>=pi)=-1;A=T./M.*z-P.grav;
end
function c=terminalEvalCap(P,rad)
lo=max(P.lo0,cos(min(pi,P.aq+min(pi,max(0,rad)))));hi=min(P.hi0,cos(max(0,P.aq-min(pi,max(0,rad)))));bad=lo>hi;lo(bad)=P.lo0;hi(bad)=P.hi0;
c=max(P.s.*lo+P.off+P.factor.*sqrt(P.base+P.d.*lo.^2),P.s.*hi+P.off+P.factor.*sqrt(P.base+P.d.*hi.^2))+1e-6;
end
function z=terminalEvalQmin(h,v,a,t)
a=reshape(a,1,[]);N=numel(a);assert(isscalar(t)&&isfinite(t)&&t>=0);
h=asRow(h,N);v=asRow(v,N);z=min(h,h+v.*t+.5*a.*t.^2);ix=a>0;tr=zeros(1,N);
if any(ix),tr(ix)=min(t,max(0,-v(ix)./a(ix)));end
z=min(z,h+v.*tr+.5*a.*tr.^2);
end
function B=terminalEvalBrake(h,v,A)
% Nonnegative constant acceleration lower bound. A=0 is valid only when
% separating/tangent (v>=0); no divide by zero and no arbitrary positive floor.
A=reshape(A,1,[]);N=numel(A);v=asRow(v,N);assert(size(h,2)==N,'REV041 brake candidate dimension');
B=h;ix=A>0;
if any(ix),pen=.5*min(v(ix),0).^2./A(ix);B(:,ix)=h(:,ix)-repmat(pen,size(h,1),1);end
bad=A<0|(A==0&v<0)|~isfinite(A)|~isfinite(v);
if any(bad),B(:,bad)=-1e6-abs(h(:,bad));end
end
function [B,A,h]=terminalEvalReserve(S,K,T,rad,cone)
P=S.tail;A=terminalEvalAcc(P,T,K.M,rad);h=P.pos-terminalEvalCap(P,cone);
if S.pair42
 P=S.near;an=terminalEvalAcc(P,T,K.M,rad);hn=P.pos-terminalEvalCap(P,cone);
 B=reshape(pairedPlaneReserve(hn(:).',repmat(P.v,1,3),repmat(an,1,3),h(:).',repmat(S.tail.v,1,3),repmat(A,1,3)),3,1);
else,B=terminalEvalBrake(h,P.v,A);end
end

function [B,ok,seed,meta,K]=terminalEvalMember(x,C)
E=struct('C',C,'x',x);K=terminalEvalPrepare(E,false);T=K.T;p=K.p;d=K.G.D*K.s;r=terminalEvalEnergy(K,T)+d/sqrt(2);bt=K.beta+d;cone=d+terminalEvalAngleE(r);bq=deg2rad(p.bodyDeg)-bt;bc=deg2rad(p.cableDeg)-bt-terminalEvalAngleE(r);
A=terminalEvalAcc(K.ground,T,K.M,d);bg=terminalEvalBrake(K.ground.pos-terminalEvalCap(K.ground,cone),K.ground.v,A);B=[bq;bc;bg];meta=zeros(0,6);
for i=1:numel(K.options)
 bi=zeros(3,1);hi=bi;ai=bi;inc=K.incumbent45{i};
 for j=unique(inc(:).'),S=K.options{i}{j};[bb,aa,hh]=terminalEvalReserve(S,K,T,d,cone);ix=inc==j;bi(ix)=bb(ix);hi(ix)=hh(ix);ai(ix)=aa;end
 B=[B;bi];meta=[meta;hi,bi,ai,repmat([K.s,0,T],3,1)];
end
rateOK=K.s<=K.G.smax+1e-10;
if isfield(K.G,'terminalNormLimit'),rateOK=K.s<=K.G.terminalNormLimit+1e-10&&all(abs(K.y)<=K.G.terminalAxisLimits+1e-10);end
ok=T>0&&T>=p.Tmin&&T<=p.Tmax&&rateOK&&r<=sqrt(2)&&all(isfinite(B))&&all(B>=-1e-9);seed=[T;-p.J.*x(10:12)/K.H];
end
function [hh,rr,sensitivity]=terminalEvalScheduleGate(S,K,U,T,delta,sp,en,et,R48,holdCone48,reserveError,finalEvaluation)
% State-dependent analytic whole-hold and successor rows. No timer or rollout.
if nargin<11,reserveError=[];end
if nargin<12,finalEvaluation=false;end
sensitivity=[];H=K.H;rad=delta+K.G.D*sp;cone=rad+terminalEvalAngleE(et);hc=holdCone48;
P=S.tail;[ah,a]=directionalAccelerationBounds(P,K,U,T,delta,sp,R48);ch=terminalEvalCap(P,hc);cf=terminalEvalCap(P,cone);pp=P.pos+P.v*H+.5*ah*H*H;vv=P.v+ah*H;h=pp-cf;
if isfield(S,'pair42')&&S.pair42
 V=S.near;[an,af]=directionalAccelerationBounds(V,K,U,T,delta,sp,R48);nh=V.pos-terminalEvalCap(V,hc);nf=V.pos+V.v*H+.5*an*H*H-terminalEvalCap(V,cone);nv=V.v+an*H;
 % Each part must have its OWN complete hold AND successor certificate.
 % The common rigid-body/cable bound and common actual input are unchanged.
 % Flatten in MATLAB column order: 3 parts per input candidate.
 N=numel(U);rep=@(z)reshape(repmat(asRow(z,N),3,1),1,[]);
 hh=reshape(pairedPlaneHoldBound(nh(:).',rep(V.v),rep(an),reshape(P.pos-ch,1,[]),rep(P.v),rep(ah),H,finalEvaluation),3,N);
 r=reshape(pairedPlaneReserve(nf(:).',rep(nv),rep(af),h(:).',rep(vv),rep(a),finalEvaluation),3,N);rr=min(r/.1,repmat(a/K.p.g,3,1));
 if ~isempty(reserveError)
  e=reserveError;rb=pairedPlaneReserve(nf(:).'-e(1),rep(nv)-e(2),rep(af)-e(3),h(:).'-e(1),rep(vv)-e(2),rep(a)-e(3),finalEvaluation);
  sensitivity=terminalSensitivityScore(reshape(rb,3,N),vv-e(2),a-e(3),K.p.g);
 end
else
 hh=terminalEvalQmin(P.pos+zeros(size(U)),P.v+zeros(size(U)),ah,H)-ch;
 rr=min(terminalEvalBrake(h,vv,a)/.1,repmat(a/K.p.g,3,1));
 if ~isempty(reserveError)
  e=reserveError;sensitivity=terminalSensitivityScore(terminalEvalBrake(h-e(1),vv-e(2),a-e(3)),vv-e(2),a-e(3),K.p.g);
 end
end
end

function score=terminalSensitivityScore(B,v,A,g)
% A finite negative score is a preference deficit. Avoid ranking by the
% arbitrary invalid-brake sentinel when the trial acceleration is negative.
% Zero or positive still requires a valid eroded braking/transfer reserve.
score=min(B/.1,repmat(A/g,size(B,1),1));
negative=A<0;score(:,negative)=repmat(A(negative)/g,size(B,1),1);
zeroApproaching=A==0&v<0;score(:,zeroApproaching)=repmat(-max(eps,abs(v(zeroApproaching))),size(B,1),1);
score(~isfinite(score))=-Inf;
end

function [g,hm,diagRows,chosen,reserveScore]=terminalEvalRows(E,U,indicesOnly)
% In a proof-thrust batch, store indices until the winning column is known.
if nargin<3,indicesOnly=false;end
if isfield(E,'terminalContext'),K=E.terminalContext;else,K=terminalEvalPrepare(E,false);end
p=K.p;G=K.G;H=K.H;N=size(U,2);no=numel(K.options);ni=5+3*no;chosen=cell(no,N);
T=repmat(K.T,1,N);if isfield(E,'nextCertificateThrust'),T=asRow(E.nextCertificateThrust,N);end
m=[U(1,:)-p.Tmin;p.Tmax-U(1,:);p.tauMax-U(2:4,:);p.tauMax+U(2:4,:)];m=m./[E.scale(1);E.scale(1);p.tauMax;p.tauMax];valid=all(isfinite(U),1)&all(m>=-1e-3,1)&U(1,:)>=0&isfinite(T)&T>0;if any(~valid),T(~valid)=K.T;U(:,~valid)=0;end
y=K.y;uj=U(2:4,:)./sqrt(p.J);
wide63=isfield(G,'terminalNormLimit')&&(~isfield(E,'legacyBounds48')||~E.legacyBounds48)&&(~isfield(E,'legacyMomentum50')||~E.legacyMomentum50);
if wide63
 [sp,delta,axis63]=axiswiseAngularEnvelope(y,uj,H,G,min(p.J));
elseif isfield(G,'tightAngularEnvelopeEnabled')&&G.tightAngularEnvelopeEnabled&&(~isfield(E,'legacyBounds48')||~E.legacyBounds48)&&(~isfield(E,'legacyMomentum50')||~E.legacyMomentum50)
 [sp,delta]=normAngularEnvelope(y,uj,H,G.c,min(p.J));
else
 s=K.s;ur=sqrt(sum(uj.^2,1));sp=sqrt(sum((y+H*uj).^2,1))+G.c*H*(s*s+s*ur*H+ur.^2*H^2/3);if ~isfield(E,'legacyBounds48')||~E.legacyBounds48,if ~isfield(E,'legacyMomentum50')||~E.legacyMomentum50,sp=momentumEndpointBound(y,uj,H,G.c);end;end;delta=angularArcBound(y,uj,H,G.c,min(p.J));
end
r0=terminalEvalEnergy(K,T);v=r0+delta/sqrt(2);dd=abs(U(1,:)-T)*H./sqrt(2*p.m*p.L*T);ex=abs(U(1,:)-T)*H./(2*sqrt(p.m*p.L*T));en=min(v+dd,v.*exp(min(ex,700)));ix=ex>700;if any(ix),en(ix)=v(ix)+dd(ix);end;et=en+G.D*sp/sqrt(2);
% Existing energy and angular bounds remain valid. Take a minimum only of
% independent sufficient upper bounds; retain the same terminal membership.
R48=[];holdCone48=delta+terminalEvalAngleE(en);betaH=K.beta+delta;bt=betaH+G.D*sp;
if ~isfield(E,'legacyBounds48')||~E.legacyBounds48
 R48=holdRotationEnvelope(K,U);
 [en,holdCone48]=holdCableEnvelope(K,U(1,:),T,delta,en);
 et=en+G.D*sp/sqrt(2);
 bt=min(bt,acos(endpointDirectionProjection(K.ground,R48))+G.D*sp);
end
rateRow=(G.smax-sp)/G.smax;
if wide63,rateRow=min((G.terminalNormLimit-sp)/G.terminalNormLimit,min((G.terminalAxisLimits-axis63)./G.terminalAxisLimits,[],1));end
rq=min(rateRow,(deg2rad(p.bodyDeg)-bt)/.1);rq=min([rq;(T-p.Tmin)/E.scale(1);(p.Tmax-T)/E.scale(1)],[],1);rc=min((sqrt(2)-et)/.1,(deg2rad(p.cableDeg)-bt-terminalEvalAngleE(et))/.1);
S=struct('near',K.ground,'tail',K.ground,'m',0);[hg,rg]=terminalEvalScheduleGate(S,K,U(1,:),T,delta,sp,en,et,R48,holdCone48);
ho=zeros(3*no,N);ro=ho;reserveScore=[];reserveError=[];finalEvaluation=isfield(E,'rankTerminalReserve')&&E.rankTerminalReserve;
if finalEvaluation&&isfield(E.C,'terminalReserveError')&&any(E.C.terminalReserveError>0),reserveError=E.C.terminalReserveError;reserveScore=-inf(3*no,N);end
for i=1:no
 opts=K.options{i};ix=3*i-2:3*i;best=-inf(3,N);win=zeros(3,N);bestSensitivity=-inf(3,N);
 % Packed trial rows include a single input with multiple schedules.
 % Every final schedule/sensitivity evaluation retains the scalar path.
 if nargout<=2&&numel(opts)>1&&~finalEvaluation&&isfield(K,'batchOptions')&& ...
    (~isfield(E,'disablePackedTerminalBatch')||~E.disablePackedTerminalBatch)
  [holdRows,successorRows]=packedTerminalScheduleGate(K.batchOptions{i},K,U(1,:),T,delta,sp,et,R48,holdCone48);
  % Near a zero row, use the original scalar arithmetic for single-input
  % trials too. This threshold selects arithmetic only; it never makes a
  % negative row acceptable. Final full scalar gate remains mandatory.
  if N>1||all(abs([holdRows(:);successorRows(:)])>1e-10)
   ho(ix,:)=holdRows;ro(ix,:)=successorRows;continue;
  end
 end
 for j=1:numel(opts)
  S=opts{j};[hh,rr,sensitivity]=terminalEvalScheduleGate(S,K,U(1,:),T,delta,sp,en,et,R48,holdCone48,reserveError,finalEvaluation);
  % Maximize the minimum of the HOLD and SUCCESSOR rows for each part.
  % No mixing of two infeasible certificates for the same part.
  val=min(hh/.1,rr);val(~isfinite(hh)|~isfinite(rr))=-Inf;pick=val>best;
  if ~isempty(sensitivity)
   % A nominally feasible complete certificate always outranks an infeasible
   % one. Among feasible certificates prefer the eroded successor score;
   % use the original score on ties. Never mix hold/successor schedules.
   feasible=val>=0;oldFeasible=best>=0;
   sensitivity(~isfinite(sensitivity))=-Inf;
   both=feasible&oldFeasible;
   % Once both meet the trial error allowance, retain the nominal ranking.
   % Otherwise improve the deficit without forcing another real input.
   score=min(sensitivity,0);oldScore=min(bestSensitivity,0);
   pick(both)=score(both)>oldScore(both)|(score(both)==oldScore(both)&val(both)>best(both));
   pick(oldFeasible&~feasible)=false;pick(feasible&~oldFeasible)=true;
   bestSensitivity(pick)=sensitivity(pick);
  end
  if any(pick(:)),best(pick)=val(pick);win(pick)=j;tmp=ho(ix,:);tmp(pick)=hh(pick);ho(ix,:)=tmp;tmp=ro(ix,:);tmp(pick)=rr(pick);ro(ix,:)=tmp;end
 end
 % No selected complete schedule is an invalid certificate, never a zero row.
 missing=win==0;if any(missing(:)),tmp=ho(ix,:);tmp(missing)=-1e6;ho(ix,:)=tmp;tmp=ro(ix,:);tmp(missing)=-1e6;ro(ix,:)=tmp;end
 if ~isempty(reserveError),reserveScore(ix,:)=bestSensitivity;end
 if nargout>=4
  if indicesOnly
   chosen{i,1}=win;
  else
   for k=1:N
    if any(win(:,k)==0),continue;end
    leaf=cell(1,3);for part=1:3,leaf{part}=opts{win(part,k)}.W;end
    chosen{i,k}=joinPartCertificates(leaf);
   end
  end
 end
end
hq=cos(min(pi,betaH))-cosd(p.bodyDeg);hc=cos(min(pi,K.beta+holdCone48))-cosd(p.cableDeg);hm=[hq;hc;hg;ho];g=[hm/.1;m;rq;rc;rg;ro];invalid=~valid|~all(isfinite(g),1)|~all(isfinite(hm),1);if any(invalid),g(:,invalid)=-1e6;hm(:,invalid)=-1e6;end
if nargout>=3,diagRows=nan(4,2,N);for k=1:N,diagRows(:,:,k)=[hq(k),rq(k);hc(k),rc(k);min(hg(:,k)),min(rg(:,k));min([NaN;ho(:,k)],[],'omitnan'),min([NaN;ro(:,k)],[],'omitnan')];end;end
end



% ===== REV041: certificate union and generated shape regression =====
function B=packTerminalScheduleBatch(options)
% State-local packing. The same fields are consumed by the scalar evaluator.
B.paired=cellfun(@(S)S.pair42,options);
B.tail=packTerminalPlanes(cellfun(@(S)S.tail,options,'UniformOutput',false));
B.near=packTerminalPlanes(cellfun(@(S)S.near,options(B.paired),'UniformOutput',false));
end

function B=packTerminalPlanes(planes)
B=struct();if isempty(planes),return;end
P=[planes{:}];
B.n=[P.n];B.dot=[P.dot].';B.az=[P.az].';B.aq=[P.aq].';B.lo0=[P.lo0].';B.hi0=[P.hi0].';
B.pos=[P.pos].';B.v=[P.v].';B.grav=[P.grav].';
B.off=[P.off];B.base=[P.base];B.d=[P.d];B.s=[P.s];B.factor=[P.factor];
end

function [hh,rr]=packedTerminalScheduleGate(B,K,U,T,delta,sp,et,R,holdCone)
% Exact algebra of terminalEvalScheduleGate, stacked over schedules and
% candidate inputs. A complete pair is chosen per part, not mixed rows.
N=numel(U);M=numel(B.paired);H=K.H;rad=delta+K.G.D*sp;cone=rad+terminalEvalAngleE(et);
[P0,P1,af,at,cap0]=packedTerminalPlaneData(B.tail,K,U,T,delta,sp,R,holdCone,cone);
% Single-plane rows: same quadratic minimum, same terminal braking reserve.
V=B.tail.v+zeros(1,N);v1=V+af*H;
minimum=packedQuadraticMin(B.tail.pos+zeros(1,N),V,af,H);
H3=reshape(minimum,1,M,N)-cap0;
F3=packedBrake(P1,v1,at);A3=repmat(reshape(at/K.p.g,1,M,N),3,1,1);
G3=min(F3/.1,A3);
% The pair equations use the same vector root evaluator as the old batch.
ix=find(B.paired);L=numel(ix);
if L>0
 [Q0,Q1,an,ant]=packedTerminalPlaneData(B.near,K,U,T,delta,sp,R,holdCone,cone);
 Vn=B.near.v+zeros(1,N);vn1=Vn+an*H;
 flat=@(A)reshape(repmat(reshape(A,1,L,N),3,1,1),1,[]);
 H3(:,ix,:)=reshape(pairedPlaneHoldBound(Q0(:).',flat(Vn),flat(an),reshape(P0(:,ix,:),1,[]),flat(V(ix,:)),flat(af(ix,:)),H),3,L,N);
 R3=reshape(pairedPlaneReserve(Q1(:).',flat(vn1),flat(ant),reshape(P1(:,ix,:),1,[]),flat(v1(ix,:)),flat(at(ix,:))),3,L,N);
 G3(:,ix,:)=min(R3/.1,A3(:,ix,:));
end
val=min(H3/.1,G3);val(~isfinite(H3)|~isfinite(G3))=-Inf;
[best,win]=max(val,[],2);win=reshape(win,3,N);best=reshape(best,3,N);
linear=(1:3).'+3*(win-1)+3*M*(0:N-1);
hh=reshape(H3(linear),3,N);rr=reshape(G3(linear),3,N);
missing=best==-Inf;hh(missing)=-1e6;rr(missing)=-1e6;
end

function [h0,h1,ah,a,c0]=packedTerminalPlaneData(P,K,U,T,delta,sp,R,holdCone,cone)
% Directional acceleration, support and endpoint bounds for all planes.
N=numel(U);M=numel(P.dot);H=K.H;rad=delta+K.G.D*sp;
proj0=P.dot.*cos(delta)-sqrt(max(0,1-P.dot.^2)).*sin(delta);proj0(P.az+delta>=pi)=-1;
proj1=P.dot.*cos(rad)-sqrt(max(0,1-P.dot.^2)).*sin(rad);proj1(P.az+rad>=pi)=-1;
ah=U./K.M.*proj0-P.grav;a=T./K.M.*proj1-P.grav;
if ~isempty(R)
 z=packedQuadraticMin(P.dot+zeros(1,N),P.n.'*R.d1+zeros(1,N),P.n.'*R.d2,H)-R.err;
 z=max(-1,min(1,z));ah=max(ah,U./K.M.*z-P.grav);
 e=max(-1,min(1,P.n.'*R.bhat-R.err));z=cos(min(pi,acos(e)+K.G.D*sp));
 a=max(a,T./K.M.*z-P.grav);
end
c0=packedTerminalCap(P,holdCone,N);c1=packedTerminalCap(P,cone,N);
h0=reshape(P.pos,1,M,1)-c0;
h1=reshape(P.pos+P.v*H+.5*ah*H^2,1,M,N)-c1;
end

function c=packedTerminalCap(P,rad,N)
M=numel(P.dot);angle=min(pi,max(0,rad));
lo=max(P.lo0,cos(min(pi,P.aq+angle)));hi=min(P.hi0,cos(max(0,P.aq-angle)));
bad=lo>hi;low=P.lo0+zeros(1,N);high=P.hi0+zeros(1,N);lo(bad)=low(bad);hi(bad)=high(bad);
lo=reshape(lo,1,M,N);hi=reshape(hi,1,M,N);
c=max(P.s.*lo+P.off+P.factor.*sqrt(P.base+P.d.*lo.^2),P.s.*hi+P.off+P.factor.*sqrt(P.base+P.d.*hi.^2))+1e-6;
end

function z=packedQuadraticMin(h,v,a,H)
z=min(h,h+v.*H+.5*a.*H.^2);tr=zeros(size(a));ix=a>0;
tr(ix)=min(H,max(0,-v(ix)./a(ix)));z=min(z,h+v.*tr+.5*a.*tr.^2);
end

function B=packedBrake(h,v,a)
% Exact nonnegative acceleration convention of terminalEvalBrake.
N=size(a,2);M=size(a,1);flatA=reshape(a,1,[]);flatV=reshape(v,1,[]);
B=reshape(terminalEvalBrake(reshape(h,3,[]),flatV,flatA),3,M,N);
end

function z=asRow(z,N)
if isscalar(z),z=repmat(z,1,N);else,assert(isvector(z)&&numel(z)==N,'REV041 candidate count mismatch');z=reshape(z,1,N);end
end

function K=directTerminalContext(E)
% A complete direct next-state certificate may bypass an admission prefix.
% Use the same state-dependent plane set as in ordinary terminal operation.
K=terminalEvalPrepare(E,true);
end

function [g,hm,dg,early,sch,reserveScore]=evaluatePrefixOrTerminalRows(E,U,preferDirect)
% One SQP, disjunctive constraint: complete old prefix OR complete direct
% tail. Do NOT take componentwise maxima across branches. A common input
% must meet every row of a single branch. Infeasible branch is never committed.
N=size(U,2);early=false(1,N);sch=cell(0,N);reserveScore=[];
if ~isfield(E,'directTerminalContext'),if nargout<3,[g,hm]=evaluatePrefixRows(E,U);else,[g,hm,dg]=evaluatePrefixRows(E,U);end;return;end
Et=E;Et.terminalContext=E.directTerminalContext;
if isfield(E,'useDirectTerminal')&&E.useDirectTerminal
 if nargout>=6,[g,hm,dg,sch,reserveScore]=evaluateTerminalCertificate('rows',Et,U);elseif nargout>=5,[g,hm,dg,sch]=evaluateTerminalCertificate('rows',Et,U);else,[g,hm,dg]=evaluateTerminalCertificate('rows',Et,U);end;early=true(1,N);return;
end
if nargout<3
 [g,hm]=evaluatePrefixRows(E,U);[b,hb]=evaluateTerminalCertificate('rows',Et,U);
else
 [g,hm,dg]=evaluatePrefixRows(E,U);if nargout>=6,[b,hb,db,sch,reserveScore]=evaluateTerminalCertificate('rows',Et,U);elseif nargout>=5,[b,hb,db,sch]=evaluateTerminalCertificate('rows',Et,U);else,[b,hb,db]=evaluateTerminalCertificate('rows',Et,U);end
end
assert(isequal(size(g),size(b))&&isequal(size(hm),size(hb)),'REV041 alternative row size');
pick=selectCompleteCertificate(g,b,preferDirect);good=all(b>=0,1)&all(hb>=0,1);
if preferDirect,pick=good;else
 % Do not treat a negative new certificate as feasible at the legacy
 % numerical tolerance. Infeasible distant branches can guide restoration.
 bmin=min(b,[],1);pick=pick&~(bmin<0&bmin>=-1e-8);
end
if any(pick),g(:,pick)=b(:,pick);hm(:,pick)=hb(:,pick);if nargout>=3,dg(:,:,pick)=db(:,:,pick);end;end
early=pick&good;
end

function pick=selectCompleteCertificate(g,b,preferDirect)
a0=min(g,[],1);b0=min(b,[],1);pick=b0>a0;
if preferDirect,pick=pick|b0>=0;end
end

function [B,t]=pairedPlaneReserve(hn,vn,an,hf,vf,af,finalEvaluation)
% hf,hn include the maximum support of ALL three physical parts. Future
% acceleration lower bounds are constant only for the existence witness.
% Earliest entry into the invariant far half-space, not a control schedule.
N=numel(af);hn=asRow(hn,N);vn=asRow(vn,N);an=asRow(an,N);hf=asRow(hf,N);vf=asRow(vf,N);af=asRow(af,N);
% Keep the original scalar arithmetic at the final three-part gate and
% at scalar membership/admission calls. Only larger batches use arrays.
if nargin<7,finalEvaluation=false;end
if N<=3||finalEvaluation,[B,t]=pairedPlaneReserveScalar(hn,vn,an,hf,vf,af);return;end
B=terminalEvalBrake(hf,vf,af);t=inf(1,N);
valid=all(isfinite([hn;vn;an;hf;vf;af]),1);B(~valid)=-1e6;
ready=valid&B>=0;t(ready)=0;pending=valid&~ready;
disc=vf.^2-2*af.*hf;ix=find(pending&af>0&disc>=0);
if ~isempty(ix)
 r=sqrt(max(0,disc(ix)));tk=(r-vf(ix))./af(ix);stable=hf(ix)<0&vf(ix)>=0;
 tk(stable)=-2*hf(ix(stable))./(vf(ix(stable))+r(stable));t(ix)=tk;
end
ix=pending&af==0&vf>0;t(ix)=max(0,-hf(ix)./vf(ix));
ix=find(pending&isfinite(t)&t>=0);
if ~isempty(ix)
 tt=t(ix);h=hn(ix);v=vn(ix);a=an(ix);tr=zeros(size(tt));pos=a>0;tr(pos)=min(tt(pos),max(0,-v(pos)./a(pos)));
 b=min(min(h,h+v.*tt+.5*a.*tt.^2),h+v.*tr+.5*a.*tr.^2);
 good=isfinite(b);B(ix(good))=max(B(ix(good)),b(good));
end
t(~isfinite(t)|t<0)=inf;
end

function b=pairedPlaneHoldBound(hn,vn,an,hf,vf,af,H,finalEvaluation)
% min over [0,H] of max of two scalar lower-bound parabolas. All minima
% lie at an endpoint, stationary point, or intersection of the parabolas.
% No time grid, plant rollout or optimization. Different planes may certify
% different instants; each plane separately covers the entire rigid shape set.
N=numel(af);hn=asRow(hn,N);vn=asRow(vn,N);an=asRow(an,N);hf=asRow(hf,N);vf=asRow(vf,N);af=asRow(af,N);b=-1e6*ones(1,N);
if nargin<8,finalEvaluation=false;end
if N<=3||finalEvaluation,b=pairedPlaneHoldBoundScalar(hn,vn,an,hf,vf,af,H);return;end
valid=all(isfinite([hn;vn;an;hf;vf;af]),1);
% Normalize t by H for root conditioning, then use cancellation-safe roots.
A=.5*(an-af)*H^2;B=(vn-vf)*H;C=hn-hf;sc=max(abs([A;B;C]),[],1);nz=sc>0;
A(nz)=A(nz)./sc(nz);B(nz)=B(nz)./sc(nz);C(nz)=C(nz)./sc(nz);
% Fixed-size array of endpoints, stationary points and intersections.
% Invalid/out-of-interval roots are replaced by the already included t=0.
ts=zeros(7,N);ts(2,:)=H;
ix=an~=0;ts(3,ix)=-vn(ix)./an(ix);ix=af~=0;ts(4,ix)=-vf(ix)./af(ix);
ix=A==0&B~=0;ts(5,ix)=H*(-C(ix)./B(ix));
disc=B.^2-4*A.*C;ix=find(A~=0&disc>=0&nz);
if ~isempty(ix)
 sg=ones(size(ix));sg(B(ix)<0)=-1;q=-.5*(B(ix)+sg.*sqrt(disc(ix)));zero=q==0;
 ts(6,ix(zero))=H*(-B(ix(zero))./(2*A(ix(zero))));
 ts(6,ix(~zero))=H*(q(~zero)./A(ix(~zero)));ts(7,ix(~zero))=H*(C(ix(~zero))./q(~zero));
end
ts(~isfinite(ts)|ts<0|ts>H)=0;
z1=hn+vn.*ts+.5*an.*ts.^2;z2=hf+vf.*ts+.5*af.*ts.^2;
b(valid)=min(max(z1(:,valid),z2(:,valid)),[],1);
end

function d=angularArcBound(y,uj,H,c,jmin)
% ydot = uj + gy(y), y''*gy=0, ||gy|| <= c ||y||^2.
% Energy inequality ||y(t)|| <= s+ur*t, and convexity of norm yields
% integral ||y+t*uj|| <= H/2*(s+||y+H*uj||). Integrate the
% gyro defect bound twice. Both this and the previous bound enclose the
% entire SO(3) path length, so their minimum is an upper bound.
s=norm(y);ur=sqrt(sum(uj.^2,1));e=sqrt(sum((y+H*uj).^2,1));
old=H*s+.5*ur*H^2;
new=.5*H*(s+e)+c*(.5*s*s*H^2+(s*ur)*H^3/3+ur.^2*H^4/12);
d=min(old,new)/sqrt(jmin);
end

function W3=geometryNormalProposal(C,K,W)
% One state-geometric candidate, not a future reference/rollout. Projection
% of current relative position onto the line normal to current velocity.
W3=[];r=K.pG-W.O.p;v=K.vG;v2=v'*v;if v2<=1e-12,return;end
n=r-v*(r'*v/v2);if norm(n)<=1e-8*max(1,norm(r)),return;end;n=n/norm(n);
if norm(n-W.n)<1e-5,return;end
if isfield(W,'nearPlaneOptions')&&norm(n-W.nearPlaneOptions.n)<1e-5,return;end
W3=terminalEvalWithNormal(C,W,n);
end

function K=preparePrefixEvaluation(E)
C=E.C;G=C.angularCertificate;P=G.obstacleCertificate;j=G.prefixIndex;p=C.p;H=C.H;
[q,qd,R,y,pg,vg]=prefixEvalState(E.x,C);
K=struct('pg',pg,'vg',vg,'r0',prefixEvalEnergy(q,qd,R,P.T,p),'ee',norm(y-P.Y(:,j)),'dd',norm(R-P.R(:,:,j),'fro')/sqrt(2),'f',exp(2*G.c*H*max(norm(P.Y(:,j)),norm(P.Y(:,j+1)))),'pn',zeros(1,numel(P.sep)),'vn',zeros(1,numel(P.sep)),'p0',zeros(1,numel(P.sep)),'v0',zeros(1,numel(P.sep)));
for i=1:numel(P.sep)
 W=P.sep{i};K.pn(i)=W.n'*(pg-W.O.p);K.vn(i)=W.n'*vg;
 if isfield(W,'nearPlaneOptions'),V=W.nearPlaneOptions;K.p0(i)=V.n'*(pg-V.O.p);K.v0(i)=V.n'*vg;end
end
end

% Original REV043 evaluator, for preflight only.
function leaf=partCertificateLeaves(W)
if isfield(W,'partwiseCertificate'),leaf=W.partwiseCertificate;assert(iscell(leaf)&&numel(leaf)==3,'REV045 part count');else,leaf={W,W,W};end
for i=1:3,assert(~isfield(leaf{i},'partwiseCertificate'),'REV045 recursive certificate');end
end
function W=compactPartCertificate(W)
% Only fields needed by the generated terminal evaluator; no rollout data.
W0=struct('O',W.O,'n',W.n,'ss',W.ss,'geo',W.geo,'ticks39',0);
if isfield(W,'nearPlaneOptions'),V=W.nearPlaneOptions;W0.nearPlaneOptions=struct('O',V.O,'n',V.n,'ss',V.ss,'geo',V.geo,'ticks39',0);end
W=W0;
end
function W=joinPartCertificates(leaf)
for i=1:3,leaf{i}=compactPartCertificate(leaf{i});end
W=leaf{1};if ~(isequaln(W,leaf{2})&&isequaln(W,leaf{3})),W.partwiseCertificate=leaf;end
end
function [opts,k]=appendCertificateOption(C,K,opts,W)
W=compactPartCertificate(W);
for k=1:numel(opts),if isequaln(opts{k}.W,W),return;end;end
k=numel(opts)+1;opts{k}=terminalEvalPackSchedule(C,K,W);
end
function T=minimumProofThrust(E,U)
% Necessary terminal certificate condition A_z>=0. The lower bound is on
% the proof thrust Tstar only, not the applied thrust. Same angular bound
% and ground projection as the generated row. Other ground braking rows,
% body/cable and obstacle rows are still evaluated unchanged.
K=E.terminalContext;p=K.p;G=K.G;H=K.H;y=K.y;uj=U(2:4,:)./sqrt(p.J);
if isfield(G,'terminalNormLimit')&&(~isfield(E,'legacyBounds48')||~E.legacyBounds48)&&(~isfield(E,'legacyMomentum50')||~E.legacyMomentum50)
 [sp,delta]=normAngularEnvelope(y,uj,H,G.terminalGyroNormConstant,min(p.J));
elseif isfield(G,'tightAngularEnvelopeEnabled')&&G.tightAngularEnvelopeEnabled&&(~isfield(E,'legacyBounds48')||~E.legacyBounds48)&&(~isfield(E,'legacyMomentum50')||~E.legacyMomentum50)
 [sp,delta]=normAngularEnvelope(y,uj,H,G.c,min(p.J));
else
 s=K.s;ur=sqrt(sum(uj.^2,1));sp=sqrt(sum((y+H*uj).^2,1))+G.c*H*(s*s+s*ur*H+ur.^2*H^2/3);if ~isfield(E,'legacyBounds48')||~E.legacyBounds48,if ~isfield(E,'legacyMomentum50')||~E.legacyMomentum50,sp=momentumEndpointBound(y,uj,H,G.c);end;end;delta=angularArcBound(y,uj,H,G.c,min(p.J));
end
rad=delta+G.D*sp;
P=K.ground;z=P.dot.*cos(rad)-sqrt(max(0,1-P.dot^2)).*sin(rad);z(P.az+rad>=pi)=-1;
if ~isfield(E,'legacyBounds48')||~E.legacyBounds48
 R48=holdRotationEnvelope(K,U);z=max(z,terminalDirectionProjection(P,K.G.D*sp,R48));
end
% Clip only impossible (>Tmax) floors for numerical conditioning. Such
% candidates still fail the unchanged hard Tstar box/angle/ground rows.
T=max(p.Tmin,min(p.Tmax+2*E.scale(1),K.M*P.grav./max(z,1e-12)));
end
function R=holdRotationEnvelope(K,U)
% bdot=R(omega x e3); bddot=R(alpha x e3+omega x (omega x e3)).
% Angular kinetic energy gives ||omega(t)|| <= W throughout the hold.
% Subtract midpoint inertia from the gyroscopic cross product:
% ||alpha||<=A, ||alpha_dot||<= (Jmax-Jmin)/Jmin * W*A.
% Taylor's integral remainder then bounds the entire b(t) enclosure.
p=K.p;H=K.H;j0=min(p.J);dj=max(p.J)-j0;
tau=U(2:4,:);uj=tau./sqrt(p.J);
W=(K.s+H*sqrt(sum(uj.^2,1)))/sqrt(j0);
A=(sqrt(sum(tau.^2,1))+.5*dj*W.^2)/j0;
B3=W.^3+(3+dj/j0)*W.*A;
R.d1=K.bdot48;R.d2=K.bddBias48+K.bddMap48*tau;
R.bhat=K.b+H*R.d1+.5*H^2*R.d2;
R.err=H^3/6*B3+1e-12; % numerical cushion, not validated arithmetic
end
function z=endpointDirectionProjection(P,R)
z=max(-1,min(1,P.n'*R.bhat-R.err));
end
function z=terminalDirectionProjection(P,tail,R)
l=endpointDirectionProjection(P,R);z=cos(min(pi,acos(l)+tail));
end
function [ah,a]=directionalAccelerationBounds(P,K,U,T,delta,sp,R)
% Keep original valid lower bounds, intersect with the directional bounds.
% Whole-hold projection is a quadratic minimum minus the uniform Taylor
% error. Tail projection uses endpoint enclosure + existing witness arc.
ah=terminalEvalAcc(P,U,K.M,delta);a=terminalEvalAcc(P,T,K.M,delta+K.G.D*sp);
if isempty(R),return;end
N=numel(U);z=terminalEvalQmin(P.dot+zeros(1,N),P.n'*R.d1+zeros(1,N),P.n'*R.d2,K.H)-R.err;
z=max(-1,min(1,z));ah=max(ah,U./K.M.*z-P.grav);
a=max(a,T./K.M.*terminalDirectionProjection(P,K.G.D*sp,R)-P.grav);
end
function [en,cone]=holdCableEnvelope(K,U,T,delta,old)
% q-speed bound ||qd(t)|| <= ||qd0||+t*U/(mL); works even at U=0.
% Actual-thrust energy (U>0) has no thrust mismatch during this ZOH.
% For any time in the hold, E_T <= max(1,U/T)*E_U. No assumption about
% next actual input: T is ONLY the successor witness parameter.
p=K.p;H=K.H;mu=p.m*p.L;qv=K.qSpeed48;alpha=K.qAngle48;
qArc=H*qv+.5*H^2*U/mu;speed=qv+H*U/mu;
rel=min(pi,alpha+qArc+delta);kin=sqrt(max(0,2*sin(rel/2).^2+mu*speed.^2./(2*T)))+1e-12;
en=min(old,kin);cone=min(delta+terminalEvalAngleE(en),alpha+qArc+1e-12);
ix=U>0;if any(ix)
 r=sqrt(max(0,1+K.q'*K.b+mu*K.qd2./(2*U(ix))))+delta(ix)/sqrt(2);
 conv=sqrt(max(1,U(ix)./T(ix))).*r+1e-12;
 en(ix)=min(en(ix),conv);cone(ix)=min(cone(ix),delta(ix)+terminalEvalAngleE(r+1e-12));
end
cone=min(cone,delta+terminalEvalAngleE(en));
end
function Ts=proofThrustCandidates(p,T,floorT)
% Existing initialCertificateThrust is the preference, NOT a hard constraint. No increase
% is made by this selection. Do not spend time on an already small proof.
% No assumed monotonicity in T for the joint obstacle/cable gate.
ref=max(initialCertificateThrust(p),floorT);Ts=[];
if isfinite(T)&&isfinite(ref)&&ref>0&&ref<T-1e-9
 Ts=unique([ref,ref+.5*(T-ref),ref+.75*(T-ref)],'stable');
 Ts=Ts(Ts>=p.Tmin&Ts<=p.Tmax&Ts<T-1e-9);
end
end

function [T,g,h,sch,a,score]=selectCertificateThrustAtFixedInput(E,U,T,g,h,score)
% All candidates share exactly the same actual input and current state.
% A lower parameter is committed only on a complete strict nonnegative
% analytic gate. In particular the winning schedule is from THAT column.
% No second SQP, no primary cost tradeoff, no unchecked parameter reset.
% Avoid moving the auxiliary certificate toward an obstacle boundary just
% to reduce its thrust. If needed, reconsider the previous proof thrust in
% the SAME batch, without changing the actual physical input.
tt=tic;old=T;g0=min([g(:);h(:)/.1]);sch={};n=0;accepted=0;
if isfinite(g0)&&g0>=0
 Ts=proofThrustCandidates(E.C.p,T,minimumProofThrust(E,U));
 count=0;incumbentReserve=Inf;target=0;
 if hasObstacleCertificate(E.C),count=3*numel(E.C.angularCertificate.obstacleCertificate.sep);end
 if count>0
  incumbentReserve=min(g(end-count+1:end));target=E.C.obstacleSuccessorReservePreference;
  if incumbentReserve<target||(~isempty(score)&&min(score(:))<0)
   priorThrust=E.terminalContext.T;
   if priorThrust>0&&priorThrust>=E.C.p.Tmin&&priorThrust<=E.C.p.Tmax&&abs(priorThrust-T)>1e-9
    Ts=unique([Ts,priorThrust],'stable');
   end
  end
 end
 n=numel(Ts);
 if n>0
  % Reuse the selected input's existing erosion score, without reevaluating it.
  Ec=E;Ec.nextCertificateThrust=Ts;
  [gg,hh,~,ss,sensitivity]=evaluateTerminalCertificate('rows',Ec,repmat(U,1,n),true);
  good=all(isfinite(gg),1)&all(isfinite(hh),1)&all(gg>=0,1)&all(hh>=0,1);
  if count>0
   reserves=min(gg(end-count+1:end,:),[],1);
   % A lower-thrust candidate must retain the interior preference. When
   % already near the boundary, accept only a strictly improved reserve.
   good=good&reserves>=target;
   if ~any(good)&&incumbentReserve<target
    improved=all(isfinite(gg),1)&all(isfinite(hh),1)&all(gg>=0,1)&all(hh>=0,1)&reserves>incumbentReserve;
    if any(improved),bestReserve=max(reserves(improved));good=improved&reserves==bestReserve;end
   end
  end
  if count>0&&~isempty(score)&&all(isfinite(score(:)))&&~isempty(sensitivity)
   sens=min(sensitivity,[],1);oldSensitivity=min(score(:));
   valid=all(isfinite(gg),1)&all(isfinite(hh),1)&all(gg>=0,1)&all(hh>=0,1)&isfinite(sens);
   % Preserve the original thrust preference once the trial reserve is met.
   % Otherwise prefer a strictly improved reserve, at unchanged actual input.
   if oldSensitivity>=0,good=good&valid&sens>=0;
   else
    good=valid&sens>oldSensitivity;
    if any(good&sens>=0),good=good&sens>=0;
    elseif any(good),good=good&sens==max(sens(good));end
   end
  end
  k=find(good,1,'first');
  if ~isempty(k)
   % The winning proof column is rechecked at the same exact physical input.
   % Commit only the scalar gate's own schedule and sensitivity.
   Ec.nextCertificateThrust=Ts(k);[gs,hs,~,scs,rs]=evaluateTerminalCertificate('rows',Ec,U);
   sameGate=all(isfinite(gs))&&all(isfinite(hs))&&all(gs>=0)&&all(hs>=0);
   sameReserve=isempty(score)||(all(isfinite(rs(:)))&&~isempty(rs)&& ...
      ((min(score(:))>=0&&min(rs(:))>=0)||(min(score(:))<0&&min(rs(:))>min(score(:)))));
   if sameGate&&sameReserve,T=Ts(k);g=gs;h=hs;sch=scs;score=rs;accepted=1;end
  end
 end
end
a=[old,T,n,accepted,g0,min([g(:);h(:)/.1]),1000*toc(tt)];
end

function sp=momentumEndpointBound(y,uj,H,c)
% ydot=uj+f(y), y'*f(y)=0, ||f(y)||<=c||y||^2.
% d ||y||^2/dt=2 y'*uj and ||y(t)||<=s+ur*t.
% Integrating the discrepancy from y+t*uj gives
% ||y(H)||^2 <= ||y+H*uj||^2 + 2*ur*c*(s^2*H^2/2+s*ur*H^3/3+ur^2*H^4/12).
% All three bounds apply to exactly the same physical motion; their minimum
% is valid. In particular zero torque preserves rotational energy exactly.
s=norm(y);ur=sqrt(sum(uj.^2,1));e2=sum((y+H*uj).^2,1);
old=sqrt(e2)+c*H*(s*s+s*ur*H+ur.^2*H^2/3);
work=sqrt(max(0,e2+2*c*ur.*(.5*s*s*H^2+s*ur*H^3/3+ur.^2*H^4/12)));
sp=min(old,min(s+H*ur,work));
end

function [P,ok,membership]=extendCommonCertificate(x,C,obs,ids,oldID,geo,rr)
membership=[];P=C.angularCertificate.obstacleCertificate;ok=false;j=C.angularCertificate.prefixIndex;p=C.p;H=C.H;G=C.angularCertificate;
[~,~,R,~,pg,vg]=centerOfMassState(x,C);[~,ix]=ismember(ids,oldID);
if numel(P.sep)~=numel(oldID)||j<1||j>P.N+1,return;end
oldSep=P.sep;P.sep=cell(1,numel(obs));P.O=obs;P.plane35=zeros(0,9);
% Every unchanged row is preserved exactly; no dropped observed part can
% enter the new certificate. Geometry equality was already checked by update34.
for i=find(ix(:).'>0),P.sep{i}=oldSep{ix(i)};end
if j<=P.N
 if ~all(isfield(P,{'axis35','l35','r35','R','pa','coneAxis','coneRadius','Ground'})),return;end
 [pp,vv]=prefixPositionVelocity(pg,vg,P,j,H);
 % The existing common witness supplies the geometric direction candidates.
 % Use the CURRENT measured velocity, not a future or planned reference.
 rg=rr;rg(1:3,2)=vg;
 for i=find(ix(:).'==0)
  [W,b,found]=constructLegacySeparation(C,P,obs(i),P.R(:,:,1),P.axis35,P.l35,P.r35,pg,vg,pp,vv,geo,rg,j);
  if ~found||~isfinite(b)||b<1e-6,return;end
  P.sep{i}=W;P.plane35(end+1,:)=[i,b,b,0,0,0,NaN,W.Aend,W.Aend];
 end
else
 % Existing terminal certificate: keep its current T and angular witness.
 % Each new object's projected stopping reserve is evaluated directly from
 % the current state; no attitude path is synthesized here.
 Et=struct('C',C,'x',x);K=terminalEvalPrepare(Et,false);T=P.T;
 if ~isfinite(T)||T<=0,return;end
 rad=G.D*K.s;er=terminalEvalEnergy(K,T)+rad/sqrt(2);cone=rad+terminalEvalAngleE(er);
 at=T/K.M*R(:,3)-p.g*[0;0;1];
 for i=find(ix(:).'==0)
  O=obs(i);r=pg-O.p;ns=[r,vg,at];if vg'*vg>1e-12,ns(:,end+1)=r-vg*(r'*vg/(vg'*vg));end
  [Wbest,best]=selectTerminalAdmissionPlane(C,K,O,geo,ns,T,rad,cone);
  if isempty(Wbest),return;end;P.sep{i}=Wbest;P.plane35(end+1,:)=[i,best,best,0,0,0,NaN,Wbest.Aend,Wbest.Aend];
 end
end
% All physical and obstacle rows are checked together, including the SAME
% common witness for the next hold. Never accept independent per-row inputs.
Ct=C;Ct.angularCertificate.obstacleCertificate=P;
K=[];
if usesGeneratedRows(Ct)&&j>P.N
 [B,valid,uw,meta,K]=terminalEvalMember(x,Ct);
else
 [B,valid,uw,meta]=generalCertificateMembership(x,Ct,j);
end
if ~valid||any(~isfinite(B))||any(B<0)||any(physicalInputMargins(uw,p)<0),return;end
E=struct('C',Ct,'x',x,'rr',rr,'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);
if ~isempty(K),E.terminalContext=K;end
[g,h]=evaluateJointCertificateRows(E,uw);if any(~isfinite(g))||any(~isfinite(h))||any(g<0)||any(h<0),return;end
P.B0=min(B(3:end));P.score=NaN; % no reference-score-based extension
if ~isempty(meta),P.Aend=min(meta(:,3));end
if ~isempty(K)
 % Same state, planes, proof thrust and angular constants. Only display
 % metadata in P was updated after the gate. Refresh the stored G record.
 K.G.obstacleCertificate=P;K.G.T=P.T;
 membership=struct('margins',B,'valid',valid,'seed',uw,'terminalPack',K);
end
ok=true;
end

% ===== REV054: common analytic angular envelope, same damping witness =====
function G=prepareAngularCertificate(p,H,enabled)
G=prepareOriginalAngularCertificate(p,H);G.tightAngularEnvelopeEnabled=enabled;if ~enabled,return;end
% For a=-y/H, ||y(t)||<=s(1-t/H)+c*s^2*t <= s (old defect <=s).
% Refined integration of the squared chord bounds the endpoint by rho*s.
% The integral of the chord bounds the total rotation in this hold.
k=G.c*H*G.smax;assert(k<=3/14+1e-12,'REV054 witness domain');
G.rho=k*(1+k+k*k)/3;G.D=(H*(1+k)/(2*sqrt(min(p.J))))/(1-G.rho);
% REV063: exact gyro norm constant from the variance of diagonal inertia.
% Retain original D/rho and prefix norm ball. The terminal domain includes
% that ball and admits additional rates if all axis torques fit the box.
G.terminalAxisLimits=H*p.tauMax./sqrt(p.J);
G.terminalGyroNormConstant=(max(p.J)-min(p.J))/(2*sqrt(prod(p.J)));
G.terminalGyroAxisConstants=reshape(abs(p.J([2 3 1])-p.J([3 1 2])),3,1)/(2*sqrt(prod(p.J)));
G.terminalNormLimit=norm(G.terminalAxisLimits);
if G.terminalGyroNormConstant>0,G.terminalNormLimit=min(G.terminalNormLimit,G.c*G.smax/G.terminalGyroNormConstant);end
if G.rho>0,G.terminalNormLimit=min(G.terminalNormLimit,min(G.terminalAxisLimits)/G.rho);end
G.terminalNormLimit=max(G.smax,G.terminalNormLimit);
assert(G.terminalGyroNormConstant<=G.c+1e-12&&G.terminalGyroNormConstant*H*G.terminalNormLimit<=k+1e-12&&G.rho*G.terminalNormLimit<=min(G.terminalAxisLimits)+1e-12,'REV063 terminal contraction domain');
end
function [sp,delta,I]=normAngularEnvelope(y,a,H,c,jmin)
% For arbitrary ZOH input, ||y(t)|| <= s+r*t and
% ||y(t)|| <= chord(s,e,t/H)+c*int_0^t (s+r*v)^2 dv.
% The latter polynomial is convex, hence bounded by its endpoint chord.
% Both imply uniform M. Then ||y(t)|| <= chord(s,e+c*H*M^2,t/H).
% Integrate this nonnegative chord and its square exactly. No future input
% assumption beyond this ZOH; terminal witness is the existing -J*w/H.
s=norm(y);r=sqrt(sum(a.^2,1));e2=sum((y+H*a).^2,1);e=sqrt(e2);
f=c*H*(s*s+s*r*H+r.^2*H^2/3);
w=c*(.5*s*s*H^2+s*r*H^3/3+r.^2*H^4/12);
sp=min(e+f,min(s+H*r,sqrt(max(0,e2+2*r.*w))));
delta=min(H*s+.5*r*H^2,.5*H*(s+e)+w)/sqrt(jmin);
M=min(s+H*r,max(s,e+f));b=e+c*H*M.^2;
sp=min(sp,e+c*H/3*(s*s+s*b+b.^2));
delta=min(delta,H/(2*sqrt(jmin))*(s+b));
if nargout>2,I=H/3*(s*s+s*b+b.^2);end
end
function A=rotationAxisColumns(R,n,t)
% Rodrigues for R*rot(n,t)*e3 (arbitrary axis, zero axis at zero angle).
e=[0;0;1];K=skewMatrix(n);A=R*e+(R*K*e)*sin(t)+(R*K*K*e)*(1-cos(t));
end
function A=rotationMatrixBatch(R,n,t)
K=skewMatrix(n);L=R*K;M=L*K;A=reshape(R(:)+L(:)*sin(t)+M(:)*(1-cos(t)),3,3,numel(t));
end
function s=certificateReferenceScore(p,v,C,P,j,rr,at)
H=C.H;horizon=1.5;steps=min(max(0,P.N-j+1),floor(horizon/H));
if steps>0,A=P.pa(:,j:j+steps-1);p=p+steps*H*v+H^2*A*((steps-.5:-1:.5)');v=v+H*sum(A,2);end
t=horizon-H*steps;p=p+t*v+.5*t*t*at;v=v+t*at;
pgref=rr(1:3,1)+C.p.m*C.p.L/(C.p.m+C.p.ml)*[0;0;1];vr=rr(1:3,2);pr=pgref+horizon*vr;s=sum((p-pr).^2)+.2*sum((v-vr).^2);
end
function n=reserveNormalProposal(r,a,err)
% Maximize n'*r on ||n||=1 and n'*a>=err. This is a proposal only;
% no feasibility claim is based on this construction. All analytic hard
% rows are checked with the existing evaluator before any commitment.
n=[];nr=norm(r);na=norm(a);if nr<=1e-10||na<=1e-10||~isfinite(err)||err<0||err>=na,return;end
r=r/nr;v=a/na;z=max(-1,min(1,v'*r));k=err/na;
if z>=k,n=r;return;end
w=r-z*v;nw=norm(w);if nw<=1e-10,return;end
n=k*v+sqrt(max(0,1-k*k))*w/nw;n=n/norm(n);
end
function [B,parts62,tailData]=batchPlaneReserve(C,Q,O,R,axis,l,r,pg,vg,geo,n,j0)
% Same fixed-plane prefix reserve as evaluatePlaneCandidate/suffix. Rows are
% separating directions, columns are hold intervals. The scalar final
% evaluator and the common current membership gate remain mandatory.
B=-inf(size(n,2),1);parts62=-inf(size(n,2),3);
% Optional tail quantities of exactly the same prefix projection. Used only
% to order pair candidates; a selected plane is reconstructed and certified.
tailData=struct('position',nan(size(n,2),1),'velocity',nan(size(n,2),1),'acceleration',nan(size(n,2),1),'cap',nan(size(n,2),3));
if isempty(n),return;end
p=C.p;H=C.H;M=p.m+p.ml;k=p.m*p.L/M;tail=C.angularCertificate.D*Q.eEnd;
if isstruct(axis),zz=max(-1,min(1,n'*Q.R(:,3,end)));rad=chordToAngle(Q.dEnd)+tail;aa=zz*cos(rad)-sqrt(max(0,1-zz.^2))*sin(rad);aa(acos(zz)+rad>=pi)=-1;aend=Q.T/M*aa-p.g*n(3,:)';else,aend=Q.T/M*(n'*Q.R(:,3,end)-Q.dEnd-tail)-p.g*n(3,:)';end;ix=find(isfinite(aend)&aend>1e-9);if isempty(ix),return;end
n=n(:,ix);aend=aend(ix);np=size(n,2);N=Q.N;
% Same fixed PW scalar and convex support maxima as directionalShapeSupport.
az=acos(max(-1,min(1,-n(3,:)')));th=deg2rad(p.cableDeg);lo0=cos(min(pi,az+th));hi0=cos(max(0,az-th));
ang=acos(max(-1,min(1,n'*Q.coneAxis)));rad=min(pi,max(0,Q.coneRadius));
lo=max(lo0,cos(min(pi,ang+rad)));hi=min(hi0,cos(max(0,ang-rad)));bad=lo>hi;
L0=repmat(lo0,1,N+1);H0=repmat(hi0,1,N+1);lo(bad)=L0(bad);hi(bad)=H0(bad);
o=sum(n.*(O.Q*n),1)';o0=sqrt(o);
% Exact arc minimum of projection on each hold, same as minimumRotationArcProjection.
pos=n'*(pg-O.p);v=n'*vg;
if j0<=N
 if isstruct(axis),z=minimumAnchoredArcProjection(n,axis,l,r);else
 e=[0;0;1];cc=(n'*R*axis)*(axis'*e);aa=n'*R*e-cc;bb=n'*R*cross(axis,e);
 z=min(cc+aa*cos(l)+bb*sin(l),cc+aa*cos(r)+bb*sin(r));t=mod(atan2(bb,aa)+pi-l,2*pi)+l;flag=t<=r;vmin=repmat(cc-hypot(aa,bb),1,N);z(flag)=min(z(flag),vmin(flag));end
 a=Q.T/M*max(-1,z-Q.d(2:end))-p.g*n(3,:)';a=a(:,j0:N);ns=size(a,2);
 dv=[zeros(np,1),H*cumsum(a,2)];vv=v+dv(:,1:ns);pp=[pos,pos+cumsum(H*vv+.5*H^2*a,2)];
 pe=pp(:,end);ve=v+dv(:,end);pp=pp(:,1:ns);
 mn=min(pp,pp+H*vv+.5*H^2*a);flag=a>0;tr=zeros(size(a));tr(flag)=min(H,max(0,-vv(flag)./a(flag)));mn=min(mn,pp+tr.*vv+.5*a.*tr.^2);
else,pe=pos;ve=v;mn=zeros(np,0);end
reserve=inf(np,1);pen=.5*min(ve,0).^2./aend;
tailData.position(ix)=pe;tailData.velocity(ix)=ve;tailData.acceleration(ix)=aend;
for i=1:3
 part=C.parts(i);rlo=part.base(1,1)+part.d*lo.^2;rhi=part.base(1,1)+part.d*hi.^2;
 if geo==1,ol=sqrt(rlo)+o0+p.clear;oh=sqrt(rhi)+o0+p.clear;
 else
  ss=o0./(o0+sqrt(part.base(1,1)+part.d*max(lo0.^2,hi0.^2)));sig=1+p.clear/(part.amin+O.amin);
  ol=sig*sqrt(((1-ss).*o+ss.*rlo)./(ss.*(1-ss)));oh=sig*sqrt(((1-ss).*o+ss.*rhi)./(ss.*(1-ss)));
 end
 cap=max((part.s-k)*lo+ol,(part.s-k)*hi+oh)+1e-6;
 tailData.cap(ix,i)=cap(:,end);
 b=pe-cap(:,end)-pen;if j0<=N,b=min(b,min(mn-cap(:,j0:N),[],2));end;reserve=min(reserve,b);parts62(ix,i)=b;
end
parts62(~isfinite(parts62))=-Inf;reserve(~isfinite(reserve))=-Inf;B(ix)=reserve;
end

function [a,b,c]=admissionScoreQuadratic(pg,vg,C,rr,ba,bf)
% Original 1.5 s score, exactly quadratic in certificate thrust T.
H=C.H;M=C.p.m+C.p.ml;tref=1.5;steps=min(size(ba,2),C.admissionScoreData.maxSteps);t=C.admissionScoreData.tail(steps+1);ez=[0;0;1];
p0=pg+tref*vg-.5*C.p.g*tref^2*ez;v0=vg-C.p.g*tref*ez;
vT=zeros(3,1);pT=zeros(3,1);if steps>0,vT=H*sum(ba(:,1:steps),2)/M;pT=H^2*ba(:,1:steps)*C.admissionScoreData.weights{steps+1}/M;end;pT=pT+t*vT+.5*t*t*bf/M;vT=vT+t*bf/M;
vr=rr(1:3,2);pr=rr(1:3,1)+C.p.m*C.p.L/M*ez+tref*vr;dp=p0-pr;dv=v0-vr;
a=pT'*pT+.2*(vT'*vT);b=2*(dp'*pT+.2*dv'*vT);c=dp'*dp+.2*(dv'*dv);
end

function S=prepareAdmissionScoring(H)
n=floor(1.5/H);theta=(0:7)*pi/4;S=struct('maxSteps',n,'headings',[cos(theta);sin(theta)],'tail',1.5-H*(0:n),'weights',{{}});
S.weights=cell(1,n+1);for j=0:n,S.weights{j+1}=(j-.5:-1:.5)';end
end

function W=emptyObstacleArray()
W=struct('Q',{},'amin',{},'p',{},'shift',{},'targetPart',{},'objectName',{});
end

function O=ellipsoidObstacle(pos,Q,name)
assert(numel(pos)==3&&isreal(pos)&&all(isfinite(pos(:)))&&isequal(size(Q),[3 3])&&isreal(Q)&&all(isfinite(Q(:)))&&norm(Q-Q','fro')<=1e-12*max(1,norm(Q,'fro')),'Invalid ellipsoid');
Q=(Q+Q')/2;a=eig(Q);assert(all(a>0)&&~isempty(name),'Ellipsoid must be SPD and named');O=struct('Q',Q,'amin',sqrt(min(a)),'p',pos(:),'shift',0,'targetPart',0,'objectName',name);
end

function [C,obs,activeID,ev]=updateObservedCertificate(C,x,rr,obs,ids,activeID,geo,nominalInput)
ev=struct('ok',true,'attempt',false,'changed',false,'reason','UNCHANGED','ms',0,'B0',NaN,'score',NaN,'N',0,'normalChange_deg',NaN,'plane35',zeros(0,9),'pruned44',0,'refreshSkipped44',false,'new53',false,'extendAttempt53',false,'extended53',false,'library53',false,'ranked53',[0 0 NaN NaN 0 0],'release49',[0 NaN NaN 0 0 0],'directAttempt',false,'directCertified',false,'directMs',0);tt=tic;
if isfield(C,'sharedOptimizerEnabled')&&C.sharedOptimizerEnabled
 [env62,travel62,lb62]=unobservedHoldBound(C,x);ev.unobservedHoldAudit=[env62,travel62,lb62];
 if ~isfinite(lb62)||lb62<0,ev.ok=false;ev.reason='UNSEEN_HOLD_UNCERTIFIED';ev.ms=1000*toc(tt);return;end
end
old=hasObstacleCertificate(C);oldID=activeID;oldP=[];ix=zeros(size(ids));
if old
 oldP=C.angularCertificate.obstacleCertificate;[~,ix]=ismember(ids,oldID);
 for i=1:numel(ix)
  if ix(i)>0&&~isequaln(obs(i),oldP.O(ix(i))),ev.ok=false;ev.reason='CHANGED_STATIC_OBJECT_UNSUPPORTED';ev.ms=1000*toc(tt);return;end
 end
end
new=any(ix==0);ev.new53=new;
if ~new
 % Projection onto a subset of the same rows preserves the common witness.
 % On an unchanged snapshot no search, nominal gate or reference scoring.
 if old&&(~isequal(ids,oldID)||(isempty(obs)&&C.angularCertificate.prefixIndex>oldP.N))
  P=oldP;P.O=obs;P.sep=P.sep(ix);C.angularCertificate.obstacleCertificate=P;activeID=ids;
  ev.reason='OBSERVED_SUBSET_REUSED';
  % Same T, same terminal physical set; only empty obstacle container removed.
  % A running prefix must finish (or take the existing certified early exit).
  if isempty(obs)&&C.angularCertificate.prefixIndex>P.N
   C.angularCertificate=C.baseAngularCertificate;C.angularCertificate.active=false;C.certificateThrust=P.T;
   ev.reason='EMPTY_TERMINAL_SAME_PROOF';
  end
 end
 ev.ms=1000*toc(tt);return;
end
% Exactly one construction transaction on an added observation. Preserve
% the incumbent witness if it extends; otherwise use the existing common
% family ordered by its inexpensive current-reference score, first full pass.
ev.attempt=true;phase=1;ok=false;P=[];ev.terminalMembership=[];ev.nominalGate=[];
% A ground-only terminal certificate already exists before the first
% observation. Extend its SAME terminal family when a full common witness
% and the current raw input both pass. This is a zero-prefix member of the
% same certificate family, not a different controller or unchecked fallback.
if ~old&&isfield(C,'directTerminalAdmissionEnabled')&&C.directTerminalAdmissionEnabled
 directClock=tic;ev.directAttempt=true;
 [P,ok,ev.terminalMembership,ev.nominalGate]=tryDirectTerminalAdmission(C,x,rr,obs,ids,geo,nominalInput);
 ev.directMs=1000*toc(directClock);ev.directCertified=ok;
 if ok,ev.reason='COMMON_TERMINAL_ADMISSION';end
end
if old
 ev.extendAttempt53=true;[P,ok,ev.terminalMembership]=extendCommonCertificate(x,C,obs,ids,oldID,geo,rr);
 if ok,phase=C.angularCertificate.prefixIndex;ev.extended53=true;ev.reason='CURRENT_COMMON_CERTIFICATE_EXTENDED';end
end
if ~ok
 ev.terminalMembership=[];ev.nominalGate=[];
 if any(terminalJumpBounds(C)>0)
  ev.ok=false;ev.reason='TRANSLATION_JUMP_TERMINAL_ADMISSION_UNAVAILABLE';ev.ms=1000*toc(tt);return;
 end
 ev.library53=true;[P,ok,why,ev.pruned44,ev.ranked53]=constructCommonCertificate(x,C,obs,geo,rr,Inf);
 ev.reason=why;
end
if ~ok
 ev.ok=false;ev.reason=['ADMISSION_UNCERTIFIED:' ev.reason];ev.ms=1000*toc(tt);return;
end
% Both constructors already checked current membership and the common
% witness gate. Commit the complete certificate, never mix individual rows.
C.angularCertificate.active=true;C.angularCertificate.hasPrefix=true;C.angularCertificate.obstacleCertificate=P;C.angularCertificate.prefixIndex=phase;C.angularCertificate.T=P.T;activeID=ids;
ev.changed=true;ev.B0=P.B0;ev.N=P.N;ev.score=P.score;ev.plane35=P.plane35;
assert(isequaln(P.O,obs)&&numel(P.sep)==numel(obs),'REV061 observation transaction mismatch');
ev.ms=1000*toc(tt);
end

function ok=checkCommonWitness(C,x,rr,P,j)
% The only input tested here is the common existence witness, not HLC's
% nominal input. Actual input selection belongs to solveJointSafetyInput.
Ct=C;Ct.angularCertificate.active=true;Ct.angularCertificate.hasPrefix=true;Ct.angularCertificate.obstacleCertificate=P;Ct.angularCertificate.prefixIndex=j;Ct.angularCertificate.T=P.T;
[B,valid,u]=generalCertificateMembership(x,Ct,j);p=C.p;ok=false;
if ~valid||any(~isfinite(B))||any(B<0)||numel(u)~=4||any(~isfinite(u))||any(physicalInputMargins(u,p)<0),return;end
E=struct('C',Ct,'x',x,'rr',rr,'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);
[g,h]=evaluateJointCertificateRows(E,u);ok=all(isfinite(g))&&all(isfinite(h))&&all(g>=0)&&all(h>=0);
end

function C=prepareJointSafetyContext(p,H,gain,generalMode,jointMode)
C=preparePhysicalModel(p,H);C.gain=gain;C.mu=reducedCableMass(p);C.physicalBarrierConstants=preparePhysicalBarrierConstants(C);C.residualInterpolation=prepareResidualInterpolation(p);C.angularCertificate=prepareAngularCertificate(p,H,generalMode);C.jointCertificateEnabled=jointMode;C.generalCertificateEnabled=generalMode;C.generatedRowsEnabled=generalMode;C.boundedOptimizationEnabled=generalMode;C.eventDrivenAdmissionEnabled=generalMode;C.sharedOptimizerEnabled=generalMode;C.baseAngularCertificate=C.angularCertificate;C.admissionScoreData=prepareAdmissionScoring(H);
if generalMode,C.qpOptions=optimoptions('quadprog','Display','off','Algorithm','active-set','MaxIterations',40);end
end

function C=advanceJointCertificate(C,d)
if isfield(d,'useDirectTerminal')&&d.useDirectTerminal,C.angularCertificate.prefixIndex=C.angularCertificate.obstacleCertificate.N+1;end
if isfield(d,'nextPlaneSchedules'),C=commitPlaneSchedules(C,d.nextPlaneSchedules);end
if isfield(d,'nextCertificateThrust'),C=commitCertificateThrust(C,d.nextCertificateThrust);end
if isfield(d,'nextPlaneNormals'),C=commitSeparationNormals(C,d.nextPlaneNormals);end
end

function D=measuredRateAttitudePrefix(R,w,bf,p,H,dwell,heading)
% Nominal angular velocity starts at the measured rate. One bounded braking
% segment then rest-to-rest steering. This is proof data, not applied control.
% Each interval has a fixed nominal body axis and linear angular speed.
s=norm(w);nb=0;n=zeros(3,1);br=0;
if s>1e-12,n=w/s;nb=max(1,ceil(max(abs(p.J.*w)./p.tauMax)/(.55*H)));br=.5*s*nb*H;end
Rb=R*rotArc(n,br);b0=Rb(:,3);ang=atan2(norm(cross(b0,bf)),b0'*bf);a=zeros(3,1);nt=0;alpha=0;
if ang>1e-10,a=Rb'*cross(b0,bf)/sin(ang);nt=max(1,ceil(sqrt(ang*max(abs(p.J.*a)./p.tauMax)/.55)/H));alpha=ang/(nt*H)^2;end
N=nb+dwell+2*nt;A=repmat(a,1,N);if nb>0,A(:,1:nb)=repmat(n,1,nb);end
left=zeros(1,N);right=left;
if nb>0,sp=s*(1-(0:nb)/nb);left(1:nb)=sp(1:end-1);right(1:nb)=sp(2:end);end
if nt>0,sp=H*alpha*[0:nt,nt-1:-1:0];ix=nb+dwell+(1:2*nt);left(ix)=sp(1:end-1);right(ix)=sp(2:end);end
arc=.5*H*(left+right);Y=zeros(3,N+1);if nb>0,Y(:,1)=sqrt(p.J).*w;end;Rall=zeros(3,3,N+1);Rall(:,:,1)=R;ba=zeros(3,N+1);tau=zeros(3,N);def=zeros(1,N);cc=zeros(3,N);aa=cc;bb=cc;e=[0;0;1];
for i=1:N
 v=A(:,i);Ri=Rall(:,:,i);cc(:,i)=Ri*v*v(3);aa(:,i)=Ri*e-cc(:,i);bb(:,i)=Ri*cross(v,e);
 Rall(:,:,i+1)=Ri*rotArc(v,arc(i));ba(:,i)=cc(:,i)+aa(:,i)*cos(arc(i)/2)+bb(:,i)*sin(arc(i)/2);
 Y(:,i+1)=sqrt(p.J).*v*right(i);gy=cross(v,p.J.*v);lo=min(left(i)^2,right(i)^2);hi=max(left(i)^2,right(i)^2);
 tau(:,i)=(p.J.*v)*(right(i)-left(i))/H+gy*(lo+hi)/2;def(i)=norm(gy./sqrt(p.J))*(hi-lo)/2;
end
Rf=Rall(:,:,end);ba(:,end)=Rf(:,3);axis=struct('cc',cc,'aa',aa,'bb',bb);
D=struct('N',N,'heading',heading,'dwell',dwell,'axis',axis,'l',zeros(1,N),'r',arc,'ang',ang+br,'bf',Rf(:,3),'Rf',Rf,'Rall',Rall,'ba',ba,'arc',arc,'Y',Y,'tau',tau,'defect',def);
end

function z=minimumAnchoredArcProjection(n,A,l,r)
% Exact minimum over each independently anchored Rodrigues arc.
cc=n'*A.cc;aa=n'*A.aa;bb=n'*A.bb;z=min(cc+aa.*cos(l)+bb.*sin(l),cc+aa.*cos(r)+bb.*sin(r));t=mod(atan2(bb,aa)+pi-l,2*pi)+l;ix=t<=r;mn=cc-hypot(aa,bb);z(ix)=min(z(ix),mn(ix));
end

function [Z,B,ok]=constructPartwiseSeparation(C,Q,O,R,axis,l,r,pg,vg,pp,vv,geo,rr,j0)
% A single set of candidate directions, one common attitude/thrust witness.
% Fixed plane first for each physical part; a near/tail pair is considered
% only for a part not certified by any fixed plane. No optimization solver.
p=C.p;H=C.H;M=p.m+p.ml;at=Q.at;pts=pp-O.p;t=[.25,.5,1,1.5,2,3,4];pts=[pts,pp(:,end)-O.p+vv(:,end)*t+.5*at*t.^2];[~,ord]=sort(sum(pts.^2,1));ord=ord(1:min(5,numel(ord)));base=[pg-O.p,pts(:,ord),at,rr(1:3,2)];
if norm(at)>1e-9,a=at/norm(at);pr=base(:,1)-a*(a'*base(:,1));base=[base,pr+.1*norm(pr)*a,pr+.4*norm(pr)*a,pr+norm(pr)*a];end
nn=vecnorm(base,2,1);ns=base(:,nn>=1e-10)./nn(nn>=1e-10);Z=[];B=-Inf;ok=false;if isempty(ns),return;end
[~,bs,tailData]=batchPlaneReserve(C,Q,O,R,axis,l,r,pg,vg,geo,ns,j0);leaf=cell(1,3);bm=-inf(3,1);cache=cell(1,size(ns,2));
for i=1:3
 [~,order]=sort(bs(:,i),'descend');
 for j=reshape(order,1,[])
  if bs(j,i)<1e-6-1e-10,break;end
  W=direction(j);b=prefixPartReserve(W,pg,vg,j0,H,i);
  if isfinite(b)&&b>=1e-6,leaf{i}=W;bm(i)=b;break;end
 end
 if ~isempty(leaf{i}),continue;end
 % Near direction uses the current part's representative center, rather
 % than requiring one COM plane to cover the cable and both masses.
 k=p.m*p.L/M;n0=pg+(k-C.parts(i).s)*Q.coneAxis(:,j0)-O.p;
 if norm(n0)<1e-10,return;end;n0=n0/norm(n0);V=constructPlaneDirection(C,Q,O,R,axis,l,r,geo,n0);
 [bn,pn,vn]=prefixReserveFinitePrefix(n0'*(pg-O.p),n0'*vg,V,j0,H);
 if bn(i)<1e-6,return;end
 % The batch already computed tail position, velocity and shape support.
 % Rank complete pair candidates without building every tail schedule.
 % The finite library is unchanged. All positive-acceleration directions
 % remain eligible, including roundoff-near-threshold directions; final
 % membership and the common witness gate use the original scalar formulas.
 eligible=1:size(ns,2); % even nonfinite batch scores remain eligible for scalar checking
 if ~isempty(eligible)
  count=numel(eligible);tailH=(tailData.position(eligible)-tailData.cap(eligible,i)).';
  pairScore=min(bn(i),pairedPlaneReserve(repmat(pn-V.capEnd(i),1,count),repmat(vn,1,count),repmat(V.Aend,1,count),tailH,tailData.velocity(eligible).',tailData.acceleration(eligible).'));
  pairScore(~isfinite(pairScore))=-Inf;
  [~,order]=sort(pairScore,'descend');
  for j=reshape(eligible(order),1,[])
   W=direction(j);if W.Aend<=1e-9||norm(W.n-n0)<1e-5,continue;end
   [~,pt,vt]=prefixReserveFinitePrefix(W.n'*(pg-O.p),W.n'*vg,W,j0,H);
   b=min(bn(i),pairedPlaneReserve(pn-V.capEnd(i),vn,V.Aend,pt-W.capEnd(i),vt,W.Aend));
   if isfinite(b)&&b>=1e-6,W.nearPlaneOptions=V;W.ticks39=0;leaf{i}=W;bm(i)=b;break;end
  end
 end
 if isempty(leaf{i}),return;end
end
Z=leaf{1};Z.partwiseCertificate=leaf;Z.Aend=min(cellfun(@(w)w.Aend,leaf));B=min(bm);ok=true;
 function W=direction(j)
  if isempty(cache{j}),cache{j}=constructPlaneDirection(C,Q,O,R,axis,l,r,geo,ns(:,j));end;W=cache{j};
 end
end

function W=constructPlaneDirection(C,Q,O,R,axis,l,r,geo,n)
p=C.p;H=C.H;M=p.m+p.ml;rad=chordToAngle(Q.dEnd)+C.angularCertificate.D*Q.eEnd;bf=Q.R(:,3,end);z=max(-1,min(1,n'*bf));lo=z*cos(rad)-sqrt(max(0,1-z*z))*sin(rad);if acos(z)+rad>=pi,lo=-1;end
% Spherical projection bound also permits a near plane with negative
% acceleration: it is used only until certified entry into the tail plane.
A=Q.T/M*lo-p.g*n(3);bm=minimumRotationArcProjection(R,n,axis,l,r);a=Q.T/M*max(-1,bm-Q.d(2:end))-p.g*n(3);W=struct('n',n,'O',O,'ss',contactPlaneParameter(C,O,n),'geo',geo);cap=directionalShapeSupport(C,W,n,Q.coneAxis,Q.coneRadius);S=completeScalarPrefixPlan(scalarPrefixPlan(Q.N,a,cap(:,end),A),H);S.cap=cap(:,1:Q.N);S.n=n;S.O=O;S.ss=W.ss;S.geo=geo;S.bmin=bm;W=S;
end

function b=prefixPartReserve(W,pg,vg,j,H,i,lower)
if nargin<7
 if isfield(W,'nearPlaneOptions'),V=W.nearPlaneOptions;lower=[V.n'*(pg-V.O.p);V.n'*vg;W.n'*(pg-W.O.p);W.n'*vg];else,lower=[W.n'*(pg-W.O.p);W.n'*vg];end
end
if isfield(W,'nearPlaneOptions')
 V=W.nearPlaneOptions;[bn,pn,vn]=prefixReserveFinitePrefix(lower(1),lower(2),V,j,H);[~,pt,vt]=prefixReserveFinitePrefix(lower(3),lower(4),W,j,H);b=min(bn(i),pairedPlaneReserve(pn-V.capEnd(i),vn,V.Aend,pt-W.capEnd(i),vt,W.Aend));
else
 if W.Aend<=0,b=-Inf;return;end;bb=suffix(lower(1),lower(2),W,j,H);b=bb(i);
end
end
function B=prefixObstacleMembership(W,pg,vg,j,H)
L=partCertificateLeaves(W);B=zeros(3,1);for i=1:3,B(i)=prefixPartReserve(L{i},pg,vg,j,H,i);end
end
function [hh,rr]=prefixObstacleHoldRows(W,pg,vg,j,H,T,M,g,dp)
L=partCertificateLeaves(W);hh=zeros(3,1);rr=hh;
for i=1:3
 S=L{i};a=T/M*max(-1,S.bmin(j)-dp)-g*S.n(3);p=S.n'*(pg-S.O.p);v=S.n'*vg;pt=p+v*H+.5*a*H^2;vt=v+a*H;
 if isfield(S,'nearPlaneOptions')
  V=S.nearPlaneOptions;an=T/M*max(-1,V.bmin(j)-dp)-g*V.n(3);pn=V.n'*(pg-V.O.p);vn=V.n'*vg;hh(i)=quadMin(pn,vn,an,H)-V.cap(i,j);lower=[pn+vn*H+.5*an*H^2;vn+an*H;pt;vt];
 else,hh(i)=quadMin(p,v,a,H)-S.cap(i,j);lower=[pt;vt];end
 rr(i)=prefixPartReserve(S,[],[],j+1,H,i,lower)/.1;
end
end

function r=terminalMomentumRadius(G)
r=G.smax;if isfield(G,'terminalNormLimit'),r=G.terminalNormLimit;end
end
function [sp,delta,axisUpper]=axiswiseAngularEnvelope(y,a,H,G,jmin)
% Let y=sqrt(J)*w. ||gyro(y)||<=terminalGyroNormConstant*||y||^2 via inertia variance.
% Component i of gyro is bounded by terminalGyroAxisConstants(i)*||y||^2.
% The norm chord from REV054 bounds the integral of ||y||^2.
[sp,delta,I]=normAngularEnvelope(y,a,H,G.terminalGyroNormConstant,jmin);
axisUpper=min(sp,abs(y+H*a)+G.terminalGyroAxisConstants*I);
end


function result=testExactRuntimeReuse(context,stateVector,referenceJet)
% Offline regression only: compare cached/uncached state packs, full/indexed
% schedule materialization and the two-output evaluator. Not a flight proof.
C=context.C;p=C.p;[x,~]=reconstructState(stateVector,p);rr=reshape(referenceJet,4,7);
U=[(p.m+p.ml)*p.g*[.95 1 1.05 1.1];.01 -.01 0 .02;0 .01 -.02 .01;0 0 .01 -.01];
for withObstacle=0:1
 Ct=C;
 if withObstacle
  O=ellipsoidObstacle([2;1;4],diag([.4,.8,.6]),'RUNTIME_REGRESSION');
  W=struct('O',O,'n',[-1;0;0],'ss',contactPlaneParameter(Ct,O,[-1;0;0]),'geo',context.geometry);
  V=W;V.n=[0;0;-1];V.ss=contactPlaneParameter(Ct,O,V.n);
  Wpair=W;Wpair.nearPlaneOptions=V;Wpair.ticks39=0;
  P=struct('T',Ct.certificateThrust,'N',0,'sep',{{joinPartCertificates({Wpair,V,W})}});
  Ct.angularCertificate.active=true;Ct.angularCertificate.hasPrefix=true;
  Ct.angularCertificate.obstacleCertificate=P;Ct.angularCertificate.prefixIndex=1;
 end
 E=struct('C',Ct,'x',x,'rr',rr,'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);
 [~,~,~,~,pack]=terminalEvalMember(x,Ct);
 fresh=terminalEvalPrepare(E,true);cached=terminalEvalPrepare(E,true,pack);
 assert(isequaln(fresh,cached),'CBFJointSD:PackRegression','Reused terminal pack differs from full preparation.');
 E.terminalContext=fresh;[g,h,~,schedule]=terminalEvalRows(E,U);
 E.terminalContext=cached;[g2,h2,~,indices]=terminalEvalRows(E,U,true);
 [g3,h3]=terminalEvalRows(E,U);
 assert(isequaln(g,g2)&&isequaln(h,h2),'CBFJointSD:RowRegression','Runtime reuse changed a safety row.');
 assertPackedTerminalParity(g,h,g3,h3);
 % Include interior, boundary and infeasible candidates; preserve full gate.
 Ureg=[U,[p.Tmin;p.tauMax],[p.Tmax;-p.tauMax],repmat([(p.m+p.ml)*p.g;zeros(3,1)],1,3)];
 E.disablePackedTerminalBatch=true;[gold,hold]=terminalEvalRows(E,Ureg);E.disablePackedTerminalBatch=false;
 [gnew,hnew]=terminalEvalRows(E,Ureg);assertPackedTerminalParity(gold,hold,gnew,hnew);
 % Full scalar schedule path is unchanged even when packed search is enabled.
 for candidateIndex=1:size(Ureg,2)
  E.disablePackedTerminalBatch=true;[gs,hs]=terminalEvalRows(E,Ureg(:,candidateIndex));
  E.disablePackedTerminalBatch=false;[gp,hp]=terminalEvalRows(E,Ureg(:,candidateIndex));
  assertPackedTerminalParity(gs,hs,gp,hp);
  assertPackedTerminalParity(gs,hs,gnew(:,candidateIndex),hnew(:,candidateIndex));
 end
 E.rankTerminalReserve=true;[gr,hr,~,~,score]=terminalEvalRows(E,U);
 assert(isequal(all(g>=0,1)&all(h>=0,1),all(gr>=0,1)&all(hr>=0,1)),'CBFJointSD:ReserveRegression','Terminal sensitivity preference changed hard-gate feasibility.');
 if withObstacle,assert(isequal(size(score),[3,size(U,2)]),'CBFJointSD:ReserveRegression','Unexpected sensitivity score dimensions.');end
 E=rmfield(E,'rankTerminalReserve');
 for i=1:size(schedule,1)
  for j=1:size(schedule,2)
   win=indices{i,1}(:,j);if any(win==0),assert(isempty(schedule{i,j}),'CBFJointSD:ScheduleRegression','Invalid schedule mismatch.');continue;end
   leaf=cell(1,3);for part=1:3,leaf{part}=cached.options{i}{win(part)}.W;end
   assert(isequaln(schedule{i,j},joinPartCertificates(leaf)),'CBFJointSD:ScheduleRegression','Indexed schedule differs from full schedule.');
  end
 end
end
result=true;
end


function assertPackedTerminalParity(gold,hold,gnew,hnew)
assert(isequal(size(gold),size(gnew))&&isequal(size(hold),size(hnew))&& ...
 all(abs(gold(:)-gnew(:))<=1e-10*(1+abs(gold(:))))&& ...
 all(abs(hold(:)-hnew(:))<=1e-10*(1+abs(hold(:))))&& ...
 isequal(all(gold>=0,1)&all(hold>=0,1),all(gnew>=0,1)&all(hnew>=0,1)), ...
 'CBFJointSD:PackedRowRegression','Packed terminal search rows disagree with the original gate.');
end


function report=auditCommittedTransition(stateVector,appliedInput,nextContext,nextStateVector)
% OFFLINE ONLY: compare the committed certificate against the original plant
% and the following estimator sample. Do not call from filterStep or commit.
% No reference reconstruction, new obstacle admission, optimization or files.
C=nextContext.C;p=C.p;geo=nextContext.geometry;
[x,~]=reconstructState(double(stateVector(:)),p);
[xObserved,~]=reconstructState(double(nextStateVector(:)),p);
u=double(appliedInput(:));
assert(numel(u)==4&&all(isfinite(u))&&all(physicalInputMargins(u,p)>=0), ...
 'CBFJointSD:AuditInput','The audited physical input must be inside its box.');
% Exact parameter order of the existing generated 24-state plant.
plantParameters=zeros(1,21);physical=nextContext.physicalParameters(:);
plantParameters([1 6 7 8 9 20 21])=physical(1:7);
assert(all(physical(8:9)==0),'CBFJointSD:AuditModel','Only the ideal fixed-parameter plant is supported.');
opt=odeset('RelTol',1e-11,'AbsTol',1e-13,'MaxStep',C.H/8);
[~,X]=ode45(@(~,z)with_load_model_euler_for_HL(z,u,plantParameters),[0,C.H],x,opt);
xIdeal=X(end,:).';
% Remove only integrator drift in redundant coordinates, exactly as in
% reconstructState. Preserve load position/velocity and reported residual.
q=xIdeal(19:21);w=xIdeal(22:24);
residual=[abs(norm(q)-1);abs(q'*w);norm(xIdeal(13:15)-xIdeal(1:3)-p.L*q); ...
 norm(xIdeal(16:18)-xIdeal(7:9)-p.L*cross(w,q))];
q=q/norm(q);w=w-q*(q'*w);xIdeal(19:21)=q;xIdeal(22:24)=w;
xIdeal(1:3)=xIdeal(13:15)-p.L*q;xIdeal(7:9)=xIdeal(16:18)-p.L*cross(w,q);
ideal=readCurrentMembership(C,xIdeal,geo);observed=readCurrentMembership(C,xObserved,geo);
report=struct('idealValid',ideal.valid,'observedValid',observed.valid, ...
 'idealMargins',ideal.margins,'observedMargins',observed.margins, ...
 'integrationResidual',residual,'idealState',xIdeal,'observedState',xObserved, ...
 'stateDifference',xObserved-xIdeal,'idealPlanes',zeros(0,10),'observedPlanes',zeros(0,10), ...
 'phase','TERMINAL');
if hasObstacleCertificate(C)&&C.angularCertificate.prefixIndex<=C.angularCertificate.obstacleCertificate.N
 report.phase='PREFIX';
elseif hasObstacleCertificate(C)
 report.idealPlanes=auditTerminalPlanes(ideal.terminalPack);
 report.observedPlanes=auditTerminalPlanes(observed.terminalPack);
end
end

function rows=auditTerminalPlanes(K)
% [membership row, object index, part index, h_tail, v_tail, a_tail,
%  h_near, v_near, a_near, B]. NaN near values mean one fixed plane.
rad=K.G.D*K.s;cone=rad+terminalEvalAngleE(terminalEvalEnergy(K,K.T)+rad/sqrt(2));
rows=zeros(3*numel(K.options),10);
for i=1:numel(K.options)
 for part=1:3
  S=K.options{i}{K.incumbent45{i}(part)};[B,A,h]=terminalEvalReserve(S,K,K.T,rad,cone);
  near=[NaN NaN NaN];
  if S.pair42
   hn=S.near.pos-terminalEvalCap(S.near,cone);
   near=[hn(part),S.near.v,terminalEvalAcc(S.near,K.T,K.M,rad)];
  end
  k=3*(i-1)+part;
  rows(k,:)=[5+k,i,part,h(part),S.tail.v,A,near,B(part)];
 end
end
end

function result=testPairedPlaneBatch()
% Offline scalar-to-batch regression; no runtime diagnostics or random work.
oldRng=rng;cleanup=onCleanup(@()rng(oldRng));rng(641,'twister'); %#ok<NASGU>
N=12000;X=randn(6,N);X(3,1:100)=0;X(6,101:200)=0;
X(4:6,201:300)=X(1:3,201:300);X(6,301:400)=X(3,301:400);
X(:,401:406)=[0 0 0 -1 1 -1;0 1 -1 1 -1 1;0 0 0 1 1 -1;0 -1 0 -1 1 0;0 1 -1 0 -1 1;0 0 0 1 1 -1];
X(1,407)=NaN;X(5,408)=Inf;X(6,409)=-Inf;
args=num2cell(X,2);[r,t]=pairedPlaneReserve(args{:});[r0,t0]=pairedPlaneReserveScalar(args{:});
h=pairedPlaneHoldBound(args{:},.025);h0=pairedPlaneHoldBoundScalar(args{:},.025);
assert(isequal(isfinite(t),isfinite(t0))&&isequal(r>=0,r0>=0)&&isequal(h>=0,h0>=0),'CBFJointSD:PairRegression','Vectorized proof sign or entry-time validity changed.');
finite=isfinite(t0);assert(all(abs(t(finite)-t0(finite))<=1e-12*(1+abs(t0(finite)))),'CBFJointSD:PairRegression','Entry times differ.');
assert(all(abs(r-r0)<=1e-12*(1+abs(r0)))&&all(abs(h-h0)<=1e-12*(1+abs(h0))),'CBFJointSD:PairRegression','Scalar and batch bounds differ.');
% Verify single-column behavior used by membership and prefix admission.
for i=1:409
 a=num2cell(X(:,i),2);[ri,ti]=pairedPlaneReserve(a{:});hi=pairedPlaneHoldBound(a{:},.025);
 assert((ri>=0)==(r(i)>=0)&&(hi>=0)==(h(i)>=0)&&abs(ri-r(i))<=1e-12*(1+abs(ri))&&abs(hi-h(i))<=1e-12*(1+abs(hi))&&((isinf(ti)&&isinf(t(i)))||(isfinite(ti)&&isfinite(t(i))&&abs(ti-t(i))<=1e-12*(1+abs(ti)))),'CBFJointSD:PairRegression','Single/batch mismatch.');
end
result=struct('cases',N,'maxHoldDifference',max(abs(h-h0)),'maxReserveDifference',max(abs(r-r0)),'signMismatch',0);
end

function [B,t]=pairedPlaneReserveScalar(hn,vn,an,hf,vf,af)
% hf,hn include the maximum support of ALL three physical parts. Future
% acceleration lower bounds are constant only for the existence witness.
% Earliest entry into the invariant far half-space, not a control schedule.
N=numel(af);hn=asRow(hn,N);vn=asRow(vn,N);an=asRow(an,N);hf=asRow(hf,N);vf=asRow(vf,N);af=asRow(af,N);
B=terminalEvalBrake(hf,vf,af);t=inf(1,N);
for k=1:N
 h=hf(k);v=vf(k);a=af(k);if ~all(isfinite([h,v,a,hn(k),vn(k),an(k)])),B(k)=-1e6;continue;end
 if B(k)>=0,t(k)=0;continue;end
 if a>0
  disc=v*v-2*a*h;if disc<0,continue;end;r=sqrt(max(0,disc));
  if h<0&&v>=0,tk=-2*h/(v+r);else,tk=(r-v)/a;end
 elseif a==0&&v>0,tk=max(0,-h/v);else,continue;end
 if ~isfinite(tk)||tk<0,continue;end;t(k)=tk;
 b=terminalEvalQmin(hn(k),vn(k),an(k),tk);
 if isfinite(b),B(k)=max(B(k),b);end
end
end

function b=pairedPlaneHoldBoundScalar(hn,vn,an,hf,vf,af,H)
% min over [0,H] of max of two scalar lower-bound parabolas. All minima
% lie at an endpoint, stationary point, or intersection of the parabolas.
% No time grid, plant rollout or optimization. Different planes may certify
% different instants; each plane separately covers the entire rigid shape set.
N=numel(af);hn=asRow(hn,N);vn=asRow(vn,N);an=asRow(an,N);hf=asRow(hf,N);vf=asRow(vf,N);af=asRow(af,N);b=-1e6*ones(1,N);
for k=1:N
 h=[hn(k),hf(k)];v=[vn(k),vf(k)];a=[an(k),af(k)];if ~all(isfinite([h,v,a])),continue;end
 ts=[0,H];for i=1:2,if a(i)~=0,w=-v(i)/a(i);if w>0&&w<H,ts(end+1)=w;end;end;end
 % Normalize t by H for root conditioning, then use cancellation-safe roots.
 A=.5*(a(1)-a(2))*H^2;B=(v(1)-v(2))*H;C=h(1)-h(2);
 sc=max(abs([A B C]));if sc>0
  A=A/sc;B=B/sc;C=C/sc;
  if A==0
   if B~=0,w=-C/B;if w>0&&w<1,ts(end+1)=H*w;end;end
  else
   disc=B*B-4*A*C;
   if disc>=0
    sg=1;if B<0,sg=-1;end;q=-.5*(B+sg*sqrt(disc));
    if q==0,ws=-B/(2*A);else,ws=[q/A,C/q];end
    for w=ws,if w>0&&w<1,ts(end+1)=H*w;end;end
   end
  end
 end
 z1=h(1)+v(1)*ts+.5*a(1)*ts.^2;z2=h(2)+v(2)*ts+.5*a(2)*ts.^2;b(k)=min(max(z1,z2));
end
end


function result=testSparseResidualBasis(context,stateVector,referenceJet)
% Offline regression against direct HLC DAG and the original 40-node basis.
% The 25-term basis is algebraically exact for this particular emitted DAG.
C=context.C;p=C.p;[x,~]=reconstructState(stateVector,p);rr=reshape(referenceJet,4,7);
oldRng=rng;cleanup=onCleanup(@()rng(oldRng));rng(2540,'twister'); %#ok<NASGU>
D=C.residualInterpolation;A=[zeros(3,1),eye(3),-eye(3),[1;1;0],[1;0;1],[0;1;1]];
z40=[repelem([-1,-.5,.5,1],10);repmat(A,1,4)];V40=fullResidualBasisReference(z40);U40=D.center+D.scale.*z40;
maxRelativeValueError=0;maxRelativeJacobianError=0;maxRelativeCoefficientError=0;directSeconds=0;interpolationSeconds=0;maxScaleError=0;maxObjectiveError=0;singleDagSeconds=0;oldDagSeconds=0;
for j=1:80
 xt=x;xt(4:6)=.5*randn(3,1);xt(10:12)=2*randn(3,1);q=[.3*randn(2,1);-1];q=q/norm(q);w=randn(3,1);xt(19:21)=q;xt(22:24)=w-q*(q'*w);xt(13:18)=randn(6,1);rt=rr+randn(4,7);
 E=struct('C',C,'x',xt,'rr',rt,'center',D.center,'scale',D.scale);
 clock=tic;E.residualPolynomial=constructResidualPolynomial(E);directSeconds=directSeconds+toc(clock);
 clock=tic;P25=CBF_REAL_JOINT_SD_HLC_RESIDUAL(xt,D.physicalNodes,p,C.H,rt,C.gain{:})*D.invV;interpolationSeconds=interpolationSeconds+toc(clock);
 coefficientError=max(abs(E.residualPolynomial-P25)./max(1,max(abs(P25),[],2)),[],'all');maxRelativeCoefficientError=max(maxRelativeCoefficientError,coefficientError);
 P40=CBF_REAL_JOINT_SD_HLC_RESIDUAL(xt,U40,p,C.H,rt,C.gain{:})/V40;
 Z=3*rand(4,12)-1.5;U=D.center+D.scale.*Z;
 direct=CBF_REAL_JOINT_SD_HLC_RESIDUAL(xt,U,p,C.H,rt,C.gain{:});r=evaluateResidualPolynomial(E,U);r40=P40*fullResidualBasisReference(Z);
 denom=max(1,max(abs(direct),[],2));err=max([abs(r-direct)./denom,abs(r-r40)./denom],[],'all');maxRelativeValueError=max(maxRelativeValueError,err);
 [~,J]=evaluateResidualPolynomial(E,U(:,1));[~,dV40]=fullResidualBasisReference(Z(:,1));J40=P40*dV40;
 eJ=max(abs(J-J40)./max(1,max(abs(J40),[],2)),[],'all');maxRelativeJacobianError=max(maxRelativeJacobianError,eJ);
 % Same current state, nominal (including out-of-box cases), seed and
 % candidate coordinates. Only residual scaling uses the direct DAG in old code.
 E.raw=U(:,1);E.up=D.center;E.rawOK=true;E.setupError='';
 clock=tic;Fnew=prepareVirtualObjective(E);singleDagSeconds=singleDagSeconds+toc(clock);assert(Fnew.DOK);
 clock=tic;Fold=E;Fold.residualPolynomial=constructResidualPolynomial(E);
 Fold.rt=CBF_REAL_JOINT_SD_HLC_RESIDUAL(xt,E.raw,p,C.H,rt,C.gain{:});
 [~,Jold]=evaluateInputResidual(Fold,Fnew.seed);Fold.rs=max([sqrt(sum(Jold.^2,2)),abs(Fold.rt),1e-8*ones(4,1)],[],2);oldDagSeconds=oldDagSeconds+toc(clock);
 maxScaleError=max(maxScaleError,max(abs(Fnew.rs-Fold.rs)./max(1e-8,Fold.rs)));
 W=generatedResidualBasis(Z)-generatedResidualBasis(Z(:,1));
 aa=sum(((Fnew.residualPolynomial*W)./Fnew.rs).^2,1);bb=sum(((Fold.residualPolynomial*W)./Fold.rs).^2,1);
 maxObjectiveError=max(maxObjectiveError,max(abs(aa-bb)./max(1,abs(bb))));

end
assert(maxRelativeValueError<1e-9&&maxRelativeJacobianError<1e-9&&maxRelativeCoefficientError<1e-9,'CBFJointSD:SparseResidualRegression','Direct coefficients disagree with the direct residual, 25-node coefficients or 40-node Jacobian.');
assert(maxScaleError<1e-8&&maxObjectiveError<1e-8,'CBFJointSD:SingleDagParity','D1 residual scale or objective changed beyond roundoff tolerance.');
result=struct('states',80,'inputEvaluations',960,'onlineInterpolationNodes',0,'referenceInterpolationNodes',size(D.z,2),'conditionNumber',D.cond,'maxRelativeValueError',maxRelativeValueError,'maxRelativeJacobianError',maxRelativeJacobianError,'maxRelativeCoefficientError',maxRelativeCoefficientError,'directMeanMs',1000*directSeconds/80,'interpolationMeanMs',1000*interpolationSeconds/80,'singleDagMeanMs',1000*singleDagSeconds/80,'oldTwoDagMeanMs',1000*oldDagSeconds/80,'maxRelativeScaleError',maxScaleError,'maxRelativeObjectiveError',maxObjectiveError);
end

function [V,dV]=fullResidualBasisReference(z)
t=z(1,:);a=z(2,:);b=z(3,:);c=z(4,:);o=ones(size(t));n=zeros(size(t));
L=[o;t;t.^2;t.^3];Q=[o;a;b;c;a.^2;b.^2;c.^2;a.*b;a.*c;b.*c];
N=size(z,2);V=reshape(reshape(Q,10,1,N).*reshape(L,1,4,N),40,N);
if nargout>1
 assert(N==1,'D polynomial Jacobian expects one point');dV=zeros(40,4);
 dV(:,1)=reshape(Q*[0,1,2*t,3*t^2],40,1);
 dQ=[n,n,n;o,n,n;n,o,n;n,n,o;2*a,n,n;n,2*b,n;n,n,2*c;b,a,n;c,n,a;n,c,b];
 for k=1:3,dV(:,k+1)=reshape(dQ(:,k)*L.',40,1);end
end
end

function result=testAdmissionTailReuse(context,stateVector)
% Offline: compare batch ranking quantities with original scalar schedules.
% Uses synthetic geometry only, never during flight or for a safety claim.
C=context.C;p=C.p;H=C.H;[x,~]=reconstructState(stateVector,p);
[~,~,R,~,pg,vg]=centerOfMassState(x,C);vg=vg+[.2;-.3;.1];
O=ellipsoidObstacle([2;1;4],[.7 .15 0;.15 .5 .1;0 .1 .9],'ADMISSION_BATCH_REGRESSION');
ns=[0 .1 -.1 .15 -.15 .05 -.05 1 -1 0;0 -.1 .1 .08 -.08 .15 -.15 0 0 0;1 1 1 1 1 1 1 0 0 -1];ns=ns./vecnorm(ns,2,1);
count=0;maxError=0;
for dwell=[0 4]
 for tilt=[0 .12]
  bf=[sin(tilt);0;cos(tilt)];D=measuredRateAttitudePrefix(R,x(10:12),bf,p,H,dwell,1);
  Q=struct('N',D.N,'T',min(p.Tmax,.8*p.Tmax),'R',D.Rall,'d',linspace(.0001,.0002,D.N+1),'dEnd',.0002,'eEnd',.0001,'coneAxis',-D.ba,'coneRadius',.05*ones(1,D.N+1));
  Q.dEnd=Q.d(end);
  for j0=unique([1,max(1,ceil(D.N/2)),D.N+1])
   [~,~,tail]=batchPlaneReserve(C,Q,O,R,D.axis,D.l,D.r,pg,vg,context.geometry,ns,j0);
   for j=1:size(ns,2)
    W=constructPlaneDirection(C,Q,O,R,D.axis,D.l,D.r,context.geometry,ns(:,j));
    if W.Aend<=1e-9,continue;end
    [~,pe,ve]=prefixReserveFinitePrefix(W.n'*(pg-O.p),W.n'*vg,W,j0,H);
    actual=[pe;ve;W.Aend;W.capEnd(:)];batched=[tail.position(j);tail.velocity(j);tail.acceleration(j);tail.cap(j,:).'];
    e=max(abs(actual-batched));assert(all(isfinite(batched))&&e<1e-9*max(1,max(abs(actual))),'CBFJointSD:AdmissionBatchRegression','Batch tail quantities differ from scalar prefix schedule.');
    count=count+1;maxError=max(maxError,e);
   end
  end
 end
end
assert(count>0,'CBFJointSD:AdmissionBatchRegression','No admissible tail directions tested.');
result=struct('geometry',context.geometry,'tailComparisons',count,'maxAbsoluteError',maxError);
end


function out=auditRobustTerminalMembership(stateVector,context,errorBounds)
% Offline sufficient membership of an entire error set in the existing
% terminal certificate, not a robust hold or recursive-feasibility theorem.
% Bounds: ||delta pG|| [m], ||delta vG|| [m/s], angle(b,bhat) [rad],
% angle(q,qhat) [rad], ||delta qdot|| [1/s], ||delta sqrt(J)*omega||.
% All refer to the same physical parameters, static obstacles and proof T.
validateattributes(errorBounds,{'numeric'},{'real','finite','nonnegative','vector','numel',6});
e=double(errorBounds(:));C=context.C;[x,~]=reconstructState(stateVector(:),C.p);
assert(~hasObstacleCertificate(C)||C.angularCertificate.prefixIndex>C.angularCertificate.obstacleCertificate.N, ...
 'CBFJointSD:RobustTerminalOnly','The robust membership test does not cover an attitude prefix.');
[B0,ok0,~,~,K]=terminalEvalMember(x,C);T=K.T;p=K.p;G=K.G;
% Bound cable energy by angle addition and the triangle inequality on qdot.
s=K.s+e(6);d=G.D*s;beta=min(pi,K.beta+e(3));
qdot=sqrt(max(0,K.qd2))+e(5);dotUpper=robustCableDotUpper(K,e);
r=sqrt(max(0,1+dotUpper+p.m*p.L*qdot^2/(2*T)))+d/sqrt(2);
cone=min(pi,e(3)+d+terminalEvalAngleE(r));rad=min(pi,e(3)+d);
B=[deg2rad(p.bodyDeg)-beta-d;deg2rad(p.cableDeg)-beta-d-terminalEvalAngleE(r)];
[h,v,a]=planeLower(K.ground);B=[B;terminalEvalBrake(h,v,a)];
for i=1:numel(K.options)
 bi=zeros(3,1);inc=K.incumbent45{i};
 for j=unique(inc(:).')
  S=K.options{i}{j};[h,v,a]=planeLower(S.tail);
  if S.pair42
   [hn,vn,an]=planeLower(S.near);
   bb=reshape(pairedPlaneReserveScalar(hn(:).',repmat(vn,1,3),repmat(an,1,3),h(:).',repmat(v,1,3),repmat(a,1,3)),3,1);
  else,bb=terminalEvalBrake(h,v,a);end
  ix=inc==j;bi(ix)=bb(ix);
 end
 B=[B;bi]; %#ok<AGROW>
end
rateOK=s<=G.smax;
if isfield(G,'terminalNormLimit'),rateOK=s<=G.terminalNormLimit&&all(abs(K.y)+e(6)<=G.terminalAxisLimits);end
valid=T>0&&T>=p.Tmin&&T<=p.Tmax&&rateOK&&r<=sqrt(2)&&all(isfinite(B))&&all(B>=0);
out=struct('nominalRows',B0,'nominalValid',ok0,'lowerRows',B,'robustMembershipSufficient',valid, ...
 'errorBounds',e,'energyUpper',r,'momentumUpper',s,'rateOK',rateOK,'proofThrust',T, ...
 'robustHoldCertified',false,'robustRecursiveFeasibilityCertified',false);
 function [h,v,a]=planeLower(P)
  h=P.pos-e(1)-terminalEvalCap(P,cone);v=P.v-e(2);a=terminalEvalAcc(P,T,K.M,rad);
 end
end

function out=fixedInputRegression(stateVector,previousContext,referenceJet,nominalInput,previousInput,U,T)
% OFFLINE only. Identical recorded current state, old certificate, current
% reference and input/proof-thrust candidates; no SQP, timers or admission.
% A fixed candidate comparison is NOT a closed-loop replay or a WCET test.
C=previousContext.C;[x,~]=reconstructState(stateVector(:),C.p);geo=previousContext.geometry;
O=[];if hasObstacleCertificate(C),O=C.angularCertificate.obstacleCertificate.O;end
m=readCurrentMembership(C,x,geo);rr=reshape(referenceJet,4,7);
external=struct('u',nominalInput(:),'ok',true,'err','');
E=prepareCurrentInputProblem(C,x,previousInput(:),rr,O,'FIXED_INPUT_REPLAY',0,'OFFLINE',previousContext.mode,32,geo,external,m);
S=struct('idx',1:(5+3*numel(O)),'geo',geo);
if ~isempty(T),E.nextCertificateThrust=T;end
clock=tic;[g,h]=evaluateSafetyRows(E,S,32,U,4);batchMs=1000*toc(clock);
scalarG=zeros(size(g));scalarH=zeros(size(h));clock=tic;
for k=1:size(U,2)
 Ec=E;if ~isempty(T),Ec.nextCertificateThrust=T(min(k,numel(T)));end
 [scalarG(:,k),scalarH(:,k)]=evaluateSafetyRows(Ec,S,32,U(:,k),4);
end
scalarMs=1000*toc(clock);
out=struct('membership',m.margins,'membershipValid',m.valid,'g',g,'h',h,'scalarG',scalarG,'scalarH',scalarH, ...
 'feasible',all(isfinite(g),1)&all(isfinite(h),1)&all(g>=0,1)&all(h>=0,1), ...
 'scalarFeasible',all(isfinite(scalarG),1)&all(isfinite(scalarH),1)&all(scalarG>=0,1)&all(scalarH>=0,1), ...
 'batchMs',batchMs,'scalarMs',scalarMs);
end


function v=robustCableDotUpper(K,e)
z=max(-1,min(1,K.q'*K.b));
if e(3)+e(4)==0,v=z;else,v=cos(max(0,acos(z)-min(pi,e(3)+e(4))));end
end

function out=auditRobustTerminalHold(stateVector,appliedInput,chosenContext,errorBounds)
% Offline common-input sufficient test for all initial states in the error
% set. chosenContext contains the SELECTED terminal planes and proof thrust,
% not an estimate of a future state. No future measured state is used.
% No uncertain plant model, prefix, unseen-obstacle or delay theorem here.
validateattributes(errorBounds,{'numeric'},{'real','finite','nonnegative','vector','numel',6});
e=double(errorBounds(:));C=chosenContext.C;p=C.p;G=C.angularCertificate;H=C.H;
assert(~hasObstacleCertificate(C)||G.prefixIndex>G.obstacleCertificate.N,'CBFJointSD:RobustTerminalOnly','Chosen certificate must be terminal.');
U=double(appliedInput(:));assert(numel(U)==4&&all(isfinite(U))&&all(physicalInputMargins(U,p)>=0),'CBFJointSD:RobustInput','Actual input must satisfy its box.');
[x,~]=reconstructState(stateVector(:),p);K=terminalEvalPrepare(struct('C',C,'x',x),false);T=K.T;
assert(T>0&&T>=p.Tmin&&T<=p.Tmax,'CBFJointSD:RobustProofThrust','Proof thrust is invalid.');
% ydot=a+g(y), y'*g(y)=0. For every initial y in the ball,
% ||y(t)|| <= s+t*||a||. Integral of its square bounds gyro drift.
s=K.s+e(6);a=U(2:4)./sqrt(p.J);ur=norm(a);I=H*(s*s+s*ur*H+(ur*H)^2/3);
c=(max(p.J)-min(p.J))/(2*sqrt(prod(p.J)));ci=reshape(abs(p.J([2 3 1])-p.J([3 1 2])),3,1)/(2*sqrt(prod(p.J)));
sp=min(s+H*ur,norm(K.y+H*a)+e(6)+c*I);
ax=min(sp,abs(K.y+H*a)+e(6)+ci*I);
delta=(s*H+.5*ur*H^2)/sqrt(min(p.J));
qdot=sqrt(max(0,K.qd2))+e(5);r0=sqrt(max(0,1+robustCableDotUpper(K,e)+p.m*p.L*qdot^2/(2*T)));
% Same energy comparison as the nominal theorem, now with upper bounds.
en=successorCableEnergy(r0,delta,H,U(1),T,p);et=en+G.D*sp/sqrt(2);
beta=min(pi,K.beta+e(3));bt=beta+delta+G.D*sp;
radH=min(pi,e(3)+delta);radT=min(pi,e(3)+delta+G.D*sp);
coneH=min(pi,radH+terminalEvalAngleE(en));coneT=min(pi,radT+terminalEvalAngleE(et));
hold=[deg2rad(p.bodyDeg)-beta-delta;deg2rad(p.cableDeg)-beta-delta-terminalEvalAngleE(en)];
succ=[deg2rad(p.bodyDeg)-bt;deg2rad(p.cableDeg)-bt-terminalEvalAngleE(et)];
[hh,rr]=onePlane(K.ground);hold=[hold;hh];succ=[succ;rr];
for i=1:numel(K.options)
 inc=K.incumbent45{i};hi=zeros(3,1);ri=hi;
 for j=unique(inc(:).')
  S=K.options{i}{j};[hh,rr,h0,h1,v0,v1,ah,at]=onePlane(S.tail);
  if S.pair42
   [~,~,n0,n1,nv0,nv1,an,ant]=onePlane(S.near);
   rep=@(z)repmat(z,1,3);
   hh=reshape(pairedPlaneHoldBoundScalar(n0(:).',rep(nv0),rep(an),h0(:).',rep(v0),rep(ah),H),3,1);
   rr=reshape(pairedPlaneReserveScalar(n1(:).',rep(nv1),rep(ant),h1(:).',rep(v1),rep(at)),3,1);
  end
  ix=inc==j;hi(ix)=hh(ix);ri(ix)=rr(ix);
 end
 hold=[hold;hi];succ=[succ;ri]; %#ok<AGROW>
end
rateOK=sp<=G.smax;if isfield(G,'terminalNormLimit'),rateOK=sp<=G.terminalNormLimit&&all(ax<=G.terminalAxisLimits);end
valid=rateOK&&et<=sqrt(2)&&all(isfinite([hold;succ]))&&all(hold>=0)&&all(succ>=0);
out=struct('holdRows',hold,'successorMembershipRows',succ,'commonInputSufficient',valid, ...
 'momentumUpper',sp,'momentumAxisUpper',ax,'energyUpper',et,'rateOK',rateOK,'errorBounds',e, ...
 'robustRecursiveFeasibilityCertified',false);
 function [hh,rr,h0,h1,v0,v1,ah,at]=onePlane(P)
  pos=P.pos-e(1);v0=P.v-e(2);
  ah=terminalEvalAcc(P,U(1),K.M,radH);at=terminalEvalAcc(P,T,K.M,radT);
  capH=terminalEvalCap(P,coneH);capT=terminalEvalCap(P,coneT);
  h0=pos-capH;h1=pos+v0*H+.5*ah*H^2-capT;v1=v0+ah*H;
  hh=terminalEvalQmin(pos,v0,ah,H)-capH;rr=terminalEvalBrake(h1,v1,at);
 end
end

function out=auditUnknownMassTerminal(stateVector,U,context,massInterval,e)
% Offline common-input sufficient test for the continuum of positive,
% constant payload masses. e is the existing 6-vector of state radii,
% with COM position/velocity expressed using the NOMINAL mass coordinate.
% Known mQ,J,L,g, actual ZOH input, taut cable, no unmodelled disturbance.
% No mass samples or true mass are used. Not a prefix, sensor or estimator
% recursive-feasibility theorem. Exact arithmetic proof; no interval rounding.
if nargin<5,e=zeros(6,1);end
validateattributes(massInterval,{'numeric'},{'vector','numel',2,'positive','real','finite'});
massInterval=double(massInterval(:));assert(massInterval(1)<=massInterval(2));
validateattributes(e,{'numeric'},{'vector','numel',6,'nonnegative','real','finite'});e=double(e(:));
C=context.C;p=C.p;G=C.angularCertificate;H=C.H;
assert(~hasObstacleCertificate(C)||G.prefixIndex>G.obstacleCertificate.N,'CBFJointSD:MassTerminalOnly','Attitude prefix is not covered.');
validateattributes(U,{'numeric'},{'vector','numel',4,'real','finite'});U=double(U(:));
assert(all(physicalInputMargins(U,p)>=0),'CBFJointSD:MassInput','Input box violated.');
[x,~]=reconstructState(stateVector(:),p);K=terminalEvalPrepare(struct('C',C,'x',x),false);T=K.T;
assert(T>0&&T>=p.Tmin&&T<=p.Tmax,'CBFJointSD:MassProofThrust','Invalid proof thrust.');
% q dynamics, rotational dynamics, angular witness and cable energy have
% no mL dependence in the actual model. Only COM and shape offsets change.
M=p.m+massInterval.';k=p.m*p.L./M;k0=p.m*p.L/K.M;dk=k0-k;
q=K.q;qd=cross(x(22:24),q);qerr=2*sin(min(pi,e(4))/2);
s=K.s+e(6);a=U(2:4)./sqrt(p.J);ur=norm(a);beta=min(pi,K.beta+e(3));
d0=G.D*s;r0=sqrt(max(0,1+robustCableDotUpper(K,e)+p.m*p.L*(sqrt(max(0,K.qd2))+e(5))^2/(2*T)));
rm=r0+d0/sqrt(2);radM=min(pi,e(3)+d0);coneM=min(pi,radM+terminalEvalAngleE(rm));
% At zero state uncertainty retain the original tight angular/Taylor and
% cable envelope (rather than introducing the older conservative audit).
R=[];
if all(e==0)
 [sp,delta,ax]=axiswiseAngularEnvelope(K.y,a,H,G,min(p.J));
 en=successorCableEnergy(r0,delta,H,U(1),T,p);
 [en,coneH]=holdCableEnvelope(K,U(1),T,delta,en);
 et=en+G.D*sp/sqrt(2);R=holdRotationEnvelope(K,U);
 betaH=K.beta+delta;bt=min(betaH+G.D*sp,acos(endpointDirectionProjection(K.ground,R))+G.D*sp);
 cableHold=K.beta+coneH;
else
 I=H*(s*s+s*ur*H+(ur*H)^2/3);
 sp=min(s+H*ur,norm(K.y+H*a)+e(6)+G.terminalGyroNormConstant*I);
 ax=min(sp,abs(K.y+H*a)+e(6)+G.terminalGyroAxisConstants*I);
 delta=(s*H+.5*ur*H^2)/sqrt(min(p.J));
 en=successorCableEnergy(r0,delta,H,U(1),T,p);et=en+G.D*sp/sqrt(2);
 betaH=beta+delta;bt=betaH+G.D*sp;coneH=min(pi,e(3)+delta+terminalEvalAngleE(en));
 cableHold=betaH+terminalEvalAngleE(en);
end
radH=min(pi,e(3)+delta);radT=min(pi,e(3)+delta+G.D*sp);coneT=min(pi,radT+terminalEvalAngleE(et));
member=[deg2rad(p.bodyDeg)-beta-d0;deg2rad(p.cableDeg)-beta-d0-terminalEvalAngleE(rm)];
hold=[deg2rad(p.bodyDeg)-betaH;deg2rad(p.cableDeg)-cableHold];
succ=[deg2rad(p.bodyDeg)-bt;deg2rad(p.cableDeg)-bt-terminalEvalAngleE(et)];
[mm,hh,ss]=oneSchedule(struct('tail',K.ground,'near',K.ground,'pair42',false));
member=[member;mm];hold=[hold;hh];succ=[succ;ss];
for i=1:numel(K.options)
 inc=K.incumbent45{i};mi=zeros(3,1);hi=mi;si=mi;
 for j=unique(inc(:).')
  [mm,hh,ss]=oneSchedule(K.options{i}{j});ix=inc==j;mi(ix)=mm(ix);hi(ix)=hh(ix);si(ix)=ss(ix);
 end
 member=[member;mi];hold=[hold;hi];succ=[succ;si]; %#ok<AGROW>
end
rateM=s<=G.terminalNormLimit&&all(abs(K.y)+e(6)<=G.terminalAxisLimits);
rateS=sp<=G.terminalNormLimit&&all(ax<=G.terminalAxisLimits);
memberOK=rateM&&rm<=sqrt(2)&&all(isfinite(member))&&all(member>=0);
holdOK=rateS&&et<=sqrt(2)&&all(isfinite([hold;succ]))&&all(hold>=0)&&all(succ>=0);
% Exact-state witness is mass-independent; only claim membership in the
% mathematical intersection. Model-wise successor membership does NOT
% imply closure of this intersection under every possible true flow.
witness=[T;-p.J.*x(10:12)/H];
out=struct('massInterval',massInterval,'nominalMass',p.ml,'stateErrorBounds',e, ...
 'membershipRows',member,'holdRows',hold,'successorRows',succ,'membershipSufficient',memberOK, ...
 'commonInputSufficient',holdOK,'commonWitness',witness,'exactStateIntersectionMember',memberOK&&all(e==0), ...
 'conditionalConstantMassOnly',true,'roundoffCertified',false,'robustForwardInvarianceCertified',false, ...
 'robustRecursiveFeasibilityCertified',false);
 function [mm,hh,ss]=oneSchedule(S)
  F=plane(S.tail);
  if S.pair42
   N=plane(S.near);rep=@(z)repmat(z,1,3);
   % The union of two planes is not concave in mass. Use simultaneous
   % lower coefficients, not a check at the two endpoint masses alone.
   mm=reshape(pairedPlaneReserveScalar(min(N.hm,[],2).',rep(min(N.v)),rep(min(N.am)),min(F.hm,[],2).',rep(min(F.v)),rep(min(F.am))),3,1);
   hh=inf(3,1);
   % All four endpoint combinations lower-bound max(near,far) at each t.
   for ni=1:2,for fi=1:2
    hh=min(hh,reshape(pairedPlaneHoldBoundScalar(N.h0(:,ni).',rep(N.v(ni)),rep(N.ah(ni)),F.h0(:,fi).',rep(F.v(fi)),rep(F.ah(fi)),H),3,1));
   end,end
   ss=reshape(pairedPlaneReserveScalar(min(N.h1,[],2).',rep(min(N.v1)),rep(min(N.at)),min(F.h1,[],2).',rep(min(F.v1)),rep(min(F.at))),3,1);
   % Original terminal hold gate also requires nonnegative far acceleration.
   if min(F.at)<0,ss=min(ss,-ones(3,1));end
  else
   mm=min(terminalEvalBrake(F.hm,F.v,F.am),[],2);
   hh=zeros(3,1);for part=1:3,hh(part)=min(terminalEvalQmin(F.h0(part,:),F.v,F.ah,H));end
   ss=min(terminalEvalBrake(F.h1,F.v1,F.at),[],2);if min(F.at)<0,ss=min(ss,-ones(3,1));end
  end
 end
 function F=plane(P)
  F=struct('hm',zeros(3,2),'h0',zeros(3,2),'h1',zeros(3,2),'v',zeros(1,2),'v1',zeros(1,2), ...
   'am',zeros(1,2),'ah',zeros(1,2),'at',zeros(1,2));
  for j=1:2
   Q=P;Q.s=P.s+dk(j); % g.s-k, since dk=k0-k
   pos=P.pos+dk(j)*(P.n'*q)-e(1)-abs(dk(j))*qerr;
   v=P.v+dk(j)*(P.n'*qd)-e(2)-abs(dk(j))*e(5);
   F.v(j)=v;F.am(j)=terminalEvalAcc(P,T,M(j),radM);
   if isempty(R)
    ah=terminalEvalAcc(P,U(1),M(j),radH);at=terminalEvalAcc(P,T,M(j),radT);
   else
    Km=K;Km.M=M(j);[ah,at]=directionalAccelerationBounds(P,Km,U(1),T,delta,sp,R);
   end
   F.ah(j)=ah;F.at(j)=at;
   F.hm(:,j)=pos-terminalEvalCap(Q,coneM);F.h0(:,j)=pos-terminalEvalCap(Q,coneH);
   F.h1(:,j)=pos+v*H+.5*ah*H^2-terminalEvalCap(Q,coneT);F.v1(j)=v+ah*H;
  end
 end
end

function out=commonMassTranslationInformation(stateVector,U,context,massInterval,e,proofT,prior)
% Offline only. Translation can be uncertain; angular/cable state is exact.
% e=[] means no new position/velocity measurement; a valid prior is required.
% A nonempty e contains independently valid six radii, last four exactly zero.
% Prior must be the committed output from the actual applied previous input.
% Same fixed terminal planes, mass interval, parameters and proof T throughout.
if nargin<7,prior=[];end
if nargin<6,proofT=[];end
out=commonMassTerminal(stateVector,U,context,massInterval,e,proofT,prior);
end

function out=commonMassTerminal(stateVector,U,context,massInterval,e,proofT,prior)
% Common invariant TERMINAL family in a fixed, mass-independent reference
% coordinate z=pL-k0*q, with k0 fixed for the certificate. Unlike the
% model-wise audit, the same state set is used after every possible flow.
% Exact-state, unknown constant mass, taut ideal model, fixed Tstar and
% fixed admitted static geometry. See THEORY_COMMON_MASS_TERMINAL.md.
% Nonzero e checks one-step containment only, NOT output-feedback closure.
% No call to this action on the production path; no unchecked input use.
infoMode=nargin>=7;useMeasurement=nargin>=5&&~isempty(e);
if nargin<5||isempty(e),e=zeros(6,1);end
C=context.C;p=C.p;G=C.angularCertificate;H=C.H;
assert(~hasObstacleCertificate(C)||G.prefixIndex>G.obstacleCertificate.N,'CBFJointSD:MassCommonTerminalOnly','Prefix not covered.');
validateattributes(massInterval,{'numeric'},{'vector','numel',2,'positive','real','finite'});m=double(massInterval(:).');assert(m(1)<=m(2));
validateattributes(e,{'numeric'},{'vector','numel',6,'nonnegative','real','finite'});e=double(e(:));
validateattributes(U,{'numeric'},{'vector','numel',4,'finite','real'});U=double(U(:));
assert(all(physicalInputMargins(U,p)>=0),'CBFJointSD:MassCommonInput','Input box violated.');
[x,~]=reconstructState(stateVector(:),p);K=terminalEvalPrepare(struct('C',C,'x',x),false);
T=K.T;if nargin>=6&&~isempty(proofT),T=double(proofT);end
validateattributes(T,{'numeric'},{'scalar','positive','real','finite','>=',p.Tmin,'<=',p.Tmax});
eta=1./(p.m+m);k0=p.m*p.L/K.M;dk=p.m*p.L*eta-k0;mu=p.m*p.L;
if infoMode
 % No approximation of EKF angular error by exact state. This restricted
 % information family assumes exact angular/cable measurement explicitly.
 assert(all(e(3:6)==0)&&all(terminalJumpBounds(C)==0),'CBFJointSD:TranslationInformationScope','Requires exact angular/cable state and zero endpoint jumps.');
 assert(useMeasurement||~isempty(prior),'CBFJointSD:TranslationInformationInitialization','Initial translation radii must be supplied.');
 signature=struct('p',p,'H',H,'parts',C.parts,'angularCertificate',G,'proofT',T,'massInterval',m);
 if ~isempty(prior)
  assert(isstruct(prior)&&isscalar(prior)&&all(isfield(prior,{'signature','lowerPosition','lowerVelocity','normals'}))&&isequaln(prior.signature,signature), ...
   'CBFJointSD:TranslationInformationChangedCertificate','Information cannot be reused after a geometry, proof, or parameter change.');
  validateattributes(prior.lowerPosition,{'numeric'},{'column','real','finite','nonempty'});
  validateattributes(prior.lowerVelocity,{'numeric'},{'column','real','finite','numel',numel(prior.lowerPosition)});
  validateattributes(prior.normals,{'numeric'},{'size',[3,numel(prior.lowerPosition)],'real','finite'});
 end
 planeCount=0;lp=zeros(0,1);lv=lp;ap=lp;ah=lp;normals=zeros(3,0);
end
% All positions, velocities and shape supports below refer to this ONE
% coordinate, never a different mass coordinate in the successor test.
s=K.s+e(6);d0=G.D*s;beta=min(pi,K.beta+e(3));
r0=sqrt(max(0,1+robustCableDotUpper(K,e)+mu*(sqrt(max(0,K.qd2))+e(5))^2/(2*T)));
rM=r0+d0/sqrt(2);radM=min(pi,e(3)+d0);coneM=min(pi,radM+terminalEvalAngleE(rM));
% For any r bounding sqrt(1+q'b+mu*||qd||^2/(2*T)), qdd has orthogonal
% radial and tangential terms. Their norm is bounded by qAcceleration.
qM=qAcceleration(rM,T,T);
a=U(2:4)./sqrt(p.J);R=[];
if all(e==0)||(infoMode&&all(e(3:6)==0))
 [sp,delta,ax]=axiswiseAngularEnvelope(K.y,a,H,G,min(p.J));
 en=successorCableEnergy(r0,delta,H,U(1),T,p);[en,coneH]=holdCableEnvelope(K,U(1),T,delta,en);
 et=en+G.D*sp/sqrt(2);R=holdRotationEnvelope(K,U);
 betaH=K.beta+delta;bt=min(betaH+G.D*sp,acos(endpointDirectionProjection(K.ground,R))+G.D*sp);
 cableHold=K.beta+coneH;
else
 ur=norm(a);I=H*(s*s+s*ur*H+(ur*H)^2/3);
 sp=min(s+H*ur,norm(K.y+H*a)+e(6)+G.terminalGyroNormConstant*I);
 ax=min(sp,abs(K.y+H*a)+e(6)+G.terminalGyroAxisConstants*I);
 delta=(s*H+.5*ur*H^2)/sqrt(min(p.J));
 en=successorCableEnergy(r0,delta,H,U(1),T,p);et=en+G.D*sp/sqrt(2);
 betaH=beta+delta;bt=betaH+G.D*sp;coneH=min(pi,e(3)+delta+terminalEvalAngleE(en));cableHold=betaH+terminalEvalAngleE(en);
end
radH=min(pi,e(3)+delta);radT=min(pi,e(3)+delta+G.D*sp);coneT=min(pi,radT+terminalEvalAngleE(et));
qH=qAcceleration(en,U(1),T);qT=qAcceleration(et,T,T);
% The old q-speed growth bound also holds over the actual hold. It can
% tighten the radial part without affecting the invariant family itself.
qSpeed=sqrt(max(0,K.qd2))+e(5)+H*U(1)/mu;
qH=min(qH,hypot(qSpeed^2,U(1)/mu));
member=[deg2rad(p.bodyDeg)-beta-d0;deg2rad(p.cableDeg)-beta-d0-terminalEvalAngleE(rM)];
hold=[deg2rad(p.bodyDeg)-betaH;deg2rad(p.cableDeg)-cableHold];
succ=[deg2rad(p.bodyDeg)-bt;deg2rad(p.cableDeg)-bt-terminalEvalAngleE(et)];
[mm,hh,ss]=schedule(struct('tail',K.ground,'near',K.ground,'pair42',false));member=[member;mm];hold=[hold;hh];succ=[succ;ss];
for i=1:numel(K.options)
 inc=K.incumbent45{i};mi=zeros(3,1);hi=mi;si=mi;
 for j=unique(inc(:).')
  [mm,hh,ss]=schedule(K.options{i}{j});ix=inc==j;mi(ix)=mm(ix);hi(ix)=hh(ix);si(ix)=ss(ix);
 end
 member=[member;mi];hold=[hold;hi];succ=[succ;si]; %#ok<AGROW>
end
rateM=s<=G.terminalNormLimit&&all(abs(K.y)+e(6)<=G.terminalAxisLimits);
rateS=sp<=G.terminalNormLimit&&all(ax<=G.terminalAxisLimits);
memberOK=rateM&&rM<=sqrt(2)&&all(isfinite(member))&&all(member>=0);
holdOK=rateS&&et<=sqrt(2)&&all(isfinite([hold;succ]))&&all(hold>=0)&&all(succ>=0);
witness=[T;-p.J.*x(10:12)/H];witnessBox=all(physicalInputMargins(witness,p)>=0);
% For exact-state members the analytic witness theorem uses nesting of the
% angular and cable budgets, not numerical success of the generic gate.
% The generic candidate gate can be more conservative for that witness.
out=struct('massInterval',m(:),'referenceMass',p.ml,'referenceOffset',k0,'stateErrorBounds',e,'proofThrust',T, ...
 'membershipRows',member,'holdRows',hold,'successorRows',succ,'membershipSufficient',memberOK, ...
 'commonInputSufficient',holdOK,'commonWitness',witness,'witnessInputBox',witnessBox, ...
 'exactStateTerminalWitnessTheoremConditions',memberOK&&all(e==0)&&witnessBox, ...
 'candidateMapsIntoCommonTerminalSet',holdOK,'qAccelerationBounds',[qM;qH;qT], ...
 'roundoffCertified',false,'outputFeedbackRecursiveFeasibilityCertified',false,'robustForwardInvarianceCertified',false);
if infoMode
 if ~isempty(prior),assert(planeCount==numel(prior.lowerPosition)&&isequal(normals,prior.normals),'CBFJointSD:TranslationInformationPlaneMismatch');end
 % The angular witness theorem depends only on exact angular state; the
 % projected translation inequalities quantify over ALL allowed translations.
 % Thus the same witness works for the entire translation information set.
 witnessOK=memberOK&&witnessBox;
 witnessInfo=[];candidateInfo=[];
 if witnessOK,witnessInfo=advanceInformation(ap);end
 % Never label a non-witness input certified from witness existence alone.
 % Generic candidate must pass the whole-hold and successor gate.
 exactWitnessApplied=isequal(U,witness);
 if memberOK&&holdOK,candidateInfo=advanceInformation(ah);end
 if witnessOK&&exactWitnessApplied
  if isempty(candidateInfo),candidateInfo=witnessInfo;
  else,candidateInfo.lowerPosition=max(candidateInfo.lowerPosition,witnessInfo.lowerPosition);
   candidateInfo.lowerVelocity=max(candidateInfo.lowerVelocity,witnessInfo.lowerVelocity);
  end
 end
 out.translationInformation=struct('signature',signature,'normals',normals,'lowerPosition',lp,'lowerVelocity',lv);
 out.nextTranslationInformation=candidateInfo;
 out.witnessTranslationInformation=witnessInfo;
 out.conditionalTranslationInformationRecursiveFamily=witnessOK;
 out.conditionalCandidateTranslationInformationSafe=~isempty(candidateInfo);
 out.exactAngularMeasurementRequired=true;
 out.validInitialTranslationBoundsRequired=true;
 out.fixedTerminalSinglePlaneScope=true;
 out.onlineApplied=false;
end
 function B=advanceInformation(aLower)
  B=struct('signature',signature,'normals',normals,'lowerPosition',lp+H*lv+.5*H^2*aLower,'lowerVelocity',lv+H*aLower);
 end
 function Q=qAcceleration(r,V,Tenergy)
  Q=hypot(2*Tenergy*r^2/mu,(V/mu)*sin(min(pi/2,terminalEvalAngleE(r))));
 end
 function z=projection(P,rad)
  z=cos(min(pi,P.az+rad));
 end
 function A=acc(P,V,z,Q)
  % For each actual eta, zdotdot=V*eta*b-ge3+(k-k0)*qdd.
  % eta*V*z-|k-k0|Q is concave in eta: minimum at an endpoint.
  A=min(V*eta*z-abs(dk)*Q)-P.grav;
 end
 function F=plane(P)
  F.v=P.v-e(2);pos=P.pos-e(1);
  if infoMode
   planeCount=planeCount+1;normals(:,planeCount)=P.n;
   if ~isempty(prior)
    assert(planeCount<=numel(prior.lowerPosition)&&isequal(P.n,prior.normals(:,planeCount)),'CBFJointSD:TranslationInformationPlaneMismatch');
    if useMeasurement
     % Intersection of independently valid lower bounds; never reset to a
     % wider, freshly centered ball or use an invalid EKF covariance bound.
     pos=max(pos,prior.lowerPosition(planeCount));F.v=max(F.v,prior.lowerVelocity(planeCount));
    else
     pos=prior.lowerPosition(planeCount);F.v=prior.lowerVelocity(planeCount);
    end
   end
   lp(planeCount,1)=pos;lv(planeCount,1)=F.v;
  end
  zm=projection(P,radM);zh=projection(P,radH);zt=projection(P,radT);
  if ~isempty(R)
   zh=max(zh,max(-1,min(1,terminalEvalQmin(P.dot,P.n'*R.d1,P.n'*R.d2,H)-R.err)));
   zt=max(zt,terminalDirectionProjection(P,G.D*sp,R));
  end
  F.am=acc(P,T,zm,qM);F.ah=acc(P,U(1),zh,qH);F.at=acc(P,T,zt,qT);
  if infoMode,ap(planeCount,1)=F.am;ah(planeCount,1)=F.ah;end
  F.hm=pos-terminalEvalCap(P,coneM);F.h0=pos-terminalEvalCap(P,coneH);
  F.h1=pos+F.v*H+.5*F.ah*H^2-terminalEvalCap(P,coneT);F.v1=F.v+F.ah*H;
 end
 function [mm,hh,ss]=schedule(S)
  if infoMode,assert(~S.pair42,'CBFJointSD:TranslationInformationPairUnsupported','Translation-information closure currently covers single planes only.');end
  F=plane(S.tail);
  if S.pair42
   N=plane(S.near);rep=@(z)repmat(z,1,3);
   mm=reshape(pairedPlaneReserveScalar(N.hm.',rep(N.v),rep(N.am),F.hm.',rep(F.v),rep(F.am)),3,1);
   hh=reshape(pairedPlaneHoldBoundScalar(N.h0.',rep(N.v),rep(N.ah),F.h0.',rep(F.v),rep(F.ah),H),3,1);
   ss=reshape(pairedPlaneReserveScalar(N.h1.',rep(N.v1),rep(N.at),F.h1.',rep(F.v1),rep(F.at)),3,1);
  else
   mm=terminalEvalBrake(F.hm,F.v,F.am);hh=zeros(3,1);
   for part=1:3,hh(part)=terminalEvalQmin(F.h0(part),F.v,F.ah,H);end
   ss=terminalEvalBrake(F.h1,F.v1,F.at);
  end
  if F.am<0,mm=min(mm,-ones(3,1));end
  if F.at<0,ss=min(ss,-ones(3,1));end
 end
end

function [P,ok,membership,gate]=tryDirectTerminalAdmission(C,x,rr,obs,ids,geo,nominalInput)
% No new direction library: reuse the existing exact terminal extension.
P=[];ok=false;membership=[];gate=[];p=C.p;
rawInBox=all(isfinite(nominalInput))&&all(physicalInputMargins(nominalInput,p)>=0);
if ~rawInBox&&~any(terminalJumpBounds(C)>0),return;end
% The complete extension checks every ground, angular and obstacle row
% and its common witness; no duplicate ground-only membership needed here.
T=C.certificateThrust;if ~isfinite(T)||T<=0,return;end
P0=struct('T',T,'N',0,'dwell',0,'axisIndex',0,'O',emptyObstacleArray(), ...
 'sep',{{}},'geo',geo,'plane35',zeros(0,9),'B0',NaN,'Aend',NaN, ...
 'score',NaN,'eEnd',0,'dEnd',0,'joint33',true);
Ct=C;Ct.angularCertificate.active=true;Ct.angularCertificate.hasPrefix=true;
Ct.angularCertificate.obstacleCertificate=P0;Ct.angularCertificate.prefixIndex=1;
Ct.angularCertificate.T=T;
[P,ok,membership]=extendCommonCertificate(x,Ct,obs,ids,[],geo,rr);
if ~ok,return;end
Ct.angularCertificate.obstacleCertificate=P;
% extendCommonCertificate checked strict current membership and the SAME
% existence witness. Require raw input in the full gate as well to avoid
% accepting this shortcut solely by a stopping input in nominal mode.
% The explicit jump mode requires the common witness; optimizer is not skipped unless raw also passes.
E=struct('C',Ct,'x',x,'rr',rr,'scale',[(p.Tmax-p.Tmin)/2;p.tauMax]);
if ~isempty(membership),E.terminalContext=membership.terminalPack;end
if rawInBox
 [g,h]=terminalEvalRows(E,nominalInput);rawOK=all(isfinite([g(:);h(:)]))&&all(g>=0)&&all(h>=0);
 if rawOK,gate=struct('g',g,'h',h,'u',nominalInput(:));return;end
end
% For the explicit terminal-only jump trial, a strict common witness is
% sufficient to admit the certificate; the ordinary optimizer still has
% to certify the actual physical input. No nominal-input relaxation.
if ~any(terminalJumpBounds(C)>0),ok=false;membership=[];end
end

function warmRuntimePaths(context,settings)
% Synthetic geometry and current jet only. No real flight data or persistent
% context is admitted, no generated flight input is applied. Best effort.
C=context.C;p=C.p;H=C.H;tick=tic;success=0;modified=0;admissions=0;library=0;
ref=zeros(4,7);z=max(3,p.L+p.rQ+p.rL+1);ref(3,1)=z;ref(2,2)=.25;
settings.referenceJet=ref(:);state=[1;0;0;0;zeros(3,1);0;0;z;zeros(3,1);0;0;-1;zeros(3,1)];
u=[min(p.Tmax,max(p.Tmin,(p.m+p.ml)*p.g));zeros(3,1)];
world=struct('parts',struct([]),'ground',struct('kind','halfspace','normal',[0;0;1],'point',[0;0;0]),'dynamicIndices',[]);
sensor=struct('centerTrue',[0;0;z+p.L],'radiusM',p.sensor,'currentOnly',true);
% A lateral object with synthetic shape; direct and library branches are
% exercised separately. Results are discarded, not used as a prior map.
r=max(p.rQ,p.rL)+p.clear+2;part=struct('kind','ellipsoid','center',[r;0;z-1], ...
 'params',struct('axes',[.3;.5;.4]),'R',eye(3),'obstacleName','SYNTHETIC_PREFLIGHT');
for direct=[false,true]
 try
  ctx=context;ctx.C.directTerminalAdmissionEnabled=direct;
  [~,~,a]=filterStep(state,u,context.physicalParameters,world,sensor,settings,ctx,u);
  success=success+double(a.success);
  w=world;w.parts=part;
  [~,next,b]=filterStep(state,u,context.physicalParameters,w,sensor,settings,ctx,u);
  success=success+double(b.success);admissions=admissions+double(b.admissionCertified);
  library=library+double(~direct&&b.admissionCertified);
  if b.success
   % Deliberately out-of-box nominal, not an applied physical input.
   bad=[p.Tmax+.1*(p.Tmax-p.Tmin);1.1*p.tauMax];
   % Repeat on identical synthetic context (no state propagation implied).
   for k=1:3
    [~,~,c]=filterStep(state,bad,context.physicalParameters,w,sensor,settings,next,u);
    success=success+double(c.success);modified=modified+double(c.virtualObjectivePrepared||c.success&&c.modified);
   end
  end
 catch ME
  fprintf(2,'[CBF WARM PATH] synthetic route not completed: %s\n',ME.message);
 end
end
fprintf('[CBF WARM PATH] successes=%d admissions=%d library=%d modified/objective=%d offlineMs=%.3f (best effort)\n',success,admissions,library,modified,1000*toc(tick));
end

function report=testDirectAdmission(context,stateVector,referenceJet,nominal)
% Known synthetic hover test; no actual observation or state is changed.
C=context.C;p=C.p;[x,~]=reconstructState(stateVector(:),p);rr=reshape(referenceJet,4,7);
[~,~,~,~,pg,~]=centerOfMassState(x,C);r=max(p.rQ,p.rL)+p.clear+2;
O=ellipsoidObstacle(pg+[2*r;0;-r],diag([.3,.5,.4].^2),'DIRECT_SYNTHETIC_REGRESSION');
[P,ok,membership,gate]=tryDirectTerminalAdmission(C,x,rr,O,1,context.geometry,nominal(:));
assert(ok&&~isempty(membership)&&~isempty(gate),'CBFJointSD:DirectAdmissionReusePack');
Ct=C;Ct.angularCertificate.active=true;Ct.angularCertificate.hasPrefix=true;Ct.angularCertificate.obstacleCertificate=P;Ct.angularCertificate.prefixIndex=1;Ct.angularCertificate.T=P.T;
M0=readCurrentMembership(Ct,x,context.geometry);assert(isequaln(M0.margins,membership.margins)&&isequaln(M0.seed,membership.seed),'CBFJointSD:DirectAdmissionMembershipParity');
[decision,~,fast]=admittedNominalDecision(Ct,x,O,context.geometry,nominal(:),membership,gate);
assert(fast&&isequal(decision.u,nominal(:))&&decision.cost==0&&all(decision.stageValues>=0),'CBFJointSD:DirectAdmissionFastGate');
assert(ok&&P.N==0&&checkCommonWitness(C,x,rr,P,1),'CBFJointSD:DirectAdmissionRegression','Expected full direct terminal witness not found.');
bad=nominal(:);bad(1)=p.Tmax+1;[~,badOK]=tryDirectTerminalAdmission(C,x,rr,O,1,context.geometry,bad);
assert(~badOK,'CBFJointSD:DirectAdmissionRawBox','Direct admission accepted out-of-box nominal.');
maxBatchError=0;N=[eye(3),-eye(3),[1;2;3]/sqrt(14)];
for jump=[zeros(2,1),[1e-4;1e-5]]
 Cv=C;Cv.terminalJumpBounds=jump;Kv=terminalEvalPrepare(struct('C',Cv,'x',x),false);
 T=Kv.T;rad=Cv.angularCertificate.D*Kv.s;cone=rad+terminalEvalAngleE(terminalEvalEnergy(Kv,T)+rad/sqrt(2));
 [batch,ab]=terminalAdmissionBatch(Cv,Kv,O,context.geometry,N,T,rad,cone);
 for k=1:size(N,2)
  W=struct('n',N(:,k),'O',O,'ss',contactPlaneParameter(Cv,O,N(:,k)),'geo',context.geometry,'ticks39',0);
  [ref,ar]=terminalEvalReserve(terminalEvalPackSchedule(Cv,Kv,W),Kv,T,rad,cone);
  er=max(abs([batch(:,k)-ref;ab(k)-ar]));maxBatchError=max(maxBatchError,er);
  assert(er<1e-9*max(1,max(abs([ref;ar]))),'CBFJointSD:TerminalAdmissionBatchParity');
 end
end
report=struct('geometry',context.geometry,'strictCommonWitness',ok,'zeroPrefix',P.N==0,'badNominalRejected',~badOK,'maxAdmissionBatchError',maxBatchError,'nominalGateReused',fast);
end


function j=terminalJumpBounds(C)
% Backwards compatible with recorded nominal contexts.
j=zeros(2,1);if isfield(C,'terminalJumpBounds'),j=C.terminalJumpBounds(:);end
end

function [d,row,ok]=admittedNominalDecision(C,x,O,geo,U,membership,gate)
% Exact zero-cost nominal, fixed already-admitted certificate. The same
% physical and strict analytic gate is required; no optional schedule search.
d=struct();row=cell(1,44);row(:)={NaN};ok=false;
if ~isequal(U(:),gate.u)||~membership.valid||any(membership.margins<0),return;end
if any(~isfinite([gate.g(:);gate.h(:)]))||any(gate.g<0)||any(gate.h<0)||any(physicalInputMargins(U,C.p)<0),return;end
I=1:(5+3*numel(O));[h,hd,~,sc]=physicalBarrierValues(x,C,O,geo,I);h=h(I);hd=hd(I);sc=sc(I);
if ~all(h./sc>=-1e-10)||~all(membership.margins./sc>=-1e-10)||any(abs(h./sc)<1e-9&hd./sc< -1e-8),return;end
% The actual u and proof T are unchanged; both A and D1 cost are zero.
d=struct('u',U(:),'cost',0,'nominalFeasible',true,'virtualObjectivePrepared',false,'optionalRefinementStopped',false, ...
 'residualSetupMs',0,'qpSolveMs',0,'qpMaxMs',0,'qpCalls',0,'feasibleRefinementCount',0,'candidateCacheHits',0, ...
 'terminalReserveScore',[],'stageValues',[gate.g(:);gate.h(:)],'holdLowerBounds',gate.h(:),'successorRows',gate.g(:));
row{9}='SAMPLED_IN_K_WITNESS';ok=true;
end

function report=testTerminalJumpBounds(context,stateVector,nominal)
% Compare the exact projected terminal terms to the zero-bound context.
% This is a smoke test, not calibration of actual plant/EKF error.
C=context.C;[x,~]=reconstructState(stateVector(:),C.p);C.terminalJumpBounds=zeros(2,1);
K0=terminalEvalPrepare(struct('C',C,'x',x),false);C.terminalJumpBounds=[1e-4;1e-5];
K1=terminalEvalPrepare(struct('C',C,'x',x),false);H=C.H;
assert(abs(K0.ground.v-K1.ground.v-C.terminalJumpBounds(1)/H)<1e-12);
assert(abs(K1.ground.grav-K0.ground.grav-C.terminalJumpBounds(2)/H)<1e-12);
E=struct('C',C,'x',x,'scale',[(C.p.Tmax-C.p.Tmin)/2;C.p.tauMax],'terminalContext',K1);
[g,h]=terminalEvalRows(E,nominal(:));assert(all(isfinite([g(:);h(:)]))&&all(g>=0)&&all(h>=0));
report=struct('translationShift',true,'velocityShift',true,'hoverGate',true,'fullOutputFeedbackCertified',false);
end


function [Wbest,best]=selectTerminalAdmissionPlane(C,K,O,geo,ns,T,rad,cone)
% Same existing at-most-four current-state directions. No extra search.
% Batch is ONLY for ranking. The selected direction receives the original
% scalar reserve, then complete common membership and witness gate.
Wbest=[];best=-Inf;len=sqrt(sum(ns.^2,1));N=ns(:,len>=1e-9);len=len(len>=1e-9);
if isempty(N),return;end
N=N./len;[B,~]=terminalAdmissionBatch(C,K,O,geo,N,T,rad,cone);score=min(B,[],1);
% Near a threshold/tie rank with the scalar implementation, not an epsilon
% relaxation. This also makes scalar/batch disagreement fail closed.
score(~isfinite(score))=-Inf;[rank,order]=sort(score,'descend');
finiteScore=score(isfinite(score));
near=any(abs(finiteScore-1e-6)<=1e-10*max(1,abs(finiteScore)))|| ...
 (numel(rank)>1&&isfinite(rank(1))&&abs(rank(1)-rank(2))<=1e-10*max(1,abs(rank(1))));
if near,order=1:size(N,2);end
for k=order
 n=N(:,k);W=struct('n',n,'O',O,'ss',contactPlaneParameter(C,O,n),'geo',geo,'ticks39',0);
 S=terminalEvalPackSchedule(C,K,W);[bi,ai]=terminalEvalReserve(S,K,T,rad,cone);b=min(bi);
 if isfinite(b)&&b>=1e-6&&b>best
  W.capEnd=terminalEvalCap(S.tail,cone);W.cap=zeros(3,0);W.Aend=ai;Wbest=W;best=b;
  if ~near,break;end
 end
end
end

function [B,A]=terminalAdmissionBatch(C,K,O,geo,N,T,rad,cone)
% Algebra of terminalEvalPack, terminalEvalCap and terminalEvalReserve
% for unpaired admission planes. Shapes are the same full cable ellipsoids.
p=C.p;jump=terminalJumpBounds(C);dotb=max(-1,min(1,N'*K.b)).';
az=acos(max(-1,min(1,-N(3,:))));th=deg2rad(p.cableDeg);
lo0=cos(min(pi,az+th));hi0=cos(max(0,az-th));aq=acos(-dotb);
lo=max(lo0,cos(min(pi,aq+min(pi,max(0,cone)))));hi=min(hi0,cos(max(0,aq-min(pi,max(0,cone)))));
bad=lo>hi;lo(bad)=lo0(bad);hi(bad)=hi0(bad);
o=sum(N.*(O.Q*N),1);r=sqrt(o);pos=(N'*(K.pG-O.p)).';v=(N'*K.vG).'-jump(1)/K.H;
z=dotb*cos(rad)-sqrt(max(0,1-dotb.^2))*sin(rad);z(acos(dotb)+rad>=pi)=-1;
A=T/K.M*z-p.g*N(3,:)-jump(2)/K.H;cap=zeros(3,size(N,2));
for i=1:3
 g=C.parts(i);base=g.base(1,1);d=g.d;offset=g.s-p.m*p.L/K.M;
 if geo==1
  off=r+p.clear;factor=1;
 else
  ss=r./(r+sqrt(base+d*max(lo0.^2,hi0.^2)));
  base=((1-ss).*o+ss*base)./(ss.*(1-ss));d=d./(1-ss);off=0;factor=1+p.clear/(g.amin+O.amin);
 end
 cap(i,:)=max(offset*lo+off+factor*sqrt(base+d.*lo.^2),offset*hi+off+factor*sqrt(base+d.*hi.^2))+1e-6;
end
B=terminalEvalBrake(pos-cap,v,A);
end
