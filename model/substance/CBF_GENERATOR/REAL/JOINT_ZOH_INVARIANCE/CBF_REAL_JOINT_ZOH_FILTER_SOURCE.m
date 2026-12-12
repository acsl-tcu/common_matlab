function varargout=CBF_REAL_JOINT_ZOH_FILTER_SOURCE(action,varargin)
% Joint 25 ms ZOH certificate and current physical input selector.
% Numeric source template derived from the tested REV043 equations.
% Exact-real certificate, conditional on current snapshot admission, ideal
% taut-cable model, frozen parameters, synchronous ZOH. No wall-clock theorem.
% Normal operation does not call the development-only reference gate.
switch char(action)
 case 'step', [varargout{1:3}]=step(varargin{:});
 case 'audit', [varargout{1:2}]=audit(varargin{:});
 otherwise,error('CBFJointZOH:Action','Unknown action.');
end
end
function [selectedInput,cache,info]=step(stateVector,nominalInput,physicalParameters,observedWorld,sensorReport,cfg,previousCache)
startTime=tic;selectedInput=[];cache=[];
info=struct('success',false,'status','UNKNOWN_CURRENT_CERTIFICATE','modified',false, ...
 'nominal',nominalInput(:),'nominalRaw',nominalInput(:),'nominalFeasible',false,'maxViolation',NaN, ...
 'stageValues',[],'barrierResiduals',[],'observedParts',0,'elapsedMs',NaN, ...
 'admissionMs',0,'inputSelectionMs',0,'admissionAttempted',false, ...
 'admissionCertified',false,'sampledDataObstacleCertified',false, ...
 'recursiveFeasibilityCertified',false,'futureSensorAdmissionGuaranteed',false, ...
 'wallClockDelayCertified',false,'sensorSweepCertified',false,'sensorSweepRadius',NaN, ...
 'sensorGuardRecursiveFeasibilityCertified',false, ...
 'proofScope','Ideal synchronous ZOH from reconstructed physical estimate, fixed observed snapshot and physical parameters; conditional admission; no estimation/model error, robust numeric or delay claim');
stateVector=double(stateVector(:));nominalInput=double(nominalInput(:));
assert(numel(stateVector)==19&&numel(nominalInput)==4&&isreal([stateVector;nominalInput])&&all(isfinite([stateVector;nominalInput])),'CBFJointZOH:State');
assert(all(isfinite([physicalParameters.m;physicalParameters.mL;physicalParameters.cableL;physicalParameters.gravity;physicalParameters.J(:)]))&&physicalParameters.m>0&&physicalParameters.mL>=0&&physicalParameters.cableL>0&&physicalParameters.gravity>0&&all(physicalParameters.J(:)>0),'CBFJointZOH:Parameters');
% The HLC supplies [quaternion; bodyAngularVelocity; pLoad; vLoad;
% cableDirection; cableAngularVelocity], not cableDirectionRate.
% A taut fixed-length cable has two direction degrees of freedom. Reconstruct
% its physical angular velocity from the estimated direction and direction
% rate: omegaCable = q x qdot, qdot = omegaCableRaw x q.
% The axial component is redundant for instantaneous direction kinematics;
% the ideal model starts from the reconstructed state, NOT from the raw
% off-manifold ODE. Estimation/model error robustness is outside this proof.
quaternionNormError=abs(norm(stateVector(1:4))-1);
cableNormError=abs(norm(stateVector(14:16))-1);
rawCableAngularVelocity=stateVector(17:19);
cableTangencyError=abs(stateVector(14:16)'*rawCableAngularVelocity);
info.manifoldResidual=[quaternionNormError;cableNormError;cableTangencyError];
% Keep the existing norm checks; do not compare an axial angular velocity
% (rad/s) with the dimensionless normalization tolerance.
if max([quaternionNormError,cableNormError])>cfg.stateProjectionTolerance,info.status='UNKNOWN_STATE_MANIFOLD';info.elapsedMs=1000*toc(startTime);return;end
stateVector(1:4)=stateVector(1:4)/norm(stateVector(1:4));
cableDirection=stateVector(14:16)/norm(stateVector(14:16));
cableDirectionRate=cross(rawCableAngularVelocity,cableDirection);
physicalCableAngularVelocity=cross(cableDirection,cableDirectionRate);
stateVector(14:16)=cableDirection;
stateVector(17:19)=physicalCableAngularVelocity;
info.cableAngularVelocityParallel=cableDirection'*rawCableAngularVelocity;
info.cableAngularVelocityProjectionError=norm(physicalCableAngularVelocity-rawCableAngularVelocity);
info.cableDirectionRateReconstructionError=norm(cross(physicalCableAngularVelocity,cableDirection)-cableDirectionRate);
info.projectedManifoldResidual=[abs(norm(stateVector(1:4))-1);abs(norm(cableDirection)-1);abs(cableDirection'*physicalCableAngularVelocity)];
[obstacles,ids]=readSnapshot(observedWorld,{},{});info.observedParts=numel(obstacles);
assert(isstruct(sensorReport)&&isfield(sensorReport,'centerTrue')&&isfield(sensorReport,'radiusM')&&isfield(sensorReport,'currentOnly')&&isequal(sensorReport.currentOnly,true),'CBFJointZOH:SensorReport');
sensorCenter=double(sensorReport.centerTrue(:));sensorRadius=double(sensorReport.radiusM);assert(numel(sensorCenter)==3&&all(isfinite(sensorCenter))&&isscalar(sensorRadius)&&isfinite(sensorRadius)&&sensorRadius>0,'CBFJointZOH:SensorDomain');
assert(ismember(cfg.geometryMode,[1 2])&&ismember(cfg.inputSelectionMethod,[1 2])&&cfg.bodyTiltLimitDeg>0&&cfg.bodyTiltLimitDeg<90&&cfg.cableTiltLimitDeg>0&&cfg.cableTiltLimitDeg<90&&cfg.clearanceM>=0,'CBFJointZOH:Configuration');
geometry=CBF_COMMON_GEOMETRY(physicalParameters,cfg.geometryOptions);
if geometry.includeGround
 assert(isfield(observedWorld,'ground')&&isstruct(observedWorld.ground)&&strcmp(observedWorld.ground.kind,'halfspace')&&norm(observedWorld.ground.normal(:)-[0;0;1])<1e-10&&abs(observedWorld.ground.point(3)-geometry.groundZ)<1e-10,'CBFJointZOH:GroundMismatch');
end
context=makeContext(physicalParameters,geometry,cfg);previousCertificate=[];sameSnapshot=false;
if ~isempty(previousCache)
 previousCertificate=previousCache.certificate;
 sameSnapshot=isequal(previousCache.context,context)&&isequal(previousCache.obstacles,obstacles)&&isequal(previousCache.ids,ids);
end
% Recheck the current state, not merely the previously successful solve.
if sameSnapshot&&isMember(stateVector,previousCertificate)
 certificate=previousCertificate;
else
 info.admissionAttempted=true;admissionStart=tic;
 if ~isempty(previousCertificate)&&~isequal(previousCache.context,context)
  % New estimated mass/parameters: rebuild witness constants; previous
  % directions are only proposals, not certificates under the new model.
  rebuiltCertificate=buildCertificate(stateVector,context,{},previousCertificate.referenceQuaternion,previousCertificate.referenceThrust,previousCertificate.attitudeResourceRadius,previousCertificate.attitudeFeedbackGain);
  if rebuiltCertificate.isValid,rebuiltCertificate.groups=previousCertificate.groups;previousCertificate=rebuiltCertificate;else,previousCertificate=[];end
 end
 [certificate,certified,admissionStatistics]=searchCertificate(stateVector,context,obstacles,cfg,previousCertificate);
 info.admissionMs=1000*toc(admissionStart);info.admissionStats=admissionStatistics;
 if ~certified,info.status='UNKNOWN_SENSOR_OR_STATE_ADMISSION';info.elapsedMs=1000*toc(startTime);return;end
end
info.admissionCertified=true;selectionStart=tic;
[selectedInput,certificate,selectionDiagnostics]=chooseCurrentInput(stateVector,nominalInput,certificate,context,obstacles,[],cfg.inputSelectionMethod,cfg.hlcGains,cfg.referenceJet,cfg);
info.inputSelectionMs=1000*toc(selectionStart);
if isempty(selectedInput),info.status='UNKNOWN_CURRENT_INPUT';info.elapsedMs=1000*toc(startTime);return;end
[certified,sweepRadius]=sensorSweep(stateVector,selectedInput,context,sensorCenter,sensorRadius);info.sensorSweepRadius=sweepRadius;info.sensorSweepCertified=certified;
if ~certified,selectedInput=[];info.status='UNKNOWN_UNSEEN_SWEEP';info.elapsedMs=1000*toc(startTime);return;end
info.success=true;info.status='CERTIFIED_CURRENT_ZOH';info.modified=any(abs(selectedInput-nominalInput)>1e-8);
% RETURN receives actual nominal feasibility, not a solver success proxy.
info.nominalFeasible=selectionDiagnostics.route==1&&all(nominalInput>=context.inputLowerBound&nominalInput<=context.inputUpperBound)&&isequal(selectedInput,nominalInput);
% Binary certificate indicator for the existing trajectory packet, not a measured minimum margin.
info.maxViolation=0;info.sampledDataObstacleCertified=true;info.recursiveFeasibilityCertified=true;
info.route=selectionDiagnostics.route;info.objective=selectionDiagnostics.objective;info.d1PolyMs=selectionDiagnostics.d1PolyMs;info.d1OptMs=selectionDiagnostics.d1OptMs;
info.input=selectedInput;info.elapsedMs=1000*toc(startTime);
cache=struct('certificate',certificate,'context',context,'obstacles',{obstacles},'ids',{ids});
end
function context=makeContext(physicalParameters,geometry,cfg)
inertia=physicalParameters.J(:);samplePeriod=cfg.samplePeriod;totalMass=physicalParameters.m+physicalParameters.mL;massLengthProduct=physicalParameters.m*physicalParameters.cableL;loadToComOffset=massLengthProduct/totalMass;gravity=physicalParameters.gravity;
% Original three parts and original clearance convention.
componentShapes=[physicalParameters.cableL,geometry.droneSafetyRadius^2,0;geometry.cableCenterFromLoad*physicalParameters.cableL,geometry.cableAxisShort^2,geometry.cableAxisLong^2-geometry.cableAxisShort^2;0,geometry.loadSafetyRadius^2,0];
assert(all(componentShapes(:,2)>0)&&all(componentShapes(:,3)>=0),'CBFJointZOH:Geometry');
groundGroups={};if geometry.includeGround
 for i=1:size(componentShapes,1)
  partShape=componentShapes(i,:);cableProjection=[-1,-cosd(cfg.cableTiltLimitDeg)];groundSupport=max((partShape(1)-loadToComOffset)*cableProjection+sqrt(partShape(2)+partShape(3)*cableProjection.^2));
  groundGroups{end+1}=struct('n',[0 0 1],'cap',groundSupport,'o',[0;0;geometry.groundZ],'ground',true,'part',partShape,'Qo',zeros(3),'eta',1); %#ok<AGROW>
 end
end
context=struct('physicalParameters',physicalParameters,'totalMass',totalMass,'massLengthProduct',massLengthProduct,'loadToComOffset',loadToComOffset,'inertia',inertia,'gravity',gravity,'samplePeriod',samplePeriod,'referenceThrust',totalMass*gravity, ...
 'groups',{groundGroups},'groundGroups',{groundGroups},'componentShapes',componentShapes,'clearanceM',cfg.clearanceM,'geometryMode',cfg.geometryMode, ...
 'inputLowerBound',cfg.inputLowerBound,'inputUpperBound',cfg.inputUpperBound,'bodyTiltLimitRad',deg2rad(cfg.bodyTiltLimitDeg),'cableTiltLimitRad',deg2rad(cfg.cableTiltLimitDeg),'geometryTolerance',1e-8);
end
function [currentCertified,nextMember]=audit(stateVector,appliedInput,cache,nextStateVector)
% Separate development action, never called by normal control.
certificate=cache.certificate;currentCertified=isMember(stateVector,certificate)&&(referenceInputBox(stateVector,appliedInput,appliedInput,certificate)||isequal(appliedInput,witnessInput(stateVector,certificate)));
nextMember=isMember(nextStateVector,certificate);
end
function roots=quadraticRoots(quadraticCoefficient,linearCoefficient,constantCoefficient)
if quadraticCoefficient==0,if linearCoefficient==0,roots=zeros(0,1);else,roots=-constantCoefficient/linearCoefficient;end;return;end
discriminant=linearCoefficient^2-4*quadraticCoefficient*constantCoefficient;if discriminant<0||~isfinite(discriminant),roots=zeros(0,1);return;end
if discriminant==0,roots=-linearCoefficient/(2*quadraticCoefficient);return;end
linearSign=1;if linearCoefficient<0,linearSign=-1;end;stableNumerator=-.5*(linearCoefficient+linearSign*sqrt(discriminant));if stableNumerator==0,roots=[(-linearCoefficient-sqrt(discriminant))/(2*quadraticCoefficient);(-linearCoefficient+sqrt(discriminant))/(2*quadraticCoefficient)];else,roots=[stableNumerator/quadraticCoefficient;constantCoefficient/stableNumerator];end
end

function cap=shapeSupportBound(geometryGroup,referenceDirection,radius,certificate)
% q belongs to the unit sphere intersected with ||q+b||<=radius.
% Exact projection endpoints of that spherical cap, in exact arithmetic.
if geometryGroup.ground,cap=geometryGroup.cap;return;end
if ~isfinite(radius)||radius<0,cap=inf(size(geometryGroup.n,1),1);return;end
coneCosine=max(-1,min(1,1-radius^2/2));normalProjection=max(-1,min(1,-geometryGroup.n*referenceDirection));
projectionSpread=sqrt(max(0,(1-normalProjection.^2)*(1-coneCosine^2)));projectionLower=normalProjection*coneCosine-projectionSpread;projectionUpper=normalProjection*coneCosine+projectionSpread;
projectionLower(-normalProjection>=coneCosine)=-1;projectionUpper(normalProjection>=coneCosine)=1;projectionLower=max(-1,min(1,projectionLower));projectionUpper=max(-1,min(1,projectionUpper));
cap=max(shapeSupportAtProjection(geometryGroup,projectionLower,certificate),shapeSupportAtProjection(geometryGroup,projectionUpper,certificate));
end

function support=shapeSupportAtProjection(geometryGroup,cableProjection,certificate)
partShape=geometryGroup.part;partSupportSquared=partShape(2)+partShape(3)*cableProjection.^2;obstacleSupportSquared=sum((geometryGroup.n*geometryGroup.Qo).*geometryGroup.n,2);
if certificate.geometryMode==1,combinedSupport=sqrt(partSupportSquared)+sqrt(obstacleSupportSquared);else,combinedSupport=sqrt(partSupportSquared./geometryGroup.eta+obstacleSupportSquared./(1-geometryGroup.eta));end
support=(partShape(1)-certificate.loadToComOffset)*cableProjection+combinedSupport+certificate.clearanceM;
end

function physical=physicalState(stateVector,context)
thrustAxis=thrustDirection(stateVector(1:4));cableDirection=stateVector(14:16);cableDirectionRate=cross(stateVector(17:19),cableDirection);bodyAngularRate=stateVector(5:7);inertiaWeightedRate=sqrt(context.inertia).*bodyAngularRate;
physical=struct('b',thrustAxis,'w',bodyAngularRate,'y',inertiaWeightedRate,'s',norm(inertiaWeightedRate),'p',stateVector(8:10)-context.loadToComOffset*cableDirection,'v',stateVector(11:13)-context.loadToComOffset*cableDirectionRate,'E',sqrt(max(0,0.5*sum((thrustAxis+cableDirection).^2)+context.massLengthProduct*(cableDirectionRate'*cableDirectionRate)/(2*context.referenceThrust))),'beta',acos(max(-1,min(1,thrustAxis(3)))));
end

function covered=coversTimeInterval(distanceCoefficient,velocityCoefficient,accelerationCoefficient,horizon,tol)
% Exact-real criterion: union of polynomial nonnegative intervals covers [0,H].
% Double precision implementation is NOT a directed-rounding certificate.
if any(~isfinite([distanceCoefficient(:);velocityCoefficient(:);accelerationCoefficient(:)])),covered=false;return;end
safeIntervals=zeros(0,2);for j=1:numel(distanceCoefficient),safeIntervals=[safeIntervals;nonnegativeQuadraticIntervals(.5*accelerationCoefficient(j),velocityCoefficient(j),distanceCoefficient(j)-tol)];end %#ok<AGROW>
safeIntervals=sortrows(safeIntervals,1);coveredUntil=0;covered=false;
for j=1:size(safeIntervals,1),if safeIntervals(j,1)>coveredUntil,return;end;coveredUntil=max(coveredUntil,safeIntervals(j,2));if coveredUntil>=horizon,covered=true;return;end,end
end

function safeIntervals=nonnegativeQuadraticIntervals(quadraticCoefficient,linearCoefficient,constantCoefficient)
safeIntervals=zeros(0,2);
if quadraticCoefficient==0
 if linearCoefficient==0,if constantCoefficient>=0,safeIntervals=[0,inf];end;return;end
 roots=-constantCoefficient/linearCoefficient;if linearCoefficient>0,safeIntervals=[max(0,roots),inf];elseif roots>=0,safeIntervals=[0,roots];end;return;
end
discriminant=linearCoefficient^2-4*quadraticCoefficient*constantCoefficient;if ~isfinite(discriminant),return;end
if discriminant<=0
 if quadraticCoefficient>0,safeIntervals=[0,inf];elseif discriminant==0,roots=-linearCoefficient/(2*quadraticCoefficient);if roots>=0,safeIntervals=[roots,roots];end,end
 return;
end
linearSign=1;if linearCoefficient<0,linearSign=-1;end;stableNumerator=-.5*(linearCoefficient+linearSign*sqrt(discriminant));if stableNumerator==0,roots=sort([(-linearCoefficient-sqrt(discriminant))/(2*quadraticCoefficient),(-linearCoefficient+sqrt(discriminant))/(2*quadraticCoefficient)]);else,roots=sort([stableNumerator/quadraticCoefficient,constantCoefficient/stableNumerator]);end
if quadraticCoefficient>0,candidateIntervals=[-inf,roots(1);roots(2),inf];else,candidateIntervals=roots;end
for j=1:size(candidateIntervals,1),intervalStart=max(0,candidateIntervals(j,1));if candidateIntervals(j,2)>=intervalStart,safeIntervals(end+1,:)=[intervalStart,candidateIntervals(j,2)];end,end %#ok<AGROW>
end

function direction=thrustDirection(quaternion)
direction=[2*(quaternion(2)*quaternion(4)+quaternion(1)*quaternion(3));2*(quaternion(3)*quaternion(4)-quaternion(1)*quaternion(2));quaternion(1)^2-quaternion(2)^2-quaternion(3)^2+quaternion(4)^2];
end

function product=quaternionProduct(leftQuaternion,rightQuaternion),product=[leftQuaternion(1)*rightQuaternion(1)-leftQuaternion(2:4)'*rightQuaternion(2:4);leftQuaternion(1)*rightQuaternion(2:4)+rightQuaternion(1)*leftQuaternion(2:4)+cross(leftQuaternion(2:4),rightQuaternion(2:4))];end

function certificate=buildCertificate(stateVector,context,obstacles,referenceQuaternion,referenceThrust,resourceRadius,feedbackGain)
% Certificate constants, not an additional control mode. Scalar rectangular
% resources bound arbitrary SO(3) axis and rate with actual ZOH torques.
certificate=context;certificate.isValid=false;samplePeriod=context.samplePeriod;inertia=context.inertia;gyroCoefficient=(max(inertia)-min(inertia))/(2*min(inertia));angularRateBound=1.25*feedbackGain*2*resourceRadius;gyroLipschitz=2*gyroCoefficient*angularRateBound;gyroDenominator=1-gyroLipschitz*samplePeriod;gainTimesPeriod=feedbackGain*samplePeriod;
if ~(referenceThrust>0&&referenceThrust>=context.inputLowerBound(1)&&referenceThrust<=context.inputUpperBound(1)&&resourceRadius>0&&feedbackGain>0&&gainTimesPeriod<1&&gyroDenominator>0),return;end
rateErrorCoefficient=gyroLipschitz*samplePeriod/(2*gyroDenominator);angleErrorCoefficient=gainTimesPeriod*(.5+gyroLipschitz*samplePeriod/(6*gyroDenominator));angleBound=resourceRadius*(1+angleErrorCoefficient);if angleBound>=pi/2||feedbackGain*(2+rateErrorCoefficient)*resourceRadius>=angularRateBound,return;end
logLipschitz=angleBound/(2*sin(angleBound/2));resourceTransition=[1-gainTimesPeriod,angleErrorCoefficient;gainTimesPeriod,logLipschitz*angleErrorCoefficient+rateErrorCoefficient];rateWeights=[1,2*angleErrorCoefficient];
if any(resourceTransition*ones(2,1)>=1)||any(rateWeights*resourceTransition>rateWeights),return;end
integralWeights=samplePeriod*rateWeights/(eye(2)-resourceTransition);if any(integralWeights<=0)||any(inertia*(feedbackGain*resourceRadius/samplePeriod+gyroCoefficient*(2*feedbackGain*resourceRadius)^2)>min(-context.inputLowerBound(2:4),context.inputUpperBound(2:4))),return;end
certificate.referenceThrust=referenceThrust;certificate.referenceQuaternion=referenceQuaternion;certificate.referenceThrustDirection=thrustDirection(referenceQuaternion);certificate.referenceTiltAngle=acos(max(-1,min(1,certificate.referenceThrustDirection(3))));certificate.attitudeFeedbackGain=feedbackGain;certificate.attitudeResourceRadius=resourceRadius;certificate.angularRateBound=angularRateBound;certificate.gyroLipschitzBound=gyroLipschitz;certificate.gyroDenominator=gyroDenominator;certificate.attitudeAngleBound=angleBound;certificate.rotationLogLipschitzBound=logLipschitz;certificate.resourceTransitionMatrix=resourceTransition;certificate.rateResourceWeights=rateWeights;certificate.integratedResourceWeights=integralWeights;certificate.isValid=true;
if ~isempty(obstacles),certificate=makeGeometryGroups(certificate,obstacles);end
end

function certificate=makeGeometryGroups(certificate,obstacles)
% Geometry exactly the original component shapes. No preselected normals.
certificate.groups=certificate.groundGroups;
for j=1:numel(obstacles)
 for ii=1:size(certificate.componentShapes,1)
  partShape=certificate.componentShapes(ii,:);obstacleShapeMatrix=obstacles{j}.R*diag(obstacles{j}.axes.^2)*obstacles{j}.R';
  certificate.groups{end+1}=struct('n',zeros(0,3),'o',obstacles{j}.o,'ground',false,'part',partShape,'Qo',obstacleShapeMatrix,'rmin',min(obstacles{j}.axes),'eta',zeros(0,1));
 end
end
end

function [certificate,certified,statistics]=searchCertificate(stateVector,context,obstacles,cfg,previousCertificate)
% First try retaining old witness parameters on the current sensor snapshot.
% If not certified, optimize a continuous SO(3) chart and thrust.
% Budget limits are solver limits, not certificates of infeasibility.
certificate=context;certificate.isValid=false;certified=false;statistics=struct('evals',0,'margin',-inf,'direct',0,'solves',0,'normalCalls',0,'normalMs',0,'reused',0,'poseDirect',0,'supportCalls',0,'coverCalls',0,'envelopeCalls',0);
geometryTemplate=makeGeometryGroups(context,obstacles);
if ~isempty(previousCertificate)&&isfield(previousCertificate,'isValid')&&previousCertificate.isValid
 candidateCertificate=previousCertificate;candidateCertificate.groups=geometryTemplate.groups;matched=false(1,numel(candidateCertificate.groups));
 for j=1:numel(candidateCertificate.groups)
  newGroup=candidateCertificate.groups{j};
  for jj=1:numel(previousCertificate.groups)
   oldGroup=previousCertificate.groups{jj};
   if isequal(newGroup.ground,oldGroup.ground)&&isequal(newGroup.o,oldGroup.o)&&isequal(newGroup.part,oldGroup.part)&&isequal(newGroup.Qo,oldGroup.Qo)&&(~newGroup.ground||isequal(newGroup.cap,oldGroup.cap))
    candidateCertificate.groups{j}=oldGroup;matched(j)=true;break;
   end
  end
 end
 statistics.reused=nnz(matched);
 % First attempt only missing proof rows. Matched rows are verified once
 % by the unchanged final membership test, not re-optimized.
 [candidateCertificate,margin,searchStatistics,passed]=completeCertificate(stateVector,candidateCertificate,cfg,~matched);
 addstats(searchStatistics);statistics.evals=1;statistics.margin=margin;
 if passed,certificate=candidateCertificate;certified=true;return;end
end
measuredQuaternion=stateVector(1:4);measuredThrustAxis=thrustDirection(measuredQuaternion);initialThrust=min(context.inputUpperBound(1),max(context.inputLowerBound(1),1.025*context.totalMass*context.gravity/max(measuredThrustAxis(3),.2)));
% Normalized unconstrained chart: rotation-vector exponential covers SO(3),
% thrust mapped by box clamp. No array of preferred direction/tilt candidates.
searchOptions=optimset('Display','off','MaxFunEvals',cfg.poseSearchEvaluations,'MaxIter',cfg.poseSearchEvaluations,'TolX',1e-4,'TolFun',1e-7,'OutputFcn',@stop);
% First certify the measured attitude directly; no search if it works.
haveFirst=false;firstValue=nan;initialChart=ones(4,1);
initialObjective=obj(initialChart);firstValue=initialObjective;haveFirst=true;if certified,statistics.poseDirect=1;return;end
% Still a local feasibility search for a COMMON proof attitude, not measured
% attitude estimation. No inner fminsearch in the default support algorithm.
fminsearch(@obj,initialChart,searchOptions);
 function stopNow=stop(~,~,~),stopNow=certified;end
 function addstats(searchStatistics)
  statistics.direct=statistics.direct+searchStatistics.direct;statistics.solves=statistics.solves+searchStatistics.solves;statistics.normalCalls=statistics.normalCalls+searchStatistics.normalCalls;statistics.normalMs=statistics.normalMs+searchStatistics.normalMs;statistics.supportCalls=statistics.supportCalls+searchStatistics.supportCalls;statistics.coverCalls=statistics.coverCalls+searchStatistics.coverCalls;statistics.envelopeCalls=statistics.envelopeCalls+searchStatistics.envelopeCalls;
 end
 function objectiveValue=obj(chartCoordinates)
  if certified,objectiveValue=-max(statistics.margin,0);return;end
  if haveFirst&&isequal(chartCoordinates,ones(4,1)),objectiveValue=firstValue;return;end
  statistics.evals=statistics.evals+1;rotationVector=chartCoordinates(1:3)-1;rotationAngle=norm(rotationVector);if rotationAngle==0,rotationQuaternion=[1;0;0;0];else,rotationQuaternion=[cos(rotationAngle/2);sin(rotationAngle/2)*rotationVector/rotationAngle];end
  referenceQuaternion=quaternionProduct(rotationQuaternion,measuredQuaternion);referenceQuaternion=referenceQuaternion/norm(referenceQuaternion);referenceThrust=min(context.inputUpperBound(1),max(context.inputLowerBound(1),initialThrust+2*(chartCoordinates(4)-1)));
  attitudeError=rotationError(referenceQuaternion,measuredQuaternion);feedbackGain=8;resourceRadius=.03;
  for gainIteration=1:8,resourceRadius=max(.03,1.01*max(norm(attitudeError),norm(stateVector(5:7)+feedbackGain*attitudeError)/feedbackGain));feedbackGain=min(8,.75*context.samplePeriod/(max(context.inertia)*resourceRadius));end
  resourceRadius=max(.03,1.01*max(norm(attitudeError),norm(stateVector(5:7)+feedbackGain*attitudeError)/feedbackGain));
  candidateCertificate=buildCertificate(stateVector,geometryTemplate,{},referenceQuaternion,referenceThrust,resourceRadius,feedbackGain);
  if ~candidateCertificate.isValid,objectiveValue=10+resourceRadius;return;end
  [candidateCertificate,margin,searchStatistics,passed]=completeCertificate(stateVector,candidateCertificate,cfg);addstats(searchStatistics);if ~isfinite(margin),objectiveValue=10+resourceRadius;return;end
  objectiveValue=-margin;if margin>statistics.margin,statistics.margin=margin;end
  if passed,certificate=candidateCertificate;certified=true;statistics.margin=margin;end
 end
end

function [certificate,margin,statistics,certified]=completeCertificate(stateVector,certificate,cfg,allowNewNormals)
% One exact-real membership pass. Uncovered rows alone need envelope margin.
% Covered row margins are nonnegative, so ignoring their positive values
% cannot change the negative minimum on an unsuccessful pose (exact real).
if nargin<4,allowNewNormals=true(1,numel(certificate.groups));end
statistics=struct('direct',0,'solves',0,'normalCalls',0,'normalMs',0,'supportCalls',0,'coverCalls',0,'envelopeCalls',0);
certified=false;margin=-inf;if ~certificate.isValid||any(~isfinite(stateVector)),return;end
resources=certificateState(stateVector,certificate);resourceSlacks=resourceMargins(resources,certificate);margin=min(resourceSlacks);if any(~isfinite(resourceSlacks)|resourceSlacks<0),return;end
certified=true;
for j=1:numel(certificate.groups)
 geometryGroup=certificate.groups{j};worstCompactTimePoint=0;groupMargin=-inf;covered=false;
 if ~isempty(geometryGroup.n)
  [distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient]=directionCoefficients(geometryGroup,resources,certificate);covered=gate(distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient);
  if ~covered,[groupMargin,worstCompactTimePoint]=score(distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient);end
 end
 if ~covered&&~geometryGroup.ground&&allowNewNormals(j)
  for it=1:cfg.normalExchangeSteps
   normalSearchStart=tic;[normal,eta,candidateGap,normalStatistics]=proposeNormal(geometryGroup,resources,certificate,worstCompactTimePoint,cfg);statistics.normalMs=statistics.normalMs+1000*toc(normalSearchStart);
   statistics.direct=statistics.direct+normalStatistics.direct;statistics.solves=statistics.solves+normalStatistics.solves;statistics.normalCalls=statistics.normalCalls+normalStatistics.calls;statistics.supportCalls=statistics.supportCalls+normalStatistics.support;
   if ~isfinite(candidateGap),break;end
   if ~isempty(geometryGroup.n)&&any(vecnorm(geometryGroup.n-normal,2,2)<1e-9 & abs(geometryGroup.eta-eta)<1e-9),break;end
   geometryGroup.n(end+1,:)=normal;geometryGroup.eta(end+1,1)=eta;
   [distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient]=directionCoefficients(geometryGroup,resources,certificate);covered=gate(distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient);if covered,break;end
   [groupMargin,worstCompactTimePoint]=score(distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient);if candidateGap<0&&it>1,break;end
  end
 end
 certificate.groups{j}=geometryGroup;
 if ~covered,certified=false;margin=min(margin,groupMargin);end
end
if certified,margin=0;end % acceptance is Boolean; this is not a quantitative margin
 function pass=gate(distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient)
  statistics.coverCalls=statistics.coverCalls+1;pass=coversTimeInterval([distanceCoefficient;distanceCoefficient],[velocityCoefficient-resourceCoefficient*resources.P;velocityCoefficient],[accelerationCoefficient;accelerationCoefficient-resourceCoefficient*resources.R],inf,0);
 end
 function [worstGap,worstTime]=score(distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient)
  statistics.envelopeCalls=statistics.envelopeCalls+1;[worstGap,worstTime]=worstCompactTime(distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient,resources);
 end
end

function [distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient]=directionCoefficients(geometryGroup,resources,certificate)
normals=geometryGroup.n;resourceCoefficient=certificate.referenceThrust/certificate.totalMass*directionResource(normals,certificate);distanceCoefficient=normals*(resources.p-geometryGroup.o)-shapeSupportBound(geometryGroup,certificate.referenceThrustDirection,resources.Z,certificate)-certificate.geometryTolerance;velocityCoefficient=normals*resources.v;accelerationCoefficient=certificate.referenceThrust/certificate.totalMass*(normals*certificate.referenceThrustDirection)-certificate.gravity*normals(:,3);
end

function [worstGap,worstTime]=worstCompactTime(distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient,resources)
if isempty(distanceCoefficient),worstGap=-inf;worstTime=0;return;end
constantTerms=[distanceCoefficient;distanceCoefficient];linearTerms=[velocityCoefficient-resourceCoefficient*resources.P;velocityCoefficient]-2*constantTerms;quadraticTerms=constantTerms-[velocityCoefficient-resourceCoefficient*resources.P;velocityCoefficient]+.5*[accelerationCoefficient;accelerationCoefficient-resourceCoefficient*resources.R];
[i,j]=find(tril(true(numel(constantTerms)),-1));quadraticDifference=quadraticTerms(i)-quadraticTerms(j);linearDifference=linearTerms(i)-linearTerms(j);constantDifference=constantTerms(i)-constantTerms(j);
linearMask=quadraticDifference==0&linearDifference~=0;quadraticMask=quadraticDifference~=0;discriminant=linearDifference.^2-4*quadraticDifference.*constantDifference;doubleRootMask=quadraticMask&discriminant==0;positiveDiscriminantMask=quadraticMask&discriminant>0&isfinite(discriminant);
quadraticPositive=quadraticDifference(positiveDiscriminantMask);linearPositive=linearDifference(positiveDiscriminantMask);constantPositive=constantDifference(positiveDiscriminantMask);linearSign=ones(size(linearPositive));linearSign(linearPositive<0)=-1;stableNumerator=-.5*(linearPositive+linearSign.*sqrt(discriminant(positiveDiscriminantMask)));nonzeroNumerator=stableNumerator~=0;
if any(~nonzeroNumerator),[worstGap,worstTime]=worstCompactTimeScalar(distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient,resources);return;end
stationaryMask=quadraticTerms~=0;candidateTimes=[0;1;-linearTerms(stationaryMask)./(2*quadraticTerms(stationaryMask));-constantDifference(linearMask)./linearDifference(linearMask);-linearDifference(doubleRootMask)./(2*quadraticDifference(doubleRootMask));stableNumerator(nonzeroNumerator)./quadraticPositive(nonzeroNumerator);constantPositive(nonzeroNumerator)./stableNumerator(nonzeroNumerator)];
candidateTimes=candidateTimes(isfinite(candidateTimes)&candidateTimes>=0&candidateTimes<=1);[worstGap,k]=min(max(quadraticTerms.*candidateTimes'.^2+linearTerms.*candidateTimes'+constantTerms,[],1));worstTime=candidateTimes(k);
end

function [worstGap,worstTime]=worstCompactTimeScalar(distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient,resources)
% Compact time exact-real lower envelope: endpoints, stationary points and
% pairwise intersections. Time scale is 1 second. No fixed time grid.
if isempty(distanceCoefficient),worstGap=-inf;worstTime=0;return;end
constantTerms=[distanceCoefficient;distanceCoefficient];linearTerms=[velocityCoefficient-resourceCoefficient*resources.P;velocityCoefficient]-2*constantTerms;quadraticTerms=constantTerms-[velocityCoefficient-resourceCoefficient*resources.P;velocityCoefficient]+.5*[accelerationCoefficient;accelerationCoefficient-resourceCoefficient*resources.R];candidateTimes=[0;1];
for i=1:numel(constantTerms)
 if quadraticTerms(i)~=0,candidateTimes(end+1,1)=-linearTerms(i)/(2*quadraticTerms(i));end
 for j=1:i-1,candidateTimes=[candidateTimes;quadraticRoots(quadraticTerms(i)-quadraticTerms(j),linearTerms(i)-linearTerms(j),constantTerms(i)-constantTerms(j))];end
end
candidateTimes=candidateTimes(isfinite(candidateTimes)&candidateTimes>=0&candidateTimes<=1);[worstGap,i]=min(max(quadraticTerms.*candidateTimes'.^2+linearTerms.*candidateTimes'+constantTerms,[],1));worstTime=candidateTimes(i);
end

function [normal,eta,bestGap,statistics]=proposeNormal(geometryGroup,resources,certificate,compactTime,cfg)
% Convex support-point separation at ONE compact time, no generic optimizer.
% For fixed eta the cap is a support function of a convex hull; FW iterates
% are feasible points of that hull. Only positive gap is a certificate.
statistics=struct('direct',0,'solves',0,'calls',0,'support',0);
positionWeight=(1-compactTime)^2;compactPosition=(resources.p-geometryGroup.o)*positionWeight+resources.v*compactTime*(1-compactTime)+.5*(certificate.referenceThrust/certificate.totalMass*certificate.referenceThrustDirection-certificate.gravity*[0;0;1])*compactTime^2;
resourceRadius=certificate.referenceThrust/certificate.totalMass*min(.5*resources.R*compactTime^2,resources.P*compactTime*(1-compactTime));referenceAxis=certificate.referenceThrustDirection;
% Include the original component center, not the COM alone.
initialDirection=compactPosition+positionWeight*(geometryGroup.part(1)-certificate.loadToComOffset)*referenceAxis;
if norm(initialDirection)==0,initialDirection=compactPosition;end;if norm(initialDirection)==0,initialDirection=referenceAxis;end
normal=initialDirection'/norm(initialDirection);eta=proposePWWeight(geometryGroup,resources,certificate,normal);bestGap=compactGap(normal,eta,geometryGroup,resources,certificate,compactTime);
if bestGap>0,statistics.direct=1;return;end
% q=-b belongs to the certified cone; cap >= its spherical inner support.
% This bound only rejects a proof parameter at this time, never a physical state.
upper=norm(initialDirection)-positionWeight*(sqrt(geometryGroup.part(2))+geometryGroup.rmin+certificate.clearanceM+certificate.geometryTolerance);
if upper<0,return;end
% eta held fixed in each convex hull iteration. A second eta is proposed
% analytically from the best direction; each accepted row is still verified.
for pass=1:1+(certificate.geometryMode==2)
 trialWeight=proposePWWeight(geometryGroup,resources,certificate,normal);trialNormal=normal';hullPoint=compactSupportPoint(geometryGroup,resources,certificate,trialNormal,trialWeight,positionWeight,resourceRadius);statistics.support=statistics.support+1;
 for it=1:cfg.supportPointIterations
  separationVector=compactPosition-hullPoint;separationNorm=norm(separationVector);if separationNorm==0,break;end;trialNormal=separationVector/separationNorm;
  supportPoint=compactSupportPoint(geometryGroup,resources,certificate,trialNormal,trialWeight,positionWeight,resourceRadius);statistics.support=statistics.support+1;
  trialGap=compactGap(trialNormal',trialWeight,geometryGroup,resources,certificate,compactTime);if trialGap>bestGap,normal=trialNormal';eta=trialWeight;bestGap=trialGap;end
  if bestGap>0,return;end
  searchDirection=supportPoint-hullPoint;directionNormSquared=searchDirection'*searchDirection;if directionNormSquared==0,break;end
  stepLength=max(0,min(1,(separationVector'*searchDirection)/directionNormSquared));if stepLength==0,break;end;hullPoint=hullPoint+stepLength*searchDirection;
 end
end
end

function eta=proposePWWeight(geometryGroup,resources,certificate,normal)
eta=.5;if certificate.geometryMode~=2,return;end
[projectionLower,projectionUpper]=coneProjectionEndpoints(normal',certificate.referenceThrustDirection,resources.Z);partSupportSquared=geometryGroup.part(2)+geometryGroup.part(3)*max(projectionLower^2,projectionUpper^2);obstacleSupportSquared=normal*geometryGroup.Qo*normal';eta=sqrt(partSupportSquared)/(sqrt(partSupportSquared)+sqrt(obstacleSupportSquared));
end

function [projectionLower,projectionUpper]=coneProjectionEndpoints(normal,referenceAxis,coneRadius)
coneCosine=max(-1,min(1,1-coneRadius^2/2));centerProjection=max(-1,min(1,-normal'*referenceAxis));projectionSpread=sqrt(max(0,(1-centerProjection^2)*(1-coneCosine^2)));projectionLower=centerProjection*coneCosine-projectionSpread;projectionUpper=centerProjection*coneCosine+projectionSpread;if -centerProjection>=coneCosine,projectionLower=-1;end;if centerProjection>=coneCosine,projectionUpper=1;end;projectionLower=max(-1,min(1,projectionLower));projectionUpper=max(-1,min(1,projectionUpper));
end

function supportPoint=compactSupportPoint(geometryGroup,resources,certificate,normal,eta,positionWeight,resourceRadius)
% Exact-real support point of the compact Minkowski body, fixed eta.
referenceAxis=certificate.referenceThrustDirection;partShape=geometryGroup.part;[projectionLower,projectionUpper]=coneProjectionEndpoints(normal,referenceAxis,resources.Z);trialGroup=geometryGroup;trialGroup.n=normal';trialGroup.eta=eta;
if shapeSupportAtProjection(trialGroup,projectionLower,certificate)>shapeSupportAtProjection(trialGroup,projectionUpper,certificate),chosenProjection=projectionLower;else,chosenProjection=projectionUpper;end
coneCosine=max(-1,min(1,1-resources.Z^2/2));coneAxis=-referenceAxis;tangentDirection=coneAxis-normal*(normal'*coneAxis);
if norm(tangentDirection)<=32*eps,[~,ii]=min(abs(normal));tangentDirection=zeros(3,1);tangentDirection(ii)=1;tangentDirection=tangentDirection-normal*(normal'*tangentDirection);end;tangentDirection=tangentDirection/norm(tangentDirection);
cableDirection=chosenProjection*normal+sqrt(max(0,1-chosenProjection^2))*tangentDirection; % maximizes p dot q at selected projection
partShapeTimesNormal=partShape(2)*normal+partShape(3)*cableDirection*(cableDirection'*normal);obstacleShapeTimesNormal=geometryGroup.Qo*normal;
if certificate.geometryMode==1,shape=partShapeTimesNormal/sqrt(normal'*partShapeTimesNormal)+obstacleShapeTimesNormal/sqrt(normal'*obstacleShapeTimesNormal);else,combinedShapeTimesNormal=partShapeTimesNormal/eta+obstacleShapeTimesNormal/(1-eta);shape=combinedShapeTimesNormal/sqrt(normal'*combinedShapeTimesNormal);end
perpendicularDirection=normal-referenceAxis*(referenceAxis'*normal);if norm(perpendicularDirection)>0,perpendicularDirection=perpendicularDirection/norm(perpendicularDirection);else,perpendicularDirection=zeros(3,1);end
% For n parallel to b, zero is an admissible support point of the disk.
supportPoint=positionWeight*((partShape(1)-certificate.loadToComOffset)*cableDirection+shape+(certificate.clearanceM+certificate.geometryTolerance)*normal)+resourceRadius*(perpendicularDirection+sign(normal'*referenceAxis)*certificate.attitudeAngleBound/2*referenceAxis);
end

function gap=compactGap(normal,eta,geometryGroup,resources,certificate,compactTime)
trialGroup=geometryGroup;trialGroup.n=normal;trialGroup.eta=eta;[distanceCoefficient,velocityCoefficient,accelerationCoefficient,resourceCoefficient]=directionCoefficients(trialGroup,resources,certificate);gap=distanceCoefficient*(1-compactTime)^2+velocityCoefficient*compactTime*(1-compactTime)+.5*accelerationCoefficient*compactTime^2-resourceCoefficient*min(.5*resources.R*compactTime^2,resources.P*compactTime*(1-compactTime));
end

function [obstacles,ids]=readSnapshot(observedWorld,previousObstacles,previousIds)
% Current sensor result only; no persistent obstacle map. Full object parts
% returned by the sensor are kept. Object name alone is NOT a part ID.
assert(isstruct(observedWorld)&&isfield(observedWorld,'parts')&&isstruct(observedWorld.parts),'CBFJointZOH:Snapshot');
if isfield(observedWorld,'dynamicIndices'),assert(isempty(observedWorld.dynamicIndices),'CBFJointZOH:StaticOnly');end
obstacles=cell(1,numel(observedWorld.parts));ids=obstacles;names=obstacles;
for i=1:numel(observedWorld.parts)
 observedPart=observedWorld.parts(i);names{i}=char(observedPart.obstacleName);id=sprintf('%s#%d',names{i},nnz(strcmp(names(1:i),names{i})));
 if strcmp(observedPart.kind,'sphere'),semiAxes=repmat(observedPart.params.radius,3,1);else,assert(strcmp(observedPart.kind,'ellipsoid'),'CBFJointZOH:Shape');semiAxes=observedPart.params.axes(:);end
 if strcmp(observedPart.kind,'sphere'),orientation=eye(3);else,orientation=observedPart.R;end
 assert(numel(semiAxes)==3&&all(isfinite(semiAxes)&semiAxes>0)&&numel(observedPart.center)==3&&all(isfinite(observedPart.center(:)))&&isequal(size(orientation),[3 3])&&all(isfinite(orientation(:)))&&norm(orientation'*orientation-eye(3),'fro')<1e-6&&det(orientation)>0,'CBFJointZOH:ObstacleGeometry');
 obstacle=struct('o',observedPart.center(:),'R',orientation,'axes',semiAxes,'amin',min(semiAxes));matchingIndex=find(strcmp(previousIds,id),1);
 if ~isempty(matchingIndex),assert(isequal(previousObstacles{matchingIndex},obstacle),'CBFJointZOH:StaticSnapshotChanged');end
 obstacles{i}=obstacle;ids{i}=id;
end
[ids,matchingIndex]=sort(ids);obstacles=obstacles(matchingIndex);
end

function [contained,sweepRadius]=sensorSweep(stateVector,appliedInput,context,sensorCenter,sensorRadius)
% Sufficient whole-hold containment in the current observed-free sensor ball.
% qdot=wL x q, |wLdot|<=T/mu; pCOMddot=T/M*b-g*e3.
% Does not assert any next-map membership. Exact-real arithmetic only.
physical=physicalState(stateVector,context);samplePeriod=context.samplePeriod;thrust=appliedInput(1);cableDirection=stateVector(14:16);initialComPosition=physical.p;
comTravelBound=norm(physical.v)*samplePeriod+.5*(thrust/context.totalMass+context.gravity)*samplePeriod^2;cableTravelBound=min(2,samplePeriod*norm(stateVector(17:19))+.5*thrust/context.massLengthProduct*samplePeriod^2);
sweepRadius=0;for i=1:size(context.componentShapes,1),partShape=context.componentShapes(i,:);partCenter=initialComPosition+(context.loadToComOffset-partShape(1))*cableDirection;sweepRadius=max(sweepRadius,norm(partCenter-sensorCenter)+comTravelBound+abs(context.loadToComOffset-partShape(1))*cableTravelBound+sqrt(partShape(2)+partShape(3))+context.clearanceM);end
contained=isfinite(sweepRadius)&&sweepRadius<sensorRadius;
end

function rotationVector=rotationError(referenceQuaternion,currentQuaternion)
relativeQuaternion=quaternionProduct([referenceQuaternion(1);-referenceQuaternion(2:4)],currentQuaternion);if relativeQuaternion(1)<0,relativeQuaternion=-relativeQuaternion;end;vectorNorm=norm(relativeQuaternion(2:4));if vectorNorm==0,rotationVector=zeros(3,1);else,rotationVector=2*atan2(vectorNorm,relativeQuaternion(1))/vectorNorm*relativeQuaternion(2:4);end
end

function resources=certificateState(stateVector,certificate)
resources=physicalState(stateVector,certificate);resources.e=rotationError(certificate.referenceQuaternion,stateVector(1:4));resources.vr=resources.w+certificate.attitudeFeedbackGain*resources.e;resources.r=[norm(resources.e);norm(resources.vr)/certificate.attitudeFeedbackGain];cableDirection=stateVector(14:16);cableDirectionRate=cross(stateVector(17:19),cableDirection);resources.z=sqrt(sum((cableDirection+certificate.referenceThrustDirection).^2)+certificate.massLengthProduct/certificate.referenceThrust*(cableDirectionRate'*cableDirectionRate));resources.P=certificate.integratedResourceWeights*resources.r;resources.R=certificate.rateResourceWeights*resources.r;resources.Z=resources.z+sqrt(certificate.referenceThrust/certificate.massLengthProduct)*resources.P;
end

function backupInput=witnessInput(stateVector,certificate),backupInput=[certificate.referenceThrust;witnessTorque(stateVector,certificate)];end

function backupTorque=witnessTorque(stateVector,certificate),bodyAngularRate=stateVector(5:7);rotationVector=rotationError(certificate.referenceQuaternion,stateVector(1:4));backupTorque=cross(bodyAngularRate,certificate.inertia.*bodyAngularRate)-certificate.inertia.*(bodyAngularRate+certificate.attitudeFeedbackGain*rotationVector)/certificate.samplePeriod;end

function directionalResource=directionResource(normals,certificate),referenceAxis=certificate.referenceThrustDirection;axisProjection=normals*referenceAxis;directionalResource=sqrt(max(0,1-axisProjection.^2))+abs(axisProjection)*certificate.attitudeAngleBound/2;end

function resourceSlacks=resourceMargins(resources,certificate),resourceSlacks=[certificate.attitudeResourceRadius-resources.r;certificate.bodyTiltLimitRad-certificate.referenceTiltAngle-certificate.attitudeAngleBound;2-resources.Z;certificate.cableTiltLimitRad-certificate.referenceTiltAngle-2*asin(max(0,min(1,resources.Z/2)))];end

function member=isMember(stateVector,certificate)
% Exact-real certificate membership; numerical roots not outward rounded.
member=false;if ~isfield(certificate,'isValid')||~certificate.isValid||any(~isfinite(stateVector)),return;end
resources=certificateState(stateVector,certificate);resourceSlacks=resourceMargins(resources,certificate);if any(~isfinite(resourceSlacks)|resourceSlacks<0),return;end
for j=1:numel(certificate.groups),geometryGroup=certificate.groups{j};normals=geometryGroup.n;resourceCoefficient=certificate.referenceThrust/certificate.totalMass*directionResource(normals,certificate);distanceCoefficient=normals*(resources.p-geometryGroup.o)-shapeSupportBound(geometryGroup,certificate.referenceThrustDirection,resources.Z,certificate)-certificate.geometryTolerance;velocityCoefficient=normals*resources.v;accelerationCoefficient=certificate.referenceThrust/certificate.totalMass*(normals*certificate.referenceThrustDirection)-certificate.gravity*normals(:,3);if ~coversTimeInterval([distanceCoefficient;distanceCoefficient],[velocityCoefficient-resourceCoefficient*resources.P;velocityCoefficient],[accelerationCoefficient;accelerationCoefficient-resourceCoefficient*resources.R],inf,0),return;end,end
member=true;
end

function certified=referenceInputBox(stateVector,inputLower,inputUpper,certificate)
% Whole-input-box proof: nonlinear gyro error, SO(3) log, cable energy,
% and unchanged physical shape constraints. No future input search.
certified=false;if ~isfield(certificate,'isValid')||~certificate.isValid||any(~isfinite([stateVector;inputLower;inputUpper]))||any(inputLower>inputUpper|inputLower<certificate.inputLowerBound|inputUpper>certificate.inputUpperBound),return;end
resources=certificateState(stateVector,certificate);samplePeriod=certificate.samplePeriod;feedbackGain=certificate.attitudeFeedbackGain;gyroAcceleration=-cross(resources.w,certificate.inertia.*resources.w)./certificate.inertia;accelerationLower=inputLower(2:4)./certificate.inertia+gyroAcceleration;accelerationUpper=inputUpper(2:4)./certificate.inertia+gyroAcceleration;
boxNormBound=@(stateVector,y)norm(max(abs(stateVector),abs(y)));accelerationNorm=boxNormBound(accelerationLower,accelerationUpper);rateResidualNorm=boxNormBound(resources.vr+samplePeriod*accelerationLower,resources.vr+samplePeriod*accelerationUpper);rateErrorBound=certificate.gyroLipschitzBound*accelerationNorm*samplePeriod^2/(2*certificate.gyroDenominator);integratedErrorBound=certificate.gyroLipschitzBound*accelerationNorm*samplePeriod^3/(6*certificate.gyroDenominator);angleIncrementBound=samplePeriod/2*(feedbackGain*resources.r(2)+rateResidualNorm)+integratedErrorBound;angleBound=resources.r(1)+angleIncrementBound;
if max(norm(resources.w),boxNormBound(resources.w+samplePeriod*accelerationLower,resources.w+samplePeriod*accelerationUpper))+rateErrorBound>=certificate.angularRateBound||angleBound>certificate.attitudeAngleBound||certificate.referenceTiltAngle+certificate.attitudeAngleBound>certificate.bodyTiltLimitRad,return;end
nextResources=[(1-feedbackGain*samplePeriod)*resources.r(1)+angleIncrementBound;rateResidualNorm/feedbackGain+feedbackGain*samplePeriod*resources.r(1)+certificate.rotationLogLipschitzBound*angleIncrementBound+rateErrorBound/feedbackGain];if any(nextResources>certificate.attitudeResourceRadius),return;end
nextIntegralResource=certificate.integratedResourceWeights*nextResources;nextRateResource=certificate.rateResourceWeights*nextResources;nextCableEnergyRadius=resources.z+sqrt(certificate.referenceThrust/certificate.massLengthProduct)*samplePeriod*(max(abs([inputLower(1),inputUpper(1)]/certificate.referenceThrust-1))+inputUpper(1)/certificate.referenceThrust*angleBound);nextConeRadius=nextCableEnergyRadius+sqrt(certificate.referenceThrust/certificate.massLengthProduct)*nextIntegralResource;
if nextConeRadius>2||certificate.referenceTiltAngle+2*asin(nextConeRadius/2)>certificate.cableTiltLimitRad,return;end
for j=1:numel(certificate.groups)
 geometryGroup=certificate.groups{j};normals=geometryGroup.n;resourceCoefficient=directionResource(normals,certificate);distanceCoefficient=normals*(resources.p-geometryGroup.o)-shapeSupportBound(geometryGroup,certificate.referenceThrustDirection,nextConeRadius,certificate)-certificate.geometryTolerance;velocityCoefficient=normals*resources.v;thrustProjectionLower=normals*certificate.referenceThrustDirection-resourceCoefficient*angleBound;
 accelerationLowerBound=min(inputLower(1)*thrustProjectionLower,inputUpper(1)*thrustProjectionLower)/certificate.totalMass-certificate.gravity*normals(:,3);referenceAcceleration=certificate.referenceThrust/certificate.totalMass*(normals*certificate.referenceThrustDirection)-certificate.gravity*normals(:,3);resourceCoefficient=certificate.referenceThrust/certificate.totalMass*resourceCoefficient;
 if ~coversTimeInterval(distanceCoefficient,velocityCoefficient,accelerationLowerBound,samplePeriod,0),return;end
 nextDistanceLower=distanceCoefficient+velocityCoefficient*samplePeriod+.5*accelerationLowerBound*samplePeriod^2;nextVelocityLower=velocityCoefficient+accelerationLowerBound*samplePeriod;if ~coversTimeInterval([nextDistanceLower;nextDistanceLower],[nextVelocityLower-resourceCoefficient*nextIntegralResource;nextVelocityLower],[referenceAcceleration;referenceAcceleration-resourceCoefficient*nextRateResource],inf,0),return;end
end
certified=true;
end

function boxContext=prepareInputBox(stateVector,certificate)
boxContext.a=certificateState(stateVector,certificate);boxContext.groups=cell(size(certificate.groups));
for j=1:numel(certificate.groups)
 geometryGroup=certificate.groups{j};normals=geometryGroup.n;axisProjection=normals*certificate.referenceThrustDirection;
 boxContext.groups{j}=struct('c',directionResource(normals,certificate),'d',normals*(boxContext.a.p-geometryGroup.o),'v',normals*boxContext.a.v,'nb',axisProjection,'A',certificate.referenceThrust/certificate.totalMass*axisProjection-certificate.gravity*normals(:,3));
end
end

function certified=certifyInputBox(stateVector,inputLower,inputUpper,certificate,boxContext)
% Whole-input-box proof: nonlinear gyro error, SO(3) log, cable energy,
% and unchanged physical shape constraints. No future input search.
certified=false;if ~isfield(certificate,'isValid')||~certificate.isValid||any(~isfinite([stateVector;inputLower;inputUpper]))||any(inputLower>inputUpper|inputLower<certificate.inputLowerBound|inputUpper>certificate.inputUpperBound),return;end
resources=boxContext.a;samplePeriod=certificate.samplePeriod;feedbackGain=certificate.attitudeFeedbackGain;gyroAcceleration=-cross(resources.w,certificate.inertia.*resources.w)./certificate.inertia;accelerationLower=inputLower(2:4)./certificate.inertia+gyroAcceleration;accelerationUpper=inputUpper(2:4)./certificate.inertia+gyroAcceleration;
boxNormBound=@(stateVector,y)norm(max(abs(stateVector),abs(y)));accelerationNorm=boxNormBound(accelerationLower,accelerationUpper);rateResidualNorm=boxNormBound(resources.vr+samplePeriod*accelerationLower,resources.vr+samplePeriod*accelerationUpper);rateErrorBound=certificate.gyroLipschitzBound*accelerationNorm*samplePeriod^2/(2*certificate.gyroDenominator);integratedErrorBound=certificate.gyroLipschitzBound*accelerationNorm*samplePeriod^3/(6*certificate.gyroDenominator);angleIncrementBound=samplePeriod/2*(feedbackGain*resources.r(2)+rateResidualNorm)+integratedErrorBound;angleBound=resources.r(1)+angleIncrementBound;
if max(norm(resources.w),boxNormBound(resources.w+samplePeriod*accelerationLower,resources.w+samplePeriod*accelerationUpper))+rateErrorBound>=certificate.angularRateBound||angleBound>certificate.attitudeAngleBound||certificate.referenceTiltAngle+certificate.attitudeAngleBound>certificate.bodyTiltLimitRad,return;end
nextResources=[(1-feedbackGain*samplePeriod)*resources.r(1)+angleIncrementBound;rateResidualNorm/feedbackGain+feedbackGain*samplePeriod*resources.r(1)+certificate.rotationLogLipschitzBound*angleIncrementBound+rateErrorBound/feedbackGain];if any(nextResources>certificate.attitudeResourceRadius),return;end
nextIntegralResource=certificate.integratedResourceWeights*nextResources;nextRateResource=certificate.rateResourceWeights*nextResources;nextCableEnergyRadius=resources.z+sqrt(certificate.referenceThrust/certificate.massLengthProduct)*samplePeriod*(max(abs([inputLower(1),inputUpper(1)]/certificate.referenceThrust-1))+inputUpper(1)/certificate.referenceThrust*angleBound);nextConeRadius=nextCableEnergyRadius+sqrt(certificate.referenceThrust/certificate.massLengthProduct)*nextIntegralResource;
if nextConeRadius>2||certificate.referenceTiltAngle+2*asin(nextConeRadius/2)>certificate.cableTiltLimitRad,return;end
for j=1:numel(certificate.groups)
 geometryGroup=certificate.groups{j};groupContext=boxContext.groups{j};normals=geometryGroup.n;resourceCoefficient=groupContext.c;distanceCoefficient=groupContext.d-shapeSupportBound(geometryGroup,certificate.referenceThrustDirection,nextConeRadius,certificate)-certificate.geometryTolerance;velocityCoefficient=groupContext.v;thrustProjectionLower=groupContext.nb-resourceCoefficient*angleBound;
 accelerationLowerBound=min(inputLower(1)*thrustProjectionLower,inputUpper(1)*thrustProjectionLower)/certificate.totalMass-certificate.gravity*normals(:,3);referenceAcceleration=groupContext.A;resourceCoefficient=certificate.referenceThrust/certificate.totalMass*resourceCoefficient;
 if ~coversTimeInterval(distanceCoefficient,velocityCoefficient,accelerationLowerBound,samplePeriod,0),return;end
 nextDistanceLower=distanceCoefficient+velocityCoefficient*samplePeriod+.5*accelerationLowerBound*samplePeriod^2;nextVelocityLower=velocityCoefficient+accelerationLowerBound*samplePeriod;if ~coversTimeInterval([nextDistanceLower;nextDistanceLower],[nextVelocityLower-resourceCoefficient*nextIntegralResource;nextVelocityLower],[referenceAcceleration;referenceAcceleration-resourceCoefficient*nextRateResource],inf,0),return;end
end
certified=true;
end

function [selectedInput,certificate,diagnostics]=chooseCurrentInput(stateVector,nominalInput,admittedCertificate,context,obstacles,unusedOptions,method,hlcGains,referenceJet,cfg) %#ok<INUSD>
% One certified set, one current-input optimization. The target proof is
% held between current sensor snapshot changes. No future input sequence or mode switch.
setupStart=tic;certificate=admittedCertificate;selectedInput=[];diagnostics=struct('updated',false,'fallback',false,'solved',false,'cost',nan,'margin',nan,'setupMs',0,'solveMs',0,'verifyMs',0,'evals',0,'exitflag',nan,'objective',nan,'polyError',nan,'alpha',0,'route',0,'d1Iters',0,'d1Evals',0,'d1PolyMs',0,'d1OptMs',0,'d1Initial',nan,'boxAudit',nan,'L',[],'R',[]);
inputMidpoint=(context.inputLowerBound+context.inputUpperBound)/2;inputHalfRange=(context.inputUpperBound-context.inputLowerBound)/2;normalizedNominal=(nominalInput-inputMidpoint)./inputHalfRange;
% Private call: step has already checked membership or completed admission.
backupInput=witnessInput(stateVector,certificate);if any(~isfinite(backupInput)|backupInput<context.inputLowerBound|backupInput>context.inputUpperBound),return;end;normalizedBackup=(backupInput-inputMidpoint)./inputHalfRange;clippedNominal=min(context.inputUpperBound,max(context.inputLowerBound,nominalInput));boxContext=prepareInputBox(stateVector,certificate);
if method==1||all(abs(normalizedNominal)<=1)
 diagnostics.evals=diagnostics.evals+1;if certifyInputBox(stateVector,clippedNominal,clippedNominal,certificate,boxContext),diagnostics.L=clippedNominal;diagnostics.R=clippedNominal;selectedInput=clippedNominal;diagnostics.route=1;diagnostics.cost=sum(((selectedInput-nominalInput)./inputHalfRange).^2);diagnostics.objective=diagnostics.cost;diagnostics.setupMs=1000*toc(setupStart);return;end
end
% Retain theorem witness as feasible even if conservative box gate rejects
% the degenerate box. No safety slack or elapsed-time termination.
acceptedExpansion=0;rejectedExpansion=1;certifiedLower=backupInput;certifiedUpper=backupInput;for j=1:cfg.inputBoxSearchSteps,if j==1,trialExpansion=1;else,trialExpansion=(acceptedExpansion+rejectedExpansion)/2;end;trialLower=(1-trialExpansion)*backupInput+trialExpansion*context.inputLowerBound;trialUpper=(1-trialExpansion)*backupInput+trialExpansion*context.inputUpperBound;diagnostics.evals=diagnostics.evals+1;if certifyInputBox(stateVector,trialLower,trialUpper,certificate,boxContext),acceptedExpansion=trialExpansion;certifiedLower=trialLower;certifiedUpper=trialUpper;if trialExpansion==1,break;end;else,rejectedExpansion=trialExpansion;end,end
diagnostics.alpha=acceptedExpansion;if acceptedExpansion>0,diagnostics.L=certifiedLower;diagnostics.R=certifiedUpper;end;diagnostics.setupMs=1000*toc(setupStart);solveStart=tic;selectedInput=backupInput;diagnostics.route=3;
if acceptedExpansion>0
 normalizedLower=(certifiedLower-inputMidpoint)./inputHalfRange;normalizedUpper=(certifiedUpper-inputMidpoint)./inputHalfRange;normalizedInput=min(normalizedUpper,max(normalizedLower,normalizedNominal));
 if method==1,selectedInput=min(certifiedUpper,max(certifiedLower,nominalInput));diagnostics.objective=sum(((selectedInput-nominalInput)./inputHalfRange).^2);diagnostics.route=2;
 else
  polynomialStart=tic;residualPolynomial=CBF_REAL_JOINT_ZOH_HLC_RESIDUAL_POLYNOMIAL(stateVector,nominalInput,context,hlcGains,referenceJet);if ~isempty(cfg.hlcResidualScale),residualPolynomial.scale=cfg.hlcResidualScale(:);end;diagnostics.d1PolyMs=1000*toc(polynomialStart);
  if numel(residualPolynomial.scale)==4&&all(isfinite(residualPolynomial.scale)&residualPolynomial.scale>0)&&all(isfinite([residualPolynomial.coeff(:);residualPolynomial.raw]))
   [backupResidual,~]=res(normalizedBackup);[initialResidual,~]=res(normalizedInput);diagnostics.d1Initial=min(sum(backupResidual.^2),sum(initialResidual.^2));if sum(backupResidual.^2)<sum(initialResidual.^2),normalizedInput=normalizedBackup;end;diagnostics.solved=true;optimizationStart=tic;
    [normalizedInput,diagnostics.exitflag,diagnostics.d1Iters,diagnostics.d1Evals]=projectedGaussNewton(@res,normalizedInput,normalizedLower,normalizedUpper,cfg.hlcResidualOptimizationSteps,cfg.hlcResidualBacktrackingSteps);
   diagnostics.d1OptMs=1000*toc(optimizationStart);selectedInput=min(certifiedUpper,max(certifiedLower,inputMidpoint+inputHalfRange.*normalizedInput));diagnostics.objective=sum(res((selectedInput-inputMidpoint)./inputHalfRange).^2);if ~isfinite(diagnostics.objective)||diagnostics.objective>sum(backupResidual.^2),selectedInput=backupInput;diagnostics.objective=sum(backupResidual.^2);diagnostics.route=3;else,diagnostics.route=2;end
  end
 end
end
diagnostics.solveMs=1000*toc(solveStart);verificationStart=tic;if any(~isfinite(selectedInput)|selectedInput<context.inputLowerBound|selectedInput>context.inputUpperBound|selectedInput<certifiedLower|selectedInput>certifiedUpper),selectedInput=[];return;end;diagnostics.cost=sum(((selectedInput-nominalInput)./inputHalfRange).^2);diagnostics.fallback=isequal(selectedInput,backupInput);diagnostics.verifyMs=1000*toc(verificationStart);
 function [residual,residualJacobian]=res(normalizedInput),[basis,basisJacobian]=basisGradient(normalizedInput);residual=[(residualPolynomial.coeff*basis-residualPolynomial.raw)./residualPolynomial.scale;sqrt(cfg.hlcResidualRegularization)*(normalizedInput-normalizedNominal)];residualJacobian=[(residualPolynomial.coeff*basisJacobian)./residualPolynomial.scale;sqrt(cfg.hlcResidualRegularization)*eye(4)];end
end

function [normalizedInput,flag,iters,evals]=projectedGaussNewton(residualFunction,normalizedInput,lowerBound,upperBound,maxSteps,maxBacktracks)
% A bounded numerical optimizer, not the safety proof. Each iterate is in
% the already certified box. Keep best monotone iterate, including start.
normalizedInput=min(upperBound,max(lowerBound,normalizedInput));[residual,jacobian]=residualFunction(normalizedInput);evals=1;iters=0;flag=0;objectiveValue=residual'*residual;
if ~isfinite(objectiveValue)||any(~isfinite(jacobian(:))),flag=-2;return;end
for k=1:maxSteps
 gradient=jacobian'*residual;gaussNewtonMatrix=jacobian'*jacobian;scale=max(1,max(diag(gaussNewtonMatrix)));if any(~isfinite([gradient;gaussNewtonMatrix(:);scale])),flag=-2;return;end
 projectedGradient=normalizedInput-min(upperBound,max(lowerBound,normalizedInput-gradient/scale));if norm(projectedGradient,inf)<=1e-8,flag=1;return;end
 freeVariables=(upperBound>lowerBound)&~((normalizedInput<=lowerBound&gradient>=0)|(normalizedInput>=upperBound&gradient<=0));searchDirection=zeros(size(normalizedInput));
 if any(freeVariables),searchDirection(freeVariables)=-(gaussNewtonMatrix(freeVariables,freeVariables)+1e-8*scale*eye(nnz(freeVariables)))\gradient(freeVariables);end
 iters=k;accepted=false;
 for kind=1:2
  if kind==2,searchDirection=-gradient/scale;end
  for j=0:maxBacktracks-1
   trialInput=min(upperBound,max(lowerBound,normalizedInput+2^(-j)*searchDirection));if isequal(trialInput,normalizedInput)||any(~isfinite(trialInput)),continue;end
   [trialResidual,trialJacobian]=residualFunction(trialInput);evals=evals+1;trialObjective=trialResidual'*trialResidual;
   if isfinite(trialObjective)&&all(isfinite(trialJacobian(:)))&&trialObjective<objectiveValue,normalizedInput=trialInput;residual=trialResidual;jacobian=trialJacobian;objectiveValue=trialObjective;accepted=true;break;end
  end
  if accepted,break;end
 end
 if ~accepted,flag=2;return;end
end
end

function [basis,basisJacobian]=basisGradient(normalizedInput)
% Analytic monomial Jacobian: never finite-difference the D1 objective.
thrust=normalizedInput(1);torqueX=normalizedInput(2);torqueY=normalizedInput(3);torqueZ=normalizedInput(4);torqueBasis=[1;torqueX;torqueY;torqueZ;torqueX*torqueX;torqueY*torqueY;torqueZ*torqueZ;torqueX*torqueY;torqueX*torqueZ;torqueY*torqueZ];
torqueJacobian=[0 0 0;1 0 0;0 1 0;0 0 1;2*torqueX 0 0;0 2*torqueY 0;0 0 2*torqueZ;torqueY torqueX 0;torqueZ 0 torqueX;0 torqueZ torqueY];
basis=[torqueBasis;thrust*torqueBasis;thrust^2*torqueBasis;thrust^3*torqueBasis];basisJacobian=[zeros(10,1),torqueJacobian;torqueBasis,thrust*torqueJacobian;2*thrust*torqueBasis,thrust^2*torqueJacobian;3*thrust^2*torqueBasis,thrust^3*torqueJacobian];
end

