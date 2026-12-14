function result=CBF_REAL_JOINT_SAMPLED_DATA_SELFTEST()
% Offline adapter smoke test, not a flight proof. Regenerate from named sources.
folder=fileparts(mfilename('fullpath'));addpath(folder,fullfile(folder,'..','..','COMMON'),'-begin');
generate_CBF_REAL_JOINT_SAMPLED_DATA();addpath(fullfile(folder,'GENERATED'),'-begin');
pairRegression=CBF_REAL_JOINT_SD_FILTER('pair_regression');disp(pairRegression);
H=.025;A2=diag(1,1);B2=[0;1];A6=diag(ones(1,5),1);B6=[zeros(5,1);1];
F1=lqrd(A2,B2,diag([150,10]),.01,H);F2=lqrd(A6,B6,diag([100,150,100,10,1,.1]),.001,H);F4=lqrd(A2,B2,diag([10,1]),.01,H);
parameters=[.762;.02237568;.02985236;.0480374;9.81;.14;2;0;0];
state=[1;0;0;0;zeros(3,1);0;0;3;zeros(3,1);0;0;-1;zeros(3,1)];
reference=zeros(4,7);reference(3,1)=3;nominal=[(parameters(1)+parameters(6))*parameters(5);zeros(3,1)];
world=struct('parts',struct([]),'ground',struct('kind','halfspace','normal',[0;0;1],'point',[0;0;0]),'dynamicIndices',[]);
sensor=struct('centerTrue',[0;0;5],'radiusM',5,'currentOnly',true);
result=struct('method',{},'geometry',{},'step',{},'status',{},'elapsedMs',{});
for method=[1 4]
 for geometry=[1 2]
  settings=struct('samplePeriod',H,'inputSelectionMethod',method,'geometryMode',geometry,'bodyTiltLimitDeg',40,'cableTiltLimitDeg',60,'sensorRadiusM',5,'geometryOptions',struct('fullCableEllipsoid',true),'inputLowerBound',[0;-1;-1;-1],'inputUpperBound',[20;1;1;1],'hlcGains',struct('F1',F1,'F2',F2,'F3',F2,'F4',F4),'referenceJet',reference(:));
  context=CBF_REAL_JOINT_SD_FILTER('prepare',parameters,settings);
  assert(context.C.feasibleRefinementLimit==2&&abs(context.C.feasibleRefinementBudgetSeconds-.010)<1e-12,'CBFJointSD:RefinementSettings','Unexpected optional optimization budget.');
  if method==4&&geometry==1,disp(CBF_REAL_JOINT_SD_FILTER('residual_regression',context,state,reference(:)));end
  if method==1,disp(CBF_REAL_JOINT_SD_FILTER('admission_batch_regression',context,state));end
  assert(CBF_REAL_JOINT_SD_FILTER('runtime_regression',context,state,reference(:)),'CBFJointSD:RuntimeRegression','Exact runtime reuse regression failed.');
  disp(CBF_REAL_JOINT_SD_FILTER('direct_admission_regression',context,state,reference(:),nominal));
  % Independent conservative uncertainty gates (not used by the flight filter).
  e=[1e-4;1e-4;1e-4;1e-4;1e-4;1e-5];
  m=CBF_REAL_JOINT_SD_FILTER('robust_terminal_membership',state,context,e);
  h=CBF_REAL_JOINT_SD_FILTER('robust_terminal_hold',state,nominal,context,e);
  assert(m.robustMembershipSufficient&&h.commonInputSufficient,'CBFJointSD:RobustHover','Small-error hover sufficient tests failed.');
  assert(~m.robustRecursiveFeasibilityCertified&&~h.robustRecursiveFeasibilityCertified,'CBFJointSD:RobustScope','Recursive robustness must not be asserted.');
  % Unknown constant mass: hover proof thrust has reserve over this trial interval.
  mm=CBF_REAL_JOINT_SD_FILTER('unknown_mass_terminal',state,nominal,context,parameters(6)+[-.02;.02],zeros(6,1));
  assert(mm.membershipSufficient&&mm.commonInputSufficient&&mm.exactStateIntersectionMember,'CBFJointSD:MassHover','Unknown-mass hover sufficient test failed.');
  assert(~mm.robustForwardInvarianceCertified&&~mm.robustRecursiveFeasibilityCertified);
  % The interval may be entirely different from the nominal estimate.
  zz=CBF_REAL_JOINT_SD_FILTER('unknown_mass_terminal',state,nominal,context,parameters(6)+[.005;.01],zeros(6,1));
  assert(zz.commonInputSufficient,'CBFJointSD:MassNoCenterRequirement','Mass interval must not require containing the estimate.');
  % A SINGLE invariant family in fixed reference coordinates, not a
  % model-specific successor. Hover has qdd=0 and sufficient proof thrust.
  massRange=parameters(6)+[-.02;.02];
  cm=CBF_REAL_JOINT_SD_FILTER('common_mass_terminal',state,nominal,context,massRange,zeros(6,1));
  assert(cm.membershipSufficient&&cm.commonInputSufficient&&cm.exactStateTerminalWitnessTheoremConditions,'CBFJointSD:CommonMassHover','Common terminal hover failed.');
  cm0=CBF_REAL_JOINT_SD_FILTER('common_mass_terminal',state,nominal,context,[parameters(6);parameters(6)],zeros(6,1));
  assert(max(abs(cm0.membershipRows-mmPointRows(context,state,nominal,parameters(6))))<1e-9,'CBFJointSD:CommonMassZeroWidth','Point-mass membership mismatch.');
  cmW=CBF_REAL_JOINT_SD_FILTER('common_mass_terminal',state,cm.commonWitness,context,massRange,zeros(6,1),cm.proofThrust);
  assert(cmW.commonInputSufficient&&~cmW.outputFeedbackRecursiveFeasibilityCertified,'CBFJointSD:CommonMassWitness','Common witness hover failed.');
  % Translation-only output-feedback information family: exact angular
  % measurements, uncertain true translation, unknown constant mass. A
  % prior is transported, not discarded and re-centered every cycle.
  er=[.01;.02;zeros(4,1)];
  ti=CBF_REAL_JOINT_SD_FILTER('common_mass_translation_information',state,cm.commonWitness,context,massRange,er,cm.proofThrust,[]);
  assert(ti.conditionalTranslationInformationRecursiveFamily&&ti.conditionalCandidateTranslationInformationSafe,'CBFJointSD:TranslationInformationInit');
  prior=ti.nextTranslationInformation;
  for jj=1:20
   % At hover the angular subsystem remains exactly constant under this
   % witness; translation center is intentionally arbitrary when no new
   % valid translation measurement is supplied.
   xx=state;xx(8:13)=xx(8:13)+jj;
   ti=CBF_REAL_JOINT_SD_FILTER('common_mass_translation_information',xx,cm.commonWitness,context,massRange,[],cm.proofThrust,prior);
   assert(ti.conditionalTranslationInformationRecursiveFamily&&ti.conditionalCandidateTranslationInformationSafe,'CBFJointSD:TranslationInformationRecursion');
   assert(isequal(ti.translationInformation.lowerPosition,prior.lowerPosition)&&isequal(ti.translationInformation.lowerVelocity,prior.lowerVelocity));
   prior=ti.nextTranslationInformation;
  end
  % No unvalidated angular uncertainty or changed mass interval allowed.
  rejected=false;try,CBF_REAL_JOINT_SD_FILTER('common_mass_translation_information',state,cm.commonWitness,context,massRange,[er(1:2);1e-3;zeros(3,1)],cm.proofThrust,[]);catch ME,rejected=strcmp(ME.identifier,'CBFJointSD:TranslationInformationScope');end
  assert(rejected,'CBFJointSD:TranslationInformationRejectAngle');
  rejected=false;try,CBF_REAL_JOINT_SD_FILTER('common_mass_translation_information',state,cm.commonWitness,context,massRange+[0;.001],[],cm.proofThrust,prior);catch ME,rejected=strcmp(ME.identifier,'CBFJointSD:TranslationInformationChangedCertificate');end
  assert(rejected,'CBFJointSD:TranslationInformationRejectMassChange');
  outside=CBF_REAL_JOINT_SD_FILTER('common_mass_translation_information',state,cm.commonWitness,context,massRange,[100;100;zeros(4,1)],cm.proofThrust,[]);
  assert(~outside.conditionalTranslationInformationRecursiveFamily&&isempty(outside.nextTranslationInformation)&&isempty(outside.witnessTranslationInformation),'CBFJointSD:TranslationInformationRejectOutside');
  fprintf('[CBF TRANSLATION INFORMATION] method=%d geometry=%d 21-cycle witness smoke PASS (exact angular state, fixed single planes)\n',method,geometry);
  cmE=CBF_REAL_JOINT_SD_FILTER('common_mass_terminal',state,nominal,context,massRange,e);
  two=CBF_REAL_JOINT_SD_INFORMATION_TUBE('two_hold',state,nominal,context,massRange,zeros(6,1));
  assert(two.conditionalFirstHold&&two.conditionalTwoHold&&~two.outputFeedbackRecursiveFeasibilityCertified,'CBFJointSD:TwoHoldHover','Two-hold hover smoke failed.');
  assert(~cmE.exactStateTerminalWitnessTheoremConditions&&~cmE.outputFeedbackRecursiveFeasibilityCertified,'CBFJointSD:CommonMassScope','Do not equate set containment with output-feedback recursion.');
  fprintf('[CBF COMMON MASS SELFTEST] method=%d geometry=%d hover=PASS (terminal exact-state scope only)\n',method,geometry);

  for step=1:4
   testState=state;
   if step>=2
    % Reproduce the reported ambient EKF drift; the represented hover state is unchanged.
    normDrift=[1.0590099925877894e-6,1.0636626578408581e-6,1e-3];
    tangentDrift=[1.6736044955417803e-5,1.8594956368682749e-5,1e-2];
    testState(1:4)=(1+2*normDrift(step-1))*testState(1:4);
    testState(14:16)=(1+normDrift(step-1))*testState(14:16);
    testState(17:19)=tangentDrift(step-1)*state(14:16);
   end
   [u,next,info]=CBF_REAL_JOINT_SD_FILTER('step',testState,nominal,parameters,world,sensor,settings,context,nominal);
   if ~info.success,disp(info);end
   assert(info.success&&isequal(u,nominal)&&info.nominalFeasible&&all(info.stageValues>=0),'CBFJointSD:Smoke','The hover adapter smoke test did not return the expected certificate.');
   assert(~info.virtualObjectivePrepared,'CBFJointSD:NominalFastPath','Nominal hover must not build the virtual objective.');
   if step>=2,assert(info.manifoldResidual(2)>1e-6,'CBFJointSD:SmokeDrift','The test must exercise the former rejected norm drift.');end
   context=next;result(end+1)=struct('method',method,'geometry',geometry,'step',step,'status',info.status,'elapsedMs',info.elapsedMs); %#ok<AGROW>
  end
  % A zero direction is undefined and must still be rejected before optimization.
  invalidState=state;invalidState(14:16)=0;
  [badInput,badContext,badInfo]=CBF_REAL_JOINT_SD_FILTER('step',invalidState,nominal,parameters,world,sensor,settings,context,nominal);
  assert(isempty(badInput)&&isempty(badContext)&&~badInfo.success&&strcmp(badInfo.errorIdentifier,'CBFJointSD:StateManifold'), ...
   'CBFJointSD:SmokeInvalidDirection','Degenerate cable direction was not rejected correctly.');
 end
end
% Parameter-change smoke test: reference mass deliberately OUTSIDE the
% unknown range, changed aircraft mass, inertia, gravity and cable length.
% This is a synthetic test, not a claimed closed-loop changed-mass flight.
pv=parameters;pv(1)=1.1;pv(2:4)=[.035;.045;.05];pv(5)=9.7;pv(6)=.08;pv(7)=1.3;
settings.runtimeWarmupPasses=0;mr=[.20;.35];T=1.2*(pv(1)+mr(2))*pv(5);
xv=state;theta=.015;xv(1:4)=[cos(theta/2);sin(theta/2);0;0];xv(5:7)=[.02;0;0];xv(14:16)=[0;sin(theta);-cos(theta)];
uv=[(pv(1)+mean(mr))*pv(5);zeros(3,1)];
for geo=[1 2]
 settings.geometryMode=geo;cv=CBF_REAL_JOINT_SD_FILTER('prepare',pv,settings);
 vv=CBF_REAL_JOINT_SD_FILTER('common_mass_terminal',xv,uv,cv,mr,zeros(6,1),T);
 assert(vv.membershipSufficient&&vv.exactStateTerminalWitnessTheoremConditions,'CBFJointSD:CommonMassParameterChange','Changed-parameter common membership failed.');
 vw=CBF_REAL_JOINT_SD_FILTER('common_mass_terminal',xv,vv.commonWitness,cv,mr,zeros(6,1),T);
 assert(vw.commonInputSufficient,'CBFJointSD:CommonMassParameterWitness','Changed-parameter witness gate failed.');
 vt=CBF_REAL_JOINT_SD_FILTER('common_mass_translation_information',xv,vv.commonWitness,cv,mr,zeros(6,1),T,[]);
 assert(vt.conditionalTranslationInformationRecursiveFamily&&vt.conditionalCandidateTranslationInformationSafe,'CBFJointSD:TranslationInformationParameterChange');
end
fprintf('[CBF COMMON MASS SELFTEST] changed physical parameters / nominal mass outside interval PASS\n');
CBF_REAL_JOINT_SD_MASS_INTERVAL_TRACKER('selftest');
CBF_REAL_JOINT_SD_INFORMATION_TUBE('selftest');
fprintf('[CBF JOINT SD] %d hover adapter checks passed.\n',numel(result));
end

function rows=mmPointRows(context,state,nominal,mass)
B=CBF_REAL_JOINT_SD_FILTER('unknown_mass_terminal',state,nominal,context,[mass;mass],zeros(6,1));rows=B.membershipRows;
end
