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
  if method==4&&geometry==1,disp(CBF_REAL_JOINT_SD_FILTER('residual_regression',context,state,reference(:)));end
  assert(CBF_REAL_JOINT_SD_FILTER('runtime_regression',context,state,reference(:)),'CBFJointSD:RuntimeRegression','Exact runtime reuse regression failed.');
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
fprintf('[CBF JOINT SD] %d hover adapter checks passed.\n',numel(result));
end
