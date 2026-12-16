function report=generate_CBF_REAL_RPI(designConfig,pythonCommand)
% Generate before flight. Default = independently screened 13 design seeds.
% Optional designConfig = explicit JSON file or MATLAB struct; Python/SciPy
% synthesis uses the same model and numerical screens; no implicit widening.
% No flight route, obstacles, EKF future values or online code generation.
if nargin<1,designConfig=[];end
if nargin<2,pythonCommand='python';end
here=fileparts(mfilename('fullpath'));oldpath=path;old=pwd;
if ~isempty(designConfig)&&~isstruct(designConfig)
 [found,attr]=fileattrib(char(designConfig));
 assert(found&&~attr.directory,'CBFRPI:DesignConfig','The design JSON file was not found.');
 designConfig=attr.Name;
end
cleanup=onCleanup(@()restore(old,oldpath));addpath(here,'-begin');cd(here);
stage=tempname;mkdir(stage);c=onCleanup(@()rmdir(stage,'s'));
CBF_RPI_PROJECTION_SELFTEST();

fprintf('[CBF RPI] Loading design bank...\n');
if isempty(designConfig)
 data=load(fullfile(here,'DESIGN_DATA','CBF_RPI_DESIGN_SEED.mat'));seed=true;
else
 seed=false;configPath=fullfile(stage,'design.json');
 if isstruct(designConfig)
  fid=fopen(configPath,'w');assert(fid>=0);fwrite(fid,jsonencode(designConfig),'char');fclose(fid);
 else
  assert(isfile(designConfig),'CBFRPI:DesignConfig','The design JSON file was not found.');copyfile(designConfig,configPath);
 end
 bankPath=fullfile(stage,'candidate.mat');
 % pythonCommand is an executable path (not shell arguments).
 cmd=sprintf('"%s" "%s" --config "%s" --output "%s" --work "%s"',char(pythonCommand),fullfile(here,'OFFLINE','build_rpi_bank.py'),configPath,bankPath,fullfile(stage,'offline'));
 [status,log]=system(cmd);fprintf('%s\n',log);
 assert(status==0&&isfile(bankPath),'CBFRPI:DesignRejected','Offline numerical design failed; previous generated bank was not replaced.');
 data=load(bankPath);
end
assert(~data.deployable&&numel(data.designs)==numel(data.proofs)&&numel(data.geometry)==numel(data.designs),'CBFRPI:Bank','Design bank is malformed or marked deployable.');
audit=zeros(numel(data.designs),12);geometryAudit=zeros(numel(data.designs),5);
fprintf('[CBF RPI] Auditing %d designs...\n',numel(data.designs));
for i=1:numel(data.designs)
 fprintf('[CBF RPI] Design %d/%d\n',i,numel(data.designs));
 R=data.designs(i);D=data.geometry(i);
 [ok,~,s]=CBF_RPI_POLYTOPE_AUDIT(R,data.proofs(i),data.limits(i,:));assert(ok,'CBFRPI:PolytopeAudit','Design %d rejected.',i);
 audit(i,:)=s;geometryAudit(i,:)=CBF_RPI_GEOMETRY_AUDIT(D,R);
end
if seed
 fprintf('[CBF RPI] Stop schedule selftests...\n');
 stopStats=CBF_RPI_STOP_SELFTEST(data.geometry(5));
 directStopStats=CBF_RPI_STOP_DIRECT_SELFTEST(data.geometry(5));
else
 stopStats=[];directStopStats=[];
end
if seed
 fprintf('[CBF RPI] Gate regression (2044 fixtures)...\n');
 % Exact released reference fixture decisions. No old set used online.
 q=load(fullfile(here,'DESIGN_DATA','CBF_RPI_GATE_TEST_DATA.mat'));
 for i=1:size(q.X,1)
  w=q.X(i,:)';[ok,s]=CBF_RPI_ADMISSION(w(1:16),w(17:20),w(21:23),w(24:26),data.designs(q.metadata(i,1)));
  assert(isequal([double(ok),s(1)],q.expected(i,[2 4])),'CBFRPI:GateRegression','Fixture %d.',i);
 end
end
ids=coder.typeof(0,[32,1],[true,false]);cc=coder.typeof(0,[3,32],[false,true]);Q=coder.typeof(0,[3,3,32],[false,false,true]);N=coder.typeof(0,[96,3],[true,false]);b=coder.typeof(0,[96,1],[true,false]);
S=coder.typeof(struct('p',zeros(3,1),'v',zeros(3,1),'a',zeros(3,1),'ids',ids,'c',cc,'Q',Q,'N',N,'b',b,'tick',0,'certified',false,'center',0,'planN',zeros(4,1),'planEnd',zeros(3,4),'sensorCenter',zeros(3,1)));
O=coder.typeof(struct('ids',ids,'c',cc,'Q',Q,'sensorCenter',zeros(3,1)));
args={S,zeros(19,1),zeros(4,1),zeros(4,1),zeros(28,1),zeros(28,1),O,data.geometry(1),data.designs(1),zeros(2,1),0,0,zeros(2,1),zeros(6,1),zeros(2,1),0};
fprintf('[CBF RPI] Compiling STEP MEX...\n');
cfg=coder.config('mex');buildDir=fullfile(stage,'codegen');mkdir(buildDir);
codegen('-config',cfg,'CBF_RPI_STEP','-args',args,'-nargout',3,'-report','-d',buildDir,'-o',fullfile(stage,'CBF_RPI_STEP_mex'));
clear CBF_RPI_STEP_mex;addpath(stage,'-begin');rehash;
assert(exist(fullfile(stage,['CBF_RPI_STEP_mex.',mexext]),'file')==3,'CBFRPI:MexBuild','The generated STEP MEX file was not found.');
fprintf('[CBF RPI] STEP MATLAB/MEX smoke tests...\n');
% Synthetic hover smoke and a forced rejected nominal, not route preplanning.
F1=lqrd([0 1;0 0],[0;1],diag([150 10]),.01,.025);
F2=lqrd(diag(ones(5,1),1),[zeros(5,1);1],diag([100 150 100 10 1 .1]),.001,.025);
F4=lqrd([0 1;0 0],[0;1],diag([10 1]),.01,.025);
for i=1:numel(data.designs)
 D=data.geometry(i);R=data.designs(i);p=[0;0;max(2,D.ground+1)];z=zeros(3,1);
 x=[1;0;0;0;z;p;z;0;0;-1;z];Y=zeros(28,1);Y(1:3)=p;
 S=CBF_RPI_BEGIN(p,z,z,D);O=struct('ids',zeros(0,1),'c',zeros(3,0),'Q',zeros(3,3,0),'sensorCenter',p+[0;0;D.L]);
 u0=[(D.m+D.center)*D.g;0;0;0];iv=D.center+[-1;1]*D.width/2;
 for mode=[1 4]
  for raw=[u0,[30;0;0;0]]
   a={S,x,raw,u0,Y,Y,O,D,R,iv,mode,D.center,F1(:),F2(:),F4(:),3};
   [u,n,r]=CBF_RPI_STEP(a{:});[um,nm,rm]=CBF_RPI_STEP_mex(a{:});
   assert(r.ok&&rm.ok&&r.status==rm.status&&r.inputMode==rm.inputMode&&~n.certified&&~nm.certified&&max(abs(u-um))<=1e-8&&max(abs([n.p-nm.p;n.v-nm.v;n.a-nm.a]))<=1e-8,'CBFRPI:SmokeTest','Design %d',i);
  end
 end
end
if seed,CBF_RPI_FAST_SMOKE(data,F1(:),F2(:),F4(:));end
data.audit=audit;data.geometryAudit=geometryAudit;data.sourceSignature=CBF_RPI_SOURCE_SIGNATURE(here);
data.mexHash=CBF_RPI_FILE_HASH(fullfile(stage,['CBF_RPI_STEP_mex.',mexext]));data.mexExtension=mexext;data.matlabRelease=version('-release');
data.conditionalNumericalOnly=true;data.deployable=false;
save(fullfile(stage,'CBF_RPI_BANK.mat'),'-struct','data','-v7');
clear CBF_RPI_STEP_mex;rmpath(stage);
out=fullfile(here,'GENERATED');if ~isfolder(out),mkdir(out);end
% Copy data last; startup hashes reject mixed pairs if transfer is interrupted.
copyfile(fullfile(stage,['CBF_RPI_STEP_mex.',mexext]),out,'f');
copyfile(fullfile(stage,'CBF_RPI_BANK.mat'),out,'f');
report=struct('built',true,'designCount',numel(data.designs),'conditionalNumericalOnly',true,'readyForLive',false,'audit',audit,'geometryAudit',geometryAudit,'stopSelftest',stopStats,'directStopSelftest',directStopStats,'folder',out);
disp(report);
end
function restore(old,oldpath),cd(old);path(oldpath);end
