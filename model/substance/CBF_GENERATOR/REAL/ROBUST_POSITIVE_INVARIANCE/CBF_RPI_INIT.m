function cfg=CBF_RPI_INIT(cfg,hlcParam,raw,opts,agent)
% Configure once before simulation. H1 only.
% USER SETTING: 1 = A (physical input change), 2 = D1 (HLC residual change).
inputSelection = 2;
assert(isscalar(inputSelection)&&ismember(inputSelection,[1 2]),'CBFRPI:InputSelection','Use 1 (A) or 2 (D1).');
assert(cfg.cbfId==8&&abs(cfg.dt-.025)<1e-12,'CBFRPI:Period','RPI requires CBF ID 8 and a 25 ms period.');
assert(isa(agent.plant,'MODEL_CLASS')&&strcmp(func2str(agent.plant.method),'with_load_model_euler_for_HL'),'CBFRPI:SimulationOnly','RPI requires the supported simulation plant model.');
% USER SETTINGS for legacy mode 8 (only at INIT).
payloadMassInterval=[0.132,0.144];
stateSourceDefault='ESTIMATE';
auditTrueMembershipDefault=false;
if ~isfield(opts,'payloadMassInterval'),opts.payloadMassInterval=payloadMassInterval;end
if ~isfield(opts,'stateSource'),opts.stateSource=stateSourceDefault;end
if ~isfield(opts,'auditTrueMembership'),opts.auditTrueMembership=auditTrueMembershipDefault;end
assert(isfield(opts,'sensorRadiusM'),'CBFRPI:ExplicitContract','Declare the observation radius.');
iv=double(opts.payloadMassInterval(:));validateattributes(iv,{'double'},{'numel',2,'positive','finite','real'});
assert(iv(1)<=iv(2),'CBFRPI:MassInterval','Mass interval must be ordered.');
p=double(raw(:));assert(numel(p)==9&&all(isfinite(p))&&all(p(8:9)==0),'CBFRPI:PhysicalParameters','Physical parameter vector is invalid or contains unsupported offsets.');
here=fileparts(mfilename('fullpath'));gd=fullfile(here,'GENERATED');
fn=fullfile(gd,'CBF_RPI_BANK.mat');mexfile=fullfile(gd,['CBF_RPI_STEP_mex.',mexext]);
assert(isfile(fn)&&isfile(mexfile),'CBFRPI:NotGenerated','Run generate_CBF_REAL_RPI before mainGUI.');
B=load(fn);
assert(isfield(B,'conditionalNumericalOnly')&&B.conditionalNumericalOnly&&~B.deployable,'CBFRPI:BankScope','The generated bank must have conditional numerical scope.');
assert(strcmp(B.matlabRelease,version('-release'))&&strcmp(B.mexExtension,mexext)&&isequal(B.sourceSignature,CBF_RPI_SOURCE_SIGNATURE(here))&&strcmp(B.mexHash,CBF_RPI_FILE_HASH(mexfile)), ...
 'CBFRPI:StaleGenerated','Source, MEX or MATLAB release changed: rerun generate_CBF_REAL_RPI.');
matches=[];
for i=1:numel(B.designs)
 R=B.designs(i);
 if isequal([R.m;R.J;R.g;R.L],p([1:5 7]))&&abs(R.H-cfg.dt)<1e-12&&iv(1)>=R.center-R.width/2&&iv(2)<=R.center+R.width/2
  matches(end+1)=i; %#ok<AGROW>
 end
end
assert(~isempty(matches),'CBFRPI:NoMatchingDesign','Generate a matching design for the known physical parameters and declared mass interval.');
[~,j]=min(abs([B.designs(matches).center]-mean(iv)));i=matches(j);R=B.designs(i);D=B.geometry(i);
% Re-audit loaded design, then keep only the selected numeric matrices.
[ok,M,s]=CBF_RPI_POLYTOPE_AUDIT(R,B.proofs(i),B.limits(i,:));assert(ok,'CBFRPI:BankAudit','The generated design failed the numerical polytope audit.');
assert(isscalar(opts.sensorRadiusM)&&isreal(opts.sensorRadiusM)&&isfinite(opts.sensorRadiusM)&&opts.sensorRadiusM>0,'CBFRPI:SensorRadius','Sensor radius must be a finite positive scalar.');
D.sensor_radius=double(opts.sensorRadiusM);
geo=CBF_RPI_GEOMETRY_AUDIT(D,R);
% Truth is used solely to falsify simulation contract, not to choose the bank.
q=double(agent.plant.param(:));assert(numel(q)==21&&isequal(q([1 6 7 8 9 21]),p([1:5 7]))&&q(20)>=iv(1)&&q(20)<=iv(2),'CBFRPI:SimulationPlantContract','Plant known parameters or true payload outside declared interval.');
assert(isequal(hlcParam.F2,hlcParam.F3),'CBFRPI:HLCGainContract','D1 core requires equal x/y HLC gains.');
F=double(hlcParam.F1(:));F2=double(hlcParam.F2(:));F4=double(hlcParam.F4(:));
assert(numel(F)==2&&numel(F2)==6&&numel(F4)==2&&all(isfinite([F;F2;F4])));
addpath(gd,'-begin');rehash;
assert(strcmpi(strrep(which('CBF_RPI_STEP_mex'),'\','/'),strrep(mexfile,'\','/')),'CBFRPI:MexShadow','The resolved STEP MEX is not the generated file.');
stateSource='ESTIMATE';if isfield(opts,'stateSource'),stateSource=upper(char(opts.stateSource));end
assert(any(strcmp(stateSource,{'ESTIMATE','SIM_TRUTH'})),'CBFRPI:StateSource','Select ESTIMATE or SIM_TRUTH.');
auditMembership=false;if isfield(opts,'auditTrueMembership'),auditMembership=logical(opts.auditTrueMembership);end
if ~auditMembership,M=[];end
cfg.name='ROBUST_POSITIVE_INVARIANCE_A';mode=1;
if inputSelection==2,cfg.name='ROBUST_POSITIVE_INVARIANCE_D1';mode=4;end
cfg.cbfEnabled=true;cfg.inputProfileKind='ZOH';cfg.failurePolicy='stop';cfg.executeFcn=@CBF_RPI_SCHEME;
cfg.lifecycleFcn=@CBF_RPI_LIFECYCLE;cfg.schemeFile='CBF_RPI_SCHEME.m';
cfg.rpi=struct('D',D,'R',R,'interval',iv,'mode',mode,'F',F,'F2',F2,'F4',F4,'stateSource',stateSource, ...
 'sensorRadiusM',double(opts.sensorRadiusM),'inputSelection',inputSelection,'auditTrueMembership',auditMembership,'M',M,'geometryAudit',geo,'polytopeAudit',s,'designIndex',i);
cfg.legacyRpiReferenceTrial=true;cfg.allowedTrajectoryMethods=["NONE","LOCAL_EXP_C6"];cfg.staticSceneRequired=true;
cfg.rpiState=[];cfg.rpiKeys={};cfg.rpiLastTime=[];cfg.rpiPrevious=zeros(4,1);cfg.rpiIssued=[];cfg.rpiBase=[];cfg.rpiRequest=[];
cfg.rpiTrajectoryActive=false;cfg.rpiNearCount=0;cfg.rpiLastTrial=-Inf;
% Warmup uses only synthetic state and no observation or route.
p0=[0;0;max(2,D.ground+1)];z=zeros(3,1);x=[1;0;0;0;z;p0;z;0;0;-1;z];
Y=zeros(28,1);Y(1:3)=p0;u=[(D.m+D.center)*D.g;0;0;0];S=CBF_RPI_BEGIN(p0,z,z,D);
O=struct('ids',zeros(0,1),'c',zeros(3,0),'Q',zeros(3,3,0),'sensorCenter',p0+[0;0;D.L]);
for k=1:8
 [~,~,rr]=CBF_RPI_STEP_mex(S,x,u,u,Y,Y,O,D,R,iv,mode,D.center,F,F2,F4,3);assert(rr.ok,'CBFRPI:Warmup','Synthetic STEP warmup rejected the input.');
end
CBF_RPI_INSTALL_STATE_PROJECTION(agent);
fprintf('[CBF RPI] FINITE STOP / H1 / input selection %d (%s) / interval [%g,%g] kg / sensor %g m / %s / SIM conditional only\n',inputSelection,cfg.name,iv(1),iv(2),opts.sensorRadiusM,stateSource);
end
