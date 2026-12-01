function report=CBF_COMMON_TEST()
% CBF_COMMON_TEST - pre-integration audit, 2026-11-30 REV008.
% Put this ONE file at common_matlab root and run CBF_COMMON_TEST.
% No project files are changed. Generators run in a temporary copy.
% Only CBF_COMMON_TEST_RESULTS.zip remains beside this file (overwritten).
% Numerical smoke tests are NOT continuous-time or recursive certificates.
root=fileparts(mfilename('fullpath'));
proj=root;
if ~isfolder(fullfile(proj,'model','substance','CBF_GENERATOR'))
    proj=fullfile(root,'project');
end
src=fullfile(proj,'model','substance','CBF_GENERATOR');
ctrl=fullfile(proj,'controller','HLC_CBF_CONTROLLER','CBF_REAL');
assert(isfolder(src)&&isfolder(ctrl),'CBFTest:Root','Place file in common_matlab (or above project).');
oldpath=path; oldpwd=pwd; oldrng=rng;
work=tempname;mkdir(work);
guard=onCleanup(@()finish(work,oldpath,oldpwd,oldrng)); %#ok<NASGU>
outdir=fullfile(work,'results');mkdir(outdir);
p=fullfile(work,'project');g=fullfile(p,'model','substance','CBF_GENERATOR');
c=fullfile(p,'controller','HLC_CBF_CONTROLLER','CBF_REAL');
mkdir(fileparts(g));mkdir(fileparts(c));
[ok,msg]=copyfile(src,g);assert(ok,'CBFTest:Copy','%s',msg);
[ok,msg]=copyfile(ctrl,c);assert(ok,'CBFTest:Copy','%s',msg);
cd(work);rng(20261130,'twister');
addpath(fullfile(g,'COMMON'),c,fullfile(c,'SCHEMES'),'-begin');
rows=cell(0,6);data=struct;logtext={};
P=struct('m',.762,'mL',.14,'cableL',2,'gravity',9.81, ...
    'J',[.02237568;.02985236;.0480374],'dstx',0,'dsty',0);
H=.025;
folders={'HOCBF_ZOH_THRUST','XY','HOCBF_XY_TORQUE','HOCBF_D2T_OBSTACLE_3D'};
gens={'generate_CBF_REAL_HOCBF_ZOH','generate_CBF_REAL_XY','generate_CBF_REAL_XY_TORQUE','generate_CBF_REAL_D2T_OBSTACLE'};
ids={'ID1','ID2','XY_TORQUE_UNREGISTERED','ID3'};
for k=1:numel(folders)
    d=fullfile(g,'REAL',folders{k});
    gd=fullfile(d,'GENERATED');
    addpath(d,'-begin');if isfolder(gd),addpath(gd,'-begin');end
    [rows,data,logtext]=runcheck(rows,data,logtext,ids{k},'regenerate', ...
        @()generate_check(gens{k},d),'GENERATOR_ONLY');
    if isfolder(gd),addpath(gd,'-begin');end
end
% Existing selftests; old experimental D2T tests are deliberately separated.
tests={ 'ID2','CBF_REAL_XY_SELFTEST','XY'; ...
    'XY_TORQUE_UNREGISTERED','CBF_REAL_XY_TORQUE_SELFTEST','HOCBF_XY_TORQUE'; ...
    'ID3_LEGACY','CBF_REAL_D2T_SELFTEST','HOCBF_D2T_OBSTACLE_3D'; ...
    'ID3_LEGACY','CBF_REAL_D2T_ZOH_SELFTEST','HOCBF_D2T_OBSTACLE_3D'; ...
    'ID3_LEGACY','CBF_REAL_D2T_DISCRETE_SELFTEST','HOCBF_D2T_OBSTACLE_3D'; ...
    'ID3_LEGACY','CBF_REAL_D2T_ZOH_GENERATED_SELFTEST','HOCBF_D2T_OBSTACLE_3D'; ...
    'ID3_LEGACY','CBF_REAL_D2T_REV60_SELFTEST','HOCBF_D2T_OBSTACLE_3D'};
for k=1:size(tests,1)
    name=tests{k,2};d=fullfile(g,'REAL',tests{k,3});
    [rows,data,logtext]=runcheck(rows,data,logtext,tests{k,1},name, ...
        @()call_exact(name,fullfile(d,[name '.m'])),'UNIT_OR_LEGACY_ONLY');
end
for id=0:3
    [rows,data,logtext]=runcheck(rows,data,logtext,sprintf('ID%d',id),'INIT', ...
        @()init_check(id,H,c),'INIT_ONLY');
end
[rows,data,logtext]=runcheck(rows,data,logtext,'ID3','input_adapter', ...
    @()CBF_REAL_PAPER_INPUT_ADAPTER('selftest'),'ACTUATOR_ONLY');
[rows,data,logtext]=runcheck(rows,data,logtext,'ID3','current_rank_and_jet', ...
    @()rank_check(P),'ANALYTIC_COEFFICIENT_CHECK');
[rows,data,logtext]=runcheck(rows,data,logtext,'ID3','current_all_rows', ...
    @()all_rows_check(P,H),'AFFINE_AND_GEOMETRY_CHECK');
[rows,data,logtext]=runcheck(rows,data,logtext,'GEOMETRY_SHIFT','containment_rank', ...
    @()candidate_geometry(P),'FORMULA_ONLY_NOT_IMPLEMENTED');
[rows,data,logtext]=runcheck(rows,data,logtext,'R1_TENSION_COORDINATE','rank', ...
    @()candidate_coordinate(P),'FORMULA_ONLY_NOT_IMPLEMENTED');
% Actual latest ID3 dispatch with all per-case config and independent ODE.
% Deliberately keep test scenarios independent (not a closed-loop trajectory).
[rows,data,logtext]=runcheck(rows,data,logtext,'ID3','current_dispatch_matrix', ...
    @()dispatch_matrix(P,H),'FINITE_NUMERICAL_PROBES_ONLY');
% Do not treat an absent implementation as passing. These are design gates.
new={'SHIFTED_ELLIPSOID','COM_ENVELOPE','TENSION_EXTENSION','FLATNESS', ...
    'SAFE_BACKSTEPPING','DRD_CBF','RECTIFIED_CBF','ICCBF', ...
    'INVARIANT_DISCRETE_CBF','BACKUP_CBF','NONLINEAR_PREDICTIVE_CBF'};
for k=1:numel(new)
    rows(end+1,:)={new{k},'full_generator_runtime','NOT_IMPLEMENTED',NaN, ...
        'No registered implementation in this baseline; formula tests are not certification.','NONE'}; %#ok<AGROW>
end
summary=cell2table(rows,'VariableNames',{'Method','Test','Status','ElapsedMs','Detail','Scope'});
report=struct('revision','REV008','summary',summary,'data',data, ...
    'matlabVersion',version,'parameters',P,'dt',H,'globalSafetyCertified',false);
writetable(summary,fullfile(outdir,'summary.csv'));
if isfield(data,'ID3_current_dispatch_matrix')
    a=data.ID3_current_dispatch_matrix;
    if isfield(a,'cases'),writetable(a.cases,fullfile(outdir,'id3_cases.csv'));end
end
save(fullfile(outdir,'report.mat'),'report','-v7');
write_text(fullfile(outdir,'console.txt'),strjoin(logtext,sprintf('\n\n')));
write_text(fullfile(outdir,'README.txt'),sprintf([ ...
    'REV008: isolated generation and numerical unit tests.\n' ...
    'PASS_TEST means only the named checks passed; NOT a safety certificate.\n' ...
    'FAIL_TEST includes MATLAB exceptions, assertions, stale legacy expectations.\n' ...
    'CHECK_RESULTS means examine cases.csv; an infeasible probe is not necessarily a bug.\n' ...
    'NOT_IMPLEMENTED is not pass. No new controller is created by this file.\n' ...
    'ID3 ODE samples use the ideal COMMON_MODEL, not certified enclosures or GUI runs.\n' ...
    'Disabled geometry/tension is monitored but not imposed in default cases.\n' ...
    'The latest ID3 fixes yaw and optimizes three variables.\n' ...
    'Only actual successful dispatch outputs are integrated; failed ones are not called safe.\n' ...
    'Timing is diagnostic, not WCET. Old selftests are tagged ID3_LEGACY.\n' ...
    'Results may include toolbox/legacy failures; inspect console.txt.\n']));
resultzip=fullfile(root,'CBF_COMMON_TEST_RESULTS.zip');
zt=fullfile(work,'result.zip');
ff=dir(outdir);ff=ff(~[ff.isdir]);zip(zt,{ff.name},outdir);
[ok,msg]=movefile(zt,resultzip,'f');assert(ok,'CBFTest:Zip','%s',msg);
fprintf('\n[CBF TEST] %s\n',resultzip);disp(summary(:,1:4));
end

function [rows,data,logs]=runcheck(rows,data,logs,method,name,fn,scope)
key=matlab.lang.makeValidName([method '_' name]);t=tic;txt='';
try
    txt=evalc('r=fn();');status='PASS_TEST';detail='Named checks passed';
    if isstruct(r)&&isfield(r,'passed')&&~r.passed,status='FAIL_TEST';detail='Returned passed=false';end
    if strcmp(status,'PASS_TEST')&&isstruct(r)&&isfield(r,'review')&&r.review,status='CHECK_RESULTS';detail='Inspect individual probe results';end
    data.(key)=r;
catch ME
    status='FAIL_TEST';detail=[ME.identifier ' ' ME.message];
    txt=[txt newline getReport(ME,'extended','hyperlinks','off')];
    data.(key)=struct('error',detail);
end
ms=1000*toc(t);rows(end+1,:)={method,name,status,ms,detail,scope};
logs{end+1}=sprintf('%s / %s / %s / %.3f ms\n%s\n%s',method,name,status,ms,detail,txt);
fprintf('[%s] %s %s (%.1f ms)\n',status,method,name,ms);
end
function r=generate_check(name,d)
assert_path(name,fullfile(d,[name '.m']));
r=feval(name);rehash;
if isfield(r,'status')&&contains(r.status,'WARNINGS'),error('CBFTest:GeneratorWarnings','%s',r.status);end
% Verify each actual SOURCE/GENERATED pair (embedded generators checked by own smoke test).
f=dir(fullfile(d,'*_SOURCE.m'));n=0;
for k=1:numel(f)
    old=erase(f(k).name,'.m');new=erase(old,'_SOURCE');dest=fullfile(d,'GENERATED',[new '.m']);
    if ~isfile(dest),continue;end % some legacy SOURCE files intentionally not emitted
    a=strrep(fileread(fullfile(d,f(k).name)),old,new);b=fileread(dest);
    assert(strcmp(strrep(a,char(13),''),strrep(b,char(13),'')),'CBFTest:SourceMismatch','%s',new);
    n=n+1;
end
if strcmp(name,'generate_CBF_REAL_D2T_OBSTACLE'),assert(n>=6,'CBFTest:MissingPair');end
r.checkedSourcePairs=n;
end
function r=call_exact(name,wanted)
assert_path(name,wanted);r=feval(name);
end
function r=init_check(id,H,c)
assert_path('CBF_REAL_INIT',fullfile(c,'CBF_REAL_INIT.m'));r=CBF_REAL_INIT(id,struct('dt',H));
assert(r.cbfId==id&&abs(r.dt-H)<1e-12);
if id==3,assert(exist('CBF_REAL_D2T_CABLE_ANGLE_ROWS','file')==2);end
end
function assert_path(fn,wanted)
a=strrep(which(fn),'\','/');b=strrep(wanted,'\','/');
if ispc,eq=strcmpi(a,b);else,eq=strcmp(a,b);end
assert(eq,'CBFTest:Shadow','%s resolves to %s; expected %s',fn,a,b);
end
function r=rank_check(P)
err=0;ranks=zeros(3,5);
for k=1:3
    x=state_case(k);T=(P.m+P.mL)*P.gravity;Td=.2;
    [BF,q]=force_map(x,T,P);M=P.m+P.mL;K=eye(3)-q*q';
    BL=q*q'*BF/M;BQ=(q*q'/M+K/P.m)*BF;BC=(q*q'/M+K/(2*P.m))*BF;Bq=-K*BF/(P.m*P.cableL);
    J=CBF_REAL_D2T_JET(x,T,Td,0,[0;0;0],P);B=zeros(6,3);
    for j=1:3
        w=zeros(3,1);w(j)=1;
        Z=CBF_REAL_D2T_JET(x,T,Td,w(1),[w(2:3);0],P);
        B(:,j)=24*(Z.stateTaylor([8:10,14:16],5)-J.stateTaylor([8:10,14:16],5));
    end
    err=max(err,norm(B-[BL;Bq],inf));
    ranks(k,:)=[rank(BQ),rank(BC),rank(Bq),rank(BL),rank(BF/M)];
    assert(norm(J.stateTaylor(:,2)-CBF_COMMON_MODEL(x,[T;0;0;0],P),inf)<1e-9);
end
assert(err<1e-7&&all(all(ranks==repmat([3 3 2 1 3],3,1))),'CBFTest:Rank');
r=struct('passed',true,'maxCoefficientError',err,'ranks',ranks);
end
function r=all_rows_check(P,H)
cfg=CBF_REAL_INIT(3,struct('dt',H));x=state_case(2);T=(P.m+P.mL)*P.gravity;y=[x;T;.2];
K=CBF_REAL_D2T_INPUT_KERNEL(T,.2,H,[0;20]);assert(K.ok);lo=[K.nu(1);-1;-1];hi=[K.nu(2);1;1];
G=CBF_COMMON_GEOMETRY(P);G.cableAxisShort=cfg.paperCableRadiusM;G.cableAxisLong=P.cableL/2+cfg.paperCableAxialMarginM;G.cableCenterFromLoad=.5;
o=struct('mode','CENTER','droneSphereEnabled',true,'loadSphereEnabled',true,'cableObstacleEnabled',true,'offset',.1,'extras',true,'bodyEnabled',true,'cableEnabled',true,'groundEnabled',true,'tensionEnabled',true,'obsLambda',cfg.paperLambda,'bodyLambda',cfg.paperBodyTiltLambda,'cableLambda',cfg.paperCableTiltLambda,'groundLambda',cfg.paperGroundLambda,'tensionLambda',cfg.paperTensionLambda,'bodyDeg',cfg.paperBodyTiltMaxDeg,'cableDeg',cfg.paperCableTiltMaxDeg,'groundZ',0,'tensionMin',.05,'angleSDRevision',125,'angleSDPeriod',H,'angleInput',struct('lo',lo,'hi',hi,'wn',zeros(3,1)));
part=obstacle([4;1;3.2]);modes={'CENTER','SHAPE','PW','FIXED_SHAPE','SELECTIVE'};errs=zeros(5,1);details=cell(5,1);
for k=1:5
    o.mode=modes{k};a=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),0,P,G,part,o);
    assert(numel(a.geometry)==3&&numel(a.names)==9&&size(a.A,2)==3);
    assert(nnz(startsWith(a.names,'GROUND_'))==3&&any(strcmp(a.names,'TENSION_MIN')));
    assert(isstruct(a.cableHold)&&size(a.cableHold.A,1)>1&&all(isfinite([a.cableHold.A(:);a.cableHold.b])));
    for j=1:5
        w=lo+(hi-lo).*rand(3,1);b=CBF_REAL_D2T_ALL_EVAL(y,w,0,P,G,part,o,a.plan);
        er=max(abs(b.last-a.b-a.A*w)./(1+abs(b.last)));errs(k)=max(errs(k),er);
        assert(norm(a.lower-b.lower,inf)<1e-7,'CBFTest:LowerStage');
    end
    assert(errs(k)<1e-7,'CBFTest:Affine');details{k}=a;
end
r=struct('passed',true,'modes',{modes},'affineErrors',errs,'details',{details});
end
function r=candidate_geometry(P)
% Proposed geometry only: support-function containment and rank bounds.
r0=.55;ss=[.01 .05 .1 .25 .5];t=linspace(0,1,10001);margin=zeros(numel(ss),2);
for k=1:numel(ss)
    s=ss(k);a=r0+s;b=sqrt(r0*a);
    margin(k,:)=[min(sqrt(b^2+(a^2-b^2)*t.^2)-r0-s*t),s-(a-b)];
end
assert(all(margin(:,1)>=-1e-12)&&all(margin(:,2)>0));
x=state_case(2);[BF,q]=force_map(x,8.85,P);M=P.m+P.mL;
r=struct('passed',true,'shift',ss,'minSupportAndNondegeneracyMargin',margin, ...
    'comRank',rank(BF/M),'note','No generated controller or interval proof.');
assert(r.comRank==3&&abs(norm(q)-1)<1e-12);
end
function r=candidate_coordinate(P)
x=state_case(2);T=8.85;[BF,q,b3,Btau]=force_map(x,T,P);M=P.m+P.mL;E=null(q');
D=[-q'/M;-E'/(P.m*P.cableL)]*BF;
eta=(P.m*P.cableL*norm(cross(x(17:19),q))^2-T*q'*b3)/M;
C=-T/(P.m*P.cableL)*(eye(3)-b3*q'/(q'*b3))*Btau;
BL6=[-q,-eta*C]; BQ4=[zeros(3,1),-P.cableL*C];
assert(rank(D)==3&&rank(BL6)==3&&rank(BQ4)==2&&eta>0);
r=struct('passed',true,'rankR1',rank(D),'rankTension6',rank(BL6),'rankDrone4',rank(BQ4),'eta',eta,'scope','Formula only, not a controller');
end
function r=dispatch_matrix(P,H)
pp=[P.m;P.J(:);P.gravity;P.mL;P.cableL;0;0];
% Nominal hover, raw thrust spikes in both directions, swing, tilted body,
% near side / above / below obstacle, approach velocity, disabled/enabled geometry.
sc={'hover',1,8.849,0,[4;0;3],false; 'high_raw',1,436,0,[4;0;3],false; ...
    'low_raw',1,-100,0,[4;0;3],false; 'tilted',2,8.849,0,[4;0;3],false; ...
    'swing',3,8.849,0,[4;0;3],false; 'all_far',1,8.849,0,[4;0;3],true; ...
    'all_side',1,8.849,0,[1.2;0;3],true; 'all_above',1,8.849,0,[0;0;5.1],true; ...
    'all_below',1,8.849,0,[0;0;.65],true; 'all_approach',2,8.849,0,[2;0;3],true; ...
    'near_T_upper',1,436,19.5,[4;0;3],true; 'near_T_lower',1,-100,.5,[4;0;3],true};
rows=cell(0,22);rawData=cell(size(sc,1),1);
for k=1:size(sc,1)
    name=sc{k,1};x=state_case(sc{k,2});T=sc{k,4};if T==0,T=(P.m+P.mL)*P.gravity;end
    cfg=CBF_REAL_INIT(3,struct('dt',H));cfg.paperThrustState=struct('initialized',true,'T',T,'q',0);
    if sc{k,6},cfg.paperDroneSphereEnabled=true;cfg.paperLoadSphereEnabled=true;cfg.paperTensionEnabled=true;cfg.paperTensionMinN=.05;end
    part=obstacle(sc{k,5});agent=struct('sensor',struct('result',struct('cbfObservedWorld',struct('parts',part),'cbfSensorTime',0)));
    nominal=[sc{k,3};0;0;0];tic0=tic;status='';angle=false;lower=false;holdOK=false;mi=nan(1,12);probeViolation=false;u=nan(4,1);success=false;err='';
    try
        out=CBF_REAL_DISPATCH(agent,cfg,x,nominal,pp,H,[],'f');info=out.info;u=out.input;success=out.success;status=info.status;
        if isfield(info,'errorMessage'),err=info.errorMessage;end
        if isfield(info,'paperAngleSDCertified'),angle=info.paperAngleSDCertified;end
        if isfield(info,'paperLowerStagesValid'),lower=info.paperLowerStagesValid;end
        if success
            h=info.paperHold;holdOK=CBF_REAL_D2T_INPUT_KERNEL(h.T0,h.q0,H,cfg.paperThrustBounds,h.nu)&&all(abs(u(2:4))<=1+1e-9);
            [tt,xx]=ode45(@(t,z)CBF_COMMON_MODEL(z,[h.T0+h.q0*t+.5*h.nu*t*t;u(2:4)],P),linspace(0,H,101),x,odeset('RelTol',1e-10,'AbsTol',1e-12));
            vals=zeros(numel(tt),12);
            for j=1:numel(tt),vals(j,:)=metrics(xx(j,:)',h.T0+h.q0*tt(j)+.5*h.nu*tt(j)^2,P,part,cfg,u(2:4));end
            mi=min(vals,[],1);probeViolation=~holdOK || (angle && min(mi(9:12)) < -1e-7);rawData{k}=struct('info',info,'time',tt,'state',xx,'margins',vals);
        else,rawData{k}=struct('info',info);end
    catch ME
        status='TEST_EXCEPTION';err=getReport(ME,'extended','hyperlinks','off');rawData{k}=struct('error',err);
    end
    rows(end+1,:)={name,sc{k,6},success,status,angle,lower,holdOK,1000*toc(tic0),mi(1),mi(2),mi(3),mi(4),mi(5),mi(6),mi(7),mi(8),mi(9),mi(10),mi(11),mi(12),probeViolation,err}; %#ok<AGROW>
end
cases=cell2table(rows,'VariableNames',{'Case','AllShapesTensionEnabled','SolverSuccess','Status','AngleCertificateFlag','LowerStagesValid','InputKernelOK','ProbeMs','DroneGapMin','CableGapMin','PayloadGapMin','GroundMinAll','BodyAngleMargin','CableAngleMargin','TensionMinN','OffsetLoadGapMin','BQMin','FQMin','EMin','PsiMin','ClaimContradictionAtSamples','Error'});
% The true physical margins are diagnostics for every shape, even when disabled.
% Nonnegative gap/angles at samples is not an interval certificate.
r=struct('review',true,'cases',cases,'raw',{rawData},'passed',~any(cases.ClaimContradictionAtSamples)&&~any(strcmp(cases.Status,'TEST_EXCEPTION'))&&~any(strcmp(cases.Status,'PAPER_EVALUATION_ERROR')));
end
function v=metrics(x,T,P,part,cfg,tau)
[dx,d]=CBF_COMMON_MODEL(x,[T;tau],P);q=x(14:16);G=CBF_COMMON_GEOMETRY(P);a=P.cableL/2+cfg.paperCableAxialMarginM;b=cfg.paperCableRadiusM;
cent=[d.pDrone,d.pLoad-P.cableL/2*q,d.pLoad];Q={G.droneSafetyRadius^2*eye(3),b*b*eye(3)+(a*a-b*b)*q*q',G.loadSafetyRadius^2*eye(3)};
gaps=zeros(1,3);gr=zeros(1,3);for i=1:3
    D=cent(:,i)-part.center(:);n=D/max(norm(D),realmin);gaps(i)=norm(D)-sqrt(max(0,n'*Q{i}*n))-part.params.radius;gr(i)=cent(3,i)-sqrt(Q{i}(3,3));
end
fc=P.mL*(P.m*P.cableL*dot(d.pTdot,d.pTdot)-T*q'*d.b3)/(P.m+P.mL);
shift=cfg.paperLoadSphereOffsetM;shiftgap=norm(d.pLoad-shift*q-part.center(:))-G.loadSafetyRadius-shift-part.params.radius;
bodyH=d.b3(3)-cosd(cfg.paperBodyTiltMaxDeg);cableH=-q(3)-cosd(cfg.paperCableTiltMaxDeg);
% b3 derivative from quaternion derivative, independently evaluated
qq=x(1:4);qd=dx(1:4);bd=[2*(qd(2)*qq(4)+qq(2)*qd(4)+qd(1)*qq(3)+qq(1)*qd(3));2*(qd(3)*qq(4)+qq(3)*qd(4)-qd(1)*qq(2)-qq(1)*qd(2));2*(qq(1)*qd(1)-qq(2)*qd(2)-qq(3)*qd(3)+qq(4)*qd(4))];
BQ=bodyH-.0105*dot(x(5:6),x(5:6));FQ=bd(3)-2*.0105*dot(x(5:6),dx(5:6))+4*BQ;
cl=.762*2/(2*(.762+.14)*9.81);vQ=d.pTdot;accQ=cross(dx(17:19),q)+cross(x(17:19),vQ);
E=cableH-cl*dot(vQ,vQ);psi=-vQ(3)-2*cl*dot(vQ,accQ)+8*E;
v=[gaps,min(gr),bodyH,cableH,fc,shiftgap,BQ,FQ,E,psi];
end
function part=obstacle(c)
part=struct('kind','sphere','center',c(:),'R',eye(3),'params',struct('radius',.4),'obstacleName','testSphere','name','testSphere');
end
function x=state_case(k)
x=[1;0;0;0;zeros(3,1);0;0;2;zeros(3,1);0;0;-1;zeros(3,1)];
if k==2,x(1:4)=[cos(.1);0;sin(.1);0];x(5:7)=[.1;-.2;.05];x(11:13)=[.4;0;0];x(14:16)=[sin(.15);0;-cos(.15)];x(17:19)=[0;.2;0];end
if k==3,x(14:16)=[sin(.5);0;-cos(.5)];x(17:19)=[0;1.5;0];end
end
function [B,q,b3,Btau]=force_map(x,T,P)
a=x(1);b=x(2);c=x(3);d=x(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
q=x(14:16);b3=R(:,3);Btau=[-R(:,2)/P.J(1),R(:,1)/P.J(2)];B=[b3,T*Btau];
end
function write_text(file,s)
f=fopen(file,'w','n','UTF-8');assert(f>=0);cc=onCleanup(@()fclose(f));fprintf(f,'%s',s);clear cc
end
function finish(work,pth,wd,rs)
cd(wd);path(pth);rng(rs);if isfolder(work),rmdir(work,'s');end
end
