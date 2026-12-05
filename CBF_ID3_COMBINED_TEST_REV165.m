function report=CBF_ID3_COMBINED_TEST_REV165(mode)
% Single-file combined flight regression + offline CBF feasibility audit.
% Default full: 9 scenes x 4 policies, 128000 nominal control intervals.
% Optional 'audit': unit tests only; 'smoke': 2 s flight plumbing only;
% 'focus': +/-X and stationary x 4, no ascent. Full is recommended.
% No production files, generated functions, original model or settings changed.
% No previous result ZIP required. Exactly one result ZIP beside this file.
if nargin<1,mode='full';end
mode=char(mode);assert(any(strcmp(mode,{'full','focus','smoke','audit'})),'REV165:Mode','Use full, focus, smoke or audit');
root=fileparts(mfilename('fullpath'));H=.025;
out=fullfile(root,'CBF_ID3_COMBINED_REV165_RESULTS.zip');
oldpath=path;oldrng=rng;work=tempname;
[ok,msg]=mkdir(work);assert(ok,'REV165:TempCreate','%s',msg);
cleanup=onCleanup(@()cleanup156(oldpath,oldrng,work)); %#ok<NASGU>
data=fullfile(work,'results');mkdir(data);
start=tic;S=struct([]);fatal='';expectedRuns=36;cbfAudit=struct('attempted',0,'completed',0,'fatal','NOT_RUN');
try
 project=root;if ~isfile(fullfile(project,'DRONE.m'))&&isfile(fullfile(root,'project','DRONE.m')),project=fullfile(root,'project');end
 % Only known production dependency roots are added temporarily. Existing
 % generated functions are read, not re-created. No recursive project clone.
 preparePaths156(project,data);
 writeText152(fullfile(data,'BUILD_ID.txt'),sprintf('REV165_COMBINED_PROGRESS_V1\nSource: %s\n',mfilename('fullpath')));
 fprintf('[REV165_COMBINED_PROGRESS_V1] %s\n',mfilename('fullpath'));
 packetSelftest151();generalSelftest158(data);stallGateSelftest162(data);detourSelftest162(data);partialSelftest164(data);localSelftest164(data);progressSelftest165(data);
 % Existing scene constructed ONCE. Axis-specific worlds are value-struct subsets.
 world=DRONE_OBSTACLES('scene_cylinders_high_side','single_ellipsoid','ground_z0');
 assert(isstruct(world)&&isfield(world,'baseParts')&&isfield(world,'sourceObjects'),'REV165:WorldInterface');
 assert(all(ismember({'a','e'}, {world.objects.name})),'REV165:Scene','Existing scene must contain a and e.');
 % Axis-aligned flights through existing a (horizontal) or e (vertical).
 % Stationary reference is safe at its endpoint but starts off-target,
 % with a between initial plant and target. No fake CBF event or moving scene.
 % Full horizontal and ascent cases approximate recent GUI flight routes.
 cases=struct('name',{'Y_PLUS_FULL','Y_MINUS','X_PLUS','X_MINUS','Z_PLUS_FULL','Z_MINUS','CURVE_XYZ_FAST','STOP_REVERSE','BLOCKED_STATIONARY'}, ...
  'points',{[0 0 3;0 40 3],[0 17 3;0 3 3],[-7 10 3;7 10 3],[7 10 3;-7 10 3],[0 0 3;0 0 40],[.5 .35 25;.5 .35 7], ...
  [0 0 3;0 40 3],[0 4 3;0 8 3],[1.628826 15.313332 3.003421;0 19 3]}, ...
  'scene',{'FULL','A_ONLY','A_ONLY','A_ONLY','FULL','E_ONLY','FULL','A_ONLY','FULL'}, ...
  'duration',{120,55,90,90,110,65,95,110,65}, ...
  'route',{'STRAIGHT','STRAIGHT','STRAIGHT','STRAIGHT','STRAIGHT','STRAIGHT','CURVE_XYZ','STOP_REVERSE','STATIONARY'}, ...
  'speed',{.5,.5,.5,.5,.5,.5,1,1,0});
 if strcmp(mode,'smoke'),cases=cases(2);cases.duration=2;
 elseif strcmp(mode,'focus'),cases=cases([3,4,9]);
  elseif strcmp(mode,'audit'),cases=cases([]);end
 methods={'REV162_BASELINE','PARTIAL_XYZ','LOCAL_XYZ','PROGRESS_XYZ'};expectedRuns=numel(cases)*numel(methods);
 for c=1:numel(cases)
  w=world;
  if strcmp(cases(c).scene,'A_ONLY'),w=subsetWorld156(world,{'a'},'A_ONLY');elseif strcmp(cases(c).scene,'E_ONLY'),w=subsetWorld156(world,{'e'},'E_ONLY');elseif strcmp(cases(c).scene,'CLEAR_MEMORY'),w=subsetWorld156(world,{},'CLEAR_MEMORY');end
  for m=1:numel(methods)
   tag=[cases(c).name,'_',methods{m}];fprintf('\n[REV165] %s\n',tag);folder=fullfile(data,tag);mkdir(folder);
   try
    ss=run152(cases(c),methods{m},w,H,folder);
   catch ME
    msg=getReport(ME,'extended','hyperlinks','off');writeText152(fullfile(folder,'ERROR.txt'),msg);fprintf(2,'%s\n',msg);
    ss=emptySummary152(cases(c),methods{m},H);ss.stopReason="INITIALIZATION_OR_OUTPUT_ERROR";
   end
   if isempty(S),S=ss;else,S(end+1)=ss;end %#ok<AGROW>
   % If the first flight cannot even start, report once; do not repeat the
   % same failed initialization across runs. Keep partial trace for analysis.
   if c==1&&m==1&&ss.cycles==0,error('REV165:FirstRunFailed','First run did not start; inspect its ERROR.txt in the result ZIP.');end
  end
 end
 % Paired initial/prefix check; independent states after intervention.
 P=cell(numel(cases)*(numel(methods)-1),8);Q=cell(size(P,1),9);row=0;
 for c=1:numel(cases)
  for m=2:numel(methods)
  f1=fullfile(data,[cases(c).name,'_',methods{1}],'DETAIL.csv');f2=fullfile(data,[cases(c).name,'_',methods{m}],'DETAIL.csv');
  N=0;err=NaN;uerr=NaN;nomerr=NaN;passed=false;why='MISSING_TRACE';M=0;pe=NaN;ue=NaN;je=NaN;ph=false;fullMatch=false;firstGuide=NaN;
  if isfile(f1)&&isfile(f2)
   A=readtable(f1);B=readtable(f2);K=min(height(A),height(B));
   if K>0
    ii=find(B.partialApplied(1:K)>0,1);if isempty(ii),M=K;else,M=ii-1;firstGuide=B.time(ii);end
    if M>0
     cols={'pDx','pDy','pDz','roll','pitch','yaw','vDx','vDy','vDz','wX','wY','wZ','pLx','pLy','pLz','vLx','vLy','vLz','qLx','qLy','qLz','wLx','wLy','wLz'};pe=max(abs(A{1:M,cols}-B{1:M,cols}),[],'all');
     cols={'T0','nu','tauX','tauY','tauZ'};aa=A{1:M,cols};ue=max(abs(aa-B{1:M,cols})./(1+abs(aa)),[],'all');
     cols={'targetX','targetY','targetZ','targetVx','targetVy','targetVz'};je=max(abs(A{1:M,cols}-B{1:M,cols}),[],'all');ph=all(string(A.phase(1:M))==string(B.phase(1:M))&string(A.cbfStatus(1:M))==string(B.cbfStatus(1:M)));
     fullMatch=M==height(A)&&M==height(B)&&pe<1e-7&&ue<1e-7&&je<1e-7&&ph;
    end
    stop=find(~strcmp(string(A.phase(1:K)),'NOMINAL')|~strcmp(string(B.phase(1:K)),'NOMINAL'),1);if isempty(stop),N=K;else,N=stop-1;end
    if N>0
     err=max(abs(A{1:N,{'pDx','pDy','pDz','pLx','pLy','pLz'}}-B{1:N,{'pDx','pDy','pDz','pLx','pLy','pLz'}}),[],'all');
     uerr=max(abs(A{1:N,{'T0','nu','tauX','tauY','tauZ'}}-B{1:N,{'T0','nu','tauX','tauY','tauZ'}})./(1+abs(A{1:N,{'T0','nu','tauX','tauY','tauZ'}})),[],'all');
     nomerr=max(abs(A{1:N,{'Traw','tauXraw','tauYraw','tauZraw'}}-B{1:N,{'Traw','tauXraw','tauYraw','tauZraw'}}),[],'all');
     passed=err<1e-7&&uerr<1e-7&&nomerr<1e-7;why='PRE_FIRST_CORRECTION_ONLY';
    end
   end
  end
  row=row+1;P(row,:)={cases(c).name,methods{m},N,err,uerr,nomerr,passed,why};Q(row,:)={cases(c).name,methods{m},M,firstGuide,pe,ue,je,ph,fullMatch};
  end
 end
 writetable(cell2table(P,'VariableNames',{'scenario','candidate','prefixCycles','maxPositionDiff','maxNormalizedAppliedDiff','maxRawDiff','matched','scope'}),fullfile(data,'PAIRED_PREFIX.csv'));
 writetable(cell2table(Q,'VariableNames',{'scenario','candidate','prePartialCycles','firstPartialTime','maxStateDiff','maxNormalizedAppliedDiff','maxTargetDiff','phaseAndCbfStatusMatch','fullStateInputPVMatch'}),fullfile(data,'PAIRED_POLICY_PREFIX.csv'));
catch ME
 fatal=getReport(ME,'extended','hyperlinks','off');writeText152(fullfile(data,'FATAL.txt'),fatal);fprintf(2,'%s\n',fatal);
end
if ~isempty(S),writetable(struct2table(S),fullfile(data,'SUMMARY.csv'));end
% Both studies use this invocation's traces in memory/on temporary disk.
% The offline diagnostic never alters an online CBF decision or a live flight.
if ~strcmp(mode,'audit') && ~strcmp(mode,'smoke')
 try
  cbfAudit=auditFailures165(data,world);
 catch ME
  cbfAudit=struct('attempted',0,'completed',0,'fatal',getReport(ME,'extended','hyperlinks','off'));
  writeText152(fullfile(data,'CBF_AUDIT_FATAL.txt'),cbfAudit.fatal);
 end
end
n=0;if ~isempty(S),n=sum([S.completed]);end
report=struct('mode',mode,'completedRuns',n,'attemptedRuns',numel(S),'expectedRuns',expectedRuns,'wallSeconds',toc(start),'fatal',fatal,'cbfAudit',cbfAudit,'output',out);
writeText152(fullfile(data,'REPORT.txt'),sprintf('REV165 COMBINED: live source, nonlinear closed loop, ideal state feedback. Mode %s. Flights %d/%d; attempted %d. Offline CBF audits %d/%d. Wall %.3f s.\nFlight fatal: %s\nCBF audit fatal: %s\n',mode,n,expectedRuns,numel(S),cbfAudit.completed,cbfAudit.attempted,report.wallSeconds,fatal,cbfAudit.fatal));
writeText152(fullfile(data,'SCOPE.txt'),['All runs use live installed HLC, original MODEL_CLASS, CBF, sensor and generated functions. ', ...
 'Baseline is the installed REV162 correction; candidates use an identical local copy with partial return only while the existing geometry screen blocks and the prior physical gate permits return. LOCAL_XYZ also operates at low speed; all methods retain stall detour precedence. ', ...
 'Candidates: full projected displacement XYZ, LOCAL_XYZ, and PROGRESS_XYZ. New candidate scores actual composed smoothed velocity relative to baseline carry, requires positive ideal total progress and positive improvement, retains detour precedence. Seven subsets, no fixed axis priority. Local geometry is not a certificate. No extra HLC/QP online. Offline CBF_AUDIT uses same-run first-failure snapshots, checks exact replay and all affine rows, compares one-interval candidate responses. No online fallback change. ', ...
 'The two full scenes approximate GUI route geometry, not exact GUI replay: true-state feedback, equilibrium seed, no takeoff/landing, time origin at flight. CBF settings unchanged. ', ...
 'First CBF failure snapshots saved for later joint feasibility investigation; no CBF redesign. Centerline sampled intersection only. ', ...
 'referenceCorrectionMs is correction alone; applicationSyncMs, physical packet, waypoint, HLC and CBF are separate. FIX1 confirms each plant interval once at the end of its own iteration, before reading the updated controller result and building the next-sample physical event. This is causally before the next reference and HLC. controlCycleMs=loopMs-plantMs (includes application confirmation and physical packet, although they occur after the plant step); loopMs includes original plant and confirmation. recordedCycleMs adds memory recording. No routine file output inside measurement. ', ...
 'PARTIAL_AXIS.csv summarizes signed position and velocity corrections and partial projection activity. Test does not alter installed source or generate.']);
% Stage archive before touching the previous result. Do not change attributes
% or force overwrite a locked file. This ZIP and all CSV/MAT intermediates
% remain inside the one temp folder until the archive is complete.
try
 staged=fullfile(work,'result.zip');listing=dir(data);listing=listing(~ismember({listing.name},{'.','..'}));zip(staged,{listing.name},data);
 assert(isfile(staged),'REV165:ZipMissing');
 if isfile(out),delete(out);assert(~isfile(out),'REV165:ResultLocked','Existing result ZIP could not be deleted. Close it and rerun.');end
 [ok,msg]=movefile(staged,out);assert(ok,'REV165:ResultMove','%s',msg);
 fprintf('\n[REV165] %d/%d completed; results: %s\n',n,expectedRuns,out);
catch ME
 report.fatal=sprintf('%s\nRESULT OUTPUT ERROR: %s',report.fatal,ME.message);report.output='';
 fprintf(2,'[REV165] Cannot write result ZIP: %s\n',ME.message);
end
% onCleanup restores path/RNG and removes ONLY this invocation's temp folder.
end

function preparePaths156(project,data)
assert(isfile(fullfile(project,'DRONE.m')),'REV165:ProjectRoot','Put this m-file at common_matlab root (DRONE.m not found).');
% Restrict automatic path registration to existing directories. No @class,
% private, hidden or generated directories created by this test.
sub={'assets','model','controller','reference','template','mode/SuspendedLoad','TRIGGER_LIGHT/TESTS/REFERENCE_DRONE_OBSTACLES/DRONE_OBSTACLES'};
for j=1:numel(sub)
 d=fullfile(project,strrep(sub{j},'/',filesep));if isfolder(d),addpath(genpath(d),'-begin');end
end
gd=fullfile(project,'model','substance','CBF_GENERATOR','REAL','HOCBF_D2T_OBSTACLE_3D','GENERATED');
if isfolder(gd),addpath(gd,'-begin');end
addpath(project,'-begin');rehash;
req={'DRONE','DRONE_PARAM_SUSPENDED_LOAD','MODEL_CLASS','STATE_CLASS','HLC_SUSPENDED_LOAD_CBF_REAL','Controller_HL_Suspended_Load','CBF_REAL_INIT','CBF_REAL_DISPATCH','CBF_REAL_SCHEME_03_PAPER_EXTENSION','CBF_REAL_SIM_INPUT_ADAPTER','CBF_TRAJ_CORRECTION_STEP','CBF_TRAJ_PHYSICAL_PACKET','CBF_TRAJ_PHYSICAL_EVENT','WAYPOINT_REFERENCE','CBF_SIM_SPHERICAL_SENSOR','DRONE_OBSTACLES','gen_ref_waypoint_smooth','with_load_model_euler_for_HL','Model_Suspended_Load','TIME','state_copy','ra_sim_sensor_config','scene_cylinders_high_side','ground_z0','FUNCTION_CLASS_PROPERTY','PARAMETER_CLASS','wp_governor_step','CBF_REAL_D2T_INPUT_KERNEL','CBF_REAL_ANGLE_SD','CBF_REAL_D2T_JET','CBF_REAL_D2T_OBSTACLE_EVAL','CBF_REAL_D2T_SAMPLED_EVAL','CBF_REAL_D2T_ALL_EVAL','CBF_REAL_D2T_ANGLE_ROWS','CBF_REAL_D2T_CABLE_ANGLE_ROWS','wp_progress_law','wp_pack_reference','wp_compose_scalar','wp_smoothstep13'};
paths=cell(size(req));passed=false(size(req));for j=1:numel(req)
 paths{j}=which(req{j});passed(j)=~isempty(paths{j})&&isfile(paths{j})&&startsWith(string(paths{j}),string([project,filesep]),'IgnoreCase',ispc);
end
writetable(table(req(:),paths(:),passed(:),'VariableNames',{'functionName','resolvedPath','passed'}),fullfile(data,'PATH_CHECK.csv'));
assert(all(passed),'REV165:MissingDependency','Missing/outside current project: %s. No files were generated.',strjoin(req(~passed),', '));
assert(exist('lqrd','file')~=0&&exist('quadprog','file')~=0&&exist('wrapToPi','file')~=0,'REV165:Toolboxes','Requires installed lqrd, quadprog and wrapToPi.');
% Ensure the installed cable generator output and source correspond. Do not
% demand re-generation of unrelated functions or use archived copies.
n='CBF_REAL_D2T_CABLE_ANGLE_ROWS';f=which(n);src=fullfile(fileparts(fileparts(f)),[n,'_SOURCE.m']);
assert(isfile(src),'REV165:CableSourceMissing','Missing cable source: %s',src);
match=strcmp(strrep(strrep(fileread(src),[n,'_SOURCE'],n),char(13),''),strrep(fileread(f),char(13),''));
assert(match,'REV165:CableSourceMismatch','Installed cable source and generated file differ. This test does not run generate.');
fprintf('[REV165] Current installed dependencies verified: %d. No source copied/generated.\n',numel(req));
end

function w=subsetWorld156(w,names,label)
% Slice the original world by obstacle ID, including all corresponding
% geometry, source objects and metadata. No extra scene function on disk.
keep=ismember({w.objects.name},names);kp=ismember({w.parts.obstacleName},names);
w.objects=w.objects(keep);w.sourceObjects=w.sourceObjects(keep);w.baseObjects=w.baseObjects(keep);
w.parts=w.parts(kp);w.baseParts=w.baseParts(kp);w.meta=w.meta(keep);
w.partBudgets=w.partBudgets(keep);w.desiredPartBudgets=w.desiredPartBudgets(keep);
w.staticIndices=find(~[w.objects.isDynamic]);w.dynamicIndices=find([w.objects.isDynamic]);w.scene=label;
assert(numel(w.objects)==numel(names)&&all(ismember({w.parts.obstacleName},names)),'REV165:SubsetWorld');
end

function cleanup156(p,r,w)
try,path(p);rehash;catch ME,warning('REV165:PathRestore','%s',ME.message);end
try,rng(r);catch ME,warning('REV165:RngRestore','%s',ME.message);end
try
 if isfolder(w),[ok,msg]=rmdir(w,'s');if ~ok,warning('REV165:TempCleanup','Cannot remove own temporary result folder %s: %s',w,msg);end,end
catch ME,warning('REV165:TempCleanup','Cannot remove own temporary result folder %s: %s',w,ME.message);end
end

function s=run152(C,method,world,H,folder)
N=round(C.duration/H);straight=strcmp(C.route,'STRAIGHT');stationary=strcmp(C.route,'STATIONARY');
routeN=zeros(3,1);if straight,d=(C.points(end,:)-C.points(1,:)).';assert(norm(d)>0);routeN=d/norm(d);end
opts=directionOptions158();opts.trackingCap=false;opts.returnCap=true;opts.smoothReturn=true;opts.adaptiveCurve=true;opts.detourEnabled=true;opts=stallOptions162(opts,H);
s=emptySummary152(C,method,H);rng(152,'twister');
a=DRONE;a.parameter=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");a.parameter.set("loadmass",.14);a.parameter.set("cableL",2);
L=a.parameter.cableL;init=struct('p',C.points(1,:).','q',zeros(3,1),'v',zeros(3,1),'w',zeros(3,1),'pT',[0;0;-1],'wL',zeros(3,1),'vL',zeros(3,1));init.pL=init.p+L*init.pT;
a.plant=MODEL_CLASS(a,Model_Suspended_Load(H,init,1,a));a.estimator.result=struct('state',a.plant.state);
if straight
 wp=WAYPOINT_REFERENCE(a,{'gen_ref_waypoint_smooth',{'pointsXYZ',C.points,'speed',C.speed},6});
else
 % Constructor needs an existing named generator; replace ONLY this local
 % object's generator in memory with the analytic test route. No file writes.
 wp=WAYPOINT_REFERENCE(a,{'gen_ref_waypoint_smooth',{'pointsXYZ',[C.points(1,:);C.points(1,:)+[0 1 0]],'speed',.5},6});
 if stationary,wp.generator=stationaryRoute159(C.points(end,:).');else,wp.generator=analyticRoute158(C.route,C.speed);end
end
routeDuration=wp.generator.duration;goalJet=wp.generator.evaluate(routeDuration);goalLoad=goalJet(1:3)-[0;0;L];
startPoint=C.points(1,:).';if stationary,startPoint=C.points(end,:).';end
assert(norm(wp.generator.evaluate(0)-[startPoint;zeros(25,1)])<1e-8,'REV165:RouteStart');
assert(norm(goalLoad-(C.points(end,:).'-[0;0;L]))<1e-8,'REV165:RouteEnd');
% Audit vertical-cable initial and goal geometry before flight; no extra plant step.
initialState=a.plant.state.get();Z=[initialState(:).';initialState(:).'];Z(2,1:3)=C.points(end,:);Z(2,13:15)=goalLoad.';
[initialHits,initialEll,~]=geometry152(Z,world);validEndpoints=~any(initialHits,2);
E=table(["INITIAL";"GOAL_VERTICAL_CABLE"],validEndpoints,[minfinite152(initialEll(1,:));minfinite152(initialEll(2,:))],'VariableNames',{'endpoint','centerlineClear','minApproxEllipsoidH'});writetable(E,fullfile(folder,'INITIAL_GEOMETRY.csv'));
assert(all(validEndpoints),'REV165:InvalidEndpoint','Initial or goal vertical cable intersects an actual cylinder; no flight started.');
par=Controller_HL_Suspended_Load(H,a);hlc=HLC_SUSPENDED_LOAD_CBF_REAL(a,par,3);a.controller.set_function_class('hlc_suspended',hlc);
assert(norm(hlc.cbfConfig.paperControlScale(:)-[100;.42725;.57001],inf)<1e-4&&hlc.cbfConfig.paperThrustRateRho==0,'REV165:WeightMismatch','Current INIT differs from the agreed center weights [100;.42725;.57001] or rho=0. Nothing has been changed.');
assert(hlc.cbfConfig.paperBodyTiltEnabled&&hlc.cbfConfig.paperCableTiltEnabled&&hlc.cbfConfig.paperGroundEnabled&&hlc.cbfConfig.paperCableObstacleEnabled,'REV165:ConstraintConfig');
assert(strcmp(hlc.cbfConfig.paperPlaneMethod,'CENTER')&&hlc.cbfConfig.paperBodyTiltMaxDeg==40&&hlc.cbfConfig.paperCableTiltMaxDeg==60,'REV165:ConstraintConfig');
config=hlc.cbfConfig;physicalParameters=a.parameter.get();save(fullfile(folder,'RUN_CONFIG.mat'),'config','physicalParameters','par','C','H','init','opts','routeN','routeDuration','goalLoad','-v7');
sensor=CBF_SIM_SPHERICAL_SENSOR(a,world,ra_sim_sensor_config(5));
st=phaseInit151();blend=-expm1(-H/.15);evt=struct('valid',false,'active',false,'gate',false,'why','FIRST_SAMPLE');
tm=TIME(0,H,C.duration);a.cha='t';
assert(ismethod(hlc,'confirmApplication')&&ismethod(wp,'completeProgressCommand'),'REV165:CurrentInterface');
wp.deferProgressCommand=true;
% Restore to initial state after the offline comparison.
tm.t=0;tm.k=1;
% Actual HLC non-flight equilibrium command as the previous applied input.
base=wp.do(tm,'t');base=flightOffset152(base,L);
if stationary
 % Previous command is hover at actual initial state, BEFORE stationary
 % target is enabled at flight t=0. Same one HLC seed call as other runs.
 x=[init.pL;zeros(25,1)];base.state.xd=x;base.state.p=x(1:3);base.state.v=x(5:7);
end
a.reference.result=base;
seed=hlc.do(tm,'t');a.controller.result=seed;a.plant.do(tm,'t');hlc.confirmApplication();
seed=a.controller.result;
assert(seed.physicalIntervalIntegrated&&seed.physicalProjectionCompleted&&seed.physicalApplicationCommitted&& ...
 seed.lastConfirmedApplicationId==seed.applicationId,'REV165:SeedApplication','Hover seed was not physically confirmed.');
expected=(a.parameter.mass+a.parameter.loadmass)*a.parameter.gravity;
assert(norm(seed.input-[expected;0;0;0],inf)<1e-7,'REV165:HoverSeed','Hover input mismatch');
a.cha='f';
% Numeric arrays are preallocated. No file/log writes in timing window.
X=nan(N+1,24);x0=a.plant.state.get();X(1,:)=x0.'; B=nan(N,28);J=B; U=nan(N,4);Raw=U;Hold=nan(N,8);T=nan(N,9);Diag=nan(N,21);G=nan(N,4);Peak=nan(N,4);Guide=nan(N,5);Det=nan(N,8);Demand=nan(N,3);Blocker=strings(N,1);ExtraTime=nan(N,4);Partial=nan(N,19);firstFailure=[];Stall=nan(N,3);BlockerComponent=nan(N,1);
Phase=strings(N,1);Reason=Phase;CBFStatus=Phase;EventReason=Phase;names=cell(N,1);stages=cell(N,1);n=0;err='';
for k=1:N
 try
  tm.t=(k-1)*H;tm.k=k;
  % Causal order: sensor, true state, waypoint/SLOAD equivalent, correction, HLC+CBF, plant.
  allStart=tic;tt=tic;a.sensor.result=sensor.do(tm,'f');sensMs=1000*toc(tt);
  % The previous interval was confirmed at the end of the preceding iteration.
  a.estimator.result.state=a.plant.state;tt=tic;
  base=wp.do(tm,'f');base=flightOffset152(base,L);before=base.state.xd(:);wpMs=1000*toc(tt);
  prevEvt=evt;tt=tic;
  parts=[];if evt.gate,parts=a.sensor.result.cbfObservedWorld.parts;end
  evp=struct('active',evt.active,'returnGate',evt.gate);
  pd=a.plant.state.p(:);p=a.plant.state.pL(:);v=a.plant.state.vL(:);
  partial=emptyPartial164();
  if strcmp(method,'REV162_BASELINE')
   [st,after,g]=CBF_TRAJ_CORRECTION_STEP(st,evp,p,v,pd,before,parts,blend,opts);
  else
   [st,after,g,partial]=candidateStep164(st,evp,p,v,pd,before,parts,blend,opts,method);
  end
  if any(after~=before),base.state=state_copy(base.state);base.state.xd=after;base.state.p=after(1:3);base.state.v=after(5:7);end
  phase=phaseName151(st.mode);a.reference.result=base;
  correctionMs=1000*toc(tt);
  blocked=g.blocked;returnAllowed=g.allowed;geometryMs=g.geometryMs;directionWeight=g.directionWeight;curveAllowance=g.curveAllowance;
  detWeight=g.detourWeight;detGuide=g.detourGuide;detTangent=g.detourTangent;detMs=g.detourMs;desiredTracking=g.desiredTracking;
  blockerName=string(g.blockerName);blockerComponent=g.blockerComponent;stallStart=g.stallStart;reason=g.reason;
  tt=tic;wp.completeProgressCommand(before(1:3),st.mode~=0);wpMs=wpMs+1000*toc(tt);
  tt=tic;cr=hlc.do(tm,'f');a.controller.result=cr;ctrlMs=1000*toc(tt);
  if strcmp(cr.cbf.status,'PAPER_EVALUATION_ERROR')||contains(string(cr.cbf.status),'SOLVER_ERROR')||contains(string(cr.cbf.status),'QUADPROG_REQUIRED')
   save(fullfile(folder,'FAILED_CONTROLLER.mat'),'cr','-v7');
   error('REV165:CBFImplementationError','CBF implementation error (not ordinary infeasibility): %s',cr.cbf.status);
  end
  if k==1
   assert(isfield(cr.cbf,'paperCableAngleMethod')&&strcmp(cr.cbf.paperCableAngleMethod,'BERNSTEIN_HOLD_TERMINAL'),'REV165:CableMethod','Existing CBF is not reporting the agreed cable angle method. No generator will be run by this test.');
  end
  % HLC publishes an uncommitted candidate. Do not consume it as an applied
  % physical interval; the packet adapter correctly rejects it at this point.
  candidateId=cr.applicationId;
  assert(~cr.physicalApplicationCommitted,'REV165:PrematureCommit');
  tt=tic;a.plant.do(tm,'f');plantMs=1000*toc(tt);
  syncStart=tic;hlc.confirmApplication();syncMs=1000*toc(syncStart);
  % IMPORTANT: cr returned by do() is a stale value struct. Read the updated
  % controller result, which now contains the physically confirmed interval.
  cr=a.controller.result;
  assert(cr.physicalIntervalIntegrated&&cr.physicalProjectionCompleted&& ...
   cr.physicalApplicationCommitted&&cr.applicationId==candidateId&& ...
   cr.lastConfirmedApplicationId==candidateId,'REV165:ApplicationEvidence', ...
   'Plant interval was not integrated, projected and committed for this candidate.');
  tt=tic;[evt,peak]=event152(cr,H,hlc.cbfConfig);packetMs=1000*toc(tt);
  loopMs=1000*toc(allStart);controlCycleMs=loopMs-plantMs;
  offlinePacketMs=0;
  if k==1&&~evt.valid
   save(fullfile(folder,'FAILED_FIRST_PACKET.mat'),'cr','evt','candidateId','H','-v7');
   error('REV165:PacketInterface','Initial confirmed physical packet invalid: %s',evt.why);
  end
  c=cr.cbf;h=c.paperHold;u=double(cr.input(:));raw=double(cr.tmp(:));
  xx=a.plant.state.get();assert(numel(xx)==24&&isreal(xx)&&all(isfinite(xx)),'REV165:PlantNonfinite');
  assert(numel(after)==28&&all(isfinite(after))&&isreal(after),'REV165:ReferenceNonfinite');
  assert(isequal(after(9:28),before(9:28))&&isequal(after([4 8]),before([4 8])),'REV165:HighOrderChanged');assert(~strcmp(phase,'RETURN')||(prevEvt.gate&&returnAllowed),'REV165:ReturnGateLost');
  [tmin,tmax]=thrustRange152(h,H);[dh,dg,dd,sl,so,sg]=barriers152(c);
  X(k+1,:)=xx.';B(k,:)=before.';J(k,:)=after.';U(k,:)=u.';Raw(k,:)=raw.';Hold(k,:)=[h.T0,h.q0,h.nu,h.Tend,h.qEnd,tmin,tmax,tmax-tmin];
  T(k,:)=[sensMs,wpMs,correctionMs,packetMs,correctionMs+packetMs,1000*cr.controllertime,getnum152(c,'elapsedMs'),ctrlMs,plantMs];
  G(k,:)=[wp.virtualTime,wp.rateState(6),wp.heldRateCommand,wp.lastPositionError];
  Diag(k,:)=[loopMs,offlinePacketMs,double(prevEvt.valid),double(prevEvt.active),double(prevEvt.gate),double(evt.valid),double(evt.active),double(evt.gate),double(c.success),getnum152(c,'appliedWithoutCertificate'),getnum152(c,'nominalFeasible'),getnum152(c,'observedParts'),getnum152(c,'paperCurrentTensionN'),dh,dg,dd,sl,so,sg,getnum152(c,'solverUsed'),double(any(strcmp(a.sensor.result.cbfSensorReport.detectedObjectNames,'d')))];
  Guide(k,:)=[blocked,double(returnAllowed),geometryMs,directionWeight,curveAllowance];Det(k,:)=[detWeight,detMs,detGuide.',detTangent.'];Demand(k,:)=desiredTracking.';Blocker(k)=blockerName;BlockerComponent(k)=blockerComponent;
  Peak(k,:)=peak.';Phase(k)=string(phase);Reason(k)=string(reason);CBFStatus(k)=string(c.status);EventReason(k)=string(evt.why);
  if isfield(c,'constraintNames')&&isfield(c,'paperAllStages'),names{k}=c.constraintNames;stages{k}=c.paperAllStages;end
  Stall(k,:)=[st.stallCount*H,double(st.stallLatched),double(stallStart)];
  Partial(k,:)=[partial.applied,partial.ms,partial.checks,partial.mask(:).',partial.f(:).',partial.projectedError(:).',double(partial.localEvaluated),double(partial.fullEvaluated),double(partial.progressEvaluated),partial.baseProgress,partial.chosenProgress,partial.improvement,partial.rejectedProgress];n=k;
  if isempty(firstFailure)&&~c.success,firstFailure=struct('time',tm.t,'state',X(k,:).','originalJet',before,'modifiedJet',after,'nominal',raw,'applied',u,'diagnostics',c,'config',hlc.cbfConfig,'observedWorld',a.sensor.result.cbfObservedWorld);end
  recordedCycleMs=1000*toc(allStart);ExtraTime(k,:)=[controlCycleMs,recordedCycleMs-loopMs,recordedCycleMs,syncMs];
  if mod(k,800)==0,fprintf('  t=%6.1f/%g, phase=%s, load=(%.2f,%.2f,%.2f)\n',tm.t,C.duration,phase,xx(13),xx(14),xx(15));end
 catch ME
  err=getReport(ME,'extended','hyperlinks','off');fprintf(2,'[REV165] %s t=%.3f: %s\n',method,tm.t,ME.message);break
 end
end
% Every completed interval, including the last, is already confirmed.
if ~isempty(err),writeText152(fullfile(folder,'ERROR.txt'),err);end
s.cycles=n;s.completed=n==N&&isempty(err);s.stopReason="FULL_HORIZON";if ~s.completed,s.stopReason="EXECUTION_ERROR";end
s.lastTime=n*H;
% Save raw diagnostics including final integrated state. A completed interval is counted only after plant advance.
X=X(1:n+1,:);B=B(1:n,:);J=J(1:n,:);U=U(1:n,:);Raw=Raw(1:n,:);Hold=Hold(1:n,:);T=T(1:n,:);Diag=Diag(1:n,:);G=G(1:n,:);Peak=Peak(1:n,:);Guide=Guide(1:n,:);Det=Det(1:n,:);Demand=Demand(1:n,:);Blocker=Blocker(1:n);Phase=Phase(1:n);Reason=Reason(1:n);CBFStatus=CBFStatus(1:n);EventReason=EventReason(1:n);names=names(1:n);stages=stages(1:n);ExtraTime=ExtraTime(1:n,:);Stall=Stall(1:n,:);BlockerComponent=BlockerComponent(1:n,:);Partial=Partial(1:n,:);
if ~isempty(firstFailure),save(fullfile(folder,'FIRST_CBF_FAILURE.mat'),'firstFailure','physicalParameters','H','-v7');end
stateNames={'pDx','pDy','pDz','roll','pitch','yaw','vDx','vDy','vDz','wX','wY','wZ','pLx','pLy','pLz','vLx','vLy','vLz','qLx','qLy','qLz','wLx','wLy','wLz'};
ST=array2table([(0:n)'*H,X],'VariableNames',[{'time'},stateNames]);
qnorm=vecnorm(X(:,19:21),2,2);body=acosd(max(-1,min(1,cos(X(:,4)).*cos(X(:,5)))));cable=acosd(max(-1,min(1,-X(:,21)./max(qnorm,realmin))));
ST.bodyTiltDeg=body;ST.cableTiltDeg=cable;ST.cableNormError=abs(qnorm-1);ST.cableLengthError=abs(vecnorm(X(:,1:3)-X(:,13:15),2,2)-L);
[hit,ell,obsNames]=geometry152(X,world);ST.centerlineHitAny=any(hit,2);ST.minCenterlineEllipsoidH=nan(n+1,1);if ~isempty(ell),ST.minCenterlineEllipsoidH=min(ell,[],2);end
for j=1:numel(obsNames),ST.(['hit_',obsNames{j}])=hit(:,j);ST.(['ellH_',obsNames{j}])=ell(:,j);end
writetable(ST,fullfile(folder,'STATES.csv'));
if n==0,return;end
% All diagnostic processing below is outside measured flight loop.
K=X(1:n,:);refSpeed=vecnorm(B(:,5:7),2,2);moving=refSpeed>1e-5;
localN=zeros(n,3);localN(moving,:)=B(moving,5:7)./refSpeed(moving);
localAlong=sum(K(:,16:18).*localN,2);localTarget=sum(J(:,5:7).*localN,2);
if straight
 progress=(X(:,13:15)-init.pL.')*routeN;vAlong=K(:,16:18)*routeN;vRef=B(:,5:7)*routeN;vTarget=J(:,5:7)*routeN;
else
 % Signed along-tangent integral, NOT a nearest-point route coordinate.
 progress=[0;cumsum(H*localAlong)];vAlong=localAlong;vRef=refSpeed;vTarget=localTarget;
end
cor=J-B;corrP=vecnorm(cor(:,1:3),2,2);corrV=vecnorm(cor(:,5:7),2,2);pvErr=vecnorm(K(:,13:15)-B(:,1:3),2,2);vvErr=vecnorm(K(:,16:18)-B(:,5:7),2,2);
rawExcess=any(Raw<[0,-1,-1,-1]-1e-9|Raw>[20,1,1,1]+1e-9,2);
duRaw=[NaN;vecnorm(diff(Raw(:,2:3)),2,2)];duApplied=[NaN;vecnorm(diff(U(:,2:3)),2,2)];
D=[ST(1:n,:),array2table([B(:,1:3),B(:,5:7),J(:,1:3),J(:,5:7),Raw,U(:,2:4),Hold, G,Peak, T,Diag,progress(1:n),vAlong,vRef,vTarget,corrP,corrV,pvErr,vvErr,rawExcess,duRaw,duApplied,max(abs(cor(:,9:28)),[],2)],'VariableNames',{'baseX','baseY','baseZ','baseVx','baseVy','baseVz','targetX','targetY','targetZ','targetVx','targetVy','targetVz','Traw','tauXraw','tauYraw','tauZraw','tauX','tauY','tauZ','T0','Tdot0','nu','Tend','TdotEnd','thrustMin','thrustMax','thrustRange','virtualTime','governorRate','governorCommand','governorError','peakDeltaT','peakDeltaTauX','peakDeltaTauY','peakDeltaTauZ','sensorMs','waypointMs','referenceCorrectionMs','onlinePacketMs','trajectoryTotalMs','hlcFormulaMs','cbfMs','controllerWallMs','plantMs','loopMs','offlinePacketMs','prevValid','prevActive','prevGate','currentValid','currentActive','currentGate','cbfSuccess','uncertified','nominalFeasible','observedParts','tensionN','minObstacleH','minGroundH','hD','minStage','minObstacleStage','minGroundStage','solverUsed','dObserved','alongDistance','alongSpeed','baseAlongSpeed','targetAlongSpeed','correctionPNorm','correctionVNorm','originalPError','originalVError','rawOutOfBox','rawTorqueJump','appliedTorqueJump','maxCorrectionD2toD6'})];
D.phase=Phase;D.reason=Reason;D.cbfStatus=CBFStatus;D.currentEventReason=EventReason;
va=localTarget;vc=vecnorm(J(:,5:7)-va.*localN,2,2);
D=[D,array2table([Guide,va,vc,refSpeed,double(moving),localAlong,vecnorm(K(:,16:18),2,2)],'VariableNames',{'returnGeometryBlocked','returnAllowed','returnGeometryMs','directionWeight','curveAllowanceM','guideAlongSpeed','guideCrossSpeed','referenceSpeed','referenceMoving','localAlongSpeed','actualSpeed'})];
D=[D,array2table([Det,Demand],'VariableNames',{'detourWeight','detourMs','detourVx','detourVy','detourVz','detourTx','detourTy','detourTz','desiredTrackingX','desiredTrackingY','desiredTrackingZ'})];D.blockingObstacle=Blocker;D.blockingComponent=BlockerComponent;D=[D,array2table([ExtraTime,Stall],'VariableNames',{'controlCycleMs','diagnosticMs','recordedCycleMs','applicationSyncMs','stallDwellSeconds','stallLatched','stallStart'})];
D=[D,array2table(Partial,'VariableNames',{'partialApplied','partialMs','partialChecks','partialMask1','partialMask2','partialMask3','partialVx','partialVy','partialVz','partialErrorX','partialErrorY','partialErrorZ','localEvaluated','fullEvaluated','progressEvaluated','baseProgress','chosenProgress','progressImprovement','progressRejected'})];
axisAudit164(D,folder,H,method);
 assert(~any(D.localEvaluated+D.fullEvaluated+D.progressEvaluated>1),'REV165:MixedBranch');
 assert(~any(D.localEvaluated) || strcmp(method,'LOCAL_XYZ'),'REV165:WrongLocalBranch');
 assert(~any(D.fullEvaluated) || strcmp(method,'PARTIAL_XYZ'),'REV165:WrongFullBranch');
 assert(~any(D.progressEvaluated) || strcmp(method,'PROGRESS_XYZ'),'REV165:WrongProgressBranch');
 assert(all(D.partialApplied==0 | D.localEvaluated==1 | D.fullEvaluated==1 | D.progressEvaluated==1),'REV165:UntrackedPartial');
 I=D.progressEvaluated==1 & D.partialApplied==1;
 ep0=K(:,13:15)-B(:,1:3);dv0=J(:,5:7)-B(:,5:7);actualProgress=-sum(ep0.*dv0,2);
 assert(all(actualProgress(I)>0)&&all(D.progressImprovement(I)>0),'REV165:ProgressSign');
 assert(all(abs(actualProgress(I)-D.chosenProgress(I))<=1e-9*(1+abs(D.chosenProgress(I)))),'REV165:ComposedProgressMismatch');
 writetable(table(D.time,D.progressEvaluated,D.partialApplied,D.baseProgress,D.chosenProgress,D.progressImprovement,D.progressRejected,actualProgress,'VariableNames',{'time','evaluated','applied','baseProgress','chosenProgress','improvement','rejectedProgress','actualTargetProgress'}),fullfile(folder,'PROGRESS_AUDIT.csv'));
 writetable(table(string(method),sum(D.localEvaluated),sum(D.fullEvaluated),sum(D.localEvaluated & D.referenceSpeed<opts.fullDirectionSpeed),sum(D.partialApplied),sum(D.partialApplied & D.referenceSpeed<opts.fullDirectionSpeed),'VariableNames',{'method','localCalls','fullCalls','localLowSpeedCalls','applied','lowSpeedApplied'}),fullfile(folder,'BRANCH_AUDIT.csv'));
assert(~any(D.partialApplied>0 & (D.prevGate~=1|D.prevActive==1|D.returnGeometryBlocked~=1|D.phase~="CARRY"|D.detourWeight>0)),'REV165:PartialGate');
assert(all(D.controlCycleMs<=D.loopMs+1e-9&D.loopMs<=D.recordedCycleMs+1e-9),'REV165:TimingOrder');
assert(~any(D.detourWeight>0 & (D.prevGate~=1 | D.prevActive==1 | D.returnGeometryBlocked~=1 | D.phase~="CARRY" | D.stallLatched~=1)),'REV165:DetourGate');
assert(~any(D.stallStart==1 & (D.stallDwellSeconds<opts.stallTime-1e-12 | D.actualSpeed>opts.stallSpeed+1e-12 | D.detourWeight<=0)), 'REV165:StallStart');
D.lowerOrUncertified=contains(CBFStatus,'UNCERTIFIED')|D.uncertified==1|D.minObstacleStage<-1e-8|D.minGroundStage<-1e-8;
% Distinguish lower-stage loss, numerical decision failure and geometry intersection.
safetyEvents157(D,ST,folder);
writetable(D,fullfile(folder,'DETAIL.csv'));
% Exact original and modified target jets and each named barrier stage for later analysis.
save(fullfile(folder,'JETS_AND_STAGES.mat'),'B','J','names','stages','H','-v7');
phaseAudit152(D,folder,H);timing152(D,folder);motion152(D,folder,H);localMotion158(D,folder,H);limitAudit159(D,B,J,K,opts,folder);curveAudit160(D,B,opts,folder);
s.cbfFailure=sum(D.cbfSuccess==0);s.uncertified=sum(D.uncertified==1);s.invalidPackets=sum(D.currentValid==0);s.interventions=sum(D.currentActive==1);s.rawOut=sum(rawExcess);s.returnRawOut=sum(rawExcess&Phase=="RETURN");s.bodyMaxDeg=max(body);s.cableMaxDeg=max(cable);s.bodyViolationSamples=sum(body>40+1e-8);s.cableViolationSamples=sum(cable>60+1e-8);s.centerlineHitSamples=sum(ST.centerlineHitAny);s.groundBelowSamples=sum(min(X(:,[3 15]),[],2)<0);s.nonpositiveTensionSamples=sum(D.tensionN<=0);s.thrustBoundViolation=sum(D.thrustMin<-1e-8|D.thrustMax>20+1e-8);s.torqueBoundViolation=sum(any(abs(U(:,2:4))>1+1e-8,2));s.obstacleHNegative=sum(D.minObstacleH<0);s.groundHNegative=sum(D.minGroundH<0);s.stageNegative=sum(D.minStage<0);s.minObstacleH=minfinite152(D.minObstacleH);s.minGroundH=minfinite152(D.minGroundH);s.minHD=minfinite152(D.hD);s.dCenterlineHitSamples=0;if any(strcmp(obsNames,'d')),s.dCenterlineHitSamples=sum(hit(:,strcmp(obsNames,'d')));end
s.finalAlong=progress(end);s.meanAlongSpeed=progress(end)/(n*H);s.reverseSeconds=H*sum(vAlong<0);s.maxLoadZ=max(X(:,15));s.finalLoadZ=X(end,15);s.finalTargetZ=J(end,3);s.finalTargetVz=J(end,7);s.finalGoalError=norm(X(end,13:15).'-goalLoad);s.finalPhase=Phase(end);s.firstGoalTime=NaN;
goalerr=vecnorm(X(:,13:15)-goalLoad.',2,2);goalok=goalerr<=.1 & vecnorm(X(:,16:18),2,2)<=.05;
finished=G(:,1)>=routeDuration-1e-8; % sample at beginning of interval
if ~straight,goalok=goalok&[finished;finished(end)];end % no start-as-goal on closed/reversed routes
at=find(goalok,1);if ~isempty(at),s.firstGoalTime=(at-1)*H;end
s.referenceDuration=routeDuration;s.finalVirtualTime=G(end,1);s.referenceFinished=finished(end);s.finalSpeed=norm(X(end,16:18));
s.firstSettledTime=firstTime157(D.time,goalok(1:n)&finished&Phase=="NOMINAL");
s.meanMovingLocalSpeed=mean(localAlong(moving));s.referenceArcLength=sum(H*refSpeed);s.actualPathLength=sum(vecnorm(diff(X(:,13:15),1,1),2,2));
s.positionErrorRms=sqrt(mean(pvErr.^2));s.stoppedSamples=sum(~moving);s.stoppedActualSpeedP95=pct152(D.actualSpeed(~moving),95);
s.lowSpeedSamples=sum(refSpeed<opts.fullDirectionSpeed);s.goalSettled=finished(end)&&goalerr(end)<=.1&&s.finalSpeed<=.05&&Phase(end)=="NOMINAL";

lastD=find(D.dObserved==1,1,'last');if ~isempty(lastD),s.dLastSeenTime=D.time(lastD);if lastD<n,s.afterDSeconds=(n-lastD)*H;s.afterDLoadZChange=X(end,15)-X(lastD+1,15);s.afterDTargetZChange=J(end,3)-J(lastD+1,3);s.afterDTargetVzMedian=pct152(J(lastD+1:end,7),50);s.afterDReturnNominal=sum(Phase(lastD:end-1)=="RETURN"&Phase(lastD+1:end)=="NOMINAL");end,end
s.requestedSpeed=C.speed;s.maxReferenceSpeed=max(refSpeed);s.maxReferenceSpeedDuringIntervention=maxfinite152(refSpeed(D.prevActive==1));s.maxCurveAllowance=maxfinite152(D.curveAllowanceM);s.curveAboveOldCap=sum(D.curveAllowanceM>.25+1e-10);s.geometryChecks=sum(isfinite(D.returnGeometryBlocked));s.geometryBlocked=sum(D.returnGeometryBlocked==1);s.returnGeometryLoss=sum(Phase(1:end-1)=="RETURN"&Phase(2:end)=="CARRY"&D.returnGeometryBlocked(2:end)==1);
s.firstObstacleHNegative=firstTime157(D.time,D.minObstacleH<0);s.firstObstacleStageNegative=firstTime157(D.time,D.minObstacleStage<-1e-8);s.firstCenterlineHit=firstTime157(ST.time,ST.centerlineHitAny);s.hitWhileCarry=sum(D.centerlineHitAny&Phase=="CARRY");s.hitWithLowerOrUncertified=sum(D.centerlineHitAny&D.lowerOrUncertified);
s.carryReturn=sum(Phase(1:end-1)=="CARRY"&Phase(2:end)=="RETURN");s.returnCarry=sum(Phase(1:end-1)=="RETURN"&Phase(2:end)=="CARRY");s.returnNominal=sum(Phase(1:end-1)=="RETURN"&Phase(2:end)=="NOMINAL");s.returnGateLoss=sum(Phase=="RETURN"&D.prevGate==0);s.rawTorqueJumpP95=pct152(duRaw,95);s.appliedTorqueJumpP95=pct152(duApplied,95);s.thrustRangeP95=pct152(Hold(:,8),95);s.bodyRateRms=sqrt(mean(sum(K(:,10:12).^2,2)));s.cableRateRms=sqrt(mean(sum(K(:,22:24).^2,2)));s.trajMedian=pct152(D.trajectoryTotalMs,50);s.trajP95=pct152(D.trajectoryTotalMs,95);s.trajMax=max(D.trajectoryTotalMs);s.loopP95=pct152(D.loopMs,95);s.loopOver25=sum(D.loopMs>25);
s.stallStarts=sum(D.stallStart==1);s.firstStallStart=firstTime157(D.time,D.stallStart==1);cut=C.duration-30*strcmp(C.name,'STOP_REVERSE')-35*any(strcmp(C.name,{'X_PLUS','X_MINUS'}));s.settledByOriginalHorizon=isfinite(s.firstSettledTime)&&s.firstSettledTime<=cut;
if n*H>=cut-1e-9,kk=round(cut/H);s.originalHorizonGoalError=goalerr(kk+1);s.originalHorizonPhase=Phase(kk);end
for nm={'controlCycleMs','loopMs','recordedCycleMs'}
 key=nm{1};vv=D.(key);pp=pct152(vv,[50,95,99]);s.([key,'Median'])=pp(1);s.([key,'P95'])=pp(2);s.([key,'P99'])=pp(3);s.([key,'Max'])=max(vv);s.([key,'Over3'])=sum(vv>3);s.([key,'OverPeriod'])=sum(vv>1000*H);
end
s.partialCycles=sum(D.partialApplied>0);s.partialP95=pct152(D.partialMs(D.partialApplied>0),95);s.partialChecks=sum(D.partialChecks);s.blockedSeconds=H*sum(D.returnGeometryBlocked==1);s.correctionOnlyMedian=pct152(D.referenceCorrectionMs(D.phase~="NOMINAL"),50);s.correctionOnlyP95=pct152(D.referenceCorrectionMs(D.phase~="NOMINAL"),95);s.detourCycles=sum(D.detourWeight>0);s.detourP95=pct152(D.detourMs(D.detourWeight>0),95);s.blockedStoppedCycles=sum(D.returnGeometryBlocked==1&D.referenceSpeed<=1e-5&D.actualSpeed<=.01);s.detourStoppedCycles=sum(D.detourWeight>0&D.referenceSpeed<=1e-5);s.initialCenterlineClear=validEndpoints(1);s.goalCenterlineClear=validEndpoints(2);
end

function s=emptySummary152(C,method,H)
s=struct('scenario',string(C.name),'method',string(method),'expectedCycles',round(C.duration/H),'cycles',0,'completed',false,'stopReason',"NOT_RUN",'lastTime',0,'cbfFailure',NaN,'uncertified',NaN,'invalidPackets',NaN,'interventions',NaN,'rawOut',NaN,'returnRawOut',NaN,'bodyMaxDeg',NaN,'cableMaxDeg',NaN,'bodyViolationSamples',NaN,'cableViolationSamples',NaN,'centerlineHitSamples',NaN,'groundBelowSamples',NaN,'nonpositiveTensionSamples',NaN,'thrustBoundViolation',NaN,'torqueBoundViolation',NaN,'obstacleHNegative',NaN,'groundHNegative',NaN,'stageNegative',NaN,'minObstacleH',NaN,'minGroundH',NaN,'minHD',NaN,'dCenterlineHitSamples',NaN,'finalAlong',NaN,'meanAlongSpeed',NaN,'reverseSeconds',NaN,'maxLoadZ',NaN,'finalLoadZ',NaN,'finalTargetZ',NaN,'finalTargetVz',NaN,'finalGoalError',NaN,'finalPhase',"UNKNOWN",'firstGoalTime',NaN,'dLastSeenTime',NaN,'afterDSeconds',NaN,'afterDLoadZChange',NaN,'afterDTargetZChange',NaN,'afterDTargetVzMedian',NaN,'afterDReturnNominal',NaN,'geometryChecks',NaN,'geometryBlocked',NaN,'returnGeometryLoss',NaN,'firstObstacleHNegative',NaN,'firstObstacleStageNegative',NaN,'firstCenterlineHit',NaN,'hitWhileCarry',NaN,'hitWithLowerOrUncertified',NaN,'carryReturn',NaN,'returnCarry',NaN,'returnNominal',NaN,'returnGateLoss',NaN,'rawTorqueJumpP95',NaN,'appliedTorqueJumpP95',NaN,'thrustRangeP95',NaN,'bodyRateRms',NaN,'cableRateRms',NaN,'trajMedian',NaN,'trajP95',NaN,'trajMax',NaN,'loopP95',NaN,'loopOver25',NaN,'referenceDuration',NaN,'finalVirtualTime',NaN,'referenceFinished',false,'finalSpeed',NaN,'firstSettledTime',NaN,'meanMovingLocalSpeed',NaN,'referenceArcLength',NaN,'actualPathLength',NaN,'positionErrorRms',NaN,'stoppedSamples',NaN,'stoppedActualSpeedP95',NaN,'lowSpeedSamples',NaN,'goalSettled',false,'requestedSpeed',C.speed,'maxReferenceSpeed',NaN,'maxReferenceSpeedDuringIntervention',NaN,'maxCurveAllowance',NaN,'curveAboveOldCap',NaN,'detourCycles',NaN,'detourP95',NaN,'blockedStoppedCycles',NaN,'detourStoppedCycles',NaN,'initialCenterlineClear',false,'goalCenterlineClear',false);
s.partialCycles=NaN;s.partialP95=NaN;s.partialChecks=NaN;s.blockedSeconds=NaN;s.correctionOnlyMedian=NaN;s.correctionOnlyP95=NaN;s.stallStarts=NaN;s.firstStallStart=NaN;s.settledByOriginalHorizon=false;s.originalHorizonGoalError=NaN;s.originalHorizonPhase="UNKNOWN";
for nm={'controlCycleMs','loopMs','recordedCycleMs'},for stat={'Median','P95','P99','Max','Over3','OverPeriod'},s.([nm{1},stat{1}])=NaN;end,end
end
function r=flightOffset152(r,L)
% Exact flight branch of archived SUSPENDED_LOAD_REF_ADJUST, no fake sensor.
x=r.state.xd;x(3)=x(3)-L;r.state.xd=x;r.state.p=x(1:3);
end
function [e,peak]=event152(cr,H,cfg)
p=CBF_TRAJ_PHYSICAL_PACKET(cr,H,cfg);d=CBF_TRAJ_PHYSICAL_EVENT(p);peak=d.peakDeltaControl;e=struct('valid',d.valid,'active',d.active,'gate',d.returnGate,'why',d.returnGateReason);
end
function [lo,hi]=thrustRange152(h,H)
a=[h.T0,h.Tend];if h.nu~=0,s=-h.q0/h.nu;if s>0&&s<H,a(end+1)=h.T0+s*(h.q0+.5*h.nu*s);end,end;lo=min(a);hi=max(a);
end
function [oh,gh,dh,sl,so,sg]=barriers152(c)
oh=NaN;gh=NaN;dh=NaN;sl=NaN;so=NaN;sg=NaN;
if isfield(c,'stageValues'),sl=minfinite152(c.stageValues);end
if ~all(isfield(c,{'constraintNames','paperCurrentH','paperAllStages'})),return;end
names=string(c.constraintNames(:));h=c.paperCurrentH(:);v=c.paperAllStages;
if numel(h)~=numel(names)||numel(v)~=numel(names),return;end
ob=startsWith(names,'CABLE_')|startsWith(names,'DRONE_SPHERE_')|startsWith(names,'LOAD_SPHERE_')|startsWith(names,'LOAD_PROTECT_SPHERE_');ob=ob&names~="CABLE_TILT";gr=startsWith(names,'GROUND_');
oh=minfinite152(h(ob));gh=minfinite152(h(gr));dh=minfinite152(h(ob&endsWith(names,'_d')));
if any(ob),so=minfinite152(cellfun(@min,v(ob)));end;if any(gr),sg=minfinite152(cellfun(@min,v(gr)));end
end
function v=getnum152(s,k)
v=NaN;if isfield(s,k)&&isscalar(s.(k))&&(isnumeric(s.(k))||islogical(s.(k))),v=double(s.(k));end
end
function [hit,ell,names]=geometry152(X,world)
% Offline exact line segment vs solid finite cylinder at each stored state.
% No vehicle/cable radius and no intersample guarantee.
obs=world.objects;N=size(X,1);names={obs.name};hit=false(N,numel(obs));ell=nan(N,numel(obs));
for j=1:numel(obs)
 o=obs(j);assert(strcmp(o.type,'cylinder'),'REV165:GeometryScope');A=(X(:,13:15)-o.position)*o.R;B=(X(:,1:3)-o.position)*o.R;d=B-A;z=A(:,3);dz=d(:,3);half=o.params.height/2;low=zeros(N,1);high=ones(N,1);nz=abs(dz)>1e-14;z1=(-half-z(nz))./dz(nz);z2=(half-z(nz))./dz(nz);low(nz)=max(0,min(z1,z2));high(nz)=min(1,max(z1,z2));ok=low<=high& (nz|abs(z)<=half);
 den=sum(d(:,1:2).^2,2);u=-sum(A(:,1:2).*d(:,1:2),2)./max(den,realmin);u=min(high,max(low,u));u(~ok)=0;rad2=sum((A(:,1:2)+u.*d(:,1:2)).^2,2);hit(:,j)=ok&rad2<=o.params.radius^2+1e-12;
 % Approximate ellipsoid centerline metric independent of CENTER barrier.
 p=world.parts(strcmp({world.parts.obstacleName},o.name));if numel(p)==1&&strcmp(p.kind,'ellipsoid')
  aa=((X(:,13:15)-p.center(:).')*p.R)./p.params.axes(:).';bb=((X(:,1:3)-p.center(:).')*p.R)./p.params.axes(:).';dd=bb-aa;u=min(1,max(0,-sum(aa.*dd,2)./max(sum(dd.^2,2),realmin)));ell(:,j)=sum((aa+u.*dd).^2,2)-1;
 end
end
end
function phaseAudit152(D,folder,H)
N=height(D);ix=find([D.phase(1)~="NOMINAL";D.phase(2:end)~=D.phase(1:end-1)]);prev=["NOMINAL";D.phase(1:end-1)];E=D(ix,{'time','phase','reason','prevActive','prevGate','currentActive','cbfSuccess','originalPError','originalVError','correctionPNorm','correctionVNorm','rawTorqueJump','appliedTorqueJump','rawOutOfBox','targetVz','returnGeometryBlocked','returnAllowed','returnGeometryMs'});E.previousPhase=prev(ix);
E.durationPrevious=nan(numel(ix),1);for j=1:numel(ix),if j==1,E.durationPrevious(j)=(ix(j)-1)*H;else,E.durationPrevious(j)=(ix(j)-ix(j-1))*H;end,end
E.maxRawJumpNext8=nan(numel(ix),1);E.maxAppliedJumpNext8=E.maxRawJumpNext8;for j=1:numel(ix),r=ix(j):min(N,ix(j)+8);E.maxRawJumpNext8(j)=maxfinite152(D.rawTorqueJump(r));E.maxAppliedJumpNext8(j)=maxfinite152(D.appliedTorqueJump(r));end
writetable(E,fullfile(folder,'PHASE_EVENTS.csv'));
end
function timing152(D,folder)
phases=["ALL","NOMINAL","CARRY","RETURN","DEGRADED"];types=["ALL","CURRENT_MODIFIED","CURRENT_UNMODIFIED","PREVIOUS_MODIFIED","PREVIOUS_UNMODIFIED","INVALID_PACKET"];fields={'trajectoryTotalMs','referenceCorrectionMs','returnGeometryMs','detourMs','partialMs','applicationSyncMs','onlinePacketMs','waypointMs','hlcFormulaMs','cbfMs','controllerWallMs','sensorMs','plantMs','controlCycleMs','loopMs','diagnosticMs','recordedCycleMs'};R={};
for p=phases,for a=types
 mask=true(height(D),1);if p~="ALL",mask=mask&D.phase==p;end
 switch a,case "CURRENT_MODIFIED",mask=mask&D.currentValid==1&D.currentActive==1;case "CURRENT_UNMODIFIED",mask=mask&D.currentValid==1&D.currentActive==0;case "PREVIOUS_MODIFIED",mask=mask&D.prevValid==1&D.prevActive==1;case "PREVIOUS_UNMODIFIED",mask=mask&D.prevValid==1&D.prevActive==0;case "INVALID_PACKET",mask=mask&D.currentValid==0;end
 for j=1:numel(fields),v=D.(fields{j})(mask);v=v(isfinite(v));if isempty(v),continue;end;ps=pct152(v,[50,95,99]);R(end+1,:)={char(p),char(a),fields{j},numel(v),mean(v),ps(1),ps(2),ps(3),max(v),sum(v>3),sum(v>25)};end %#ok<AGROW>
end,end
writetable(cell2table(R,'VariableNames',{'phase','inputGroup','component','count','meanMs','medianMs','p95Ms','p99Ms','maxMs','over3Ms','over25Ms'}),fullfile(folder,'TIMING.csv'));
end
function v=pct152(x,p)
x=sort(x(isfinite(x)));if isempty(x),v=NaN;else,k=1+(numel(x)-1)*p/100;a=floor(k);b=ceil(k);xa=reshape(x(a),size(k));xb=reshape(x(b),size(k));v=xa+(k-a).*(xb-xa);end
end
function v=minfinite152(x),x=x(isfinite(x));if isempty(x),v=NaN;else,v=min(x);end,end
function v=maxfinite152(x),x=x(isfinite(x));if isempty(x),v=NaN;else,v=max(x);end,end
function writeText152(f,s),id=fopen(f,'w');assert(id>=0,'REV165:FileWrite');c=onCleanup(@()fclose(id));fprintf(id,'%s',s);end
% Exact REV151 packet/event and correction core (method17).
function p=packetID3_151(cr,H)
% Log adapter only. Production common code will consume physical packet, not this ID3 record.
p=struct('valid',false,'nominal',zeros(4,3),'applied',zeros(4,3),'returnEligible',false,'why','INVALID_INTERVAL');
try
 c=cr.cbf;raw=double(cr.tmp(:));u=double(cr.input(:));h=c.paperHold;
 if isfield(c,'paperActuatorFallbackRateReset')&&~isempty(c.paperActuatorFallbackRateReset)&&logical(c.paperActuatorFallbackRateReset),return;end
 b=double(c.paperAdmissibleNuAfterViability(:));v=[raw;u;b;h.T0;h.q0;h.nu;h.Tend;h.qEnd;h.dt;c.paperNominalNuRaw];
 if numel(raw)~=4||numel(u)~=4||numel(b)~=2||~h.active||any(~isfinite(v))||b(1)>b(2)||abs(h.dt-H)>1e-10||abs(u(1)-h.T0)>1e-8||abs(h.Tend-(h.T0+H*h.q0+.5*H^2*h.nu))>1e-8||abs(h.qEnd-(h.q0+H*h.nu))>1e-8||any(u<[0;-1;-1;-1]-1e-8|u>[20;1;1;1]+1e-8),return;end
 nb=min(b(2),max(b(1),double(c.paperNominalNuRaw)));
 p.nominal=[h.T0,H*h.q0,.5*H^2*nb;min(1,max(-1,raw(2:4))),zeros(3,2)];
 p.applied=[h.T0,H*h.q0,.5*H^2*h.nu;u(2:4),zeros(3,2)];p.valid=true;
 p.why='RAW_INPUT_OUT_OF_BOX';if any(raw<[0;-1;-1;-1]-1e-9|raw>[20;1;1;1]+1e-9),return;end
 p.why='CBF_NOT_SUCCESS';if ~c.success,return;end
 p.why='ACCEPTANCE_UNKNOWN';if ~isfield(c,'appliedWithoutCertificate')||~isscalar(c.appliedWithoutCertificate)||~isfield(c,'stageValues'),return;end
 p.why='UNCERTIFIED_FALLBACK';if c.appliedWithoutCertificate,return;end
 p.why='NOMINAL_NOT_FEASIBLE';if ~c.nominalFeasible,return;end
 p.why='CBF_RESIDUAL';if ~isscalar(c.maxViolation)||~isfinite(c.maxViolation)||c.maxViolation>1e-8,return;end
 p.why='CBF_STAGE_NEGATIVE';if any(~isfinite(c.stageValues(:))|c.stageValues(:)<-1e-8),return;end
 p.returnEligible=true;p.why='PREVIOUS_SAMPLE_FEASIBLE';
catch ME,p.valid=false;p.returnEligible=false;p.why=ME.identifier;end
end
function [valid,active,gate,why,peak]=commonEvent151(p)
% Physical profile contract. No CBF ID, barrier values, optimizer or extension derivatives.
valid=false;active=false;gate=false;why=p.why;peak=nan(4,1);
if ~p.valid||~isequal(size(p.nominal),[4,3])||~isequal(size(p.applied),[4,3])||any(~isfinite([p.nominal(:);p.applied(:)])),return;end
valid=true;a=p.applied-p.nominal;peak=max(abs(a(:,1)),abs(sum(a,2)));
for k=1:4
 if a(k,3)~=0,s=-a(k,2)/(2*a(k,3));if s>0&&s<1,peak(k)=max(peak(k),abs(a(k,1)+s*(a(k,2)+s*a(k,3))));end,end
end
active=any(peak>1e-8);if active,why='CBF_INTERVENTION';return;end
gate=logical(p.returnEligible);
end
function packetSelftest151()
p=struct('valid',true,'nominal',[8;0;0;0]*[1,0,0],'applied',[8;0;0;0]*[1,0,0],'returnEligible',true,'why','TEST');
[v,a,g,d,pk]=commonEvent151(p);assert(v&&~a&&g&&all(pk==0)); %#ok<ASGLU>
p.applied(1,:)=[8,4,-4];[v,a,g,~,pk]=commonEvent151(p);assert(v&&a&&~g&&abs(pk(1)-1)<1e-12,'REV151:InteriorProfileDifference');
p.applied=p.nominal;p.returnEligible=false;[v,a,g]=commonEvent151(p);assert(v&&~a&&~g);
p.valid=false;[v,a,g]=commonEvent151(p);assert(~v&&~a&&~g);
p.valid=true;p.returnEligible=true;p.applied(2,1)=.1;[v,a,g,~,pk]=commonEvent151(p);assert(v&&a&&~g&&abs(pk(2)-.1)<1e-12);
end
function s=phaseInit151()
s=struct('mode',0,'quiet',0,'age',0,'corr',zeros(3,7),'trackingError',zeros(3,2),'detourAxis',zeros(3,1),'detourName','','detourComponent',NaN,'stallCount',0,'stallLatched',false,'stallName','','stallComponent',NaN);
end
function n=phaseName151(mode)
names={'NOMINAL','CARRY','RETURN'};n=names{mode+1};
end
function y=clip151(x,r),y=min(r,max(-r,x));end
function y=satNorm151(x,r),y=x*min(1,r/max(norm(x),realmin));end
function motion152(D,folder,H)
R={};groups=["ALL","NOMINAL","CARRY","RETURN","DEGRADED"];
for g=groups
 sel=true(height(D),1);if g~="ALL",sel=D.phase==g;end
 for mode=0:2
  m=sel;if mode==1,m=m&D.currentValid==1&D.currentActive==1;elseif mode==2,m=m&D.currentValid==1&D.currentActive==0;end
  if ~any(m),continue;end
  x=D(m,:);R(end+1,:)={char(g),mode,height(x),mean(x.alongSpeed),pct152(x.alongSpeed,50),H*sum(x.alongSpeed<0),mean(x.targetAlongSpeed),pct152(hypot(x.tauXraw,x.tauYraw),50),pct152(x.rawTorqueJump,95),pct152(x.appliedTorqueJump,95),pct152(x.thrustRange,95),sqrt(mean(x.wX.^2+x.wY.^2+x.wZ.^2)),sqrt(mean(x.wLx.^2+x.wLy.^2+x.wLz.^2)),sum(x.rawOutOfBox),sum(x.cbfSuccess==0)}; %#ok<AGROW>
 end
end
writetable(cell2table(R,'VariableNames',{'phase','inputGroup0All1Modified2Unmodified','count','meanActualAlongSpeed','medianActualAlongSpeed','reverseSeconds','meanTargetAlongSpeed','medianRawXYTorque','rawTorqueJumpP95','appliedTorqueJumpP95','thrustRangeP95','bodyRateRms','cableRateRms','rawOutOfBox','cbfFailures'}),fullfile(folder,'MOTION_BY_PHASE.csv'));
end


function o=directionOptions157()
% Trial guide parameters only. Neither input limits nor CBF settings change.
o=struct('alongReturnCap',.5,'crossReturnCap',.35,'returnGain',.6,'crossDamping',.25,'forwardLook',.75,'backLook',.25,'margin',.15,'quietSamples',16);
end
function [blocked,ib]=returnBlocked157(parts,pL,pD,ep,n,o)
% Conservative directional SCREEN, not a safety certificate. On straight
% routes, consider transverse return of the cable midpoint to the local
% path and longitudinal overlap with current cable plus a short lookahead.
% Only current sensor approximation parts are used. Any separating support
% direction excludes that part from this guide screen; otherwise block.
blocked=false;ib=0;if isempty(parts),return;end
mid=.5*(pL+pD);half=.5*(pD-pL);longHalf=abs(dot(n,half));halfPerp=half-n*dot(n,half);
shift=-(ep-n*dot(n,ep));shift2=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);along=dot(n,d);
 if strcmp(part.kind,'ellipsoid'),ax=part.params.axes(:);R=part.R;rn=norm(ax.*(R.'*n));
 elseif strcmp(part.kind,'sphere'),ax=part.params.radius;rn=ax;
 else,error('REV165:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
 % obstacle projection vs cable interval enlarged in forward/back direction
 if along-longHalf-o.backLook>rn+o.margin || along+longHalf+o.forwardLook<-(rn+o.margin),continue;end
 d=d-n*along;
 if shift2>1e-16,u=min(1,max(0,-dot(d,shift)/shift2));d=d+u*shift;end
 r=norm(d);if r<=1e-12,blocked=true;ib=j;return;end
 z=d/r;
 if strcmp(part.kind,'ellipsoid'),rz=norm(ax.*(R.'*z));else,rz=ax;end
 % Exact support along z for the transverse projection of the ellipsoid
 % and cable half-vector. Overlap does NOT prove collision.
 if r<=rz+abs(dot(z,halfPerp))+o.margin,blocked=true;ib=j;return;end
end
end
function t=firstTime157(time,flag)
k=find(flag,1);t=NaN;if ~isempty(k),t=time(k);end
end
function safetyEvents157(D,ST,folder)
% Offline only. First occurrence is a temporal association, not causality.
labels={'OBSTACLE_H_NEGATIVE','OBSTACLE_STAGE_BELOW_NEG_1E_MINUS_8','GROUND_H_NEGATIVE','CBF_DECISION_FAILURE','LOWER_OR_UNCERTIFIED','CENTERLINE_HIT'};
flags={D.minObstacleH<0,D.minObstacleStage<-1e-8,D.minGroundH<0,D.cbfSuccess==0,D.lowerOrUncertified,ST.centerlineHitAny};
R=cell(numel(labels),9);
for j=1:numel(labels)
 k=find(flags{j},1);R(j,:)={labels{j},sum(flags{j}),NaN,'NONE',NaN,NaN,NaN,NaN,'NONE'};
 if isempty(k),continue;end
 R{j,3}=ST.time(k);
 if k<=height(D),R(j,4:9)={char(D.phase(k)),D.cbfSuccess(k),D.uncertified(k),D.minObstacleH(k),D.minObstacleStage(k),char(D.cbfStatus(k))};else,R{j,4}='FINAL_STATE_NO_CONTROL';end
end
writetable(cell2table(R,'VariableNames',{'event','count','firstTime','phase','decisionSuccess','appliedWithoutCertificate','obstacleH','obstacleStage','status'}),fullfile(folder,'SAFETY_EVENTS.csv'));
end

function o=directionOptions158()
o=directionOptions157();
o.zeroDirectionSpeed=.005;o.fullDirectionSpeed=.05;
o.curveMarginCap=.25;o.lookTimeCap=1.5;o.trackingCap=true;o.returnCap=true;o.smoothReturn=false;o.adaptiveCurve=false;
end
function [n,w,speed]=localDirection158(vb,o)
% Directional weight is C1 in speed and exactly zero near stationary.
% Neither normalization of zero nor previous/future route orientation needed.
speed=norm(vb);n=zeros(3,1);w=0;
if speed<=o.zeroDirectionSpeed,return;end
n=vb/speed;
a=min(1,(speed-o.zeroDirectionSpeed)/(o.fullDirectionSpeed-o.zeroDirectionSpeed));w=a*a*(3-2*a);
end
function f=returnField158(ep,n,w,o)
% A convex blend of two attractive fields, independent of CBF details.
% e'*f <=0, strictly negative for e~=0, in ideal velocity tracking.
if ~o.returnCap,f=-o.returnGain*ep;return;end
if o.smoothReturn
 % Smooth radial saturation in each subspace; no component-wise tracking cap.
 if w==0,f=-smoothSat160(o.returnGain*ep,o.alongReturnCap);return;end
 ea=dot(n,ep);ec=ep-n*ea;
 f=-n*smoothSat160(o.returnGain*ea,o.alongReturnCap)-smoothSat160(o.returnGain*ec,o.crossReturnCap);
 if w<1,f=w*f-(1-w)*smoothSat160(o.returnGain*ep,o.alongReturnCap);end
 return
end
if w==0,f=-satNorm151(o.returnGain*ep,o.alongReturnCap);return;end
ea=dot(n,ep);ec=ep-n*ea;
a=min(o.alongReturnCap,max(-o.alongReturnCap,-o.returnGain*ea));
f=n*a-satNorm151(o.returnGain*ec,o.crossReturnCap);
if w<1,f=w*f-(1-w)*satNorm151(o.returnGain*ep,o.alongReturnCap);end
end
function [corr,s,reason,ve]=generalCore158(s,active,gate,allowed,ep,ev,n,w,blend,o,detError,detWeight)
% Common correction, depends only on current PV reference and physical event.
if nargin<11,detError=zeros(3,1);detWeight=0;end
old=s.mode;reason='NONE';ve=nan(3,1);gate=gate&&~active;allowed=allowed&&gate;
if old==0&&~active,corr=s.corr;return;end
if old==0,s.mode=1;s.quiet=0;reason='PHYSICAL_INTERVENTION';
elseif old==2
 if ~allowed,s.mode=1;s.quiet=0;if gate,reason='DIRECTIONAL_RETURN_BLOCKED';else,reason='RETURN_GATE_LOST';end,end
else
 if allowed,s.quiet=s.quiet+1;else,s.quiet=0;end
 if s.quiet>=o.quietSamples,s.mode=2;s.quiet=0;reason='DIRECTIONAL_QUIET_ELIGIBLE';end
end
if s.mode==1
 along=dot(n,ev);da=-.5*w*along;
 if ~gate&&~active,da=min(0,da);end
 ve=n*da;
 if gate,ve=ve-o.crossDamping*(ev-w*n*along);end
 if gate&&~allowed&&detWeight>0,ve=ve+detWeight*(detError-ve);end
else
 ve=-ev+returnField158(ep,n,w,o);
 % Keep the last orbit orientation through RETURN; reset only at NOMINAL.
end
anchor=s.trackingError(:,2);if old==0,anchor=-ev;end
% The blend is a convex combination. The previous error is already in the
% box when enabled; only the new desired error and initial anchor need clipping.
if o.trackingCap
 rv=[.4;.4;.2];ve=clip151(ve,rv);if old==0,anchor=clip151(anchor,rv);end
end
err=anchor+blend*(ve-anchor);cv=ev+err;
corr=[ep,cv,zeros(3,5)];
if s.mode==2&&allowed&&norm(ep)<=.005&&norm(ev)<=.04&&norm(cv)<=.01
 s.mode=0;s.quiet=0;corr=zeros(3,7);reason='RESIDUAL_COMPLETE';
end
s.corr=corr;s.trackingError(:,1)=0;s.trackingError(:,2)=err;if s.mode==0,s.trackingError(:)=0;s.detourAxis(:)=0;s.detourName='';s.detourComponent=NaN;end
end
function [blocked,extra,ib]=returnBlocked158(parts,pL,pD,ep,n,w,speed,ab,o)
% Only a guide screen. No claim of safety, reachability or recursive feasibility.
% At normal speed retain REV157 geometry, with a bounded curvature allowance.
% At slow speed use full 3D midpoint-to-reference translation with gradually
% reduced forward/back extents, independent of tangent at a stop.
blocked=false;extra=0;ib=0;if isempty(parts),return;end
if w>0,[extra,~]=curveAllowance160(n,w,speed,ab,o);end
o.margin=o.margin+extra;
if w==1,[blocked,ib]=returnBlocked157(parts,pL,pD,ep,n,o);return;end
mid=.5*(pL+pD);half=.5*(pD-pL);shift=-ep+w*n*dot(n,ep);ss=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);
 if ss>1e-16,u=min(1,max(0,-dot(d,shift)/ss));d=d+u*shift;end
 r=norm(d);if r<=1e-12,blocked=true;ib=j;return;end
 z=d/r;
 if strcmp(part.kind,'ellipsoid'),rz=norm(part.params.axes(:).*(part.R.'*z));
 elseif strcmp(part.kind,'sphere'),rz=part.params.radius;
 else,error('REV165:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
 % Along z, compare the obstacle support to the full translation segment,
 % cable half-vector, and asymmetric longitudinal lookahead support.
 along=dot(z,n);look=w*max(o.backLook*along,-o.forwardLook*along);
 if r<=rz+abs(dot(z,half))+look+o.margin,blocked=true;ib=j;return;end
end
end
function ref=analyticRoute158(kind,speed)
% Test-only analytic curve generator. Production correction sees only jet.
% Existing smooth scalar progress law and Bell-polynomial composition.
if nargin<2,speed=.5;end
ramp=7.5;if speed>.5,ramp=12;end
dwell=4;d1=11;d2=7;
if strcmp(kind,'CLOSED_LOOP'),distance=16*pi;
elseif strcmp(kind,'STOP_REVERSE'),distance=d1;
elseif strcmp(kind,'TIGHT_XY'),distance=20;
else,distance=40;end
[~,T1]=wp_progress_law(0,distance,speed,ramp,false);
[~,T2]=wp_progress_law(0,d2,speed,ramp,false);
T=T1;if strcmp(kind,'STOP_REVERSE'),T=T1+dwell+T2;end
ref=struct('evaluate',@evalTime,'evaluateWarped',@evalWarped,'order',6,'duration',T,'curveType',kind);
 function sd=timeLaw(t)
  if strcmp(kind,'STOP_REVERSE')
   if t<=T1,sd=wp_progress_law(t,d1,speed,ramp,false);
   elseif t<=T1+dwell,sd=[d1;zeros(6,1)];
   else,sd=-wp_progress_law(t-T1-dwell,d2,speed,ramp,false);sd(1)=d1+sd(1);end
  else,sd=wp_progress_law(t,distance,speed,ramp,false);end
 end
 function xd=evalTime(t)
  sd=timeLaw(t);xd=wp_pack_reference(spatial(sd(1)),sd,0);
 end
 function xd=evalWarped(t,tauDer)
  sd=wp_compose_scalar(timeLaw(t),tauDer);xd=wp_pack_reference(spatial(sd(1)),sd,0);
 end
 function P=spatial(s)
  P=zeros(3,7);
  switch kind
   case 'STOP_REVERSE'
    P(:,1)=[0;4+s;3];P(2,2)=1;
   case 'CLOSED_LOOP'
    r=8;k=1/r;P(:,1)=[r*sin(k*s);15-r*cos(k*s);3];
    for j=1:6,P(1,j+1)=r*k^j*sin(k*s+j*pi/2);P(2,j+1)=-r*k^j*cos(k*s+j*pi/2);end
   case 'TIGHT_XY'
    k=2*pi/5;A=.65;P(:,1)=[A*sin(k*s);s;3];P(2,2)=1;
    for j=1:6,P(1,j+1)=A*k^j*sin(k*s+j*pi/2);end
   case {'CURVE_XY','CURVE_XYZ'}
    k=2*pi/40;P(:,1)=[1.2*sin(k*s);s;3];P(2,2)=1;
    for j=1:6,P(1,j+1)=1.2*k^j*sin(k*s+j*pi/2);end
    if strcmp(kind,'CURVE_XYZ')
     P(3,1)=3+.75*(1-cos(k*s));for j=1:6,P(3,j+1)=-.75*k^j*cos(k*s+j*pi/2);end
    end
   otherwise,error('REV165:RouteKind','Unknown analytic test route %s',kind);
  end
 end
end
function generalSelftest158(data)
% Startup tests are offline, not included in trajectory timing.
o=directionOptions158();H=.025;b=-expm1(-H/.15);z=zeros(3,1);n=[0;1;0];
[dir,w]=localDirection158(z,o);assert(all(dir==0)&&w==0);
[dir,w]=localDirection158(.5*n,o);assert(isequal(dir,n)&&w==1);
% Geometry: clear, blocked, stationary, reversal and normal-speed match.
p=[2;0;0];pd=p+[0;0;2];ep=p;
part=struct('kind','ellipsoid','center',[0;0;1],'params',struct('axes',[1;1;1]),'R',eye(3));
assert(returnBlocked158(part,p,pd,ep,z,0,0,z,o));
assert(returnBlocked158(part,p,pd,ep,n,1,.5,z,o)==returnBlocked157(part,p,pd,ep,n,o));
part.center=[-5;0;1];assert(~returnBlocked158(part,p,pd,ep,z,0,0,z,o));
part.center=[0;0;1];assert(returnBlocked158(part,p,pd,ep,-n,1,.5,z,o));
% Dense direction/field checks; strict inward velocity in ideal tracking.
R=cell(8,6);
for j=1:8
 st=phaseInit151();ep=[2;-1;.4];v=z;vb=z;[~,st]=generalCore158(st,true,false,false,ep,v,z,0,b,o);complete=false;minDescent=Inf;maxJet=0;
 for k=1:2400
  t=(k-1)*H;
  switch j
   case 1,vb=[.5;0;0];
   case 2,vb=[0;.5;0];
   case 3,vb=[0;0;.5];
   case 4,vb=.4*[cos(.15*t);sin(.15*t);0];
   case 5,vb=.3*[cos(.15*t);sin(.15*t);.5*cos(.1*t)];
   case 6,vb=.5*n*cos(.4*t); % smooth stop/reversal
   case 7,vb=z; % stationary
   case 8,vb=.02*n*sin(.8*t); % low speed sign change
  end
  % For continuously moving tests verify variable heading before stationary finish.
  if j>=4&&t>=15,vb=z;end
  ev=v-vb;[dir,w]=localDirection158(vb,o);f=returnField158(ep,dir,w,o);
  if norm(ep)>1e-10,minDescent=min(minDescent,-dot(ep,f));assert(dot(ep,f)<0,'REV165:ReturnFieldDescent');end
  active=(j==8&&k>=100&&k<=110);gate=~active;
  [c,st]=generalCore158(st,active,gate,gate,ep,ev,dir,w,b,o);
  maxJet=max(maxJet,max(abs(c(:,3:7)),[],'all'));assert(all(isfinite(c(:))));
  if st.mode==0,complete=true;break;end
  v=vb+c(:,2);ep=ep+H*(v-vb);
 end
 R(j,:)={j,complete,k*H,norm(ep),minDescent,maxJet};
end
writetable(cell2table(R,'VariableNames',{'caseID','complete','seconds','positionResidual','minIdealDescent','maxD2toD6'}),fullfile(data,'GENERAL_CORE_SELFTEST.csv'));
assert(all(cell2mat(R(:,2))),'REV165:GeneralIdealReturn');
% Analytic 0..6 jet consistency against centered finite differences, and
% warped identity + affine time map. No numerical differentiation online.
kinds={'CURVE_XY','CURVE_XYZ','STOP_REVERSE','CLOSED_LOOP','TIGHT_XY','CURVE_XYZ','STOP_REVERSE'};speeds=[.5,.5,.5,.5,1,1,1];Q=cell(numel(kinds),7);d=.0002;
for j=1:numel(kinds)
 r=analyticRoute158(kinds{j},speeds(j));E=0;W=0;A=0;F=0;
 for t=linspace(0,r.duration,121)
  x=r.evaluate(t);lo=r.evaluate(t-d);hi=r.evaluate(t+d);
  E=max(E,max(abs((hi(1:24)-lo(1:24))/(2*d)-x(5:28))./(1+abs(x(5:28)))));
  y=r.evaluateWarped(t,[t;1;zeros(5,1)]);W=max(W,max(abs(y-x)));
  y=r.evaluateWarped(t,[t;.7;zeros(5,1)]);q=reshape(x,4,7).*(.7.^(0:6));A=max(A,max(abs(y-q(:))));
  assert(all(isfinite([x;y])));F=max(F,max(abs(x(25:28))));
 end
 Q(j,:)={kinds{j},r.duration,E,W,A,F,speeds(j)};
end
writetable(cell2table(Q,'VariableNames',{'route','duration','finiteDiffMaxNormalizedError','identityWarpMaxError','affineWarpMaxError','maxAbsD6','requestedSpeed'}),fullfile(data,'ROUTE_JET_CHECK.csv'));
assert(all(cell2mat(Q(:,3))<.003)&&all(cell2mat(Q(:,4))<1e-10)&&all(cell2mat(Q(:,5))<1e-10),'REV165:RouteJetCheck');
end

function localMotion158(D,folder,H)
% Separate progress from dwell and low speed. These are diagnostic only.
R={};phases=["ALL","NOMINAL","CARRY","RETURN"];
for p=phases
 for m=0:2
  mask=true(height(D),1);if p~="ALL",mask=mask&D.phase==p;end
  if m==1,mask=mask&D.currentValid==1&D.currentActive==1;elseif m==2,mask=mask&D.currentValid==1&D.currentActive==0;end
  if ~any(mask),continue;end
  mov=mask&D.referenceMoving==1;stop=mask&D.referenceMoving==0;
  R(end+1,:)={char(p),m,sum(mask),sum(mov),sum(stop),mean(D.localAlongSpeed(mov)),mean(D.referenceSpeed(mov)),H*sum(D.localAlongSpeed(mov)<0),pct152(D.actualSpeed(stop),95),sqrt(mean(D.originalPError(mask).^2)),pct152(D.appliedTorqueJump(mask),95)}; %#ok<AGROW>
 end
end
writetable(cell2table(R,'VariableNames',{'phase','inputGroup0All1Modified2Unmodified','count','movingCount','stoppedCount','meanActualMovingAlongSpeed','meanReferenceMovingSpeed','reverseMovingSeconds','stoppedActualSpeedP95','positionErrorRms','appliedTorqueJumpP95'}),fullfile(folder,'LOCAL_MOTION_BY_PHASE.csv'));
end

function ref=stationaryRoute159(p)
% Constant jet at a physically clear endpoint, independent of virtual time.
x=[p(:);zeros(25,1)];ref=struct('evaluate',@(t)x,'evaluateWarped',@(t,tauDer)x,'order',6,'duration',0,'curveType','STATIONARY');
end
function limitAudit159(D,B,J,K,o,folder)
% Diagnostics outside online timing. Distinguish velocity field saturation,
% requested tracking error saturation, applied demand and position shift.
N=height(D);active=D.phase~="NOMINAL";ret=D.phase=="RETURN";carry=D.phase=="CARRY";
ep=K(:,13:15)-B(:,1:3);ev=K(:,16:18)-B(:,5:7);applied=J(:,5:7)-K(:,16:18);posErr=J(:,1:3)-K(:,13:15);offset=J(:,1:3)-B(:,1:3);velShift=J(:,5:7)-B(:,5:7);
raw=nan(N,3);fieldLimited=false(N,1);trackingWouldClip=false(N,1);trackingClipped=false(N,1);
for k=find(active).'
 [n,w]=localDirection158(B(k,5:7).',o);e=ev(k,:).';p=ep(k,:).';gate=D.prevGate(k)==1&&D.prevActive(k)==0;
 if ret(k)
  f=returnField158(p,n,w,o);fieldLimited(k)=norm(f+o.returnGain*p)>1e-10;ve=-e+f;
 end
 ve=D{k,{'desiredTrackingX','desiredTrackingY','desiredTrackingZ'}}.';raw(k,:)=ve.';trackingWouldClip(k)=any(abs(ve)>[.4;.4;.2]+1e-10);trackingClipped(k)=o.trackingCap&&trackingWouldClip(k);
end
D2=table(D.time,D.phase,D.prevActive,D.currentActive,D.referenceSpeed,fieldLimited,trackingWouldClip,trackingClipped,vecnorm(raw,2,2),vecnorm(applied,2,2),vecnorm(posErr,2,2),vecnorm(offset,2,2), ...
 'VariableNames',{'time','phase','prevActive','currentActive','referenceSpeed','returnFieldLimited','trackingWouldClip','trackingClipped','requestedTrackingNorm','appliedTrackingNorm','appliedPositionError','positionCorrectionNorm'});
writetable(D2,fullfile(folder,'LIMIT_AUDIT.csv'));
R={};prev=[false;D.currentActive(1:end-1)==1];newEvent=D.currentActive==1&~prev;stopped=D.referenceSpeed<=1e-8;
for p=["ALL","CARRY","RETURN"]
 mask=active;if p=="CARRY",mask=carry;elseif p=="RETURN",mask=ret;end
 for j=1:3
  R(end+1,:)={char(p),j,sum(mask),sum(mask&fieldLimited),sum(mask&trackingWouldClip),sum(mask&trackingClipped),sum(mask&D.prevActive==1),sum(mask&newEvent&stopped), ...
   sum(mask&velShift(:,j)>.01),sum(mask&velShift(:,j)<-.01),maxfinite152(abs(raw(mask,j))),maxfinite152(abs(applied(mask,j))),maxfinite152(abs(posErr(mask,j))),maxfinite152(abs(offset(mask,j))),sum(mask&D.rawOutOfBox==1),pct152(D.trajectoryTotalMs(mask),95)}; %#ok<AGROW>
 end
end
writetable(cell2table(R,'VariableNames',{'phase','axis123','count','fieldLimited','wouldClip','trackingClipped','previousIntervention','newStoppedIntervention','positiveCorrection','negativeCorrection','maxRequestedTracking','maxAppliedTracking','maxPositionError','maxPositionCorrection','rawOutOfBox','trajectoryP95Ms'}),fullfile(folder,'LIMIT_SUMMARY.csv'));
% Do not count a no-intervention run as exercising correction.
C=table(sum(D.currentActive==1),sum(active),sum(stopped&newEvent),sum(stopped&D.prevActive==1&active),sum(D.phase=="RETURN"), ...
 'VariableNames',{'actualInterventionCycles','correctedPhaseCycles','newStoppedInterventions','stoppedCorrectionAfterIntervention','returnCycles'});
C.interventionCoverage="EXERCISED";if C.actualInterventionCycles==0,C.interventionCoverage="NOT_EXERCISED";end
C.stoppedInterventionCoverage="EXERCISED";if C.newStoppedInterventions==0||C.stoppedCorrectionAfterIntervention==0,C.stoppedInterventionCoverage="NOT_EXERCISED";end
writetable(C,fullfile(folder,'COVERAGE.csv'));
end


function y=smoothSat160(x,c)
% x and c have speed units; smooth at zero, asymptotic norm c.
y=x*(c/hypot(c,norm(x)));
end
function [extra,tl]=curveAllowance160(n,w,speed,ab,o)
extra=0;tl=0;if w==0,return;end
aperp=norm(ab-n*dot(n,ab));D=o.forwardLook;
if o.adaptiveCurve
 % Local second-order distance budget; not a bound on the true future jet.
 a=norm(ab);tl=2*D/(speed+hypot(speed,sqrt(2*a*D)));
 extra=w*(.5*aperp*tl^2); % <= w*D analytically; no empirical cap
else
 tl=min(o.lookTimeCap,D/max(speed,o.fullDirectionSpeed));
 extra=w*min(o.curveMarginCap,.5*aperp*tl^2);
end
end
function curveAudit160(D,B,o,folder)
ix=find(isfinite(D.returnGeometryBlocked)&isfinite(D.curveAllowanceM));A=zeros(numel(ix),8);p=o;p.adaptiveCurve=true;q=o;q.adaptiveCurve=false;
for j=1:numel(ix)
 k=ix(j);[n,w,sp]=localDirection158(B(k,5:7).',o);ab=B(k,9:11).';
 [a,t]=curveAllowance160(n,w,sp,ab,q);[b,u]=curveAllowance160(n,w,sp,ab,p);
 A(j,:)=[D.time(k),sp,norm(ab-n*dot(n,ab)),w,a,t,b,u];
end
T=array2table(A,'VariableNames',{'time','speed','perpAcceleration','directionWeight','oldMargin','oldTime','adaptiveMargin','adaptiveTime'});
T.observedScreenBlocked=D.returnGeometryBlocked(ix);T.usedMargin=D.curveAllowanceM(ix);writetable(T,fullfile(folder,'CURVATURE_AUDIT.csv'));
end
function r=referenceDeferred160(wp,tm)
% Equivalent to installed WAYPOINT_REFERENCE.do flight branch, except
% defer the next command (which is overwritten in the corrected phase).
% Old command is held over the elapsed interval, never the new command.
assert(wp.adaptiveProgress,'REV165:ReferenceMode');wp.cha='f';
if isempty(wp.t),wp.t=tm.t;wp.lastFlightTime=tm.t;wp.virtualTime=0;wp.rateState=ones(6,1);wp.heldRateCommand=1;end
dt=max(0,tm.t-wp.lastFlightTime);
[wp.rateState,wp.virtualTime,tauDer]=wp_governor_step(wp.rateState,wp.virtualTime,wp.heldRateCommand,dt,wp.filterTime);
wp.lastFlightTime=tm.t;xd=wp.generator.evaluateWarped(wp.virtualTime,tauDer);
wp.result.state.xd=xd;wp.result.state.p=xd(1:3);wp.result.state.v=xd(5:7);wp.result.state.q=[0;0;xd(4)];r=wp.result;
end
function referenceCommand160(wp,originalLoadJet,corrected)
if corrected
 wp.lastPositionError=0;wp.heldRateCommand=1;wp.lastProgressScale=1;return
end
e=wp.load_error(originalLoadJet(1:3));wp.lastPositionError=e;
if isfinite(e)
 u=max(0,min(1,(e-wp.slowdownStart)/(wp.slowdownFull-wp.slowdownStart)));u=u*u*(3-2*u);wp.heldRateCommand=1-(1-wp.minScale)*u;
else,wp.heldRateCommand=1;end
wp.lastProgressScale=wp.heldRateCommand;
end
function referenceSelftest160(wp,tm,L,folder,H)
% Check the installed implementation instead of assuming the archive matches.
% No plant/HLC/CBF evaluation and no reference writes outside this local object.
if ~wp.adaptiveProgress,return;end
fields={'t','cha','lastFlightTime','virtualTime','rateState','heldRateCommand','lastPositionError','lastProgressScale'};
initial=cell(size(fields));for j=1:numel(fields),initial{j}=wp.(fields{j});end
R=zeros(8,5);row=0;
for k=1:4
 for corrected=[false,true]
  for j=1:numel(fields),wp.(fields{j})=initial{j};end
  tm.t=0;if k>1,wp.t=0;wp.lastFlightTime=2;wp.virtualTime=.5*k;wp.rateState=linspace(.3,.9,6).';wp.heldRateCommand=.2*k;tm.t=2+H;end
  snap=cell(size(fields));for j=1:numel(fields),snap{j}=wp.(fields{j});end
  a=wp.do(tm,'f');xa=a.state.xd(:);pa=[wp.virtualTime;wp.rateState];
  if corrected,wp.lastPositionError=0;wp.heldRateCommand=1;wp.lastProgressScale=1;end
  ca=[wp.heldRateCommand;wp.lastProgressScale;wp.lastPositionError];
  for j=1:numel(fields),wp.(fields{j})=snap{j};end
  bb=referenceDeferred160(wp,tm);xb=bb.state.xd(:);pb=[wp.virtualTime;wp.rateState];xload=xb;xload(3)=xload(3)-L;
  referenceCommand160(wp,xload,corrected);cb=[wp.heldRateCommand;wp.lastProgressScale;wp.lastPositionError];
  delta=abs(ca-cb);delta(isnan(ca)&isnan(cb))=0;assert(all(isfinite(delta)),'REV165:GovernorCommand');
  row=row+1;R(row,:)=[k,corrected,max(abs(xa-xb)),max(abs(pa-pb)),max(delta)];
 end
end
for j=1:numel(fields),wp.(fields{j})=initial{j};end
writetable(array2table(R,'VariableNames',{'caseID','corrected','jetError','governorStateError','commandError'}),fullfile(folder,'REFERENCE_EQUIVALENCE.csv'));
assert(all(R(:,3:5)<1e-10,'all'),'REV165:ReferenceMismatch','Installed reference differs from deferred-command implementation. No flight started; inspect REFERENCE_EQUIVALENCE.csv.');
end

function o=stallOptions162(o,H)
% Trial stall detector, not a speed cap: 10% of the existing cross-return
% speed scale, twice the existing quiet interval. No dependence on route speed.
o.stallSpeed=.1*o.crossReturnCap;o.stallSamples=2*o.quietSamples;o.stallTime=H*o.stallSamples;
end
function [s,engaged,started]=stallGate162(s,part,ep,v,o)
% Caller guarantees gated, blocked CARRY. A continuous dwell of nearly
% stationary measured motion is required. Latch avoids on/off at threshold.
key=part.obstacleName;component=part.componentIndex;
if ~strcmp(s.stallName,key)||~isequal(s.stallComponent,component)
 s.stallName=key;s.stallComponent=component;s.stallCount=0;s.stallLatched=false;
end
started=false;
if ~s.stallLatched
 if dot(v,v)<=o.stallSpeed^2&&dot(ep,ep)>.005^2,s.stallCount=s.stallCount+1;else,s.stallCount=0;end
 if s.stallCount>=o.stallSamples,s.stallLatched=true;started=true;end
end
engaged=s.stallLatched;
end
function [guide,weight,tangent,s]=detourGuide162(s,part,pL,pD,ep,v,o)
% Same REV161 orbit geometry. Only invoked after sustained actual stall.
% Existing tracking-error blend supplies continuous onset; no new speed cap.
guide=zeros(3,1);tangent=zeros(3,1);weight=1;
mid=.5*(pL+pD);half=.5*(pD-pL);rad=mid-part.center(:);r=norm(rad);goal=-ep;
if r<=1e-12
 % Degenerate center: choose a finite outward direction; no safety claim.
 if norm(goal)>1e-12,rad=goal/norm(goal);else,rad=[1;0;0];end
else,rad=rad/r;end
% Same obstacle component retains the oriented orbit plane. Avoid left/right
% switching near collinearity. A changed component starts a new plane.
key=part.obstacleName;component=part.componentIndex;
axis=s.detourAxis;candidate=cross(axis,rad);
if ~strcmp(s.detourName,key)||~isequal(s.detourComponent,component)||norm(candidate)<=1e-10
 t=goal-rad*dot(rad,goal);
 if norm(t)<=1e-8*max(1,norm(goal)),t=v-rad*dot(rad,v);end
 if norm(t)<=1e-8*max(1,norm(v))
  % Head-on with no useful measured tangential velocity: deterministic
  % horizontal tangent where possible; no arbitrary global path direction.
  t=cross([0;0;1],rad);if norm(t)<=1e-10,t=cross([1;0;0],rad);end
 end
 t=t/norm(t);axis=cross(rad,t);axis=axis/norm(axis);
 s.detourAxis=axis;s.detourName=key;s.detourComponent=component;candidate=cross(axis,rad);
end
tangent=candidate/norm(candidate);
if strcmp(part.kind,'ellipsoid'),support=norm(part.params.axes(:).*(part.R.'*rad));
elseif strcmp(part.kind,'sphere'),support=part.params.radius;
else,error('REV165:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
% A local support-gap estimate, NOT the actual signed distance. Outward
% radial component is nonnegative; tangent is orthogonal to radial.
gap=max(0,support+abs(dot(rad,half))+o.margin-r);
vt=smoothSat160(o.returnGain*norm(ep),o.crossReturnCap);
vr=smoothSat160(o.returnGain*gap,o.crossReturnCap);
guide=vt*tangent+vr*rad;
end

function detourSelftest162(data)
% Ideal velocity tracking with a known part, no CBF claims. The screen and
% phase core are the same as online. Test head-on and oblique geometry in
% multiple orientations. A failure is recorded, not hidden or called safe.
o=directionOptions158();o.smoothReturn=true;o.adaptiveCurve=true;o.trackingCap=false;H=.025;o=stallOptions162(o,H);b=-expm1(-H/.15);z=zeros(3,1);R={};
for j=1:6
 switch j
  case 1,p=[-3;0;0];goal=[3;0;0];ax=[1;1;1];
  case 2,p=[0;-3;0];goal=[0;3;0];ax=[1;1;1];
  case 3,p=[0;0;-3];goal=[0;0;3];ax=[1;1;1];
  case 4,p=[-3;.3;0];goal=[3;.2;0];ax=[1.4;.8;1.2];
  case 5,p=[-3;-1;-.4];goal=[3;1;.4];ax=[1.4;.8;1.2];
  case 6,p=[0;3;.2];goal=[0;-3;-.2];ax=[.8;1.4;1.2];
 end
 part=struct('kind','ellipsoid','center',[0;0;1],'params',struct('axes',ax),'R',eye(3),'obstacleName','test','componentIndex',1);
 for use=[false,true]
  st=phaseInit151();x=p;v=z;complete=false;detCount=0;blockedCount=0;minRadial=Inf;maxOrth=0;maxD6=0;maxGuide=0;
  for k=1:4800
   ep=x-goal;active=k==1;gate=~active;[blocked,~,idx]=returnBlocked158(part,x,x+[0;0;2],ep,z,0,0,z,o);allowed=gate&&~blocked;guide=z;weight=0;
   if gate&&blocked,blockedCount=blockedCount+1;end
   if gate&&blocked&&use&&st.mode==1
    assert(idx==1,'REV165:BlockerIndex');[st,engaged]=stallGate162(st,part,ep,v,o);
    if engaged,[guide,weight,t,st]=detourGuide162(st,part,x,x+[0;0;2],ep,v,o);
    radial=x;nr=norm(radial);if nr>1e-12,radial=radial/nr;minRadial=min(minRadial,dot(radial,guide));maxOrth=max(maxOrth,abs(dot(radial,t)));end
    maxGuide=max(maxGuide,norm(guide));detCount=detCount+(weight>0);end
   else,st.stallCount=0;end
   [c,st]=generalCore158(st,active,gate,allowed,ep,v,z,0,b,o,guide-v,weight);maxD6=max(maxD6,max(abs(c(:,3:7)),[],'all'));
   if st.mode~=1,st.stallLatched=false;st.stallCount=0;end
   assert(all(isfinite(c(:)))&&all(c(:,3:7)==0,'all'),'REV165:DetourJet');
   if st.mode==0,complete=true;break;end
   v=c(:,2);x=x+H*v;
  end
  assert(maxOrth<1e-10&&minRadial>=-1e-10,'REV165:DetourGeometry');
  R(end+1,:)={j,use,complete,k*H,norm(x-goal),detCount,blockedCount,maxOrth,minRadial,maxGuide,maxD6}; %#ok<AGROW>
 end
end
writetable(cell2table(R,'VariableNames',{'caseID','detourEnabled','complete','seconds','positionResidual','detourCycles','blockedCycles','maxTangentOrthogonalityError','minRadialGuide','maxGuideNorm','maxD2toD6'}),fullfile(data,'DETOUR_SELFTEST.csv'));
end

function stallGateSelftest162(data)
o=stallOptions162(directionOptions158(),.025);s=phaseInit151();p=struct('obstacleName','a','componentIndex',1);ep=[3;0;0];z=zeros(3,1);r=false(6,1);
for k=1:200,[s,e]=stallGate162(s,p,ep,[.1;0;0],o);assert(~e);end;r(1)=true;
for k=1:o.stallSamples-1,[s,e]=stallGate162(s,p,ep,z,o);assert(~e);end;r(2)=true;
[s,e,started]=stallGate162(s,p,ep,z,o);r(3)=e&&started;
[s,e,started]=stallGate162(s,p,ep,[.5;0;0],o);r(4)=e&&~started;
p.componentIndex=2;[s,e]=stallGate162(s,p,ep,z,o);r(5)=~e&&s.stallCount==1;
s.stallCount=0;[s,e]=stallGate162(s,p,ep,z,o);r(6)=~e&&s.stallCount==1;
assert(all(r),'REV165:StallGateSelftest');writetable(table(["moving_no_trigger";"before_dwell";"at_dwell";"latched_speed_recovery";"blocker_change";"dwell_reset"],r,'VariableNames',{'test','passed'}),fullfile(data,'STALL_GATE_SELFTEST.csv'));
end

function [s,after,d,partial]=candidateStep164(s,evt,p,v,pD,before,parts,blend,o,method)
partial=emptyPartial164();
% Single production law from REV162 STALL_GUIDE. No HLC/CBF calls.
after=before;d=struct('reason','NOMINAL_FAST_PATH','blocked',NaN,'allowed',evt.returnGate, ...
    'directionWeight',NaN,'curveAllowance',NaN,'geometryMs',0,'detourMs',0, ...
    'detourWeight',0,'detourGuide',zeros(3,1),'detourTangent',zeros(3,1), ...
    'desiredTracking',nan(3,1),'blockerName','','blockerComponent',NaN,'stallStart',false);
if ~evt.active&&s.mode==0,return;end
vb=before(5:7);ep=p-before(1:3);ev=v-vb;
[n,d.directionWeight,sp]=localDirection(vb,o);w=d.directionWeight;
stallChecked=false;
if evt.returnGate
    d.blocked=false;
    if ~isempty(parts)
        gt=tic;[d.blocked,d.curveAllowance,ib]=returnBlocked(parts,p,pD,ep,n,w,sp,before(9:11),o);d.geometryMs=1000*toc(gt);
        if d.blocked
            d.blockerName=parts(ib).obstacleName;d.blockerComponent=parts(ib).componentIndex;
            if s.mode==1
                dt=tic;stallChecked=true;[s,engaged,d.stallStart]=stallGate(s,parts(ib),ep,v,o);
                if engaged,[d.detourGuide,d.detourWeight,d.detourTangent,s]=detourGuide(s,parts(ib),p,pD,ep,v,o);end
                d.detourMs=1000*toc(dt);
            end
        end
    end
    d.allowed=~d.blocked;
end
if ~stallChecked,s.stallCount=0;end
% Only modify the blocked, gated carry demand. Preserve detour precedence and low-speed behavior.
if evt.returnGate&&~evt.active&&d.blocked&&d.detourWeight==0&&~strcmp(method,'REV162_BASELINE')
    ts=tic;
    if strcmp(method,'PROGRESS_XYZ')
        partial=chooseProgress165(parts,p,pD,ep,ev,vb,n,w,d.curveAllowance,o,s,blend);
    elseif strcmp(method,'LOCAL_XYZ')
        partial=chooseLocal164(parts,p,pD,ep,ev,vb,n,w,d.curveAllowance,o,s,blend);
    elseif w==1
        partial=choosePartial164(parts,p,pD,ep,n,w,d.curveAllowance,o,method);
    end
    partial.ms=1000*toc(ts);
end
[corr,s,d.reason,d.desiredTracking]=generalCore(s,evt.active,evt.returnGate,d.allowed,ep,ev,n,w,blend,o,d.detourGuide-v,d.detourWeight,partial);
if s.mode~=1,s.stallCount=0;s.stallLatched=false;end
if s.mode~=0,after(1:3)=p;after(5:7)=vb+corr(:,2);end
end

function [n,w,speed]=localDirection(vb,o)
% Directional weight is C1 in speed and exactly zero near stationary.
% Neither normalization of zero nor previous/future route orientation needed.
speed=norm(vb);n=zeros(3,1);w=0;
if speed<=o.zeroDirectionSpeed,return;end
n=vb/speed;
a=min(1,(speed-o.zeroDirectionSpeed)/(o.fullDirectionSpeed-o.zeroDirectionSpeed));w=a*a*(3-2*a);
end

function f=returnField(ep,n,w,o)
% A convex blend of two attractive fields, independent of CBF details.
% e'*f <=0, strictly negative for e~=0, in ideal velocity tracking.
if w==0,f=-smoothSat(o.returnGain*ep,o.alongReturnCap);return;end
ea=dot(n,ep);ec=ep-n*ea;
f=-n*smoothSat(o.returnGain*ea,o.alongReturnCap)-smoothSat(o.returnGain*ec,o.crossReturnCap);
if w<1,f=w*f-(1-w)*smoothSat(o.returnGain*ep,o.alongReturnCap);end
end

function [corr,s,reason,ve]=generalCore(s,active,gate,allowed,ep,ev,n,w,blend,o,detError,detWeight,partial)
% Common correction, depends only on current PV reference and physical event.
old=s.mode;reason='NONE';ve=nan(3,1);gate=gate&&~active;allowed=allowed&&gate;
if old==0&&~active,corr=s.corr;return;end
if old==0,s.mode=1;s.quiet=0;reason='PHYSICAL_INTERVENTION';
elseif old==2
 if ~allowed,s.mode=1;s.quiet=0;if gate,reason='DIRECTIONAL_RETURN_BLOCKED';else,reason='RETURN_GATE_LOST';end,end
else
 if allowed,s.quiet=s.quiet+1;else,s.quiet=0;end
 if s.quiet>=o.quietSamples,s.mode=2;s.quiet=0;reason='DIRECTIONAL_QUIET_ELIGIBLE';end
end
if s.mode==1
 along=dot(n,ev);da=-.5*w*along;
 if ~gate&&~active,da=min(0,da);end
 ve=n*da;
 if gate,ve=ve-o.crossDamping*(ev-w*n*along);end
 if gate&&~allowed&&detWeight>0,ve=ve+detWeight*(detError-ve);end
 if gate&&~allowed&&partial.applied,ve=ve+partial.P*(-ev+partial.f-ve);end
else
 ve=-ev+returnField(ep,n,w,o);
 % Keep the last orbit orientation through RETURN; reset only at NOMINAL.
end
anchor=s.trackingError(:,2);if old==0,anchor=-ev;end
% Blend the tracking error, without clipping.
err=anchor+blend*(ve-anchor);cv=ev+err;
corr=[ep,cv,zeros(3,5)];
if s.mode==2&&allowed&&norm(ep)<=.005&&norm(ev)<=.04&&norm(cv)<=.01
 s.mode=0;s.quiet=0;corr=zeros(3,7);reason='RESIDUAL_COMPLETE';
end
s.corr=corr;s.trackingError(:,1)=0;s.trackingError(:,2)=err;if s.mode==0,s.trackingError(:)=0;s.detourAxis(:)=0;s.detourName='';s.detourComponent=NaN;end
end

function [blocked,extra,ib]=returnBlocked(parts,pL,pD,ep,n,w,speed,ab,o)
% Only a guide screen. No claim of safety, reachability or recursive feasibility.
% At normal speed retain REV157 geometry, with a bounded curvature allowance.
% At slow speed use full 3D midpoint-to-reference translation with gradually
% reduced forward/back extents, independent of tangent at a stop.
blocked=false;extra=0;ib=0;if isempty(parts),return;end
if w>0,[extra,~]=curveAllowance(n,w,speed,ab,o);end
o.margin=o.margin+extra;
if w==1,[blocked,ib]=returnBlockedFullDirection(parts,pL,pD,ep,n,o);return;end
mid=.5*(pL+pD);half=.5*(pD-pL);shift=-ep+w*n*dot(n,ep);ss=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);
 if ss>1e-16,u=min(1,max(0,-dot(d,shift)/ss));d=d+u*shift;end
 r=norm(d);if r<=1e-12,blocked=true;ib=j;return;end
 z=d/r;
 if strcmp(part.kind,'ellipsoid'),rz=norm(part.params.axes(:).*(part.R.'*z));
 elseif strcmp(part.kind,'sphere'),rz=part.params.radius;
 else,error('CBFTraj:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
 % Along z, compare the obstacle support to the full translation segment,
 % cable half-vector, and asymmetric longitudinal lookahead support.
 along=dot(z,n);look=w*max(o.backLook*along,-o.forwardLook*along);
 if r<=rz+abs(dot(z,half))+look+o.margin,blocked=true;ib=j;return;end
end
end

function [blocked,ib]=returnBlockedFullDirection(parts,pL,pD,ep,n,o)
% Conservative directional SCREEN, not a safety certificate. On straight
% routes, consider transverse return of the cable midpoint to the local
% path and longitudinal overlap with current cable plus a short lookahead.
% Only current sensor approximation parts are used. Any separating support
% direction excludes that part from this guide screen; otherwise block.
blocked=false;ib=0;if isempty(parts),return;end
mid=.5*(pL+pD);half=.5*(pD-pL);longHalf=abs(dot(n,half));halfPerp=half-n*dot(n,half);
shift=-(ep-n*dot(n,ep));shift2=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);along=dot(n,d);
 if strcmp(part.kind,'ellipsoid'),ax=part.params.axes(:);R=part.R;rn=norm(ax.*(R.'*n));
 elseif strcmp(part.kind,'sphere'),ax=part.params.radius;rn=ax;
 else,error('CBFTraj:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
 % obstacle projection vs cable interval enlarged in forward/back direction
 if along-longHalf-o.backLook>rn+o.margin || along+longHalf+o.forwardLook<-(rn+o.margin),continue;end
 d=d-n*along;
 if shift2>1e-16,u=min(1,max(0,-dot(d,shift)/shift2));d=d+u*shift;end
 r=norm(d);if r<=1e-12,blocked=true;ib=j;return;end
 z=d/r;
 if strcmp(part.kind,'ellipsoid'),rz=norm(ax.*(R.'*z));else,rz=ax;end
 % Exact support along z for the transverse projection of the ellipsoid
 % and cable half-vector. Overlap does NOT prove collision.
 if r<=rz+abs(dot(z,halfPerp))+o.margin,blocked=true;ib=j;return;end
end
end

function y=smoothSat(x,c)
% x and c have speed units; smooth at zero, asymptotic norm c.
y=x*(c/hypot(c,norm(x)));
end

function [extra,tl]=curveAllowance(n,w,speed,ab,o)
extra=0;tl=0;if w==0,return;end
aperp=norm(ab-n*dot(n,ab));D=o.forwardLook;
a=norm(ab);tl=2*D/(speed+hypot(speed,sqrt(2*a*D)));
extra=w*(.5*aperp*tl^2); % local quadratic distance budget, not a future safety proof
end

function [s,engaged,started]=stallGate(s,part,ep,v,o)
% Caller guarantees gated, blocked CARRY. A continuous dwell of nearly
% stationary measured motion is required. Latch avoids on/off at threshold.
key=part.obstacleName;component=part.componentIndex;
if ~strcmp(s.stallName,key)||~isequal(s.stallComponent,component)
 s.stallName=key;s.stallComponent=component;s.stallCount=0;s.stallLatched=false;
end
started=false;
if ~s.stallLatched
 if dot(v,v)<=o.stallSpeed^2&&dot(ep,ep)>.005^2,s.stallCount=s.stallCount+1;else,s.stallCount=0;end
 if s.stallCount>=o.stallSamples,s.stallLatched=true;started=true;end
end
engaged=s.stallLatched;
end

function [guide,weight,tangent,s]=detourGuide(s,part,pL,pD,ep,v,o)
% Same REV161 orbit geometry. Only invoked after sustained actual stall.
% Existing tracking-error blend supplies continuous onset; no new speed cap.
guide=zeros(3,1);tangent=zeros(3,1);weight=1;
mid=.5*(pL+pD);half=.5*(pD-pL);rad=mid-part.center(:);r=norm(rad);goal=-ep;
if r<=1e-12
 % Degenerate center: choose a finite outward direction; no safety claim.
 if norm(goal)>1e-12,rad=goal/norm(goal);else,rad=[1;0;0];end
else,rad=rad/r;end
% Same obstacle component retains the oriented orbit plane. Avoid left/right
% switching near collinearity. A changed component starts a new plane.
key=part.obstacleName;component=part.componentIndex;
axis=s.detourAxis;candidate=cross(axis,rad);
if ~strcmp(s.detourName,key)||~isequal(s.detourComponent,component)||norm(candidate)<=1e-10
 t=goal-rad*dot(rad,goal);
 if norm(t)<=1e-8*max(1,norm(goal)),t=v-rad*dot(rad,v);end
 if norm(t)<=1e-8*max(1,norm(v))
  % Head-on with no useful measured tangential velocity: deterministic
  % horizontal tangent where possible; no arbitrary global path direction.
  t=cross([0;0;1],rad);if norm(t)<=1e-10,t=cross([1;0;0],rad);end
 end
 t=t/norm(t);axis=cross(rad,t);axis=axis/norm(axis);
 s.detourAxis=axis;s.detourName=key;s.detourComponent=component;candidate=cross(axis,rad);
end
tangent=candidate/norm(candidate);
if strcmp(part.kind,'ellipsoid'),support=norm(part.params.axes(:).*(part.R.'*rad));
elseif strcmp(part.kind,'sphere'),support=part.params.radius;
else,error('CBFTraj:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
% A local support-gap estimate, NOT the actual signed distance. Outward
% radial component is nonnegative; tangent is orthogonal to radial.
gap=max(0,support+abs(dot(rad,half))+o.margin-r);
vt=smoothSat(o.returnGain*norm(ep),o.crossReturnCap);
vr=smoothSat(o.returnGain*gap,o.crossReturnCap);
guide=vt*tangent+vr*rad;
end


function q=emptyPartial164()
q=struct('applied',false,'ms',0,'checks',0,'mask',zeros(3,1),'f',zeros(3,1),'projectedError',zeros(3,1),'P',zeros(3),'localEvaluated',false,'fullEvaluated',false,'progressEvaluated',false,'baseProgress',NaN,'chosenProgress',NaN,'improvement',NaN,'rejectedProgress',0);
end
function q=choosePartial164(parts,p,pD,ep,n,w,extra,o,method)
% Exhaustive tiny projection-set test, NOT physical-input optimization.
% Screen selected displacement of the cable with current orientation and the
% existing short longitudinal lookahead. No new distance/speed cap.
q=emptyPartial164();q.fullEvaluated=true;
if strcmp(method,'PARTIAL_TANGENT_CROSS'),G=cat(3,n*n.',eye(3)-n*n.');m=2;
else,G=zeros(3,3,3);for k=1:3,G(k,k,k)=1;end;m=3;end
best=0;mid=.5*(p+pD);half=.5*(pD-p);margin=o.margin+extra;
for k=1:2^m-1
 mask=zeros(3,1);P=zeros(3);
 for j=1:m,if bitget(k,j),mask(j)=1;P=P+G(:,:,j);end,end
 E=P*ep;if norm(E)<=1e-10,continue;end % numerical zero only
 F=P*returnField(E,n,w,o);score=-dot(ep,F);
 if score<=best,continue;end
 q.checks=q.checks+1;
 if ~clearShift164(parts,mid,half,-E,n,w,margin,o),continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
end
end
function clear=clearShift164(parts,mid,half,shift,n,w,margin,o)
% Sufficient separation of fixed-orientation cable segment, translation
% segment, and lookahead segment from each observed approximation part.
% The direction chosen here may fail even if disjoint (conservative screen).
% Does not include orientation evolution, tracking dynamics, or unseen parts.
clear=true;ss=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);
 if ss>1e-20,d=d+min(1,max(0,-dot(d,shift)/ss))*shift;end
 r=norm(d);if r<=1e-12,clear=false;return;end
 z=d/r;along=dot(z,n);look=w*max(o.backLook*along,-o.forwardLook*along);
 if strcmp(part.kind,'ellipsoid'),support=norm(part.params.axes(:).*(part.R.'*z));
 elseif strcmp(part.kind,'sphere'),support=part.params.radius;
 else,error('REV165:UnsupportedGuideGeometry');end
 if r<=support+abs(dot(z,half))+look+margin,clear=false;return;end
end
end
function partialSelftest164(data)
% Independent deterministic checks of signed XYZ, diagonal and joint block.
o=stallOptions162(directionOptions158(),.025);o.smoothReturn=true;
part=struct('kind','sphere','center',[0;0;1],'params',struct('radius',1),'R',eye(3),'obstacleName','test','componentIndex',1);
R={};for j=1:3
 for sg=[-1,1]
  n=zeros(3,1);n(j)=sg;t=zeros(3,1);t(mod(j,3)+1)=1;
  p=3*t+3*n;pd=p+[0;0;2];ep=3*n+3*t;
  for meth={'PARTIAL_TANGENT_CROSS','PARTIAL_XYZ'}
   q=choosePartial164(part,p,pd,ep,n,1,0,o,meth{1});
   ok=~q.applied||(dot(ep,q.f)<0&&norm(q.P*q.P-q.P,'fro')<1e-12&&clearShift164(part,.5*(p+pd),.5*(pd-p),-q.projectedError,n,1,o.margin,o));
   assert(ok,'REV165:ProjectionSelftest');R(end+1,:)={j,sg,meth{1},q.applied,q.checks,dot(ep,q.f),ok}; %#ok<AGROW>
  end
 end
end
% Clear individual moves but blocked combined move: diagonal into sphere.
p=[3;3;0];pd=p+[0;0;2];n=[0;1;0];ep=[3;3;0];
assert(clearShift164(part,.5*(p+pd),.5*(pd-p),[-3;0;0],n,1,o.margin,o));
assert(clearShift164(part,.5*(p+pd),.5*(pd-p),[0;-3;0],n,1,o.margin,o));
assert(~clearShift164(part,.5*(p+pd),.5*(pd-p),[-3;-3;0],n,1,o.margin,o));
q=choosePartial164(part,p,pd,ep,n,1,0,o,'PARTIAL_XYZ');assert(q.applied&&sum(q.mask)==1,'REV165:CombinedBlock');
% Check local no-change policy against installed REV162 step on controlled
% examples, including an intervention and sequential return/stall states.
b=-expm1(-.025/.15);maxJet=0;maxState=0;count=0;
for j=1:6
 st=phaseInit151();ss=st;p=[3;2;1];pd=p+[0;0;2];v=zeros(3,1);before=zeros(28,1);before(1:3)=[0;0;1];before(5:7)=.5*[cos(j);sin(j);0];
 for k=1:80
  e=struct('active',k==1,'returnGate',k>1);if j<=3,parts=part;else,parts=[];end
  [st,a,da]=CBF_TRAJ_CORRECTION_STEP(st,e,p,v,pd,before,parts,b,o);
  [ss,c,dc,q]=candidateStep164(ss,e,p,v,pd,before,parts,b,o,'REV162_BASELINE');
  maxJet=max(maxJet,max(abs(a-c)));maxState=max(maxState,max(abs(st.corr(:)-ss.corr(:))));count=count+1;
  assert(isequaln(st,ss)&&isequaln(a,c)&&strcmp(da.reason,dc.reason)&&~q.applied,'REV165:BaselineMismatch','Installed baseline differs from local candidate core. No flight started.');
 end
end
writetable(cell2table(R,'VariableNames',{'axis','sign','method','applied','checks','idealErrorDot','passed'}),fullfile(data,'PARTIAL_SELFTEST.csv'));
writetable(table(count,maxJet,maxState),fullfile(data,'BASELINE_LOCAL_CHECK.csv'));
end
function axisAudit164(D,folder,H,method)
% Signed actual/base/target values are in DETAIL.csv; aggregate by axis and phase.
R={};A={'X','Y','Z'};for m=["ALL","NOMINAL","CARRY","RETURN","PARTIAL"]
 if m=="ALL",I=true(height(D),1);elseif m=="PARTIAL",I=D.partialApplied>0;else,I=D.phase==m;end
 for j=1:3
  x=A{j};l=lower(x);e=D.(['pL',l])-D.(['base',x]);dv=D.(['targetV',l])-D.(['baseV',l]);f=D.(['partialV',l]);
  R(end+1,:)={method,char(m),x,sum(I),H*sum(I),maxfinite152(abs(e(I))),sqrt(mean(e(I).^2)),minfinite152(dv(I)),maxfinite152(dv(I)),sum(I&dv>.01),sum(I&dv<-.01),sum(I&f>.01),sum(I&f<-.01)}; %#ok<AGROW>
 end
end
writetable(cell2table(R,'VariableNames',{'method','phase','axis','count','seconds','maxAbsPositionErrorM','rmsPositionErrorM','minVelocityCorrection','maxVelocityCorrection','positiveCorrectionCount','negativeCorrectionCount','positivePartialCount','negativePartialCount'}),fullfile(folder,'PARTIAL_AXIS.csv'));
end

function q=chooseLocal164(parts,p,pD,ep,ev,vb,n,w,extra,o,s,blend)
% Test the actual composed, smoothed candidate velocity, not the entire
% position error. Reuse the existing forward look DISTANCE, not a new cap
% on velocity or position. This is a frozen-orientation guide only.
q=emptyPartial164();q.localEvaluated=true;best=0;mid=.5*(p+pD);half=.5*(pD-p);
along=dot(n,ev);ve0=-.5*w*n*along-o.crossDamping*(ev-w*n*along);
anchor=s.trackingError(:,2);
for k=1:7
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end;P=diag(mask);E=P*ep;
 if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);score=-dot(ep,F);if score<=best,continue;end
 ve=ve0+P*(-ev+F-ve0);err=anchor+blend*(ve-anchor);
 V=vb+ev+err; % exactly the velocity sent by generalCore in blocked CARRY
 speed=norm(V);if speed<=1e-12,continue;end
 shift=o.forwardLook*V/speed;
 q.checks=q.checks+1;
 if ~clearShift164(parts,mid,half,shift,zeros(3,1),0,o.margin+extra,o),continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
end
end

function localSelftest164(data)
% Positive and negative axes at stationary reference; choose a clear local
% move while the full goal displacement intersects a sphere further ahead.
o=stallOptions162(directionOptions158(),.025);o.smoothReturn=true;
R={};b=-expm1(-.025/.15);
for j=1:3
 for sg=[-1,1]
  d=zeros(3,1);d(j)=sg;t=zeros(3,1);t(mod(j,3)+1)=1;
  p=zeros(3,1);pd=p+2*t;ep=-5*d;
  part=struct('kind','sphere','center',3*d+t,'params',struct('radius',.5),'R',eye(3),'obstacleName','test','componentIndex',1);
  st=phaseInit151();st.mode=1;v=zeros(3,1);
  q=chooseLocal164(part,p,pd,ep,v,v,v,0,0,o,st,b);
  fullClear=clearShift164(part,.5*(p+pd),.5*(pd-p),-ep,v,0,o.margin,o);
  assert(q.applied&&~fullClear&&dot(ep,q.f)<0,'REV165:LocalStationaryTest');
  before=zeros(28,1);before(1:3)=-ep;evt=struct('active',false,'returnGate',true);
  [~,a,~,ql]=candidateStep164(st,evt,p,v,pd,before,part,b,o,'LOCAL_XYZ');
  [~,~,~,qf]=candidateStep164(st,evt,p,v,pd,before,part,b,o,'PARTIAL_XYZ');
  assert(ql.localEvaluated&&ql.applied&&~ql.fullEvaluated&&~qf.applied&&~qf.localEvaluated&&dot(d,a(5:7))>0,'REV165:LocalBranchTest');
  R(end+1,:)={j,sg,q.applied,fullClear,dot(ep,q.f),ql.localEvaluated,qf.applied,dot(d,a(5:7))}; %#ok<AGROW>
 end
end
writetable(cell2table(R,'VariableNames',{'axis','sign','localApplied','fullClear','idealErrorDot','localBranchExecuted','oldApplied','actualTargetAlong'}),fullfile(data,'LOCAL_SELFTEST.csv'));
end

function q=chooseProgress165(parts,p,pD,ep,ev,vb,n,w,extra,o,s,blend)
% Compare the ACTUAL composed smoothed target to the unmodified carry target.
% This score is ideal instantaneous Vdot, not measured plant Vdot or proof.
q=emptyPartial164();q.progressEvaluated=true;best=0;mid=.5*(p+pD);half=.5*(pD-p);
along=dot(n,ev);ve0=-.5*w*n*along-o.crossDamping*(ev-w*n*along);
anchor=s.trackingError(:,2);err0=anchor+blend*(ve0-anchor);V0=vb+(ev+err0);dv0=V0-vb;
q.baseProgress=-dot(ep,dv0);
for k=1:7
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end;P=diag(mask);E=P*ep;
 if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);
 ve=ve0+P*(-ev+F-ve0);err=anchor+blend*(ve-anchor);V=vb+(ev+err);dv=V-vb;
 % Strictly improve over baseline AND reduce total position error in the
 % ideal tracking field. Do not impose this condition on the baseline or detour.
 total=-dot(ep,dv);gain=-dot(ep,dv-dv0);
 tol=64*eps(max([1,abs(total),abs(gain),norm(ep)*(norm(V)+norm(V0)+norm(vb))]));
 if total<=tol||gain<=tol,q.rejectedProgress=q.rejectedProgress+1;continue;end
 if gain<=best,continue;end
 sp=norm(V);if sp<=1e-12,continue;end
 q.checks=q.checks+1;
 if ~clearShift164(parts,mid,half,o.forwardLook*V/sp,zeros(3,1),0,o.margin+extra,o),continue;end
 best=gain;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
 q.chosenProgress=total;q.improvement=gain;
end
end

function progressSelftest165(data)
% Six signed axes with a distant blocking sphere: local move is possible.
% Additional moving test: a tiny orthogonal correction must not disguise
% growing total error; a sufficiently large useful correction remains allowed.
o=stallOptions162(directionOptions158(),.025);o.smoothReturn=true;
b=-expm1(-.025/.15);R={};evt=struct('active',false,'returnGate',true);
for j=1:3
 for sg=[-1,1]
  d=zeros(3,1);d(j)=sg;t=zeros(3,1);t(mod(j,3)+1)=1;
  p=zeros(3,1);pd=p+2*t;ep=-5*d;v=zeros(3,1);
  part=struct('kind','sphere','center',3*d+t,'params',struct('radius',.5),'R',eye(3),'obstacleName','test','componentIndex',1);
  st=phaseInit151();st.mode=1;before=zeros(28,1);before(1:3)=-ep;
  [~,a,~,q]=candidateStep164(st,evt,p,v,pd,before,part,b,o,'PROGRESS_XYZ');
  actual=-dot(ep,a(5:7));assert(q.progressEvaluated&&q.applied&&actual>0&&q.improvement>0&&abs(actual-q.chosenProgress)<1e-12,'REV165:SignedAxis');
  R(end+1,:)={sprintf('AXIS_%d_%+d',j,sg),q.applied,q.baseProgress,q.chosenProgress,q.improvement,actual,q.rejectedProgress}; %#ok<AGROW>
 end
end
% Deliberately lag a moving X target: inherited tracking velocity is too
% slow; a tiny Y correction cannot make total Vdot negative. All candidates
% fail the progress condition before geometry, even with no obstacles.
p=zeros(3,1);pd=[0;0;2];ep=[-8;.01;0];vb=[.5;0;0];ev=-vb;n=[1;0;0];w=1;st=phaseInit151();st.mode=1;
q=chooseProgress165([],p,pd,ep,ev,vb,n,w,0,o,st,b);
assert(q.progressEvaluated&&~q.applied&&q.rejectedProgress>0,'REV165:RejectNonprogress');
R(end+1,:)={'MOVING_LAG_REJECT',q.applied,q.baseProgress,q.chosenProgress,q.improvement,NaN,q.rejectedProgress};
% Same error but baseline tracks nominal speed: a true X catch-up is useful.
ev=zeros(3,1);q=chooseProgress165([],p,pd,ep,ev,vb,n,w,0,o,st,b);
assert(q.applied&&q.mask(1)==1&&q.chosenProgress>0&&q.improvement>0,'REV165:UsefulCatchup');
R(end+1,:)={'MOVING_CATCHUP_ACCEPT',q.applied,q.baseProgress,q.chosenProgress,q.improvement,q.chosenProgress,q.rejectedProgress};
writetable(cell2table(R,'VariableNames',{'case','applied','baseProgress','chosenProgress','improvement','actualTargetProgress','rejectedProgress'}),fullfile(data,'PROGRESS_SELFTEST.csv'));
end

function report=auditFailures165(src,world)
data=fullfile(src,'CBF_AUDIT');mkdir(data);
fatal='';records={};clock=tic;
try
 assert(exist('linprog','file')~=0,'REV165:LinprogRequired');
 actual=fileread(which('CBF_REAL_ANGLE_SD'));actual=strrep(actual,char(13),'');
 expected='ad5c1cdd595729f2b925322a3107423788d33c9ad7622c8b37028f76feb4ca0c';digest=sha256local(actual);
 writeText152(fullfile(data,'ANGLE_SOURCE_CHECK.txt'),sprintf('actual SHA256 %s\nreference SHA256 %s\n',digest,expected));
 assert(strcmp(digest,expected),'REV165:AngleSourceChanged','Live angle solver differs from reference. Row reconstruction not authorized; return result ZIP.');
 files=dir(fullfile(src,'*','FIRST_CBF_FAILURE.mat'));
 if isempty(files),writeText152(fullfile(data,'NO_SNAPSHOTS.txt'),'No first-failure snapshots from completed or partial flights. No CBF infeasibility claim.');end
 for i=1:numel(files)
  [~,tag]=fileparts(files(i).folder);folder=fullfile(data,tag);mkdir(folder);
  try
   D=load(fullfile(files(i).folder,files(i).name));F=D.firstFailure;H=D.H;cfg=F.config;
   cfg.paperThrustState=struct('initialized',true,'T',F.diagnostics.paperThrust0,'q',F.diagnostics.paperRate0);
   a=DRONE;a.parameter=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");a.parameter.set("loadmass",D.physicalParameters(20));a.parameter.set("cableL",D.physicalParameters(21));
   pp0=a.parameter.get();assert(numel(pp0)==numel(D.physicalParameters)&&norm(pp0(:)-D.physicalParameters(:),inf)<1e-10,'REV165:ParameterMismatch');
   xx=F.state(:);init=struct('p',xx(1:3),'q',xx(4:6),'v',xx(7:9),'w',xx(10:12),'pL',xx(13:15),'vL',xx(16:18),'pT',xx(19:21),'wL',xx(22:24));
   a.plant=MODEL_CLASS(a,Model_Suspended_Load(H,init,1,a));a.plant.set_state(xx);a.cha='f';
   [r,b,known]=reconstruct(a,cfg,F.nominal,F.observedWorld,H);
   c=F.diagnostics;
   % Check the actual logged affine rows, not just the status string.
   Aerr=max(abs(r.A-c.paperControlEffect),[],'all');berr=max(abs(r.b+r.A*b.wn-c.nominalBarrierResiduals(:)));
   tolA=1e-8*(1+max(abs(c.paperControlEffect),[],'all'));tolB=1e-8*(1+max(abs(c.nominalBarrierResiduals(:))));
   match=isequal(string(r.names(:)),string(c.constraintNames(:)))&&Aerr<=tolA&&berr<=tolB&&norm(b.lo-c.paperInputLower(:),inf)<1e-7&&norm(b.hi-c.paperInputUpper(:),inf)<1e-7;
   [~,ok,~,~,~,d]=CBF_REAL_ANGLE_SD('solve',r,b);sameStatus=strcmp(d.status,c.paperAngleSDStatus)&&logical(ok)==logical(c.success);
   writetable(table(F.time,Aerr,berr,match,sameStatus,string(d.status),string(c.paperAngleSDStatus)),fullfile(folder,'EXACT_REPLAY.csv'));
   assert(match&&sameStatus,'REV165:ReplayMismatch','Exact snapshot did not match installed solver.');
   [A,B,names,group,baseA,baseB,baseGroup]=allrows(r,b);
   save(fullfile(folder,'FULL_ROWS.mat'),'r','b','A','B','names','group','baseA','baseB','baseGroup','known','F','-v7');
   rowMax=B+sum(max(A.*(b.lo./b.S).',A.*(b.hi./b.S).'),2);impossible=(all(A==0,2)&B<0)|rowMax< -1e-10;
   writetable(table(names,group,B,A(:,1),A(:,2),A(:,3),rowMax,impossible, 'VariableNames',{'name','group','scaledBias','scaledNu','scaledTauX','scaledTauY','maxBoxResidual','boxImpossible'}),fullfile(folder,'ROW_BOX.csv'));
   [G,Candidates,Tags]=groupAudit(A,B,group,b,baseA,baseB,baseGroup,r);
   writetable(G,fullfile(folder,'JOINT_FEASIBILITY.csv'));
   % Test original fallback, zero extension acceleration, rate stop, equal
   % terminal thrust, and LP witnesses. Each candidate is independent.
   W=[c.paperHold.nu;F.applied(2:3)];W=[W,[0;0;0],[-b.y(21)/H;0;0],[-2*b.y(21)/H;0;0],Candidates];
   Tags=["LOGGED_FALLBACK";"ZERO_NU_TAU";"TERMINAL_RATE_ZERO";"EQUAL_ENDPOINT_THRUST";Tags];
   % Explore torque signs and braking without claiming exhaustive nonlinear search.
   nvals=unique([b.lo(1);max(b.lo(1),min(b.hi(1),-b.y(21)/H));max(b.lo(1),min(b.hi(1),-2*b.y(21)/H));max(b.lo(1),min(b.hi(1),0));b.hi(1)]);
   for nv=nvals(:).',for tx=linspace(b.lo(2),b.hi(2),5),for ty=linspace(b.lo(3),b.hi(3),5)
    W(:,end+1)=[nv;tx;ty];Tags(end+1,1)="GRID_DIAGNOSTIC"; %#ok<AGROW>
   end,end,end
   % Same original sensor scene; only a counterfactual one-step LP audit.
   wNext=world;runCfg=load(fullfile(files(i).folder,'RUN_CONFIG.mat'),'C');
   if strcmp(runCfg.C.scene,'A_ONLY'),wNext=subsetWorld156(world,{'a'},'A_ONLY');elseif strcmp(runCfg.C.scene,'E_ONLY'),wNext=subsetWorld156(world,{'e'},'E_ONLY');elseif strcmp(runCfg.C.scene,'CLEAR_MEMORY'),wNext=subsetWorld156(world,{},'CLEAR_MEMORY');end
   nextRaw=F.nominal;nextRawScope="CURRENT_RAW_REUSED";nextTime=F.time+H;detail=readtable(fullfile(files(i).folder,'DETAIL.csv'));
   [~,jj]=min(abs(detail.time-nextTime));if abs(detail.time(jj)-nextTime)<1e-8,nextRaw=detail{jj,{'Traw','tauXraw','tauYraw','tauZraw'}}.';nextRawScope="RECORDED_NEXT_RAW";end
   tab=candidateAudit(a,xx,F.observedWorld,r,b,A,B,baseA,baseB,W,Tags,cfg,wNext,nextRaw,nextTime,nextRawScope);
   writetable(tab,fullfile(folder,'PHYSICAL_CANDIDATES.csv'));
   selectAudit165(tab,xx,folder);
   % Selected before/after cycles, reconstructed from logged state, raw
   % input and original sensor (not exact saved world); verify base rows/stages.
   if strcmp(tag,'Z_PLUS_FULL_REV162_BASELINE')
    auditWindow(a,cfg,files(i).folder,F,H,world,folder);
   end
   records(end+1,:)={tag,F.time,string(d.status),match,sameStatus,sum(impossible),sum(tab.pointAndBaseOK),sum(tab.sampledSafe),sum(tab.sampledSafe&tab.endVz<xx(18)&tab.Tend<=b.y(20)+1e-10),"COMPLETE"}; %#ok<AGROW>
  catch ME
   writeText152(fullfile(folder,'ERROR.txt'),getReport(ME,'extended','hyperlinks','off'));
   records(end+1,:)={tag,NaN,"UNKNOWN",false,false,NaN,NaN,NaN,NaN,"ERROR"}; %#ok<AGROW>
  end
 end
catch ME
 fatal=getReport(ME,'extended','hyperlinks','off');writeText152(fullfile(data,'FATAL.txt'),fatal);
end
if ~isempty(records),writetable(cell2table(records,'VariableNames',{'case','time','status','rowReplayMatch','statusMatch','impossibleRows','pointAndBaseCandidates','sampledSafeCandidates','sampledSafeBrakingCandidates','audit'}),fullfile(data,'SUMMARY.csv'));end
writeText152(fullfile(data,'SCOPE.txt'),['Offline first-failure audit only; no online fallback is changed. Full rows are in z=w./S coordinates, reconstructed from the installed evaluator and exact local copy of the verified body interval algebra. LP max-min margins use normalized rows. A negative optimum is numerical evidence of infeasibility, not directed-rounding certification. Group deletion is diagnosis, not a proposed controller. POINT witnesses retain original point proof and all base/cable rows, not the full-box body lower rows. Physical samples use the original nonlinear RHS with exact quadratic thrust and fixed torque over ONE interval, not a safe backup policy or intersample proof. Grid is finite and not a proof of physical impossibility. Next-step margins for named witnesses use the recorded next nominal objective and a fresh sensor at the counterfactual endpoint; not a closed-loop fallback or recursive proof. Window uses recomputed sensor and CSV states; lower stages (not final rows evaluated at different applied inputs) and success are compared to logs. AUTO_CANDIDATE is a diagnostic ranking, not an online backup policy. Sampled physical checks use cable centerline vs full scene, centers vs ground, and sampled angles/tension; not full protected geometry or continuous safety. No generated file modified.']);
n=0;if ~isempty(records),n=sum(strcmp(string(records(:,end)),"COMPLETE"));end
report=struct('attempted',size(records,1),'completed',n,'fatal',fatal,'elapsedSeconds',toc(clock));
end
function [r,a,K]=reconstruct(agent,cfg,raw,obs,H)
raw=raw(:);st=agent.plant.state;Q=st.getq('compact');x=[Q;st.w;st.pL;st.vL;st.pT;st.wL];x(1:4)=x(1:4)/norm(x(1:4));x(14:16)=x(14:16)/norm(x(14:16));
pp=agent.parameter.get(["mass","jx","jy","jz","gravity","loadmass","cableL"]);pp=pp(:);
P=struct('m',pp(1),'J',pp(2:4),'gravity',pp(5),'mL',pp(6),'cableL',pp(7),'dstx',0,'dsty',0);
T=cfg.paperThrustState.T;q=cfg.paperThrustState.q;K=CBF_REAL_D2T_INPUT_KERNEL(T,q,H,cfg.paperThrustBounds);assert(K.ok,'REV165:ActuatorState');
tb=cfg.paperTorqueBounds;lo=[K.nu(1);tb(1:2,1)];hi=[K.nu(2);tb(1:2,2)];tz=min(max(raw(4),tb(3,1)),tb(3,2));
rho=cfg.paperThrustRateRho;tr=raw(1);if rho>0,tr=min(cfg.paperThrustBounds(2),max(cfg.paperThrustBounds(1),tr));end
nu=(2*(tr-T-H*q)-4*rho*H*q)/((1+4*rho)*H^2);W=[1+4*rho;1;1];wn=[nu;raw(2:3)];
g=CBF_COMMON_GEOMETRY(P,struct());geom=struct('collisionMode','cable_ellipsoid','cableAxisShort',cfg.paperCableRadiusM,'cableAxisLong',max(P.cableL/2+cfg.paperCableAxialMarginM,cfg.paperCableRadiusM),'cableCenterFromLoad',.5,'droneSafetyRadius',g.droneSafetyRadius,'loadSafetyRadius',g.loadSafetyRadius);
o=struct('mode',cfg.paperPlaneMethod,'droneSphereEnabled',cfg.paperDroneSphereEnabled,'loadSphereEnabled',cfg.paperLoadSphereEnabled,'extras',true,'cableObstacleEnabled',cfg.paperCableObstacleEnabled,'offset',cfg.paperLoadSphereOffsetM,'bodyEnabled',cfg.paperBodyTiltEnabled,'cableEnabled',cfg.paperCableTiltEnabled,'groundEnabled',cfg.paperGroundEnabled,'tensionEnabled',cfg.paperTensionEnabled,'obsLambda',cfg.paperLambda,'bodyLambda',cfg.paperBodyTiltLambda,'cableLambda',cfg.paperCableTiltLambda,'groundLambda',cfg.paperGroundLambda,'tensionLambda',cfg.paperTensionLambda,'bodyDeg',cfg.paperBodyTiltMaxDeg,'cableDeg',cfg.paperCableTiltMaxDeg,'groundZ',cfg.paperGroundZ,'tensionMin',cfg.paperTensionMinN,'angleSDRevision',125,'angleSDPeriod',H,'angleInput',struct('lo',lo,'hi',hi,'wn',wn));
y=[x;T;q];r=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),tz,P,geom,obs.parts,o);assert(strcmp(r.cableAngleMethod,'BERNSTEIN_HOLD_TERMINAL'));
a=struct('y',y,'P',P,'G',geom,'o',o,'tz',tz,'H',H,'lo',lo,'hi',hi,'S',cfg.paperControlScale(:),'W',W,'wn',wn);
end

function [A,B,names,group,baseA,baseB,baseGroup]=allrows(r,a)
% Exact rows in decide() before prune, with identical scaling/padding.
j=find(strcmp(r.names,'BODY_TILT'));k=find(strcmp(r.names,'CABLE_TILT'));L=r.cableHold;
keep=true(numel(r.b),1);keep(k)=false;R=r.A(keep,:);b=r.b(keep);nn=string(r.names(keep));nn=nn(:);
sr=max([abs(b),max(abs(R.*a.S.'),[],2),1e-12*ones(size(b))],[],2);A=(R.*a.S.')./sr;B=b./sr;
group=repmat("OBSTACLE",numel(nn),1);group(startsWith(nn,'GROUND_'))="GROUND";group(nn=="BODY_TILT")="BODY_BASE";group(contains(nn,'TENSION'))="TENSION";names=nn;
if ~isempty(k)
 nc=numel(L.b);nn="CABLE_HOLD_"+string((1:nc).');gg=repmat("CABLE_TERMINAL",nc,1);gg(L.psiMask)="CABLE_PSI";
 A=[(L.A.*a.S.')./L.scale;A];B=[(L.b-L.pad)./L.scale;B];names=[nn;names];group=[gg;group];
end
baseA=A;baseB=B;baseGroup=group;
if ~isempty(j)
 c=CBF_REAL_D2T_ANGLE_ROWS('config');H=a.H;C=a.lo+(a.hi-a.lo)/2;D=max(C-a.lo,a.hi-C);LL=body_interval(a,c,C,D);ix=D>0;
 B(names=="BODY_TILT")=B(names=="BODY_TILT")-5e-8;
 for m=1:size(LL,3)
  slope=zeros(1,3);slope(ix)=LL(1,find(ix)+1,m)./D(ix).';ar=r.A(j,:)+H*slope;br=r.b(j)+H*(LL(1,1,m)-slope*C);
  se=max([abs(br),max(abs(ar.*a.S.')),1e-12]);A(end+1,:)=(ar.*a.S.')/se;B(end+1,1)=(br-5e-8*se)/se;names(end+1,1)="BODY_HOLD_"+string(m);group(end+1,1)="BODY_HOLD";
 end
end
end

function [T,W,tags]=groupAudit(A,B,g,a,BA,BB,bg,r)
% Solve a max-min LP in the entire physical box. Extra 4th coordinate = common margin.
labels=["ALL";"OBSTACLE_ONLY";"GROUND_ONLY";"BODY_ONLY";"CABLE_ONLY";"OBS_GROUND";"OBS_GROUND_BODY";"ANGLE_ONLY";"NO_BODY_HOLD";"NO_CABLE";"NO_OBSTACLE";"NO_GROUND";"BASE_AND_CABLE";"NONINCREASING_T_ALL";"NONINCREASING_T_BASE_CABLE"];
obs=g=="OBSTACLE";ground=g=="GROUND";body=startsWith(g,'BODY');cable=startsWith(g,'CABLE');hard=body|cable|g=="TENSION";
I={true(size(g)),obs,ground,body,cable,obs|ground,obs|ground|body,hard,g~="BODY_HOLD",~cable,~obs,~ground,true(size(bg)),true(size(g)),true(size(bg))};
R={};W=zeros(3,0);tags=strings(0,1);lo=a.lo./a.S;hi=a.hi./a.S;op=optimoptions('linprog','Display','none');
for j=1:numel(labels)
 AA=A;bb=B;l=lo;h=hi;if j==13||j==15,AA=BA;bb=BB;end
 if j>=14,h(1)=min(h(1),-2*a.y(21)/a.H/a.S(1));end
 ix=I{j};[z,mu,flag,ms]=marginLP(AA(ix,:),bb(ix),l,h,op);feas=flag>0&&mu>=-1e-9;
 R(end+1,:)={labels(j),nnz(ix),mu,flag,feas,ms,z(1)*a.S(1),z(2)*a.S(2),z(3)*a.S(3)}; %#ok<AGROW>
 if all(isfinite(z)),W(:,end+1)=z.*a.S;tags(end+1,1)=labels(j);end %#ok<AGROW>
end
% Diagnostic emergency optimization: hard input and all angle rows, soft
% obstacle/ground only. If hard rows infeasible, do NOT relax angles silently.
soft=obs|ground;tt=tic;z=nan(3,1);mu=NaN;flag=-99;
if any(soft)
 M=[-A(hard,:),zeros(nnz(hard),1);-A(soft,:),ones(nnz(soft),1)];b=[B(hard);B(soft)];
 [v,~,flag]=linprog([0;0;0;-1],M,b,[],[],[lo;-Inf],[hi;Inf],op);
 if flag>0&&numel(v)==4,z=v(1:3);mu=min(A(soft,:)*z+B(soft));if all(A(hard,:)*z+B(hard)>=-1e-9),W(:,end+1)=z.*a.S;tags(end+1,1)="SOFT_OBS_GROUND_HARD_ANGLE";end,end
end
R(end+1,:)={"SOFT_OBS_GROUND_HARD_ANGLE",size(A,1),mu,flag,flag>0&&mu>=-1e-9,1000*toc(tt),z(1)*a.S(1),z(2)*a.S(2),z(3)*a.S(3)};
% Same diagnostic with nonincreasing endpoint thrust, without modifying hard angle rows.
tt=tic;z=nan(3,1);mu=NaN;flag=-99;h=hi;h(1)=min(h(1),-2*a.y(21)/a.H/a.S(1));
if any(soft)&&all(lo<=h)
 [v,~,flag]=linprog([0;0;0;-1],[-A(hard,:),zeros(nnz(hard),1);-A(soft,:),ones(nnz(soft),1)],[B(hard);B(soft)],[],[],[lo;-Inf],[h;Inf],op);
 if flag>0&&numel(v)==4,z=v(1:3);mu=min(A(soft,:)*z+B(soft));if all(A(hard,:)*z+B(hard)>=-1e-9),W(:,end+1)=z.*a.S;tags(end+1,1)="SOFT_OBS_GROUND_HARD_ANGLE_BRAKE";end,end
end
R(end+1,:)={"SOFT_OBS_GROUND_HARD_ANGLE_BRAKE",size(A,1),mu,flag,flag>0&&mu>=-1e-9,1000*toc(tt),z(1)*a.S(1),z(2)*a.S(2),z(3)*a.S(3)};

T=cell2table(R,'VariableNames',{'subset','rows','minResidualAtLP','exitflag','jointFeasibleNumeric','lpMs','nu','tauX','tauY'});
end

function [z,mu,flag,ms]=marginLP(A,B,lo,hi,op)
tt=tic;z=nan(3,1);mu=NaN;flag=-99;
if all(lo<=hi)&&~isempty(B)
 [v,~,flag]=linprog([0;0;0;-1],[-A,ones(size(A,1),1)],B,[],[],[lo;-Inf],[hi;Inf],op);
 if flag>0&&numel(v)==4,z=v(1:3);mu=min(A*z+B);end
elseif isempty(B)&&all(lo<=hi),z=(lo+hi)/2;mu=Inf;flag=1;end
ms=1000*toc(tt);
end

function T=candidateAudit(agent,x,obs,r,a,A,B,BA,BB,W,tags,cfg,wNext,nextRaw,nextTime,nextRawScope)
R={};c=CBF_REAL_D2T_ANGLE_ROWS('config');j=find(strcmp(r.names,'BODY_TILT'));L=r.cableHold;H=a.H;T0=a.y(20);q0=a.y(21);
opt=odeset('RelTol',1e-8,'AbsTol',1e-10);method=agent.plant.method;param=agent.plant.param;
nextSensor=CBF_SIM_SPHERICAL_SENSOR(agent,wNext,ra_sim_sensor_config(5));nextTm=TIME(0,H,nextTime+H);nextTm.t=nextTime;nextTm.k=round(nextTime/H)+1;lop=optimoptions('linprog','Display','none');
for i=1:size(W,2)
 w=W(:,i);inBox=all(w>=a.lo-1e-9&w<=a.hi+1e-9)&&all(isfinite(w));z=w./a.S;fullMin=min(A*z+B);baseMin=min(BA*z+BB);bodyLB=NaN;point=false;anglePoint=false;Tend=T0+H*q0+.5*H^2*w(1);qend=q0+H*w(1);
 body=NaN;cable=NaN;ground=NaN;hit=NaN;endVz=NaN;endVx=NaN;endVy=NaN;minT=NaN;maxT=NaN;tension=NaN;sampled=false;msg="OUTSIDE_BOX";elapsed=NaN;nextFull=NaN;nextBase=NaN;nextFlag=NaN;nextBaseFlag=NaN;nextInitial=false;nextStatus="NOT_EVALUATED";
 if inBox
  initial=(isempty(j)||r.stages{j}(1)>=0)&&(isempty(L)||(L.B0>=0&&L.psi0>=0));
  bp=true;if ~isempty(j),[bp,bodyLB]=body_point(r,a,c,w,j);end
  sc=max([abs(r.b),max(abs(r.A.*a.S.'),[],2),1e-12*ones(size(r.b))],[],2);rr=r.b+r.A*w;
  anglePoint=initial&&bp&&(isempty(L)||all(L.b+L.A*w>=5e-8*L.scale));
  point=anglePoint&&baseMin>=-1e-10&&all(rr>=-1e-8*sc)&&all(rr>=-1e-7);
  try
   t0=tic;u=@(t)[T0+q0*t+.5*w(1)*t.^2;w(2:3);a.tz];
   [t,X]=ode15s(@(t,x)method(x,u(t),param),linspace(0,H,21),x,opt);elapsed=1000*toc(t0);
   assert(abs(t(end)-H)<1e-10&&all(isfinite(X(:))),'REV165:ODE');
   body=max(acosd(max(-1,min(1,cos(X(:,4)).*cos(X(:,5))))));
   q=X(:,19:21);q=q./vecnorm(q,2,2);cable=max(acosd(max(-1,min(1,-q(:,3)))));ground=min([X(:,3);X(:,15)]);
   [hits,~,~]=geometry152(X,wNext);hit=sum(any(hits,2));endVx=X(end,16);endVy=X(end,17);endVz=X(end,18);
   ts=[0;H];if w(1)~=0,te=-q0/w(1);if te>0&&te<H,ts(end+1)=te;end,end
   tv=T0+q0*ts+.5*w(1)*ts.^2;minT=min(tv);maxT=max(tv);
   % Physical taut-model tension (not a continuous-time certificate).
   Rb=[cos(X(:,6)).*sin(X(:,5)).*cos(X(:,4))+sin(X(:,6)).*sin(X(:,4)),sin(X(:,6)).*sin(X(:,5)).*cos(X(:,4))-cos(X(:,6)).*sin(X(:,4)),cos(X(:,5)).*cos(X(:,4))];
   qd=cross(X(:,22:24),q,2);tv=T0+q0*t+.5*w(1)*t.^2;
   tension=min(a.P.mL/(a.P.m+a.P.mL)*(a.P.m*a.P.cableL*sum(qd.^2,2)-tv.*sum(q.*Rb,2)));
   sampled=hit==0&&body<=a.o.bodyDeg&&cable<=a.o.cableDeg&&ground>=a.o.groundZ&&tension>0&&minT>=-1e-9&&maxT<=20+1e-9;msg="SAMPLED_ONLY";
   if tags(i)~="GRID_DIAGNOSTIC"
    % Next-cycle margin using the recorded NEXT raw HLC as a diagnostic
    % objective, not a prediction or proof of a recursive backup policy.
    try
     agent.plant.set_state(agent.plant.projection(X(end,:).'));ns=nextSensor.do(nextTm,'f');
     cf=cfg;cf.paperThrustState=struct('initialized',true,'T',Tend,'q',qend);
     [nr,na]=reconstruct(agent,cf,nextRaw,ns.cbfObservedWorld,H);
     [nA,nB,~,~,nBA,nBB]=allrows(nr,na);
     [~,nextFull,nextFlag]=marginLP(nA,nB,na.lo./na.S,na.hi./na.S,lop);
     [~,nextBase,nextBaseFlag]=marginLP(nBA,nBB,na.lo./na.S,na.hi./na.S,lop);
     jn=find(strcmp(nr.names,'BODY_TILT'));nextInitial=(isempty(jn)||nr.stages{jn}(1)>=0)&&(isempty(nr.cableHold)||(nr.cableHold.B0>=0&&nr.cableHold.psi0>=0));nextStatus="COUNTERFACTUAL_"+nextRawScope;
    catch ME,nextStatus=string(ME.message);end
    agent.plant.set_state(x);
   end
  catch ME,msg=string(ME.message);end
 end
 R(end+1,:)={tags(i),w(1),w(2),w(3),a.tz,inBox,fullMin,baseMin,bodyLB,point,anglePoint,all(r.lower>=0),T0,Tend,qend,minT,maxT,body,cable,ground,hit,tension,endVx,endVy,endVz,sampled,elapsed,msg,nextFull,nextFlag,nextBase,nextBaseFlag,nextInitial,nextStatus}; %#ok<AGROW>
end
T=cell2table(R,'VariableNames',{'candidate','nu','tauX','tauY','tauZ','inPhysicalBox','minFullRow','minBaseRow','bodyPointLB','pointAndBaseOK','anglePointOK','initialAllLowerOK','T0','Tend','qend','minT','maxT','bodyMaxDeg','cableMaxDeg','groundMinZ','centerlineHitSamples','minTension','endVx','endVy','endVz','sampledSafe','odeMs','status','nextFullMargin','nextFullFlag','nextBaseCableMargin','nextBaseFlag','nextAngleInitialOK','nextScope'});
end

function auditWindow(agent,cfg,source,F,H,world,folder)
D=readtable(fullfile(source,'DETAIL.csv'));J=load(fullfile(source,'JETS_AND_STAGES.mat'),'names','stages');
[~,k0]=min(abs(D.time-F.time));inds=max(1,k0-round(1/H)):min(height(D),k0+round(.25/H));
sensor=CBF_SIM_SPHERICAL_SENSOR(agent,world,ra_sim_sensor_config(5));tm=TIME(0,H,max(D.time)+H);op=optimoptions('linprog','Display','none');R={};
for k=inds
 try
  x=D{k,2:25}.';agent.plant.set_state(x);tm.t=D.time(k);tm.k=k;
  ss=sensor.do(tm,'f');raw=D{k,{'Traw','tauXraw','tauYraw','tauZraw'}}.';
  cfg.paperThrustState=struct('initialized',true,'T',D.T0(k),'q',D.Tdot0(k));
  [r,a]=reconstruct(agent,cfg,raw,ss.cbfObservedWorld,H);[A,B,names,g,BA,BB]=allrows(r,a);
  [~,ok,~,~,~,d]=CBF_REAL_ANGLE_SD('solve',r,a);
  eqNames=isequal(string(r.names(:)),string(J.names{k}(:)));stageErr=Inf;
  if eqNames,stageErr=0;for j=1:numel(r.stages),aa=r.stages{j};bb=J.stages{k}{j};if numel(aa)~=numel(bb),stageErr=Inf;break;end;aa=aa(1:end-1);bb=bb(1:end-1);if ~isempty(aa),stageErr=max(stageErr,max(abs(aa(:)-bb(:))./(1+abs(bb(:)))));end;end,end
  statusOK=logical(ok)==logical(D.cbfSuccess(k));match=eqNames&&stageErr<1e-6&&statusOK;
  lo=a.lo./a.S;hi=a.hi./a.S;rm=B+sum(max(A.*lo.',A.*hi.'),2);[mn,idx]=min(rm);
  [~,mu,f]=marginLP(A,B,lo,hi,op);[~,mu0,f0]=marginLP(BA,BB,lo,hi,op);
  R(end+1,:)={D.time(k),match,eqNames,stageErr,statusOK,string(d.status),string(D.cbfStatus(k)),mn,names(idx),g(idx),mu,f,mu0,f0,D.vLz(k),D.T0(k),D.Tdot0(k),"RECONSTRUCTED"}; %#ok<AGROW>
 catch ME
  R(end+1,:)={D.time(k),false,false,NaN,false,"ERROR",string(D.cbfStatus(k)),NaN,"","",NaN,NaN,NaN,NaN,D.vLz(k),D.T0(k),D.Tdot0(k),string(ME.message)}; %#ok<AGROW>
 end
end
writetable(cell2table(R,'VariableNames',{'time','replayMatch','namesMatch','maxRelativeLowerStageError','successMatch','solverStatus','loggedStatus','worstRowBoxMargin','worstRow','worstGroup','fullMargin','fullLPFlag','baseCableMargin','baseCableLPFlag','vLz','T0','Tdot0','scope'}),fullfile(folder,'ASCENT_WINDOW.csv'));
end

function h=sha256local(s)
m=java.security.MessageDigest.getInstance('SHA-256');m.update(uint8(unicode2native(s,'UTF-8')));v=typecast(m.digest(),'uint8');h=lower(reshape(dec2hex(v,2).',1,[]));
end

% Exact local diagnostic copy from the archived angle solver; SHA checked.
function [ok,val,sl]=body_point(r,a,c,w,j)
% Original SIGNED_ONEPASS body point proof, independent of cable dynamics.
y=a.y;P=a.P;H=a.H;J=P.J;om0=y(5:7);tau=[w(2:3);a.tz];
O=(sqrt(sum(J.*om0.^2))+H*sqrt(sum(tau.^2./J)))/sqrt(min(J));
O=O+128*eps(max(1,O));g=([J(2)-J(3);J(3)-J(1);J(1)-J(2)])./J;
Od=norm(tau./J)+norm(g)*O^2/2;Od=Od+128*eps(max(1,Od));
Odd=2*norm(g)*O*Od;Ot=min(O,norm(om0(1:2))+H*Od);
B1=Ot;B2=O*Ot+Od;
MQ=B2+2*c.cQ*(Od^2+Ot*Odd)+c.kQ*(B1+2*c.cQ*Ot*Od);
M=MQ+256*eps(max(1,MQ));
if all(om0(1:2)==0)&&all(w(2:3)==0),M=0;end
f=r.b(j)+r.A(j,:)*w;sl=-M;val=min(f,f+H*sl);
sc=max([abs(r.b(j)),max(abs(r.A(j,:).*a.S.'),[],2),1e-12]);margin=5e-8*sc;
if M==0,margin=0;end
if val<margin
 L=bodytaylor123(a,c,w,zeros(3,1));st=min(reshape(L(1,1,:),[],1));v=min(f,f+H*st);
 if v>val,val=v;sl=st;end
end
ok=isfinite(val)&&val>=margin&&all(w>=a.lo&w<=a.hi);
end

function L=body_interval(a,c,C,D)
% Body-only algebra of existing slopelower121 with guard=27.
% Full physical box; no artificial exploration radius. Angular tube and
% FQdot formula unchanged. One enclosure contraction, NOT a time step.
P=a.P;H=a.H;y=a.y;J=iv121(P.J);ji=recip121(J);gyro=mul121(ji,sub121(J([2 3 1],:,:),J([3 1 2],:,:)));
ta=[abs(C(2:3))+D(2:3);abs(a.tz)];
O=(sqrt(sum(P.J.*y(5:7).^2))+H*sqrt(sum(ta.^2./P.J)))/sqrt(min(P.J));
O=O+64*eps(max(1,O));
R0=rot119(y(1:4));om0=y(5:7);si=range121(0,H);
U=aff121(C,D);tau=cat(1,U(2:3,:,:),affconst121(iv121(a.tz)));ur=rangeaff121(U);
 odmax=ta./P.J+abs([P.J(3)-P.J(2);P.J(1)-P.J(3);P.J(2)-P.J(1)])./P.J*O^2/2;odmax=odmax+64*eps(max(1,odmax));
 om=inter121(add121(iv121(om0),mul121(si,range121(-odmax,odmax))),range121(-O*ones(3,1),O*ones(3,1)));
 % Enclose initial floating point rotation (mathematical exact unit state assumed).
 R0i=range121(R0(:)-16*eps,R0(:)+16*eps);Rspan=H*O*ones(9,1);
 R=inter121(add121(R0i,range121(-Rspan,Rspan)),range121(-ones(9,1),ones(9,1)));
  od=gyro121(om,urTau121(ur,a.tz),ji,gyro);
  rd=cat(1,mat121(R,cross121(om,iv121([1;0;0]))),mat121(R,cross121(om,iv121([0;1;0]))),mat121(R,cross121(om,iv121([0;0;1]))));
  om=inter121(om,add121(iv121(om0),mul121(si,od)));R=inter121(R,add121(R0i,mul121(si,rd)));
 e3=iv121([0;0;1]);od=gyro121(om,tau,ji,gyro);
 odd=mul121(gyro,add121(mul121(od([2 3 1],:,:),om([3 1 2],:,:)),mul121(om([2 3 1],:,:),od([3 1 2],:,:))));
 t1=cross121(om,e3);t2=add121(cross121(om,t1),cross121(od,e3));
 bd=mat121(R,t1);bdd=mat121(R,t2);
 cq2=iv121(2*c.cQ);omxy=om(1:2,:,:);odxy=od(1:2,:,:);
 BQd=sub121(bd(3,:,:),mul121(cq2,dot121(omxy,odxy)));
 nq=negsq121(odxy);
 BQdd=add121(sub121(bdd(3,:,:),mul121(cq2,dot121(omxy,odd(1:2,:,:)))),mul121(cq2,nq));
 FQd=add121(BQdd,mul121(iv121(c.kQ),BQd));
 if any(D>0),L=signrows121(FQd);else,L=robust121(FQd);end
 assert(all(isfinite(L(:))),'CBF_REAL_ANGLE_SD:BoundNonfinite');
end

function L=bodytaylor123(a,c,C,D)
% For ALL held inputs w=C+D.*xi, |xi|<=1, construct an affine-envelope
% lower bound on Fdot(0) - H*M2/2, M2>=sup |Fddot| on the entire hold.
% F(s)>=F(0)+s*(Fdot(0)-H*M2/2) by the Taylor integral remainder.
% NOT a pointwise bound on Fdot(s). No state integration.
y=a.y;J=a.P.J;H=a.H;o=y(5:7);R=rot119(y(1:4));ez=[0;0;1];
t=[C(2:3);a.tz];tm=abs(t)+[D(2:3);0];
g=(J([2 3 1])-J([3 1 2]))./J;
if all(o(1:2)==0)&&all(tm(1:2)==0),L=zeros(1,4,8);return;end
O=(sqrt(sum(J.*o.^2))+H*sqrt(sum(tm.^2./J)))/sqrt(min(J));O=O+128*eps(max(1,O));
Od=norm(tm./J)+norm(g)*O^2/2;Od=Od+128*eps(max(1,Od));
Odd=2*norm(g)*O*Od;Ot=min(O,norm(o(1:2))+H*Od);Ot=Ot+128*eps(max(1,Ot));
Oddd=2*norm(g)*(O*Odd+Od^2);
B1=Ot;B2=O*Ot+Od;B3=O*B2+2*Od*Ot+O*Od+Odd;
M2=B3+2*c.cQ*(3*Od*Odd+Ot*Oddd)+c.kQ*(B2+2*c.cQ*(Od^2+Ot*Odd));
M2=M2+512*eps(max(1,M2));
% Initial angular acceleration affine in xi. Initial angular jerk also
% affine, because omega is fixed and torque held. Only square term is odxy.
od=t./J+g.*o([2 3 1]).*o([3 1 2]);K=zeros(3,3);K(1,2)=D(2)/J(1);K(2,3)=D(3)/J(2);
odd=g.*(od([2 3 1]).*o([3 1 2])+o([2 3 1]).*od([3 1 2]));
Kodd=g.*(K([2 3 1],:).*o([3 1 2])+o([2 3 1]).*K([3 1 2],:));
bd=R*cross(o,ez);bdd=R*(cross(o,cross(o,ez))+cross(od,ez));
Kb=R*[K(2,:);-K(1,:);zeros(1,3)];
cq2=2*c.cQ;
f0=bdd(3)-cq2*(dot(od(1:2),od(1:2))+dot(o(1:2),odd(1:2)))+c.kQ*(bd(3)-cq2*dot(o(1:2),od(1:2)));
lin=Kb(3,:)-cq2*(2*od(1:2).'*K(1:2,:)+o(1:2).'*Kodd(1:2,:)+c.kQ*o(1:2).'*K(1:2,:));
% K has orthogonal columns: negative squares bounded by -q_j*abs(xi_j).
pen=cq2*sum(K(1:2,:).^2,1);b=f0-H*M2/2;
% Padding for practical floating evaluation; not formal directed rounding.
pad=512*eps(max([1,abs(b),abs(f0),sum(abs(lin)),sum(pen),M2]));b=b-pad;
persistent signs;if isempty(signs),signs=2*(dec2bin(0:7,3)-'0')-1;end
L=zeros(1,4,8);for k=1:8,L(1,:,k)=[b,lin+signs(k,:).*pen];end
end

function R=rot119(Q)
 a=Q(1);b=Q(2);c=Q(3);d=Q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
end

function r=urTau121(u,tz),r=cat(1,u(2:3,:,:),iv121(tz));end

function a=iv121(x),x=x(:);a=cat(3,x,x);end

function a=range121(l,h),a=out121(l(:),h(:));end

function a=out121(l,h)
 % Same binary64 outward padding as REV120. Hot operations checked at
 % tube intersection and final rows; not a directed-rounding proof.
 a=cat(3,l-eps(max(abs(l),realmin)),h+eps(max(abs(h),realmin)));
end

function a=aff121(C,D),x=[C(:),diag(D(:))];a=cat(3,x,x);end

function a=affconst121(a),a=cat(2,a,zeros(size(a,1),3,2));end

function a=expand121(a,b),if size(a,2)==1&&size(b,2)==4,a=affconst121(a);end,end

function c=add121(a,b)
 a=expand121(a,b);b=expand121(b,a);c=out121(a(:,:,1)+b(:,:,1),a(:,:,2)+b(:,:,2));
end

function b=neg121(a),b=-a(:,:,[2,1]);end

function c=sub121(a,b),c=add121(a,neg121(b));end

function c=mul121(a,b)
 assert(size(a,2)==1||size(b,2)==1,'CBF_REAL_ANGLE_SD:NonAffineProduct');
 p=a(:,:,1).*b(:,:,1);q=a(:,:,1).*b(:,:,2);r=a(:,:,2).*b(:,:,1);t=a(:,:,2).*b(:,:,2);
 c=out121(min(min(p,q),min(r,t)),max(max(p,q),max(r,t)));
end

function b=recip121(a),assert(all(a(:)>0));b=out121(1./a(:,:,2),1./a(:,:,1));end

function c=inter121(a,b)
 l=max(a(:,:,1),b(:,:,1));h=min(a(:,:,2),b(:,:,2));assert(all(l(:)<=h(:)),'CBF_REAL_ANGLE_SD:EmptyTube');c=cat(3,l,h);
end

function c=cross121(a,b)
 p=mul121(a([2 3 1 3 1 2],:,:),b([3 1 2 2 3 1],:,:));c=sub121(p(1:3,:,:),p(4:6,:,:));
end

function s=sum121(a)
 % Only one, two or three vector components; preserve outward rounding.
 s=a(1,:,:);for i=2:size(a,1),s=add121(s,a(i,:,:));end
end

function c=dot121(a,b),c=sum121(mul121(a,b));end

function c=mat121(R,v)
 p=mul121(R,v([1 1 1 2 2 2 3 3 3],:,:));c=add121(p(1:3,:,:),add121(p(4:6,:,:),p(7:9,:,:)));
end

function b=rangeaff121(a)
 a=affconstif121(a);r=iv121(zeros(size(a,1),1));for j=2:4,r=add121(r,range121(zeros(size(a,1),1),max(abs(a(:,j,1)),abs(a(:,j,2)))));end
 b=add121(a(:,1,:),cat(3,-r(:,:,2),r(:,:,2)));
end

function a=affconstif121(a),if size(a,2)==1,a=affconst121(a);end,end

function b=negsq121(a)
 % For every component l<=a(z)<=h: -a^2 >= -(l+h)*a+lh.
 r=rangeaff121(a);l=iv121(r(:,:,1));h=iv121(r(:,:,2));b=sum121(sub121(mul121(l,h),mul121(add121(l,h),a)));
end

function v=robust121(a)
 % For affine interval coefficients, pick slope midpoint and subtract
 % each coefficient radius, valid for all normalized input coordinates.
 a=affconstif121(a);lo=a(1,2:4,1);hi=a(1,2:4,2);m=lo+(hi-lo)/2;
 rad=max(m-lo,hi-m);b=a(1,1,1);for j=1:3,b=b-rad(j);b=b-eps(max(abs(b),realmin));end
 v=[b,m];
end

function L=signrows121(a)
 % Exact lower envelope of uncertain affine coefficients on [-1,1]^3.
 % For every z, min of all 8 corner slopes is a valid lower bound.
 a=affconstif121(a);l=a(1,2:4,1);h=a(1,2:4,2);
 persistent bits;if isempty(bits),bits=dec2bin(0:7,3)-'0';end
 L=zeros(1,4,8);for j=1:8,L(1,:,j)=[a(1,1,1),l.*(1-bits(j,:))+h.*bits(j,:)];end
end

function od=gyro121(om,tau,ji,g)
 % Euler equations with moment differences factored BEFORE interval evaluation.
 od=add121(mul121(ji,tau),mul121(g,mul121(om([2 3 1],:,:),om([3 1 2],:,:))));
end



function selectAudit165(T,x,folder)
% Automatic *offline* candidate ranking only. No input is applied to a flight.
% Tier 1: preserve point body + cable proof rows and all base rows, plus
% sampled physical checks. Tier 2: preserve angle rows only (uncertified
% for obstacles/ground); still require sampled physical checks. Never
% return a fallback as safe when no candidate meets either condition.
I=T.inPhysicalBox&T.sampledSafe&T.pointAndBaseOK;label="POINT_AND_BASE_WITNESS";
if ~any(I),I=T.inPhysicalBox&T.sampledSafe&T.anglePointOK;label="ANGLE_ONLY_UNCERTIFIED";end
if ~any(I)
 writeText152(fullfile(folder,'AUTO_CANDIDATE.txt'),'NO_CANDIDATE_MEETS_DIAGNOSTIC_GATES; no certified backup implied.');return;
end
ix=find(I); % prefer nonincreasing thrust and reduced upward velocity if ascending.
if x(18)>0
 % Use the explicit braking indicator passed by the physical trial: endVz decreases.
 jj=ix(T.endVz(ix)<x(18)&T.Tend(ix)<=T.T0(ix)+1e-10);
 if isempty(jj),jj=ix(T.endVz(ix)<x(18));end
 if ~isempty(jj),ix=jj;end
end
% Next-step margins available only for named candidates, not every grid point.
% Rank finite replay margins first, otherwise use the current base residual.
next=T.nextFullMargin(ix);valid=isfinite(next)&T.nextFullFlag(ix)>0&T.nextAngleInitialOK(ix);
if any(valid),ix=ix(valid);[~,j]=max(T.nextFullMargin(ix));else,[~,j]=max(T.minBaseRow(ix));end
k=ix(j);R=T(k,:);R.diagnosticTier=label;R.initialVz=x(18);R.deltaVz=R.endVz-x(18);R.deltaT=R.Tend-R.T0;
writetable(R,fullfile(folder,'AUTO_CANDIDATE_OFFLINE.csv'));
writeText152(fullfile(folder,'AUTO_CANDIDATE.txt'),sprintf('%s. Offline one-period witness ranking, not an online fallback, obstacle interval proof, or recursive safety certificate.',char(label)));
end
