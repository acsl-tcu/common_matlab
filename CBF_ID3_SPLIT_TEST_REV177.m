function report=CBF_ID3_SPLIT_TEST_REV177(mode,inputZip,extraCases,settings)
% REV177: separate GEO_GOV trajectory screening, CT LEVEL comparison, augmented DT snapshot audit.
% GUI stopped. dt_audit (default); optional inherited REV174 modes.
% select: settings.caseNames and settings.methods, optional windowSeconds,
% wallSeconds (per flight, checked between cycles), fullLogs (logical).
if nargin<1||isempty(mode),mode='dt_audit';end
mode=char(mode);assert(any(strcmp(mode,{'dt_audit','traj','cbf','cbf_audit','quick','isolate','stall','smoke','audit','select'})),'REV172:Mode');
if nargin<4||isempty(settings),settings=struct;end
assert(isstruct(settings)&&isscalar(settings),'REV172:Settings');
assert(all(ismember(fieldnames(settings),{'caseNames','methods','windowSeconds','wallSeconds','fullLogs'})),'REV172:SettingName');
root=fileparts(mfilename('fullpath'));H=.025;
if nargin<2||isempty(inputZip),inputZip=fullfile(root,'CBF_ID3_COMBINED_REV167_RESULTS.zip');if strcmp(mode,'cbf_audit'),inputZip=fullfile(root,'CBF_ID3_COMBINED_REV172_RESULTS.zip');end;end
if strcmp(mode,'dt_audit')&&(nargin<2||isempty(inputZip)||isequal(inputZip,fullfile(root,'CBF_ID3_COMBINED_REV167_RESULTS.zip')))
 inputZip={fullfile(root,'CBF_ID3_SPLIT_REV174_TRAJ_RESULTS.zip'),fullfile(root,'CBF_ID3_COMBINED_REV172_RESULTS.zip')};
end
if nargin<3,extraCases=struct([]);end
out=fullfile(root,['CBF_ID3_SPLIT_REV177_',upper(mode),'_RESULTS.zip']);
global REV177_TEST_STATE
assert(isempty(REV177_TEST_STATE),'REV169:GlobalInUse','Clear previous REV172 test state before rerun.');
REV177_TEST_STATE=struct('useOverlay',false,'bodyDirect',false,'autoFallback',false,'signedBody',false,'refinedFallback',false,'next171',false,'recovery171',false,'nextLevel174',false,'recLevel174',false,'last',[],'diag',emptyDiag169());
oldpath=path;oldrng=rng;work=tempname;
[ok,msg]=mkdir(work);assert(ok,'REV164:TempCreate','%s',msg);
cleanup=onCleanup(@()cleanup169(oldpath,oldrng,work)); %#ok<NASGU>
data=fullfile(work,'results');mkdir(data);
start=tic;S=struct([]);fatal='';expectedRuns=0;auditN=0;newAuditN=0;
try
 project=root;if ~isfile(fullfile(project,'DRONE.m'))&&isfile(fullfile(root,'project','DRONE.m')),project=fullfile(root,'project');end
 % Only known production dependency roots are added temporarily. Existing
 % generated functions are read, not re-created. No recursive project clone.
 preparePaths156(project,data);
 writeText152(fullfile(data,'BUILD_ID.txt'),sprintf('REV177_PARALLEL_V1\nSource: %s\n',mfilename('fullpath')));
 fprintf('[REV177_PARALLEL_V1] %s\n',mfilename('fullpath'));
 adapter=prepare169(work,data);
 packetSelftest151();stallGateSelftest162(data);selftest171(data);selftest174(data);
 if strcmp(mode,'dt_audit')
  auditN=auditDT175(inputZip,work,data,out,start);
 elseif strcmp(mode,'cbf_audit')
  auditN=audit174(inputZip,work,data);
 elseif strcmp(mode,'audit')
  auditN=snapshotAudit169(fullfile(root,'CBF_ID3_COMBINED_REV165_RESULTS.zip'),work,data);
  newAuditN=latestSnapshot169(inputZip,work,data);
  audit171(fullfile(root,'CBF_ID3_COMBINED_REV169_RESULTS.zip'),work,data);
  selftest169(data);selftest169next(data);fallbackSelftest169(data);
 else
  writeText152(fullfile(data,'HISTORICAL_AUDITS_SKIPPED.txt'),'Historical ZIP replay is separate: run REV172(''audit''). No claim of a new historical audit.');
 end
 % Existing scene constructed ONCE. Axis-specific worlds are value-struct subsets.
 world=DRONE_OBSTACLES('scene_cylinders_high_side','single_ellipsoid','ground_z0');
 assert(isstruct(world)&&isfield(world,'baseParts')&&isfield(world,'sourceObjects'),'REV164:WorldInterface');
 assert(all(ismember({'a','e'}, {world.objects.name})),'REV164:Scene','Existing scene must contain a and e.');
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
 % New paths chosen before seeing new-policy results. Keep all previous routes.
 more=struct('name',{'OBLIQUE_XY','OBLIQUE_CLIMB','OBLIQUE_DESCENT','WAYPOINT_3D','SLOW_MOVING'}, ...
  'points',{[-5 4 3;5 16 3],[-4 -3 8;4 3 24],[3 -4 24;-3 4 7],[-3 3 3;.2 10 3;-1 15 4;.4 23 3;4 29 5],[-2 5 3;2 15 3]}, ...
  'scene',{'A_ONLY','E_ONLY','E_ONLY','FULL','A_ONLY'}, ...
  'duration',{95,110,110,150,125}, ...
  'route',{'STRAIGHT','STRAIGHT','STRAIGHT','WAYPOINT','STRAIGHT'}, ...
  'speed',{.8,.8,.65,.9,.2});
 cases=[cases,more];
 if ~isempty(extraCases),cases=[cases,validateCases169(extraCases,{cases.name})];end
 for i=1:numel(cases),cases(i).yawRotationDeg=0;end
 % Rotate both geometry and route about gravity, keeping original vehicle yaw.
 % Head-on stress cases intentionally chosen before new results; no injected stop.
 rot1=cases(3);rot1.name='X_PLUS_ROT37';rot1.yawRotationDeg=37;
 rot2=cases(5);rot2.name='Z_PLUS_ROT113';rot2.yawRotationDeg=113;
 h1=cases(3);h1.name='HEADON_MOVING';h1.points=[.2 5 3;.2 15 3];h1.speed=.35;h1.duration=100;
 h2=h1;h2.name='HEADON_SLOW';h2.speed=.12;h2.duration=160;
 cases=[cases,rot1,rot2,h1,h2];
 assert(numel(unique({cases.name}))==numel(cases),'REV171:DuplicateCaseName');
 writeText152(fullfile(data,'CASES_REQUESTED.txt'),strjoin({cases.name},newline));
 [cases,methods]=select172(cases,mode,settings,H);
 expectedRuns=numel(cases)*numel(methods);
 writeText152(fullfile(data,'CASES_EXECUTED.txt'),strjoin({cases.name},newline));
 writeText152(fullfile(data,'SCOPE.txt'),['REV177 independent screening; GEO_GOV uses side-effect-free HLC raw input previews to compare a bounded velocity-error adjustment; not a certified reference governor. CT LEVEL modes unchanged. Original plant, 25ms, original reference generator. ', ...
 'Short windows are screening only, not completed routes or safety proof. Per-flight wall budget checked between completed cycles, not a hard process timeout. ', ...
 'Full sample DETAIL, STATES and POLICY_DETAIL retained; compact mode keeps exact jets, first failure and first 8 plus last failure contexts (failure count not capped), no per-cycle named stages. ', ...
 'Source hash checks and sample safety/settling/timing/stall metrics retained. Historical snapshots only in audit/cbf_audit modes.']);
 if strcmp(mode,'dt_audit'),writeText152(fullfile(data,'SCOPE.txt'),['REV175 numerical snapshot audit only. Original observed parts, fixed plan, original full actuator box and exact thrust kernel. RK4 flow (2 substeps optimization, 16 substeps endpoint recheck). DT_ENDPOINT and DT_AUG_ENDPOINT/LEVEL/APPLIED_AUG rho=0, DT_DECAY and DT_AUGMENTED rho=exp(-4H), experimental. LEVEL changes only objective centre. Augmented includes original BQ,E,Psi values. Finite next augmented-endpoint witness, fixed yaw/parts, no global infeasibility inference. No certificate, no recursive guarantee, no flight. Tension positive checked as diagnostic/taut domain, not new production constraint. Local SQP failure not proof of infeasibility. Existing geometry evaluator still computes unused CT jets; not a realtime benchmark for future dedicated generator.']);end
 if ~isempty(cases)
  plan=table(string({cases.name}).',[cases.duration].',[cases.testSeconds].',[cases.wallBudget].',[cases.compact].','VariableNames',{'scenario','originalDuration','testWindowSeconds','wallBudgetSeconds','compactLogs'});
  writetable(plan,fullfile(data,'PLAN.csv'));writeText152(fullfile(data,'METHODS.txt'),strjoin(methods,newline));
 end
 % First archive even before a flight. Refresh at each attempted flight.
 checkpoint172(data,out,S,mode,expectedRuns,auditN,newAuditN,start,'RUNNING',fatal);
 for c=1:numel(cases)
  w=world;
  if strcmp(cases(c).scene,'A_ONLY'),w=subsetWorld156(world,{'a'},'A_ONLY');elseif strcmp(cases(c).scene,'E_ONLY'),w=subsetWorld156(world,{'e'},'E_ONLY');elseif strcmp(cases(c).scene,'CLEAR_MEMORY'),w=subsetWorld156(world,{},'CLEAR_MEMORY');end
  if cases(c).yawRotationDeg~=0,[w,rotated]=rotateCase171(w,cases(c));cases(c)=rotated;end
  for m=1:numel(methods)
   configure169(methods{m},adapter);tag=[cases(c).name,'_',methods{m}];fprintf('\n[REV172] %s\n',tag);folder=fullfile(data,tag);mkdir(folder);
   try
    ss=run152(cases(c),methods{m},w,H,folder);
   catch ME
    msg=getReport(ME,'extended','hyperlinks','off');writeText152(fullfile(folder,'ERROR.txt'),msg);fprintf(2,'%s\n',msg);
    ss=emptySummary152(cases(c),methods{m},H);ss.stopReason="INITIALIZATION_OR_OUTPUT_ERROR";
   end
   if isempty(S),S=ss;else,S(end+1)=ss;end %#ok<AGROW>
   checkpoint172(data,out,S,mode,expectedRuns,auditN,newAuditN,start,'RUNNING',fatal);
   % If the first flight cannot even start, report once; do not repeat the
   % same failed initialization across runs. Keep partial trace for analysis.
   if c==1&&m==1&&ss.cycles==0,error('REV164:FirstRunFailed','First run did not start; inspect its ERROR.txt in the result ZIP.');end
  end
 end
 % Actual first divergence of state/target/input, not assumed common prefix.
 if ~isempty(methods)&&numel(methods)>1,paired169(cases,methods,data);end
catch ME
 fatal=getReport(ME,'extended','hyperlinks','off');writeText152(fullfile(data,'FATAL.txt'),fatal);fprintf(2,'%s\n',fatal);
end
postSource169(data);
n=0;if ~isempty(S),n=sum([S.completed]);end
report=struct('mode',mode,'completedRuns',n,'attemptedRuns',numel(S),'expectedRuns',expectedRuns,'snapshotAudits',auditN,'latestSnapshotAudits',newAuditN,'wallSeconds',toc(start),'fatal',fatal,'output',out);
state='FINISHED';if n<expectedRuns,state='FINISHED_WITH_INCOMPLETE_WINDOWS';end;if ~isempty(fatal),state='ERROR';end
try
 checkpoint172(data,out,S,mode,expectedRuns,auditN,newAuditN,start,state,fatal);
 fprintf('\n[REV172] %d/%d windows completed; results: %s\n',n,expectedRuns,out);
catch ME
 report.fatal=sprintf('%s\nRESULT OUTPUT ERROR: %s',report.fatal,ME.message);
 if ~isfile(out),report.output='';end
 fprintf(2,'[REV172] Last successful checkpoint, if any, remains at %s\n%s\n',out,ME.message);
end
end

function [cases,methods]=select172(cases,mode,settings,H)
allMethods={'COMBINED','GEO','NEXT','RECOVERY','GEO_NEXT','GEO_RECOVERY','NEXT_RECOVERY','ALL171','GEO_RAMP','GEO_GOV','NEXTLEVEL_RECOVERY','NEXT_RECOVERYLEVEL'};
window=[];wall=45;methods={'COMBINED','ALL171'};fullLogs=false;
switch mode
 case 'traj',names={'WAYPOINT_3D','BLOCKED_STATIONARY'};window=[36,22];methods={'GEO','GEO_GOV'};
 case 'cbf',names={'Z_PLUS_FULL'};window=32;methods={'COMBINED','NEXT_RECOVERY','NEXTLEVEL_RECOVERY','NEXT_RECOVERYLEVEL'};
 case {'cbf_audit','dt_audit'},names={};methods={};
 case 'quick',names={'Z_PLUS_FULL','WAYPOINT_3D','BLOCKED_STATIONARY'};window=[32,36,22];
 case 'isolate',names={'Z_PLUS_FULL'};window=32;methods={'COMBINED','GEO','NEXT','RECOVERY'};
 case 'stall',names={'BLOCKED_STATIONARY','STOP_REVERSE'};window=[22,72];wall=90;
 case 'smoke',names={'Y_MINUS'};window=2;methods={'COMBINED','ALL171'};
 case 'audit',names={};methods={};
 case 'select'
  assert(isfield(settings,'caseNames')&&isfield(settings,'methods'),'REV172:SelectNeedsNamesAndMethods');names=cellstr(string(settings.caseNames));methods=cellstr(string(settings.methods));
end
if ~strcmp(mode,'select')
 assert(~isfield(settings,'caseNames')&&~isfield(settings,'methods'),'REV172:UseSelectForNames');
end
if isfield(settings,'windowSeconds'),window=settings.windowSeconds;end
if isfield(settings,'wallSeconds'),wall=settings.wallSeconds;end
if isfield(settings,'fullLogs'),fullLogs=settings.fullLogs;end
assert(isnumeric(wall)&&isscalar(wall)&&isfinite(wall)&&wall>0,'REV172:WallBudget');
assert(islogical(fullLogs)&&isscalar(fullLogs),'REV172:FullLogs');
assert(all(ismember(names,{cases.name}))&&numel(unique(names))==numel(names),'REV172:CaseSelection');
assert(all(ismember(methods,allMethods))&&numel(unique(methods))==numel(methods),'REV172:MethodSelection');
if ~any(strcmp(mode,{'audit','cbf_audit','dt_audit'})),assert(~isempty(names)&&~isempty(methods),'REV172:EmptySelection');end
[~,ix]=ismember(names,{cases.name});cases=cases(ix);methods=reshape(methods,1,[]);
if isempty(window),window=[cases.duration];elseif isscalar(window),window=repmat(window,1,numel(cases));end
assert(isnumeric(window)&&numel(window)==numel(cases)&&all(isfinite(window(:)))&&all(window(:)>=H)&&all(abs(window(:)/H-round(window(:)/H))<1e-7),'REV172:Window');
for k=1:numel(cases)
 assert(window(k)<=cases(k).duration+1e-9,'REV172:WindowExceedsOriginalHorizon');
 cases(k).testSeconds=window(k);cases(k).wallBudget=wall;cases(k).compact=~fullLogs;
end
end

function checkpoint172(data,out,S,mode,expected,audits,newAudits,start,state,fatal)
% Stage in same directory, then replace. Never delete a previous checkpoint
% before a new archive has been produced. If replacement fails, retain staged ZIP.
if ~isempty(S),writetable(struct2table(S),fullfile(data,'SUMMARY.csv'));end
n=0;cycles=0;if ~isempty(S),n=sum([S.completed]);cycles=sum([S.cycles]);end
writeText152(fullfile(data,'REPORT.txt'),sprintf(['REV175 split screening / discrete snapshot audit. Mode %s; status %s.\n', ...
 'Completed WINDOWS %d/%d; attempted %d; actual intervals %d.\n', ...
 'Primary snapshot audits %d; secondary snapshot audits %d; elapsed before ZIP %.3f s.\n', ...
 'Screen window completion is not full route success. Last archive is a checkpoint.\n%s\n'],mode,state,n,expected,numel(S),cycles,audits,newAudits,toc(start),fatal));
root=fileparts(out);staged=[tempname(root),'.zip'];listing=dir(data);listing=listing(~ismember({listing.name},{'.','..'}));
zip(staged,{listing.name},data);assert(isfile(staged),'REV172:ZipMissing');
% Atomic replacement when supported. On a filesystem without atomic move,
% retry with REPLACE_EXISTING. A lock/error retains the staged complete ZIP.
src=java.io.File(staged);dst=java.io.File(out);
opts=javaArray('java.nio.file.CopyOption',2);opts(1)=javaMethod('valueOf','java.nio.file.StandardCopyOption','REPLACE_EXISTING');opts(2)=javaMethod('valueOf','java.nio.file.StandardCopyOption','ATOMIC_MOVE');
try
 java.nio.file.Files.move(src.toPath(),dst.toPath(),opts);
catch
 opts=javaArray('java.nio.file.CopyOption',1);opts(1)=javaMethod('valueOf','java.nio.file.StandardCopyOption','REPLACE_EXISTING');
 try,java.nio.file.Files.move(src.toPath(),dst.toPath(),opts);
 catch ME,error('REV172:CheckpointReplace','Cannot replace %s; staged ZIP kept: %s (%s)',out,staged,ME.message);end
end
fprintf('[REV172 checkpoint] %s: %d/%d windows; %d intervals; %.1fs\n',state,n,expected,cycles,toc(start));
end

function preparePaths156(project,data)
assert(isfile(fullfile(project,'DRONE.m')),'REV164:ProjectRoot','Put this m-file at common_matlab root (DRONE.m not found).');
% Restrict automatic path registration to existing directories. No @class,
% private, hidden or generated directories created by this test.
sub={'assets','model','controller','reference','template','mode/SuspendedLoad','TRIGGER_LIGHT/TESTS/REFERENCE_DRONE_OBSTACLES/DRONE_OBSTACLES'};
for j=1:numel(sub)
 d=fullfile(project,strrep(sub{j},'/',filesep));if isfolder(d),addpath(genpath(d),'-begin');end
end
gd=fullfile(project,'model','substance','CBF_GENERATOR','REAL','HOCBF_D2T_OBSTACLE_3D','GENERATED');
if isfolder(gd),addpath(gd,'-begin');end
addpath(project,'-begin');rehash;
req={'DRONE','DRONE_PARAM_SUSPENDED_LOAD','MODEL_CLASS','STATE_CLASS','HLC_SUSPENDED_LOAD_CBF_REAL','Controller_HL_Suspended_Load','CBF_REAL_INIT','CBF_REAL_DISPATCH','CBF_REAL_SCHEME_03_PAPER_EXTENSION','CBF_REAL_SIM_INPUT_ADAPTER','CBF_TRAJ_CORRECTION_STEP','CBF_TRAJ_PHYSICAL_PACKET','CBF_TRAJ_PHYSICAL_EVENT','WAYPOINT_REFERENCE','CBF_SIM_SPHERICAL_SENSOR','DRONE_OBSTACLES','gen_ref_waypoint_smooth','with_load_model_euler_for_HL','Model_Suspended_Load','TIME','state_copy','ra_sim_sensor_config','scene_cylinders_high_side','ground_z0','FUNCTION_CLASS_PROPERTY','PARAMETER_CLASS','wp_governor_step','CBF_REAL_D2T_INPUT_KERNEL','CBF_REAL_ANGLE_SD','CBF_REAL_D2T_JET','CBF_REAL_D2T_OBSTACLE_EVAL','CBF_REAL_D2T_SAMPLED_EVAL','CBF_REAL_D2T_ALL_EVAL','CBF_REAL_D2T_ANGLE_ROWS','CBF_REAL_D2T_CABLE_ANGLE_ROWS','wp_progress_law','wp_pack_reference','wp_compose_scalar','wp_smoothstep13','obs_rpy_matrix'};
paths=cell(size(req));passed=false(size(req));for j=1:numel(req)
 paths{j}=which(req{j});passed(j)=~isempty(paths{j})&&isfile(paths{j})&&startsWith(string(paths{j}),string([project,filesep]),'IgnoreCase',ispc);
end
writetable(table(req(:),paths(:),passed(:),'VariableNames',{'functionName','resolvedPath','passed'}),fullfile(data,'PATH_CHECK.csv'));
assert(all(passed),'REV164:MissingDependency','Missing/outside current project: %s. No files were generated.',strjoin(req(~passed),', '));
assert(exist('lqrd','file')~=0&&exist('quadprog','file')~=0&&exist('wrapToPi','file')~=0,'REV164:Toolboxes','Requires installed lqrd, quadprog and wrapToPi.');
% Ensure the installed cable generator output and source correspond. Do not
% demand re-generation of unrelated functions or use archived copies.
n='CBF_REAL_D2T_CABLE_ANGLE_ROWS';f=which(n);src=fullfile(fileparts(fileparts(f)),[n,'_SOURCE.m']);
assert(isfile(src),'REV164:CableSourceMissing','Missing cable source: %s',src);
match=strcmp(strrep(strrep(fileread(src),[n,'_SOURCE'],n),char(13),''),strrep(fileread(f),char(13),''));
assert(match,'REV164:CableSourceMismatch','Installed cable source and generated file differ. This test does not run generate.');
fprintf('[REV169] Current installed dependencies verified: %d. No source copied/generated.\n',numel(req));
end

function w=subsetWorld156(w,names,label)
% Slice the original world by obstacle ID, including all corresponding
% geometry, source objects and metadata. No extra scene function on disk.
keep=ismember({w.objects.name},names);kp=ismember({w.parts.obstacleName},names);
w.objects=w.objects(keep);w.sourceObjects=w.sourceObjects(keep);w.baseObjects=w.baseObjects(keep);
w.parts=w.parts(kp);w.baseParts=w.baseParts(kp);w.meta=w.meta(keep);
w.partBudgets=w.partBudgets(keep);w.desiredPartBudgets=w.desiredPartBudgets(keep);
w.staticIndices=find(~[w.objects.isDynamic]);w.dynamicIndices=find([w.objects.isDynamic]);w.scene=label;
assert(numel(w.objects)==numel(names)&&all(ismember({w.parts.obstacleName},names)),'REV164:SubsetWorld');
end

function cleanup156(p,r,w)
try,path(p);rehash;catch ME,warning('REV164:PathRestore','%s',ME.message);end
try,rng(r);catch ME,warning('REV164:RngRestore','%s',ME.message);end
try
 if isfolder(w),[ok,msg]=rmdir(w,'s');if ~ok,warning('REV164:TempCleanup','Cannot remove own temporary result folder %s: %s',w,msg);end,end
catch ME,warning('REV164:TempCleanup','Cannot remove own temporary result folder %s: %s',w,ME.message);end
end

function s=run152(C,method,world,H,folder)
trajMethod='GUARDED_XYZ';
runStart=tic;budgetHit=false;N=round(C.testSeconds/H);straight=strcmp(C.route,'STRAIGHT');stationary=strcmp(C.route,'STATIONARY');
routeN=zeros(3,1);if straight,d=(C.points(end,:)-C.points(1,:)).';assert(norm(d)>0);routeN=d/norm(d);end
opts=directionOptions158();opts.trackingCap=false;opts.returnCap=true;opts.smoothReturn=true;opts.adaptiveCurve=true;opts.detourEnabled=true;opts=stallOptions162(opts,H);opts.relativeDamping=false;opts.geoDamping=contains(method,'GEO')||strcmp(method,'ALL171');opts.returnRamp174=strcmp(method,'GEO_RAMP');
s=emptySummary152(C,method,H);rng(152,'twister');
a=DRONE;a.parameter=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");a.parameter.set("loadmass",.14);a.parameter.set("cableL",2);
L=a.parameter.cableL;init=struct('p',C.points(1,:).','q',zeros(3,1),'v',zeros(3,1),'w',zeros(3,1),'pT',[0;0;-1],'wL',zeros(3,1),'vL',zeros(3,1));init.pL=init.p+L*init.pT;
a.plant=MODEL_CLASS(a,Model_Suspended_Load(H,init,1,a));a.estimator.result=struct('state',a.plant.state);
if straight||strcmp(C.route,'WAYPOINT')
 wp=WAYPOINT_REFERENCE(a,{'gen_ref_waypoint_smooth',{'pointsXYZ',C.points,'speed',C.speed},6});
else
 % Constructor needs an existing named generator; replace ONLY this local
 % object's generator in memory with the analytic test route. No file writes.
 wp=WAYPOINT_REFERENCE(a,{'gen_ref_waypoint_smooth',{'pointsXYZ',[C.points(1,:);C.points(1,:)+[0 1 0]],'speed',.5},6});
 if stationary,wp.generator=stationaryRoute159(C.points(end,:).');else,wp.generator=analyticRoute158(C.route,C.speed);end
end
routeDuration=wp.generator.duration;goalJet=wp.generator.evaluate(routeDuration);goalLoad=goalJet(1:3)-[0;0;L];
startPoint=C.points(1,:).';if stationary,startPoint=C.points(end,:).';end
assert(norm(wp.generator.evaluate(0)-[startPoint;zeros(25,1)])<1e-8,'REV164:RouteStart');
assert(norm(goalLoad-(C.points(end,:).'-[0;0;L]))<1e-8,'REV164:RouteEnd');
% Audit vertical-cable initial and goal geometry before flight; no extra plant step.
initialState=a.plant.state.get();Z=[initialState(:).';initialState(:).'];Z(2,1:3)=C.points(end,:);Z(2,13:15)=goalLoad.';
[initialHits,initialEll,~]=geometry152(Z,world);validEndpoints=~any(initialHits,2);
E=table(["INITIAL";"GOAL_VERTICAL_CABLE"],validEndpoints,[minfinite152(initialEll(1,:));minfinite152(initialEll(2,:))],'VariableNames',{'endpoint','centerlineClear','minApproxEllipsoidH'});writetable(E,fullfile(folder,'INITIAL_GEOMETRY.csv'));
assert(all(validEndpoints),'REV164:InvalidEndpoint','Initial or goal vertical cable intersects an actual cylinder; no flight started.');
par=Controller_HL_Suspended_Load(H,a);hlc=HLC_SUSPENDED_LOAD_CBF_REAL(a,par,3);a.controller.set_function_class('hlc_suspended',hlc);
checkOverlay169(hlc,method);
assert(norm(hlc.cbfConfig.paperControlScale(:)-[100;.42725;.57001],inf)<1e-4&&hlc.cbfConfig.paperThrustRateRho==0,'REV164:WeightMismatch','Current INIT differs from the agreed center weights [100;.42725;.57001] or rho=0. Nothing has been changed.');
assert(hlc.cbfConfig.paperBodyTiltEnabled&&hlc.cbfConfig.paperCableTiltEnabled&&hlc.cbfConfig.paperGroundEnabled&&hlc.cbfConfig.paperCableObstacleEnabled,'REV164:ConstraintConfig');
assert(strcmp(hlc.cbfConfig.paperPlaneMethod,'CENTER')&&hlc.cbfConfig.paperBodyTiltMaxDeg==40&&hlc.cbfConfig.paperCableTiltMaxDeg==60,'REV164:ConstraintConfig');
config=hlc.cbfConfig;physicalParameters=a.parameter.get();save(fullfile(folder,'RUN_CONFIG.mat'),'config','physicalParameters','par','C','H','init','opts','routeN','routeDuration','goalLoad','-v7');
sensor=CBF_SIM_SPHERICAL_SENSOR(a,world,ra_sim_sensor_config(5));
st=phaseInit151();blend=-expm1(-H/.15);evt=struct('valid',false,'active',false,'gate',false,'why','FIRST_SAMPLE');
tm=TIME(0,H,C.duration);a.cha='t';
assert(ismethod(hlc,'confirmApplication')&&ismethod(wp,'completeProgressCommand'),'REV164:CurrentInterface');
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
 seed.lastConfirmedApplicationId==seed.applicationId,'REV164:SeedApplication','Hover seed was not physically confirmed.');
expected=(a.parameter.mass+a.parameter.loadmass)*a.parameter.gravity;
assert(norm(seed.input-[expected;0;0;0],inf)<1e-7,'REV164:HoverSeed','Hover input mismatch');
a.cha='f';
% Numeric arrays are preallocated. No file/log writes in timing window.
X=nan(N+1,24);x0=a.plant.state.get();X(1,:)=x0.'; B=nan(N,28);J=B; U=nan(N,4);Raw=U;Hold=nan(N,8);T=nan(N,9);Diag=nan(N,21);G=nan(N,4);Peak=nan(N,4);Guide=nan(N,5);Det=nan(N,8);Demand=nan(N,3);Blocker=strings(N,1);ExtraTime=nan(N,4);Partial=nan(N,14);Policy=nan(N,numel(diagNames169()));PredictionCheck=nan(N,2);contextLimit=N;if C.compact,contextLimit=min(8,N);end;failureContexts=cell(contextLimit,1);failureCount=0;lastFailureContext=[];PolicyStatus=strings(N,1);firstFailure=[];Stall=nan(N,3);BlockerComponent=nan(N,1);
Gov177=nan(N,8);ReturnAuthority174=nan(N,1);Phase=strings(N,1);Reason=Phase;CBFStatus=Phase;EventReason=Phase;names=cell(N,1);stages=cell(N,1);n=0;err='';
for k=1:N
 try
  tm.t=(k-1)*H;tm.k=k;
  % Causal order: sensor, true state, waypoint/SLOAD equivalent, correction, HLC+CBF, plant.
  allStart=tic;tt=tic;a.sensor.result=sensor.do(tm,'f');sensMs=1000*toc(tt);
  % The previous interval was confirmed at the end of the preceding iteration.
  a.estimator.result.state=a.plant.state;tt=tic;
  base=wp.do(tm,'f');base=flightOffset152(base,L);before=base.state.xd(:);wpMs=1000*toc(tt);
  prevEvt=evt;tt=tic;
  parts=[];if evt.gate||opts.geoDamping,parts=a.sensor.result.cbfObservedWorld.parts;end
  evp=struct('active',evt.active,'returnGate',evt.gate);
  pd=a.plant.state.p(:);p=a.plant.state.pL(:);v=a.plant.state.vL(:);
  partial=emptyPartial164();
  if strcmp(method,'REV162_BASELINE')
   [st,after,g]=CBF_TRAJ_CORRECTION_STEP(st,evp,p,v,pd,before,parts,blend,opts);
  else
   [st,after,g,partial]=candidateStep164(st,evp,p,v,pd,before,parts,blend,opts,trajMethod);
  end
  % Trial governor evaluates generated HLC formulas only, not do(), CBF, or plant.
  % Preserve static-reference behaviour and NOMINAL path exactly.
  if strcmp(method,'GEO_GOV') && st.mode~=0 && norm(before(5:7))>opts.zeroDirectionSpeed && ~partial.applied && g.detourWeight==0
   [after,st,Gov177(k,:)]=govern177(hlc,a,after,st,v,before);
  end
  if any(after~=before),base.state=state_copy(base.state);base.state.xd=after;base.state.p=after(1:3);base.state.v=after(5:7);end
  phase=phaseName151(st.mode);a.reference.result=base;ReturnAuthority174(k)=st.returnAuthority174;
  correctionMs=1000*toc(tt);
  blocked=g.blocked;returnAllowed=g.allowed;geometryMs=g.geometryMs;directionWeight=g.directionWeight;curveAllowance=g.curveAllowance;
  detWeight=g.detourWeight;detGuide=g.detourGuide;detTangent=g.detourTangent;detMs=g.detourMs;desiredTracking=g.desiredTracking;
  blockerName=string(g.blockerName);blockerComponent=g.blockerComponent;stallStart=g.stallStart;reason=g.reason;
  tt=tic;wp.completeProgressCommand(before(1:3),st.mode~=0);wpMs=wpMs+1000*toc(tt);
  resetDiag169();tt=tic;cr=hlc.do(tm,'f');a.controller.result=cr;ctrlMs=1000*toc(tt);
  if isfinite(Gov177(k,1))
   Gov177(k,8)=norm(cr.tmp(:)-Gov177(k,4:7).',inf);
   assert(Gov177(k,8)<=1e-8*max(1,norm(cr.tmp(:),inf)),'REV177:HLCPreviewMismatch');
  end
  if strcmp(cr.cbf.status,'PAPER_EVALUATION_ERROR')||contains(string(cr.cbf.status),'SOLVER_ERROR')||contains(string(cr.cbf.status),'QUADPROG_REQUIRED')
   save(fullfile(folder,'FAILED_CONTROLLER.mat'),'cr','-v7');
   error('REV164:CBFImplementationError','CBF implementation error (not ordinary infeasibility): %s',cr.cbf.status);
  end
  if k==1
   assert(isfield(cr.cbf,'paperCableAngleMethod')&&strcmp(cr.cbf.paperCableAngleMethod,'BERNSTEIN_HOLD_TERMINAL'),'REV164:CableMethod','Existing CBF is not reporting the agreed cable angle method. No generator will be run by this test.');
  end
  % HLC publishes an uncommitted candidate. Do not consume it as an applied
  % physical interval; the packet adapter correctly rejects it at this point.
  candidateId=cr.applicationId;
  assert(~cr.physicalApplicationCommitted,'REV164:PrematureCommit');
  tt=tic;a.plant.do(tm,'f');plantMs=1000*toc(tt);
  syncStart=tic;hlc.confirmApplication();syncMs=1000*toc(syncStart);
  % IMPORTANT: cr returned by do() is a stale value struct. Read the updated
  % controller result, which now contains the physically confirmed interval.
  cr=a.controller.result;
  assert(cr.physicalIntervalIntegrated&&cr.physicalProjectionCompleted&& ...
   cr.physicalApplicationCommitted&&cr.applicationId==candidateId&& ...
   cr.lastConfirmedApplicationId==candidateId,'REV164:ApplicationEvidence', ...
   'Plant interval was not integrated, projected and committed for this candidate.');
  tt=tic;[evt,peak]=event152(cr,H,hlc.cbfConfig);packetMs=1000*toc(tt);
  loopMs=1000*toc(allStart);controlCycleMs=loopMs-plantMs;
  offlinePacketMs=0;
  if k==1&&~evt.valid
   save(fullfile(folder,'FAILED_FIRST_PACKET.mat'),'cr','evt','candidateId','H','-v7');
   error('REV164:PacketInterface','Initial confirmed physical packet invalid: %s',evt.why);
  end
  c=cr.cbf;h=c.paperHold;u=double(cr.input(:));raw=double(cr.tmp(:));
  xx=a.plant.state.get();assert(numel(xx)==24&&isreal(xx)&&all(isfinite(xx)),'REV164:PlantNonfinite');
  assert(numel(after)==28&&all(isfinite(after))&&isreal(after),'REV164:ReferenceNonfinite');
  assert(isequal(after(9:28),before(9:28))&&isequal(after([4 8]),before([4 8])),'REV164:HighOrderChanged');assert(~strcmp(phase,'RETURN')||(prevEvt.gate&&returnAllowed),'REV164:ReturnGateLost');
  [tmin,tmax]=thrustRange152(h,H);[dh,dg,dd,sl,so,sg]=barriers152(c);
  X(k+1,:)=xx.';B(k,:)=before.';J(k,:)=after.';U(k,:)=u.';Raw(k,:)=raw.';Hold(k,:)=[h.T0,h.q0,h.nu,h.Tend,h.qEnd,tmin,tmax,tmax-tmin];
  T(k,:)=[sensMs,wpMs,correctionMs,packetMs,correctionMs+packetMs,1000*cr.controllertime,getnum152(c,'elapsedMs'),ctrlMs,plantMs];
  G(k,:)=[wp.virtualTime,wp.rateState(6),wp.heldRateCommand,wp.lastPositionError];
  Diag(k,:)=[loopMs,offlinePacketMs,double(prevEvt.valid),double(prevEvt.active),double(prevEvt.gate),double(evt.valid),double(evt.active),double(evt.gate),double(c.success),getnum152(c,'appliedWithoutCertificate'),getnum152(c,'nominalFeasible'),getnum152(c,'observedParts'),getnum152(c,'paperCurrentTensionN'),dh,dg,dd,sl,so,sg,getnum152(c,'solverUsed'),double(any(strcmp(a.sensor.result.cbfSensorReport.detectedObjectNames,'d')))];
  Guide(k,:)=[blocked,double(returnAllowed),geometryMs,directionWeight,curveAllowance];Det(k,:)=[detWeight,detMs,detGuide.',detTangent.'];Demand(k,:)=desiredTracking.';Blocker(k)=blockerName;BlockerComponent(k)=blockerComponent;
  Peak(k,:)=peak.';Phase(k)=string(phase);Reason(k)=string(reason);CBFStatus(k)=string(c.status);EventReason(k)=string(evt.why);
  if ~C.compact&&isfield(c,'constraintNames')&&isfield(c,'paperAllStages'),names{k}=c.constraintNames;stages{k}=c.paperAllStages;end
  Stall(k,:)=[st.stallCount*H,double(st.stallLatched),double(stallStart)];
  [Policy(k,:),PolicyStatus(k)]=readDiag169();
  Partial(k,:)=[partial.applied,partial.ms,partial.checks,partial.mask(:).',partial.f(:).',partial.projectedError(:).',double(partial.localEvaluated),double(partial.fullEvaluated)];n=k;
  if isempty(firstFailure)&&~c.success,firstFailure=struct('time',tm.t,'state',X(k,:).','originalJet',before,'modifiedJet',after,'nominal',raw,'applied',u,'diagnostics',c,'config',hlc.cbfConfig,'observedWorld',a.sensor.result.cbfObservedWorld,'policyContext',lastContext169());end
  if ~c.success,failureCount=failureCount+1;lastFailureContext=struct('time',tm.t,'context',lastContext169(),'status',string(c.status),'applied',u,'hold',h,'state',X(k,:).');if failureCount<=numel(failureContexts),failureContexts{failureCount}=lastFailureContext;end,end
  % Outside measured control/plant window: actual applied one-hold model audit.
  if Policy(k,22)>0||Policy(k,31)>0
   try
    lc=lastContext169();yp=flow171(lc.a,[h.nu;u(2:3)],2);
    PredictionCheck(k,:)=[norm(yp(8:10)-reshape(xx(13:15),3,1)),norm(yp(11:13)-reshape(xx(16:18),3,1))];
   catch
    % NaN explicitly means unavailable, never a successful prediction.
   end
  end
  recordedCycleMs=1000*toc(allStart);ExtraTime(k,:)=[controlCycleMs,recordedCycleMs-loopMs,recordedCycleMs,syncMs];
  if mod(k,400)==0,fprintf('  t=%6.1f/%g, phase=%s, load=(%.2f,%.2f,%.2f), wall=%.1fs\n',tm.t,C.testSeconds,phase,xx(13),xx(14),xx(15),toc(runStart));end
  if k<N&&toc(runStart)>=C.wallBudget,budgetHit=true;break;end
 catch ME
  err=getReport(ME,'extended','hyperlinks','off');fprintf(2,'[REV169] %s t=%.3f: %s\n',method,tm.t,ME.message);break
 end
end
% Every completed interval, including the last, is already confirmed.
if ~isempty(err),writeText152(fullfile(folder,'ERROR.txt'),err);end
s.cycles=n;s.completed=n==N&&isempty(err);s.stopReason="FULL_HORIZON";
if C.testSeconds<C.duration-1e-9,s.stopReason="SCREEN_WINDOW";end
if budgetHit,s.stopReason="WALL_BUDGET";elseif ~s.completed,s.stopReason="EXECUTION_ERROR";end
s.lastTime=n*H;s.flightWallSeconds=toc(runStart);s.fullHorizonCompleted=s.completed&&C.testSeconds>=C.duration-1e-9;
% Save raw diagnostics including final integrated state. A completed interval is counted only after plant advance.
X=X(1:n+1,:);B=B(1:n,:);J=J(1:n,:);U=U(1:n,:);Raw=Raw(1:n,:);Hold=Hold(1:n,:);T=T(1:n,:);Diag=Diag(1:n,:);G=G(1:n,:);Peak=Peak(1:n,:);Guide=Guide(1:n,:);Det=Det(1:n,:);Demand=Demand(1:n,:);Blocker=Blocker(1:n);Phase=Phase(1:n);Reason=Reason(1:n);CBFStatus=CBFStatus(1:n);EventReason=EventReason(1:n);names=names(1:n);stages=stages(1:n);ExtraTime=ExtraTime(1:n,:);Stall=Stall(1:n,:);BlockerComponent=BlockerComponent(1:n,:);Partial=Partial(1:n,:);
if ~isempty(firstFailure),save(fullfile(folder,'FIRST_CBF_FAILURE.mat'),'firstFailure','physicalParameters','H','-v7');end
if failureCount>0,failureContexts=failureContexts(1:min(failureCount,numel(failureContexts)));if failureCount>numel(failureContexts),failureContexts{end+1}=lastFailureContext;end;save(fullfile(folder,'FAILURE_CONTEXTS.mat'),'failureContexts','failureCount','H','-v7');end
s.savedFailureContexts=numel(failureContexts)*(failureCount>0);s.totalFailureContexts=failureCount;
stateNames={'pDx','pDy','pDz','roll','pitch','yaw','vDx','vDy','vDz','wX','wY','wZ','pLx','pLy','pLz','vLx','vLy','vLz','qLx','qLy','qLz','wLx','wLy','wLz'};
ST=array2table([(0:n)'*H,X],'VariableNames',[{'time'},stateNames]);
qnorm=vecnorm(X(:,19:21),2,2);body=acosd(max(-1,min(1,cos(X(:,4)).*cos(X(:,5)))));cable=acosd(max(-1,min(1,-X(:,21)./max(qnorm,realmin))));
ST.bodyTiltDeg=body;ST.cableTiltDeg=cable;ST.cableNormError=abs(qnorm-1);ST.cableLengthError=abs(vecnorm(X(:,1:3)-X(:,13:15),2,2)-L);
[hit,ell,obsNames]=geometry152(X,world);ST.centerlineHitAny=any(hit,2);ST.minCenterlineEllipsoidH=nan(n+1,1);if ~isempty(ell),ST.minCenterlineEllipsoidH=min(ell,[],2);end
for j=1:numel(obsNames),ST.(['hit_',obsNames{j}])=hit(:,j);ST.(['ellH_',obsNames{j}])=ell(:,j);end
writetable(ST,fullfile(folder,'STATES.csv'));
P169=array2table(Policy(1:n,:),'VariableNames',diagNames169());P169.time=(0:n-1)'*H;P169.status=PolicyStatus(1:n);writetable(P169,fullfile(folder,'POLICY_DETAIL.csv'));
% Compare conditional predicted next witness to actual next cycle, with
% actual next yaw/observed geometry; not the same fixed-input problem.
if n>0
 actualNext=[Diag(2:n,9);NaN];change=[Diag(2:n,12)-Diag(1:n-1,12);NaN];
 writetable(table(P169.time,P169.nextTriggered,P169.nextWitness,actualNext,change,PredictionCheck(1:n,1),PredictionCheck(1:n,2),'VariableNames',{'time','nextTriggered','numericalWitness','actualNextCBFSuccess','nextObservedPartCountChange','appliedOneHoldPositionErrorM','appliedOneHoldVelocityErrorMps'}),fullfile(folder,'SUCCESSOR_ACTUAL_CHECK.csv'));
end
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
D.phase=Phase;D.reason=Reason;D.returnAuthority174=ReturnAuthority174(1:n);D.returnEffective174=zeros(n,1);ix174=Phase=="RETURN";D.returnEffective174(ix174)=1-Guide(ix174,4).*(1-D.returnAuthority174(ix174));D.cbfStatus=CBFStatus;D.currentEventReason=EventReason;
va=localTarget;vc=vecnorm(J(:,5:7)-va.*localN,2,2);
D=[D,array2table([Guide,va,vc,refSpeed,double(moving),localAlong,vecnorm(K(:,16:18),2,2)],'VariableNames',{'returnGeometryBlocked','returnAllowed','returnGeometryMs','directionWeight','curveAllowanceM','guideAlongSpeed','guideCrossSpeed','referenceSpeed','referenceMoving','localAlongSpeed','actualSpeed'})];
D=[D,array2table([Det,Demand],'VariableNames',{'detourWeight','detourMs','detourVx','detourVy','detourVz','detourTx','detourTy','detourTz','desiredTrackingX','desiredTrackingY','desiredTrackingZ'})];D.blockingObstacle=Blocker;D.blockingComponent=BlockerComponent;D=[D,array2table([ExtraTime,Stall],'VariableNames',{'controlCycleMs','diagnosticMs','recordedCycleMs','applicationSyncMs','stallDwellSeconds','stallLatched','stallStart'})];
D=[D,array2table(Partial,'VariableNames',{'partialApplied','partialMs','partialChecks','partialMask1','partialMask2','partialMask3','partialVx','partialVy','partialVz','partialErrorX','partialErrorY','partialErrorZ','localEvaluated','fullEvaluated'})];
if ~C.compact,axisAudit164(D,folder,H,method);end
 motionCoverage169(D,folder,H,opts);
 assert(~any(D.localEvaluated & D.fullEvaluated),'REV164:MixedBranch');
 assert(~any(D.localEvaluated) || any(strcmp(trajMethod,{'LOCAL_XYZ','GUARDED_XYZ'})),'REV164:WrongLocalBranch');
 assert(~any(D.fullEvaluated) || strcmp(trajMethod,'PARTIAL_XYZ'),'REV164:WrongFullBranch');
 assert(all(D.partialApplied==0 | D.localEvaluated==1 | D.fullEvaluated==1),'REV164:UntrackedPartial');
 writetable(table(string(method),sum(D.localEvaluated),sum(D.fullEvaluated),sum(D.localEvaluated & D.referenceSpeed<opts.fullDirectionSpeed),sum(D.partialApplied),sum(D.partialApplied & D.referenceSpeed<opts.fullDirectionSpeed),'VariableNames',{'method','localCalls','fullCalls','localLowSpeedCalls','applied','lowSpeedApplied'}),fullfile(folder,'BRANCH_AUDIT.csv'));
assert(~any(D.partialApplied>0 & (D.prevGate~=1|D.prevActive==1|D.returnGeometryBlocked~=1|D.phase~="CARRY"|D.detourWeight>0)),'REV164:PartialGate');
assert(all(D.controlCycleMs<=D.loopMs+1e-9&D.loopMs<=D.recordedCycleMs+1e-9),'REV164:TimingOrder');
assert(~any(D.detourWeight>0 & (D.prevGate~=1 | D.prevActive==1 | D.returnGeometryBlocked~=1 | D.phase~="CARRY" | D.stallLatched~=1)),'REV164:DetourGate');
assert(~any(D.stallStart==1 & (D.stallDwellSeconds<opts.stallTime-1e-12 | D.actualSpeed>opts.stallSpeed+1e-12 | D.detourWeight<=0)), 'REV164:StallStart');
D=[D,array2table(Gov177(1:n,:),'VariableNames',{'govSelectedScale','govOriginalViolation','govSelectedViolation','govPreviewT','govPreviewTauX','govPreviewTauY','govPreviewTauZ','govActualRawDifference'})];
D.bodyBQNegative174=P169.bodyInitialBQ<0;D.cableBNegative174=P169.cableInitialB<0;D.cablePsiNegative174=P169.cableInitialPsi<0;
D.lowerOrUncertified=contains(CBFStatus,'UNCERTIFIED')|D.uncertified==1|D.minObstacleStage<-1e-8|D.minGroundStage<-1e-8;
% Distinguish lower-stage loss, numerical decision failure and geometry intersection.
safetyEvents157(D,ST,folder);
writetable(D,fullfile(folder,'DETAIL.csv'));
% Exact original and modified target jets and each named barrier stage for later analysis.
if C.compact,save(fullfile(folder,'JETS.mat'),'B','J','H','-v7');else,save(fullfile(folder,'JETS_AND_STAGES.mat'),'B','J','names','stages','H','-v7');end
phaseAudit152(D,folder,H);if C.compact,timing172(D,folder);else,timing152(D,folder);end
if ~C.compact,motion152(D,folder,H);localMotion158(D,folder,H);limitAudit159(D,B,J,K,opts,folder);curveAudit160(D,B,opts,folder);end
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
s.maxLoadSpeed=max(D.actualSpeed);s.maxOriginalPositionError=max(D.originalPError);s.nextTriggered=sum(P169.nextTriggered>0);s.nextWitness=sum(P169.nextWitness>0);s.nextMsMax=maxfinite152(P169.nextMs(P169.nextTriggered>0));s.recoveryCalls=sum(P169.recoveryCandidates>0);s.fallbackMsMax=maxfinite152(P169.fallbackMs(P169.fallbackAttempt>0));
s.partialCycles=sum(D.partialApplied>0);s.partialP95=pct152(D.partialMs(D.partialApplied>0),95);s.partialChecks=sum(D.partialChecks);s.blockedSeconds=H*sum(D.returnGeometryBlocked==1);s.correctionOnlyMedian=pct152(D.referenceCorrectionMs(D.phase~="NOMINAL"),50);s.correctionOnlyP95=pct152(D.referenceCorrectionMs(D.phase~="NOMINAL"),95);s.detourCycles=sum(D.detourWeight>0);s.detourP95=pct152(D.detourMs(D.detourWeight>0),95);s.blockedStoppedCycles=sum(D.returnGeometryBlocked==1&D.referenceSpeed<=1e-5&D.actualSpeed<=.01);s.detourStoppedCycles=sum(D.detourWeight>0&D.referenceSpeed<=1e-5);s.initialCenterlineClear=validEndpoints(1);s.goalCenterlineClear=validEndpoints(2);
end

function s=emptySummary152(C,method,H)
s=struct('scenario',string(C.name),'method',string(method),'expectedCycles',round(C.testSeconds/H),'cycles',0,'completed',false,'stopReason',"NOT_RUN",'lastTime',0,'cbfFailure',NaN,'uncertified',NaN,'invalidPackets',NaN,'interventions',NaN,'rawOut',NaN,'returnRawOut',NaN,'bodyMaxDeg',NaN,'cableMaxDeg',NaN,'bodyViolationSamples',NaN,'cableViolationSamples',NaN,'centerlineHitSamples',NaN,'groundBelowSamples',NaN,'nonpositiveTensionSamples',NaN,'thrustBoundViolation',NaN,'torqueBoundViolation',NaN,'obstacleHNegative',NaN,'groundHNegative',NaN,'stageNegative',NaN,'minObstacleH',NaN,'minGroundH',NaN,'minHD',NaN,'dCenterlineHitSamples',NaN,'finalAlong',NaN,'meanAlongSpeed',NaN,'reverseSeconds',NaN,'maxLoadZ',NaN,'finalLoadZ',NaN,'finalTargetZ',NaN,'finalTargetVz',NaN,'finalGoalError',NaN,'finalPhase',"UNKNOWN",'firstGoalTime',NaN,'dLastSeenTime',NaN,'afterDSeconds',NaN,'afterDLoadZChange',NaN,'afterDTargetZChange',NaN,'afterDTargetVzMedian',NaN,'afterDReturnNominal',NaN,'geometryChecks',NaN,'geometryBlocked',NaN,'returnGeometryLoss',NaN,'firstObstacleHNegative',NaN,'firstObstacleStageNegative',NaN,'firstCenterlineHit',NaN,'hitWhileCarry',NaN,'hitWithLowerOrUncertified',NaN,'carryReturn',NaN,'returnCarry',NaN,'returnNominal',NaN,'returnGateLoss',NaN,'rawTorqueJumpP95',NaN,'appliedTorqueJumpP95',NaN,'thrustRangeP95',NaN,'bodyRateRms',NaN,'cableRateRms',NaN,'trajMedian',NaN,'trajP95',NaN,'trajMax',NaN,'loopP95',NaN,'loopOver25',NaN,'referenceDuration',NaN,'finalVirtualTime',NaN,'referenceFinished',false,'finalSpeed',NaN,'firstSettledTime',NaN,'meanMovingLocalSpeed',NaN,'referenceArcLength',NaN,'actualPathLength',NaN,'positionErrorRms',NaN,'stoppedSamples',NaN,'stoppedActualSpeedP95',NaN,'lowSpeedSamples',NaN,'goalSettled',false,'requestedSpeed',C.speed,'maxReferenceSpeed',NaN,'maxReferenceSpeedDuringIntervention',NaN,'maxCurveAllowance',NaN,'curveAboveOldCap',NaN,'detourCycles',NaN,'detourP95',NaN,'blockedStoppedCycles',NaN,'detourStoppedCycles',NaN,'initialCenterlineClear',false,'goalCenterlineClear',false);
s.fullHorizonSeconds=C.duration;s.screenWindowSeconds=C.testSeconds;s.wallBudgetSeconds=C.wallBudget;s.fullHorizonCompleted=false;s.flightWallSeconds=NaN;s.savedFailureContexts=0;s.totalFailureContexts=0;s.maxLoadSpeed=NaN;s.maxOriginalPositionError=NaN;s.nextTriggered=NaN;s.nextWitness=NaN;s.nextMsMax=NaN;s.recoveryCalls=NaN;s.fallbackMsMax=NaN;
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
 o=obs(j);assert(strcmp(o.type,'cylinder'),'REV164:GeometryScope');A=(X(:,13:15)-o.position)*o.R;B=(X(:,1:3)-o.position)*o.R;d=B-A;z=A(:,3);dz=d(:,3);half=o.params.height/2;low=zeros(N,1);high=ones(N,1);nz=abs(dz)>1e-14;z1=(-half-z(nz))./dz(nz);z2=(half-z(nz))./dz(nz);low(nz)=max(0,min(z1,z2));high(nz)=min(1,max(z1,z2));ok=low<=high& (nz|abs(z)<=half);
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
function timing172(D,folder)
% Compact diagnostic table; all samples are used, no decimation.
groups={'ALL','CBF_SUCCESS','CBF_FAILURE'};masks={true(height(D),1),D.cbfSuccess==1,D.cbfSuccess==0};
fields={'trajectoryTotalMs','referenceCorrectionMs','onlinePacketMs','hlcFormulaMs','cbfMs','controllerWallMs','plantMs','controlCycleMs','loopMs','diagnosticMs','recordedCycleMs'};R={};
for k=1:numel(groups),for j=1:numel(fields)
 v=D.(fields{j})(masks{k});v=v(isfinite(v));if isempty(v),continue;end;ps=pct152(v,[50,95,99]);
 R(end+1,:)={'ALL',groups{k},fields{j},numel(v),mean(v),ps(1),ps(2),ps(3),max(v),sum(v>3),sum(v>25)}; %#ok<AGROW>
end,end
writetable(cell2table(R,'VariableNames',{'phase','inputGroup','component','count','meanMs','medianMs','p95Ms','p99Ms','maxMs','over3Ms','over25Ms'}),fullfile(folder,'TIMING.csv'));
end
function v=pct152(x,p)
x=sort(x(isfinite(x)));if isempty(x),v=NaN;else,k=1+(numel(x)-1)*p/100;a=floor(k);b=ceil(k);xa=reshape(x(a),size(k));xb=reshape(x(b),size(k));v=xa+(k-a).*(xb-xa);end
end
function v=minfinite152(x),x=x(isfinite(x));if isempty(x),v=NaN;else,v=min(x);end,end
function v=maxfinite152(x),x=x(isfinite(x));if isempty(x),v=NaN;else,v=max(x);end,end
function writeText152(f,s),id=fopen(f,'w');assert(id>=0,'REV164:FileWrite');c=onCleanup(@()fclose(id));fprintf(id,'%s',s);end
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
s=struct('mode',0,'quiet',0,'age',0,'corr',zeros(3,7),'trackingError',zeros(3,2),'detourAxis',zeros(3,1),'detourName','','detourComponent',NaN,'stallCount',0,'stallLatched',false,'stallName','','stallComponent',NaN,'returnAuthority174',0);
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
 else,error('REV164:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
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
 else,error('REV164:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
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
   otherwise,error('REV164:RouteKind','Unknown analytic test route %s',kind);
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
  if norm(ep)>1e-10,minDescent=min(minDescent,-dot(ep,f));assert(dot(ep,f)<0,'REV164:ReturnFieldDescent');end
  active=(j==8&&k>=100&&k<=110);gate=~active;
  [c,st]=generalCore158(st,active,gate,gate,ep,ev,dir,w,b,o);
  maxJet=max(maxJet,max(abs(c(:,3:7)),[],'all'));assert(all(isfinite(c(:))));
  if st.mode==0,complete=true;break;end
  v=vb+c(:,2);ep=ep+H*(v-vb);
 end
 R(j,:)={j,complete,k*H,norm(ep),minDescent,maxJet};
end
writetable(cell2table(R,'VariableNames',{'caseID','complete','seconds','positionResidual','minIdealDescent','maxD2toD6'}),fullfile(data,'GENERAL_CORE_SELFTEST.csv'));
assert(all(cell2mat(R(:,2))),'REV164:GeneralIdealReturn');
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
assert(all(cell2mat(Q(:,3))<.003)&&all(cell2mat(Q(:,4))<1e-10)&&all(cell2mat(Q(:,5))<1e-10),'REV164:RouteJetCheck');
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
assert(wp.adaptiveProgress,'REV164:ReferenceMode');wp.cha='f';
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
  delta=abs(ca-cb);delta(isnan(ca)&isnan(cb))=0;assert(all(isfinite(delta)),'REV164:GovernorCommand');
  row=row+1;R(row,:)=[k,corrected,max(abs(xa-xb)),max(abs(pa-pb)),max(delta)];
 end
end
for j=1:numel(fields),wp.(fields{j})=initial{j};end
writetable(array2table(R,'VariableNames',{'caseID','corrected','jetError','governorStateError','commandError'}),fullfile(folder,'REFERENCE_EQUIVALENCE.csv'));
assert(all(R(:,3:5)<1e-10,'all'),'REV164:ReferenceMismatch','Installed reference differs from deferred-command implementation. No flight started; inspect REFERENCE_EQUIVALENCE.csv.');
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
else,error('REV164:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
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
    assert(idx==1,'REV164:BlockerIndex');[st,engaged]=stallGate162(st,part,ep,v,o);
    if engaged,[guide,weight,t,st]=detourGuide162(st,part,x,x+[0;0;2],ep,v,o);
    radial=x;nr=norm(radial);if nr>1e-12,radial=radial/nr;minRadial=min(minRadial,dot(radial,guide));maxOrth=max(maxOrth,abs(dot(radial,t)));end
    maxGuide=max(maxGuide,norm(guide));detCount=detCount+(weight>0);end
   else,st.stallCount=0;end
   [c,st]=generalCore158(st,active,gate,allowed,ep,v,z,0,b,o,guide-v,weight);maxD6=max(maxD6,max(abs(c(:,3:7)),[],'all'));
   if st.mode~=1,st.stallLatched=false;st.stallCount=0;end
   assert(all(isfinite(c(:)))&&all(c(:,3:7)==0,'all'),'REV164:DetourJet');
   if st.mode==0,complete=true;break;end
   v=c(:,2);x=x+H*v;
  end
  assert(maxOrth<1e-10&&minRadial>=-1e-10,'REV164:DetourGeometry');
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
assert(all(r),'REV164:StallGateSelftest');writetable(table(["moving_no_trigger";"before_dwell";"at_dwell";"latched_speed_recovery";"blocker_change";"dwell_reset"],r,'VariableNames',{'test','passed'}),fullfile(data,'STALL_GATE_SELFTEST.csv'));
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
    if strcmp(method,'GUARDED_XYZ')
        partial=chooseGuarded169(parts,p,pD,ep,ev,vb,n,w,d.curveAllowance,o,s,blend);
    elseif strcmp(method,'LOCAL_XYZ')
        partial=chooseLocal164(parts,p,pD,ep,ev,vb,n,w,d.curveAllowance,o,s,blend);
    elseif w==1
        partial=choosePartial164(parts,p,pD,ep,n,w,d.curveAllowance,o,method);
    end
    partial.ms=1000*toc(ts);
end
if isfield(o,'geoDamping')&&o.geoDamping&&~evt.returnGate,o.geoTerm=geoTerm171(parts,p,pD,ev,n,w,o);end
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
 if gate,ve=ve-o.crossDamping*(ev-w*n*along);
 elseif isfield(o,'geoTerm'),ve=ve-o.geoTerm;
 elseif isfield(o,'relativeDamping')&&o.relativeDamping,ve=ve-relativeExcess169(ev-w*n*along,o.crossReturnCap);end
 if gate&&~allowed&&detWeight>0,ve=ve+detWeight*(detError-ve);end
 if gate&&~allowed&&partial.applied,ve=ve+partial.P*(-ev+partial.f-ve);end
else
 ve=-ev+returnField(ep,n,w,o);
 if isfield(o,'returnRamp174')&&o.returnRamp174
  % Homotopy from eligible CARRY demand to full RETURN demand. Same existing
  % blend time constant. Low-speed limit exactly preserves legacy demand.
  if old~=2,s.returnAuthority174=0;end
  s.returnAuthority174=s.returnAuthority174+blend*(1-s.returnAuthority174);
  beta=1-w*(1-s.returnAuthority174);
  along=dot(n,ev);carry=-.5*w*n*along-o.crossDamping*(ev-w*n*along);
  ve=(1-beta)*carry+beta*ve;
 else,s.returnAuthority174=1;end
 % Keep the last orbit orientation through RETURN; reset only at NOMINAL.
end
if s.mode~=2,s.returnAuthority174=0;end
anchor=s.trackingError(:,2);if old==0,anchor=-ev;end
% Blend the tracking error, without clipping.
err=anchor+blend*(ve-anchor);cv=ev+err;
corr=[ep,cv,zeros(3,5)];
if s.mode==2&&allowed&&norm(ep)<=.005&&norm(ev)<=.04&&norm(cv)<=.01
 s.mode=0;s.quiet=0;s.returnAuthority174=0;corr=zeros(3,7);reason='RESIDUAL_COMPLETE';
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
q=struct('applied',false,'ms',0,'checks',0,'mask',zeros(3,1),'f',zeros(3,1),'projectedError',zeros(3,1),'P',zeros(3),'localEvaluated',false,'fullEvaluated',false);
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
 else,error('REV164:UnsupportedGuideGeometry');end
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
   assert(ok,'REV164:ProjectionSelftest');R(end+1,:)={j,sg,meth{1},q.applied,q.checks,dot(ep,q.f),ok}; %#ok<AGROW>
  end
 end
end
% Clear individual moves but blocked combined move: diagonal into sphere.
p=[3;3;0];pd=p+[0;0;2];n=[0;1;0];ep=[3;3;0];
assert(clearShift164(part,.5*(p+pd),.5*(pd-p),[-3;0;0],n,1,o.margin,o));
assert(clearShift164(part,.5*(p+pd),.5*(pd-p),[0;-3;0],n,1,o.margin,o));
assert(~clearShift164(part,.5*(p+pd),.5*(pd-p),[-3;-3;0],n,1,o.margin,o));
q=choosePartial164(part,p,pd,ep,n,1,0,o,'PARTIAL_XYZ');assert(q.applied&&sum(q.mask)==1,'REV164:CombinedBlock');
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
  assert(isequaln(st,ss)&&isequaln(a,c)&&strcmp(da.reason,dc.reason)&&~q.applied,'REV164:BaselineMismatch','Installed baseline differs from local candidate core. No flight started.');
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
  assert(q.applied&&~fullClear&&dot(ep,q.f)<0,'REV164:LocalStationaryTest');
  before=zeros(28,1);before(1:3)=-ep;evt=struct('active',false,'returnGate',true);
  [~,a,~,ql]=candidateStep164(st,evt,p,v,pd,before,part,b,o,'LOCAL_XYZ');
  [~,~,~,qf]=candidateStep164(st,evt,p,v,pd,before,part,b,o,'PARTIAL_XYZ');
  assert(ql.localEvaluated&&ql.applied&&~ql.fullEvaluated&&~qf.applied&&~qf.localEvaluated&&dot(d,a(5:7))>0,'REV164:LocalBranchTest');
  R(end+1,:)={j,sg,q.applied,fullClear,dot(ep,q.f),ql.localEvaluated,qf.applied,dot(d,a(5:7))}; %#ok<AGROW>
 end
end
writetable(cell2table(R,'VariableNames',{'axis','sign','localApplied','fullClear','idealErrorDot','localBranchExecuted','oldApplied','actualTargetAlong'}),fullfile(data,'LOCAL_SELFTEST.csv'));
end


% ---- REV169 independent additions ----
function adapter=prepare169(work,data)
% Do not relax production source validation. Check source used to construct
% test-local scheme, then create ONLY a temporary INIT adapter. Original
% INIT checks still run against the original scheme and generated files.
N={'CBF_REAL_SCHEME_03_PAPER_EXTENSION','CBF_REAL_ANGLE_SD','CBF_REAL_INIT'};
expected={'d1837841eff436993e996adc808f86141275bc3e1cb62aafbf491284d22e4767','ad5c1cdd595729f2b925322a3107423788d33c9ad7622c8b37028f76feb4ca0c','dfa3f7379aff899090873bb244e0d0e344cbc09124f6350eb6a437706abdd92c'};paths=cell(3,1);actual=paths;
for k=1:3
 paths{k}=which(N{k});assert(isfile(paths{k}),'REV169:MissingSource');
 actual{k}=hash169(readUtf8169(paths{k}));
end
passed=strcmp(actual,expected(:));writetable(table(N(:),paths,expected(:),actual,passed,'VariableNames',{'name','path','expectedNormalizedSHA256','actualNormalizedSHA256','passed'}),fullfile(data,'SOURCE_HASH_CHECK.csv'));
assert(all(passed),'REV169:SourceMismatch','Active source differs from supplied 20261201 GUI export. Do not bypass this gate. Send result ZIP.');
text=readUtf8169(paths{3});needle="classDir = fileparts(fileparts(mfilename('fullpath')));";
assert(count(string(text),needle)==1,'REV169:InitAnchor');
original=fileparts(fileparts(paths{3}));text=strrep(text,char(needle),['classDir = ''',strrep(original,'''',''''''),''';']);
needle='cfg.generatorRoot=generatorRoot;cfg.cbfEnabled=true;';assert(count(string(text),needle)==1,'REV169:InitAnchor');
text=strrep(text,needle,[needle,newline,'global REV177_TEST_STATE',newline, ...
 'if cbfId==3 && REV177_TEST_STATE.useOverlay',newline, ...
 '    cfg.executeFcn=REV177_TEST_STATE.schemeFcn;',newline,'end']);
adapter=fullfile(work,'test_only_init');mkdir(adapter);f=fopen(fullfile(adapter,'CBF_REAL_INIT.m'),'wb');assert(f>=0,'REV169:AdapterWrite');cl=onCleanup(@()fclose(f));fwrite(f,unicode2native(text,'UTF-8'),'uint8');clear cl
end
function s=readUtf8169(f)
id=fopen(f,'rb');assert(id>=0,'REV169:SourceRead');cl=onCleanup(@()fclose(id));s=native2unicode(fread(id,Inf,'*uint8').','UTF-8');
end
function h=hash169(s)
s=strrep(s,char(13),'');d=java.security.MessageDigest.getInstance('SHA-256');d.update(typecast(uint8(unicode2native(s,'UTF-8')),'int8'));h=lower(reshape(dec2hex(typecast(d.digest(),'uint8'),2).',1,[]));
end
function postSource169(data)
f=fullfile(data,'SOURCE_HASH_CHECK.csv');if ~isfile(f),return;end
try
 T=readtable(f,'TextType','string');after=strings(height(T),1);for k=1:height(T),after(k)=string(hash169(readUtf8169(char(T.path(k)))));end
 T.afterNormalizedSHA256=after;T.unchanged=after==T.actualNormalizedSHA256;writetable(T,fullfile(data,'SOURCE_HASH_AFTER.csv'));
catch ME,writeText152(fullfile(data,'SOURCE_POSTCHECK_ERROR.txt'),getReport(ME,'extended','hyperlinks','off'));end
end
function configure169(method,adapter)
global REV177_TEST_STATE
REV177_TEST_STATE.useOverlay=true;
REV177_TEST_STATE.bodyDirect=true;REV177_TEST_STATE.autoFallback=true;
REV177_TEST_STATE.signedBody=false;REV177_TEST_STATE.next171=contains(method,'NEXT')||strcmp(method,'ALL171');
REV177_TEST_STATE.refinedFallback=false;REV177_TEST_STATE.recovery171=contains(method,'RECOVERY')||strcmp(method,'ALL171');
REV177_TEST_STATE.nextLevel174=strcmp(method,'NEXTLEVEL_RECOVERY');REV177_TEST_STATE.recLevel174=strcmp(method,'NEXT_RECOVERYLEVEL');
REV177_TEST_STATE.schemeFcn=@scheme169;REV177_TEST_STATE.last=[];REV177_TEST_STATE.diag=emptyDiag169();
if any(strcmp(strsplit(path,pathsep),adapter)),rmpath(adapter);end
if REV177_TEST_STATE.useOverlay,addpath(adapter,'-begin');end
clear CBF_REAL_INIT;rehash;
if REV177_TEST_STATE.useOverlay,assert(strcmpi(which('CBF_REAL_INIT'),fullfile(adapter,'CBF_REAL_INIT.m')),'REV169:AdapterResolution');end
end
function checkOverlay169(hlc,method)
global REV177_TEST_STATE
f=hlc.cbfConfig.executeFcn;assert(isa(f,'function_handle'),'REV169:SchemeHandle');
if REV177_TEST_STATE.useOverlay
 assert(isequal(f,REV177_TEST_STATE.schemeFcn),'REV169:OverlayNotActive','%s',method);
else
 assert(strcmp(func2str(f),'CBF_REAL_SCHEME_03_PAPER_EXTENSION'),'REV169:BaselineNotOriginal');
end
end
function cleanup169(p,r,w)
try,path(p);clear CBF_REAL_INIT;rehash;catch ME,warning('REV169:AdapterCleanup','%s',ME.message);end
clear global REV177_TEST_STATE
cleanup156(p,r,w);
end
function d=emptyDiag169()
d=struct('values',[0,nan(1,5),0,0,nan(1,5),0,0,nan(1,3),0,NaN,0,0,0,0,NaN,NaN,0,0,NaN,NaN,0],'status',"NOT_INSTRUMENTED");
end
function n=diagNames169()
n={'angleCalled','bodyBQHoldLB','bodyFQSample','minBaseNormalized','minCableNormalized','bodyExtraRows','fallbackAttempt','fallbackApplied','fallbackSlack','fallbackOldMinNormalized','fallbackNewMinNormalized','fallbackMs','fallbackLPFlag','signedAttempt','signedAccepted','bodyInitialBQ','cableInitialB','cableInitialPsi','fallbackConstantRows','fallbackConstantMin','fallbackLPUnproven','nextTriggered','nextCandidates','nextWitness','nextOldScore','nextSelectedScore','nextChanged','nextMs','recoveryOldScore','recoverySelectedScore','recoveryCandidates'};
end
function resetDiag169()
global REV177_TEST_STATE
REV177_TEST_STATE.diag=emptyDiag169();REV177_TEST_STATE.last=[];
end
function resetContext169()
resetDiag169();
end
function [v,s]=readDiag169()
global REV177_TEST_STATE
v=REV177_TEST_STATE.diag.values;s=REV177_TEST_STATE.diag.status;
end
function l=lastContext169()
global REV177_TEST_STATE
l=REV177_TEST_STATE.last;
end
function yes=isDirect169()
global REV177_TEST_STATE
yes=REV177_TEST_STATE.bodyDirect;
end
function [w,ok,qp,nom,res,d]=angleHook169(r,a)
global REV177_TEST_STATE
REV177_TEST_STATE.last=struct('r',r,'a',a);REV177_TEST_STATE.diag.values(1)=1;
if isDirect169()
 [w,ok,qp,nom,res,d,extra]=direct169(r,a);
 j=find(strcmp(r.names,'BODY_TILT'),1);if ~isempty(j),REV177_TEST_STATE.diag.values(16)=r.stages{j}(1);end
 if ~isempty(r.cableHold),REV177_TEST_STATE.diag.values(17:18)=[r.cableHold.B0,r.cableHold.psi0];end
 if ~ok&&d.angleInitialOK&&REV177_TEST_STATE.signedBody
  REV177_TEST_STATE.diag.values(14)=1;
  [ws,oks,qps,noms,ress,ds,exs]=signedSolve169(r,a,d,extra);
  qp=qp+qps;
  if oks,w=ws;ok=oks;nom=noms;res=ress;ds.ms=ds.ms+d.ms;ds.iter=ds.iter+d.iter;d=ds;extra=exs;REV177_TEST_STATE.diag.values(15)=1;
  else,d.ms=d.ms+ds.ms;d.iter=d.iter+ds.iter;d.status=[d.status,'|',ds.status];end
 end
 if REV177_TEST_STATE.next171 && isfield(a,'parts')
  try
   [w,ok,qp,nom,res,d,extra,logNext]=nextPolicy171(r,a,w,ok,qp,nom,res,d,extra,REV177_TEST_STATE.nextLevel174);
   REV177_TEST_STATE.diag.values(22:28)=logNext;
  catch ME
   % MATLAB multiple assignment does not commit on a thrown exception.
   d.status=[d.status,'|NEXT_TRIAL_ERROR:',ME.identifier];REV177_TEST_STATE.diag.values(22)=1;
  end
 end
 REV177_TEST_STATE.diag.values(2:6)=extra;
else
 [w,ok,qp,nom,res,d]=CBF_REAL_ANGLE_SD('solve',r,a);
end
REV177_TEST_STATE.diag.status=string(d.status);
end
function [A,b,meta]=rows169(r,a)
% Normalized coordinate z=w./S. Keep every original sampled row, including
% the cable log row checked by the original candidate_ok, and cable holds.
S=a.S(:);R=r.A;B=r.b(:);sc=max([abs(B),max(abs(R.*S.'),[],2),1e-12*ones(size(B))],[],2);
A=(R.*S.')./sc;b=B./sc;nb=numel(b);L=r.cableHold;nc=0;
if ~isempty(L)
 nc=numel(L.b);pad=max(L.pad(:),5.1e-8*L.scale(:));
 A=[A;(L.A.*S.')./L.scale(:)];b=[b;(L.b(:)-pad)./L.scale(:)];
end
j=find(strcmp(r.names,'BODY_TILT'));c=CBF_REAL_D2T_ANGLE_ROWS('config');
[Ar,br,tube]=bodyRows169(a,c,~isempty(j));
if ~isempty(br)
 scb=max([abs(br),max(abs(Ar.*S.'),[],2),1e-12*ones(size(br))],[],2);
 A=[A;(Ar.*S.')./scb];b=[b;br./scb];
end
meta=struct('nb',nb,'nc',nc,'j',j,'tube',tube,'bodyRows',numel(br),'scale',sc);
end
function [A,b,t]=bodyRows169(a,c,enabled)
% Uniform bound for the original safe set BQ, not an assertion FQ>=0
% continuously. All torque inputs in full physical box are considered.
A=zeros(0,3);b=zeros(0,1);t=struct('enabled',enabled,'theta',NaN,'O',NaN,'Odd',NaN,'om',[],'g',[],'J',[],'H',a.H,'tz',a.tz,'cQ',c.cQ,'limit',NaN);
if ~enabled,return;end
J=a.P.J(:);om=a.y(5:7);om=om(:);Q=a.y(1:4);Q=Q(:);H=a.H;ez=1-2*(Q(2)^2+Q(3)^2);theta=acos(min(1,max(-1,ez)));limit=deg2rad(a.o.bodyDeg);
g=(J([2 3 1])-J([3 1 2]))./J;tm=[max(abs(a.lo(2:3)),abs(a.hi(2:3)));abs(a.tz)];
O=(sqrt(sum(J.*om.^2))+H*sqrt(sum(tm.^2./J)))/sqrt(min(J));O=O+128*eps(max(1,O));
Od=norm(tm./J)+norm(g)*O^2/2;Od=Od+128*eps(max(1,Od));
Odd=2*norm(g)*O*Od;Odd=Odd+128*eps(max(1,Odd));
t=struct('enabled',true,'theta',theta,'O',O,'Odd',Odd,'om',om,'g',g,'J',J,'H',H,'tz',a.tz,'cQ',c.cQ,'limit',limit);
% BQ(t) >= cos(min(pi,theta+H*V))-cos(limit)-cQ*V^2.
% Full-box energy certificate: no extra rows if uniform bound suffices.
margin=1e-10;
if bodyBound169(t,O)>=margin,return;end
% Monotonic scalar equation for the largest permissible speed bound.
if theta>limit||bodyBound169(t,0)<margin,A=zeros(1,3);b=-1;return;end
l=0;h=max(0,(limit-theta)/H);
for k=1:48,m=(l+h)/2;if bodyBound169(t,m)>=margin,l=m;else,h=m;end,end
V=l;rad=V-.5*H^2*Odd;
if norm(om(1:2))>V||rad<0,A=zeros(1,3);b=-1;return;end
% Conservative inscribed 32-gon of the exact endpoint norm disk. Not a
% local exploration box. Entire actuator box is searched subject to rows.
N=32;ang=(0:N-1)'*(2*pi/N);D=[cos(ang),sin(ang)];
base=om+H*(g.*om([2 3 1]).*om([3 1 2]));
K=H*diag(1./J(1:2));A=[zeros(N,1),-D*K];b=rad*cos(pi/N)-D*base(1:2);
end
function B=bodyBound169(t,V)
B=cos(min(pi,t.theta+t.H*V))-cos(t.limit)-t.cQ*V^2;
B=B-256*eps(max(1,abs(B)));
end
function B=pointBQ169(t,w)
B=NaN;if ~t.enabled,return;end
om=t.om;od=[w(2:3);t.tz]./t.J+t.g.*om([2 3 1]).*om([3 1 2]);
V=min(t.O,max(norm(om(1:2)),norm(om(1:2)+t.H*od(1:2))+.5*t.H^2*t.Odd));
V=V+128*eps(max(1,V));B=bodyBound169(t,V);
end
function [w,ok,qp,nom,res,d,extra]=direct169(r,a)
tm=tic;qp=0;w=nan(3,1);ok=false;nom=false;res=NaN;extra=nan(1,5);
d=struct('status','INITIAL_ANGLE_SET','ms',0,'iter',0,'v',nan(1,6),'fastPoint',false,'boundCalls',0,'intervalCalls',0,'angleInitialOK',false,'cableRows',0,'cableRowsKept',0,'cablePsiLB',NaN,'cableTerminalLB',NaN,'cableELB',NaN,'pruneMs',0,'solverFlag',NaN);
[A,b,m]=rows169(r,a);L=r.cableHold;d.cableRows=m.nc;d.cableRowsKept=m.nc;d.boundCalls=double(m.tube.enabled);d.intervalCalls=d.boundCalls;extra(5)=m.bodyRows;
if (~isempty(m.j)&&r.stages{m.j}(1)<0)||(~isempty(L)&&(L.B0<0||L.psi0<0)),d.ms=1000*toc(tm);return;end
d.angleInitialOK=true;S=a.S(:);lo=a.lo(:)./S;hi=a.hi(:)./S;z0=a.wn(:)./S;W=a.W(:);zb=min(hi,max(lo,z0));
if any(b+sum(max(A.*lo.',A.*hi.'),2)<-1e-10),d.status='DIRECT_BQ_ROW_BOX_INFEASIBLE';d.ms=1000*toc(tm);return;end
if all(A*zb+b>=0),z=zb;d.fastPoint=true;flag=1;
else
 [z,ord]=project122(A,b,lo,hi,z0,W);
 if ord>0&&all(A*z+b>=-1e-10),d.fastPoint=true;flag=1;
 else
  persistent opt;if isempty(opt),opt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-12,'OptimalityTolerance',1e-10);end
  tt=tic;d.iter=1;use=any(A~=0,2);[z,flag]=centered_qp(A(use,:),b(use),lo,hi,z0,W,zb,opt);qp=1000*toc(tt);
 end
end
d.solverFlag=flag;if numel(z)~=3||any(~isfinite(z)),d.status='DIRECT_BQ_NO_FINITE_CANDIDATE';d.ms=max(0,1000*toc(tm)-qp);return;end
zz=min(hi,max(lo,z(:)));ww=S.*zz;ww=min(a.hi(:),max(a.lo(:),ww));if isequal(zz,zb),ww=min(a.hi(:),max(a.lo(:),a.wn(:)));end;zz=ww./S;rr=b+A*zz;
extra(1)=pointBQ169(m.tube,ww);if ~isempty(m.j),extra(2)=r.b(m.j)+r.A(m.j,:)*ww;end
extra(3)=minOrNaN169(rr(1:m.nb));extra(4)=minOrNaN169(rr(m.nb+(1:m.nc)));
base=r.b(:)+r.A*ww;
if max(abs(zz-z(:)))>1e-8||any(rr<-1e-9)||any(base<-1e-7)||any(base<-1e-8*m.scale)||(~isempty(m.j)&&~(extra(1)>=0))||(~isempty(L)&&any(L.b(:)+L.A*ww<5e-8*L.scale(:)))
 d.status='DIRECT_BQ_FINAL_REJECT';d.ms=max(0,1000*toc(tm)-qp);return;
end
w=ww;ok=true;nom=all(r.lower>=-1e-10)&&isequal(w,a.wn(:));res=minOrNaN169(rr);d.status='CERT_DIRECT_BQ';if flag<=0,d.status='CERT_DIRECT_BQ_NONOPTIMAL';end
d.v(2)=extra(1);d.v(5)=a.hi(1)-a.lo(1);
if ~isempty(L),cc=L.b(:)+L.A*w;d.cablePsiLB=min([L.psi0;cc(L.psiMask)]);d.cableTerminalLB=min(cc(~L.psiMask));d.cableELB=L.B0*exp(-8*a.H);d.v(1)=d.cablePsiLB;end
vv=d.v(1:2);vv=vv(isfinite(vv));if ~isempty(vv),d.v(6)=min(vv);end
d.ms=max(0,1000*toc(tm)-qp);
end
function [w,d]=auto169(r,a)
% Failure ONLY: lexicographic least maximum normalized violation. At the
% optimal slack, minimize distance to rate-arrest candidate using original
% objective weights. Does not certify safety or future feasibility.
tm=tic;[A,b,m]=rows169(r,a);S=a.S(:);lo=a.lo(:)./S;hi=a.hi(:)./S;old=min(hi,max(lo,a.wn(:)./S));
d=struct('slack',NaN,'oldMin',minOrNaN169(b+A*old),'newMin',NaN,'flag',NaN,'ms',NaN,'why',"AUTO_NO_CANDIDATE");w=[];
J=a.P.J(:);om=a.y(5:7);om=om(:);gy=cross(om,J.*om);tau=gy-J.*om/a.H;
brake=[-a.y(21)/a.H;tau(1:2)];target=brake./S;anchor=min(hi,max(lo,target));
persistent lpopt qpopt
if isempty(lpopt),lpopt=optimoptions('linprog','Display','none');qpopt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-12,'OptimalityTolerance',1e-10);end
[x,~,flag]=linprog([0;0;0;1],[-A,-ones(size(b))],b,[],[],[lo;0],[hi;inf],lpopt);d.flag=flag;
if flag<=0||numel(x)~=4||any(~isfinite(x)),d.ms=1000*toc(tm);return;end
sl=max(0,x(4));d.slack=sl;zz=min(hi,max(lo,x(1:3)));tol=1e-8*(1+sl);use=any(A~=0,2);
if all(A*anchor+b+sl>=-tol),z=anchor;else,[z,~]=centered_qp(A(use,:),b(use)+sl+tol,lo,hi,target,a.W(:),anchor,qpopt);end
if numel(z)==3&&all(isfinite(z)),z=min(hi,max(lo,z(:)));if all(A*z+b>=-sl-2*tol),zz=z;end,end
if any(A*zz+b<-sl-2*tol),d.why="AUTO_RESIDUAL_REJECT";d.ms=1000*toc(tm);return;end
w=min(a.hi(:),max(a.lo(:),S.*zz));d.newMin=minOrNaN169(b+A*(w./S));
if ~isfinite(d.newMin)||d.newMin<-sl-3*tol,w=[];d.why="AUTO_CLIP_REJECT";else,d.why="AUTO_MINIMAX_RATE_ARREST_UNCERTIFIED";end
d.ms=1000*toc(tm);
end
function [u,fb]=fallbackHook169(cfg,raw,H,u,fb)
global REV177_TEST_STATE
if ~REV177_TEST_STATE.autoFallback,return;end
start=tic;d=REV177_TEST_STATE.diag;d.values(7)=1;last=REV177_TEST_STATE.last;
if isempty(last),d.status=d.status+"|AUTO_NO_CURRENT_ROWS";d.values(12)=1000*toc(start);REV177_TEST_STATE.diag=d;return;end
a=last.a;r=last.r;state=cfg.paperThrustState;
% Context must be this exact failed call, not last cycle. Reset occurs at
% start of each test-local scheme invocation; independently match hold.
if ~state.initialized||abs(a.y(20)-state.T)>1e-10||abs(a.y(21)-state.q)>1e-10||abs(a.H-H)>1e-12||norm(a.wn(2:3)-raw(2:3),inf)>1e-10
 d.status=d.status+"|AUTO_CONTEXT_REJECT";d.values(12)=1000*toc(start);REV177_TEST_STATE.diag=d;return;
end
try
 if REV177_TEST_STATE.recovery171&&isfield(a,'parts')
  [w,z,lr]=recovery171(r,a,[fb.paperNu;u(2:3)],REV177_TEST_STATE.recLevel174);d.values(19:21)=[z.constantCount,z.constantMin,z.unproven];d.values(29:31)=lr;
 elseif REV177_TEST_STATE.refinedFallback
  [w,z]=refinedAuto169(r,a,[fb.paperNu;u(2:3)]);d.values(19:21)=[z.constantCount,z.constantMin,z.unproven];
 else
  [w,z]=auto169(r,a);[Ar,br]=rows169(r,a);actualOld=[fb.paperNu;u(2:3)];z.oldMin=minOrNaN169(br+Ar*(actualOld./a.S(:)));
 end
 d.values(9:11)=[z.slack,z.oldMin,z.newMin];d.values(13)=z.flag;d.status=d.status+"|"+z.why;
 if ~isempty(w)&&CBF_REAL_D2T_INPUT_KERNEL(state.T,state.q,H,cfg.paperThrustBounds,w(1))&&all(w>=a.lo&w<=a.hi)
  T=state.T;q=state.q;nu=w(1);Tend=T+H*q+.5*H^2*nu;qend=q+H*nu;
  u=[T;w(2:3);a.tz];fb.paperNu=nu;fb.paperThrustEnd=Tend;fb.paperRateEnd=qend;fb.paperHold=struct('active',true,'T0',T,'q0',q,'nu',nu,'dt',H,'Tend',Tend,'qEnd',qend);
  fb.status=char(z.why);fb.success=false;d.values(8)=1;
 elseif ~isempty(w),d.status=d.status+"|AUTO_ACTUATOR_REJECT";end
catch ME
 d.status=d.status+"|AUTO_ERROR:"+string(ME.identifier);
end
d.values(12)=1000*toc(start);REV177_TEST_STATE.diag=d;
end
function q=chooseGuarded169(parts,p,pD,ep,ev,vb,n,w,extra,o,s,blend)
% No new HLC solve. Compare actual composed smoothed candidate velocity to
% baseline CARRY velocity. Full displacement screen retained at speed;
% smoothly shorten its tested displacement near zero speed. Local screen
% is only a geometric candidate filter, not a physical safety certificate.
q=emptyPartial164();q.localEvaluated=true;best=0;mid=.5*(p+pD);half=.5*(pD-p);margin=o.margin+extra;
along=dot(n,ev);ve0=-.5*w*n*along-o.crossDamping*(ev-w*n*along);anchor=s.trackingError(:,2);
V0=vb+ev+anchor+blend*(ve0-anchor);
for k=1:7
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end;P=diag(mask);E=P*ep;if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);ve=ve0+P*(-ev+F-ve0);V=vb+ev+anchor+blend*(ve-anchor);delta=V-V0;
 score=-dot(ep,delta);if score<=best||dot(ep,V-vb)>=0,continue;end
 if w>0&&dot(n,ep)*dot(n,delta)>1e-12,continue;end
 if norm(V)<=1e-12,continue;end
 q.checks=q.checks+1;
 if ~clearShift164(parts,mid,half,-w*E,n,w,margin,o),continue;end
 if ~clearShift164(parts,mid,half,o.forwardLook*V/norm(V),zeros(3,1),0,margin,o),continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
end
end
function a=minOrNaN169(x)
if isempty(x),a=NaN;else,a=min(x);end
end
function n=snapshotAudit169(inputZip,work,data)
n=0;R={};
if ~isfile(inputZip),writeText152(fullfile(data,'SNAPSHOT_AUDIT_SKIPPED.txt'),sprintf('Missing REV165 result ZIP: %s. Closed-loop tests still available.',inputZip));return;end
zf=java.util.zip.ZipFile(java.io.File(char(inputZip)));closeZip=onCleanup(@()zf.close()); %#ok<NASGU>
C={'Z_PLUS_FULL','Z_MINUS','CURVE_XYZ_FAST'};M={'REV162_BASELINE','PARTIAL_XYZ','LOCAL_XYZ','PROGRESS_XYZ'};
for i=1:3,for j=1:4
 tag=[C{i},'_',M{j}];file=fullfile(work,'snapshot.mat');if isfile(file),delete(file);end
 try
  ent=zf.getEntry(['CBF_AUDIT/',tag,'/FULL_ROWS.mat']);assert(~isempty(ent),'REV169:SnapshotMissing');stream=zf.getInputStream(ent);closeStream=onCleanup(@()stream.close());
  jf=java.io.File(file);java.nio.file.Files.copy(stream,jf.toPath(),javaArray('java.nio.file.CopyOption',0));clear closeStream
  v=load(file,'r','b','F');r=v.r;a=v.b;assert(numel(a.y)==21&&abs(a.H-.025)<1e-12,'REV169:SnapshotInterface');
  t=tic;[~,oldOK,~,~,~,oldD]=CBF_REAL_ANGLE_SD('solve',r,a);oldMs=1000*toc(t);
  t=tic;[w,ok,~,~,~,d,ex]=direct169(r,a);newMs=1000*toc(t);
  [wa,fa]=auto169(r,a);wold=min(a.hi,max(a.lo,a.wn));wstop=wold;wstop(1)=min(a.hi(1),max(a.lo(1),-a.y(21)/a.H));wstop(2:3)=min(a.hi(2:3),max(a.lo(2:3),zeros(2,1)));
  [Ar,br,meta]=rows169(r,a);minOld=min(br+Ar*(wold./a.S));minStop=min(br+Ar*(wstop./a.S));
  dense=NaN;denseF=NaN;autob=NaN;autoF=NaN;autoNu=NaN;autoX=NaN;autoY=NaN;autoT=NaN;autoQ=NaN;
  if ok,[dense,denseF]=bodySample169(a,w);assert(dense+1e-8>=ex(1),'REV169:BoundFalsified');end
  if ~isempty(wa),[autob,autoF]=bodySample169(a,wa);autoNu=wa(1);autoX=wa(2);autoY=wa(3);autoT=a.y(20)+a.H*a.y(21)+.5*a.H^2*wa(1);autoQ=a.y(21)+a.H*wa(1);end
  R(end+1,:)={tag,v.F.time,oldOK,string(oldD.status),ok,string(d.status),ex(1),ex(2),dense,denseF,meta.bodyRows,oldMs,newMs,minOld,minStop,fa.newMin,fa.slack,fa.ms,autoNu,autoX,autoY,autoT,autoQ,autob,autoF,string(fa.why)}; %#ok<AGROW>
  n=n+1;
 catch ME
  writeText152(fullfile(data,['SNAPSHOT_ERROR_',tag,'.txt']),getReport(ME,'extended','hyperlinks','off'));
 end
end,end
if ~isempty(R),writetable(cell2table(R,'VariableNames',{'caseName','time','oldOK','oldStatus','directOK','directStatus','directBQBound','directFQSample','directBQDenseMin','directFQDenseMin','bodyExtraRows','oldMs','directMs','oldMinNormalized','stopRateZeroTorqueMinNormalized','autoMinNormalized','autoSlack','autoMs','autoNu','autoTauX','autoTauY','autoTend','autoQend','autoBQDenseMin','autoFQDenseMin','autoStatus'}),fullfile(data,'SNAPSHOT_AUDIT.csv'));end
end
function [Bmin,Fmin]=bodySample169(a,w)
% Independent dense numerical rotation-subsystem witness, NOT an interval
% certificate. Rotation and omega use the original diagonal-inertia RHS.
J=a.P.J(:);tau=[w(2:3);a.tz];q=a.y(1:4);om=a.y(5:7);c=CBF_REAL_D2T_ANGLE_ROWS('config');
[~,Y]=ode45(@(s,y)rotRhs169(y,J,tau),linspace(0,a.H,65),[q;om],odeset('RelTol',1e-10,'AbsTol',1e-12));Bmin=inf;Fmin=inf;
for i=1:size(Y,1),q=Y(i,1:4).';q=q/norm(q);om=Y(i,5:7).';od=(tau-cross(om,J.*om))./J;R=rot169(q);B=R(3,3)-cosd(a.o.bodyDeg)-c.cQ*dot(om(1:2),om(1:2));v=R*cross(om,[0;0;1]);F=v(3)-2*c.cQ*dot(om(1:2),od(1:2))+c.kQ*B;Bmin=min(Bmin,B);Fmin=min(Fmin,F);end
end
function dy=rotRhs169(y,J,tau)
q=y(1:4);o=y(5:7);dy=[-.5*dot(q(2:4),o);.5*(q(1)*o+cross(q(2:4),o));(tau-cross(o,J.*o))./J];
end
function R=rot169(Q)
a=Q(1);b=Q(2);c=Q(3);d=Q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
end
function selftest169(data)
% Independent arithmetic and signed trajectory tests, no flight success claim.
c=CBF_REAL_D2T_ANGLE_ROWS('config');rng(167,'twister');maxErr=-inf;N=60;poly=0;
for k=1:N
 a=struct('y',[1;0;0;0;randn(3,1)*.8;zeros(12,1);8;0],'P',struct('J',[.02237568;.02985236;.0480374]),'H',.025,'tz',2*rand-1,'lo',[-1000;-1;-1],'hi',[1000;1;1],'o',struct('bodyDeg',40));
 % Include near-boundary attitudes to exercise nontrivial polygon.
 theta=(35*pi/180)*rand;q=[cos(theta/2);sin(theta/2);0;0];a.y(1:4)=q;
 [A,b,t]=bodyRows169(a,c,true);poly=poly+double(size(A,1)==32);w=a.lo+rand(3,1).*(a.hi-a.lo);lb=pointBQ169(t,w);[mn,~]=bodySample169(a,w);maxErr=max(maxErr,lb-mn);assert(lb<=mn+1e-8,'REV169:BoundSelftest');
 if all(A*w+b>=0),assert(lb>=-1e-9,'REV169:PolygonSelftest');end
end
% +/- XYZ stationary movement toward target, geometric acceptance not safety.
o=stallOptions162(directionOptions158(),.025);o.smoothReturn=true;b=-expm1(-.025/.15);R={};
for j=1:3,for sg=[-1,1]
 d=zeros(3,1);d(j)=sg;t=zeros(3,1);t(mod(j,3)+1)=1;p=zeros(3,1);pd=p+2*t;ep=-5*d;
 part=struct('kind','sphere','center',3*d+t,'params',struct('radius',.5),'R',eye(3),'obstacleName','test','componentIndex',1);st=phaseInit151();st.mode=1;v=zeros(3,1);
 q=chooseGuarded169(part,p,pd,ep,v,v,v,0,0,o,st,b);assert(q.applied&&dot(ep,q.f)<0,'REV169:GuardedStationary');R(end+1,:)={j,sg,q.applied,dot(ep,q.f)}; %#ok<AGROW>
end,end
writetable(table(N,maxErr,poly,'VariableNames',{'denseWitnessCount','maxBoundMinusDenseMin','polygonCases'}),fullfile(data,'BODY_BOUND_SELFTEST.csv'));writetable(cell2table(R,'VariableNames',{'axis','sign','selected','errorDotField'}),fullfile(data,'GUARDED_SELFTEST.csv'));
end
function paired169(cases,methods,data)
R={};for i=1:numel(cases),for j=2:numel(methods)
 tag=cases(i).name;f=fullfile(data,[tag,'_',methods{1}],'DETAIL.csv');g=fullfile(data,[tag,'_',methods{j}],'DETAIL.csv');if ~isfile(f)||~isfile(g),continue;end
 A=readtable(f);B=readtable(g);K=min(height(A),height(B));if K==0,continue;end
 p={'pLx','pLy','pLz','pDx','pDy','pDz','wX','wY','wZ'};u={'T0','nu','tauX','tauY','tauZ'};t={'targetX','targetY','targetZ','targetVx','targetVy','targetVz'};
 pe=max(abs(A{1:K,p}-B{1:K,p}),[],2);aa=A{1:K,u};ue=max(abs(aa-B{1:K,u})./(1+abs(aa)),[],2);te=max(abs(A{1:K,t}-B{1:K,t}),[],2);
 firstP=firstTime157(A.time(1:K),pe>1e-7);firstU=firstTime157(A.time(1:K),ue>1e-7);firstT=firstTime157(A.time(1:K),te>1e-7);R(end+1,:)={tag,methods{j},K,firstP,firstU,firstT,max(pe),max(ue),max(te)}; %#ok<AGROW>
end,end
if ~isempty(R),writetable(cell2table(R,'VariableNames',{'scenario','candidate','comparedCycles','firstStateDifference','firstInputDifference','firstTargetDifference','maxStateDifference','maxNormalizedInputDifference','maxTargetDifference'}),fullfile(data,'PAIRED_DIVERGENCE.csv'));end
end


% ---- Test-local scheme from verified active GUI source (not a production file) ----
function [u,info]=scheme169(agent,cfg,x,uNom,Praw,dt,varargin)
% ID3 SIM-ONLY: Liu et al. (2026) dynamic thrust extension, Eq.(13),(17).
% Augmented state y=[x19; T; qT]; held controls w=[nuT;tauX;tauY].
% Plant thrust WITHIN the interval is T(s)=T+qT*s+nuT*s^2/2.
% REV69: clipped physical thrust target + terminal thrust-rate objective.
% rho=1 by default; rho=0 restores REV60 objective (unclipped raw target).
% Continuous-time HOCBF-QP does NOT prove sampled-data invariance.
% REV60: full-cable ellipsoid plus optional endpoint spheres and mixed-degree rows.
% Standalone actuator-bound regression, independent of Sim and generator.
if nargin>=1 && (ischar(agent) || (isstring(agent) && isscalar(agent)))
    action=lower(char(agent));
    if strcmp(action,'selftest') && nargin==1
        u=paper_viability_selftest();
        info=struct('success',true,'status','SELFTEST_PASS');
        return
    elseif strcmp(action,'fallback') && nargin==4
        % Usage: [physicalU,details]=SCHEME('fallback',cfg,rawHLC,dt).
        % Reuse this file's EXACT scalar actuator interval functions.
        [u,info]=paper_bounded_continuation(cfg,x,uNom);
        [u,info]=fallbackHook169(cfg,x,uNom,u,info);
        return
    elseif strcmp(action,'continuetest') && nargin==1
        u=paper_continuation_selftest();
        info=struct('success',true,'status','CONTINUE_SELFTEST_PASS');
        return
    end
end
resetContext169();
start=tic;
validateattributes(x,{'numeric'},{'vector','numel',19,'finite','real'});
validateattributes(uNom,{'numeric'},{'vector','numel',4,'finite','real'});
validateattributes(Praw,{'numeric'},{'vector','numel',9,'finite','real'});
validateattributes(dt,{'numeric'},{'scalar','positive','finite'});
raw=double(uNom(:)); x=double(x(:)); pp=double(Praw(:));
P=struct('m',pp(1),'J',pp(2:4),'gravity',pp(5),'mL',pp(6), ...
    'cableL',pp(7),'dstx',pp(8),'dsty',pp(9));
if P.m<=0 || P.mL<0 || P.cableL<=0 || any(P.J<=0)
    error('CBFPaper:Parameters','Invalid physical parameters');
end
% First active control cycle starts from the physically requested nominal
% thrust in the physical box. Later cycles inherit T,qT, NEVER reset to HLC.
state=cfg.paperThrustState;
first=~state.initialized;
if first
    T0=min(max(raw(1),cfg.paperThrustBounds(1)),cfg.paperThrustBounds(2));
    q0=0;
else
    T0=double(state.T);q0=double(state.q);
end
tb=cfg.paperTorqueBounds;
tauZ=min(max(raw(4),tb(3,1)),tb(3,2));
u=[T0;min(max(raw(2:3),tb(1:2,1)),tb(1:2,2));tauZ];
info=struct('cbfId',3,'success',false,'status','PAPER_NOT_EVALUATED', ...
    'nominal',raw,'nominalRaw',raw,'initializationFromClippedRaw',first, ...
    'modified',true,'paperThrust0',T0,'paperRate0',q0, ...
    'paperNu',NaN,'paperThrustEnd',NaN,'paperRateEnd',NaN, ...
    'paperNominalNuRaw',NaN,'paperTrackingNuRaw',NaN, ...
    'paperThrustRateRho',NaN,'paperThrustReference',NaN,'paperObjectiveWeight',[], ...
    'paperHold',[], ...
    'paperStageValues',[],'paperCurrentH',[],'paperHOCBFResidual',[], ...
    'stageValues',[],'barrierResiduals',[],'maxViolation',NaN, ...
    'nominalFeasible',false,'observedParts',0,'input',u, ...
    'paperControlEffect',[],'paperThrustInterval',[], ...
    'paperViabilityAtStart',[],'paperViabilityAtEnd',[], ...
    'paperAdmissibleNuBeforeViability',[],'paperAdmissibleNuAfterViability',[], ...
    'paperActuatorFailureReason','', ...
    'paperControlScale',cfg.paperControlScale(:), ...
    'paperThrustCap',NaN, ... % obsolete scalar cap: no longer used
    'paperRateCap',NaN, ...
    'solverUsed',false,'solverExitflag',NaN,'elapsedMs',NaN, ...
    'groundActive',false,'recursiveFeasibilityCertified',false, ...
    'sampledDataObstacleCertified',false, ...
    'proofScope','CT HOCBF; sampled-data obstacle/tilt/ground/tension and joint future feasibility NOT certified');
try
    validateattributes(cfg.paperThrustBounds,{'numeric'},{'numel',2,'finite','nonnegative'});
    assert(diff(cfg.paperThrustBounds(:))>0 && cfg.paperThrustBounds(2)<=20,'CBF60:PhysicalBox','Configured thrust must remain inside original plant physical box [0,20].');
    assert(isequal(size(tb),[3,2])&&all(isfinite(tb(:)))&&all(tb(:,1)>=-1)&&all(tb(:,2)<=1)&&all(tb(:,1)<tb(:,2)),'CBF60:PhysicalBox','Torque box must remain inside original plant limits.');
    % Actual state-dependent input limits; used by both normal and fallback.
    K=CBF_REAL_D2T_INPUT_KERNEL(T0,q0,dt,cfg.paperThrustBounds);
    info.paperThrustInterval=K.hold;
    info.paperAdmissibleNuBeforeViability=K.hold;
    info.paperAdmissibleNuAfterViability=K.nu;
    info.paperViabilityAtStart=K.startMargin;
    info.paperRateInterval=K.qRange;
    [nuNom,W,Tref,rho]=thrust_objective69(cfg,T0,q0,raw(1),dt);
    % Legacy field now holds the unconstrained center of the ACTIVE objective.
    % Physical comparison reads this field; keep original endpoint map separately.
    info.paperNominalNuRaw=nuNom;
    info.paperTrackingNuRaw=2*(raw(1)-T0-dt*q0)/dt^2;
    info.paperThrustRateRho=rho;info.paperThrustReference=Tref;
    info.paperObjectiveWeight=W;
    if ~K.ok
        info.paperActuatorFailureReason=K.status;info.status=['THRUST_' K.status];info.elapsedMs=1000*toc(start);return;
    end
    nuLo=K.nu(1);nuHi=K.nu(2);lo=[nuLo;tb(1:2,1)];hi=[nuHi;tb(1:2,2)];
    if ~isfield(agent.sensor.result,'cbfObservedWorld')
        info.status='SENSOR_SNAPSHOT_MISSING';info.elapsedMs=1000*toc(start);return;
    end
    obs=agent.sensor.result.cbfObservedWorld;
    if ~isstruct(obs) || ~isfield(obs,'parts') || ~isstruct(obs.parts)
        info.status='INVALID_OBSTACLE_SNAPSHOT';info.elapsedMs=1000*toc(start);return;
    end
    parts=obs.parts;
    info.observedParts=numel(parts);
    if isfield(obs,'dynamicIndices') && ~isempty(obs.dynamicIndices)
        info.status='MOVING_OBSTACLES_UNSUPPORTED';info.elapsedMs=1000*toc(start);return;
    end
    if numel(parts)>cfg.paperMaxParts
        info.status='TOO_MANY_OBSTACLES';info.elapsedMs=1000*toc(start);return;
    end
    if isfield(agent.sensor.result,'cbfSensorTime') && ~isempty(varargin) && ...
            isobject(varargin{1}) && isprop(varargin{1},'t') && ...
            abs(double(varargin{1}.t)-double(agent.sensor.result.cbfSensorTime))>1.5*dt
        info.status='STALE_OBSTACLES';info.elapsedMs=1000*toc(start);return;
    end
    if abs(norm(x(1:4))-1)>cfg.paperStateProjectionLimit || ...
       abs(norm(x(14:16))-1)>cfg.paperStateProjectionLimit
        info.status='STATE_MANIFOLD_OUT_OF_RANGE';info.elapsedMs=1000*toc(start);return;
    end
    x(1:4)=x(1:4)/norm(x(1:4));
    x(14:16)=x(14:16)/norm(x(14:16));
    % Reject any ellipsoid not encompassing the physical cable tube.
    ellA=max(P.cableL/2+cfg.paperCableAxialMarginM,cfg.paperCableRadiusM);
    if cfg.paperCableObstacleEnabled && (cfg.paperCableAxialMarginM<0 || ...
         cable_margin(P.cableL/2,ellA,cfg.paperCableRadiusM) ...
            <cfg.paperPhysicalCableRadiusM-1e-10)
        info.status='CABLE_ELLIPSOID_NOT_ENCLOSING_CABLE';info.elapsedMs=1000*toc(start);return;
    end
    geom=struct('collisionMode','cable_ellipsoid', ...
        'cableAxisShort',cfg.paperCableRadiusM, ...
        'cableAxisLong',ellA,'cableCenterFromLoad',0.5);
    y=[x;T0;q0];
    common=CBF_COMMON_GEOMETRY(P,struct());
    geom.droneSafetyRadius=common.droneSafetyRadius;
    geom.loadSafetyRadius=common.loadSafetyRadius;
    phase='';if isobject(agent)&&isprop(agent,'cha'),phase=char(agent.cha);elseif numel(varargin)>=2,phase=char(varargin{2});end
    o=struct('mode',cfg.paperPlaneMethod,'droneSphereEnabled',cfg.paperDroneSphereEnabled, ...
        'loadSphereEnabled',cfg.paperLoadSphereEnabled,'extras',true, ...
        'cableObstacleEnabled',cfg.paperCableObstacleEnabled, ...
        'offset',cfg.paperLoadSphereOffsetM, ...
        'bodyEnabled',cfg.paperBodyTiltEnabled,'cableEnabled',cfg.paperCableTiltEnabled, ...
        'groundEnabled',cfg.paperGroundEnabled&&strcmp(phase,'f'), ...
        'tensionEnabled',cfg.paperTensionEnabled,'obsLambda',cfg.paperLambda, ...
        'bodyLambda',cfg.paperBodyTiltLambda,'cableLambda',cfg.paperCableTiltLambda, ...
        'groundLambda',cfg.paperGroundLambda,'tensionLambda',cfg.paperTensionLambda, ...
        'bodyDeg',cfg.paperBodyTiltMaxDeg,'cableDeg',cfg.paperCableTiltMaxDeg, ...
        'groundZ',cfg.paperGroundZ,'tensionMin',cfg.paperTensionMinN);
    for nm={'bodyDeg','cableDeg'},validateattributes(o.(nm{1}),{'numeric'},{'scalar','real','finite','>',0,'<',90});end
    validateattributes(o.groundZ,{'numeric'},{'scalar','real','finite'});
    validateattributes(o.tensionMin,{'numeric'},{'scalar','real','finite','nonnegative'});
    for nm={'droneSphereEnabled','loadSphereEnabled','cableObstacleEnabled','bodyEnabled','cableEnabled','groundEnabled','tensionEnabled'}
        assert(isscalar(o.(nm{1}))&&ismember(o.(nm{1}),[0,1]),'CBF60:Flag','Invalid constraint flag');
    end
    for nm={'obsLambda','cableLambda','groundLambda'},validateattributes(o.(nm{1}),{'numeric'},{'numel',4,'real','positive','finite'});end
    for nm={'bodyLambda','tensionLambda'},validateattributes(o.(nm{1}),{'numeric'},{'numel',2,'real','positive','finite'});end
    % Same evaluator and support function as REV58; eta held within tick.
    o.angleSDRevision=125;
    o.angleSDPeriod=dt;
    o.angleInput=struct('lo',lo,'hi',hi,'wn',[nuNom;raw(2:3)]);
    z=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),tauZ,P,geom,parts,o);
    assert(isfield(z,'angleSDRevision')&&z.angleSDRevision==125&&isfield(z,'cableAngleMethod')&&strcmp(z.cableAngleMethod,'BERNSTEIN_HOLD_TERMINAL'),'CBF_REAL_ANGLE_SD:Regenerate','Run generate_CBF_REAL_D2T_OBSTACLE after replacing source files.');
    angleSD124=true;
    aa124=struct('y',y,'P',P,'G',geom,'o',o,'tz',tauZ,'H',dt, ...
        'lo',lo,'hi',hi,'S',cfg.paperControlScale(:),'W',W(:),'wn',[nuNom;raw(2:3)],'parts',parts,'thrustBounds',cfg.paperThrustBounds(:));
    info.paperAngleSDMode='BODY_SIGNED_CABLE_BERNSTEIN';
    info.paperCableAngleMethod=z.cableAngleMethod;
    info.paperCableAngleBuildMs=0;
    if ~isempty(z.cableHold),info.paperCableAngleBuildMs=z.cableHold.buildMs;end
    info.paperAngleSDCertified=false;
    info.paperAngleSDStageLabels={{'BQ','FQ'},{'E','PSI','HOLD_ROW'}};
    info.proofScope='Ideal-model angle hold certificate only; obstacles/ground/tension sampled-data and recursive feasibility NOT certified';
    rows=struct('barrierBias',z.b,'barrierInfluence',z.A,'lowerStagesValid',all(z.lower>=0));
    % Legacy 5-row view only for fourth-order constraints; mixed rows logged
    % separately, preserving actual relative degrees and avoiding fake psi4.
    deg=cellfun(@numel,z.stages)-1;four=find(deg==4);
    rows.lowerStages=zeros(4,numel(four));
    for j=1:numel(four),rows.lowerStages(:,j)=z.stages{four(j)}(1:4);end
    info.paperStageValues=rows.lowerStages;
    info.paperCurrentH=z.h(:).';info.currentH=z.h(:);
    info.paperAllStages=z.stages;info.paperConstraintDegree=deg; % cable entry is stage-count index; physical degree separately below
    info.paperAngleFinalRelativeDegree=[1;3]; % generic degree of BQ/E to w, not stage count
    info.paperAngleStageCount=[2;3];
    info.paperAllLowerStages=z.lower;info.paperPlanePlan=z.plan;
    info.paperPlaneMethod=char(o.mode);info.constraintNames=z.names;
    info.paperFourthOrderIndices=four;
    info.paperControlEffect=z.A;info.paperAffineError=NaN; % analytic coefficient, no online probe
    info.paperLowerStagesValid=rows.lowerStagesValid;
    info.groundActive=o.groundEnabled && any(startsWith(z.names,'GROUND_'));
    info.paperGeometry=z.geometry; % exact evaluated shapes; renderer reads this logged record
    info.paperCurrentTensionN=z.tensionN;
    info.paperTautModelAtStart=z.tensionN>0; % diagnostic, not interval certificate
    info.paperGroundEntryValid=true;
    gi=find(startsWith(z.names,'GROUND_'));
    if ~isempty(gi),info.paperGroundEntryValid=all(cellfun(@(v)all(v(1:end-1)>=0),z.stages(gi)));end
    info.stageValues=[rows.lowerStages;z.b(four).'];
    % Never discard a hard row because a lower stage is negative.
    % Recovery candidates remain explicitly uncertified, including ground.
    % REV69: same objective center for nominal, constrained QP and fallback.
    wNom=[nuNom;raw(2:3)];
    info.nominalBarrierResiduals=rows.barrierBias+rows.barrierInfluence*wNom;
    info.paperInputLower=lo;info.paperInputUpper=hi;
    info.nominalFeasible=rows.lowerStagesValid && ...
        all(wNom >= lo) && ...
        all(wNom <= hi) && ...
        all(rows.barrierBias+rows.barrierInfluence*wNom>=-1e-9);
    S=cfg.paperControlScale(:);
    if any(S<=0) || any(~isfinite(S))
        info.status='INVALID_CONTROL_SCALE';info.elapsedMs=1000*toc(start);return;
    end
    % Strictly convex normalized box-QP in z=S^-1*w (three variables).
    B=rows.barrierInfluence; bias=rows.barrierBias;
    Az=-bsxfun(@times,B,S.'); bz=bias;
    if ~isempty(bz)
        rowScale=max([abs(bz),max(abs(Az),[],2), ...
                     1e-9*ones(size(bz))],[],2);
        Az=bsxfun(@rdivide,Az,rowScale);
        bz=bz./rowScale;
    end
    zNom=wNom./S;
    zlo=lo./S;zhi=hi./S;
    zbox=min(max(zNom,zlo),zhi);
    if angleSD124
        [w124,ok124,qp124,nom124,~,d124]=angleHook169(z,aa124);
        info.paperAngleSDStatus=d124.status;
        if isDirect169(),info.paperAngleSDMode='BODY_DIRECT_BQ_CABLE_BERNSTEIN';info.paperAngleSDStageLabels={{'BQ','FQ_SAMPLE_ONLY'},{'E','PSI','HOLD_ROW'}};info.proofScope='Ideal-model BQ hold and cable Bernstein; FQ at sample only; other interval/recursive safety NOT certified';end
        info.paperAngleSDPoint=d124.fastPoint;
        info.paperAngleSDBoundCalls=d124.boundCalls;
        info.paperAngleSDIntervalCalls=d124.intervalCalls;
        info.paperAngleSDMin=[d124.v(2);d124.v(1)]; % body FQ, cable Psi hold lower bounds
        info.paperAngleSDInitialOK=d124.angleInitialOK;
        info.paperAngleSDQPMs=qp124;
        info.paperAngleSDProofMs=d124.ms;
        info.paperCableAngleRows=d124.cableRows;
        info.paperCableAngleRowsKept=d124.cableRowsKept;
        info.paperCableAnglePsiLower=d124.cablePsiLB;
        info.paperCableAngleTerminalLower=d124.cableTerminalLB;
        info.paperCableAngleELower=d124.cableELB;
        info.paperCableAnglePruneMs=d124.pruneMs;
        info.paperCableAngleSolverFlag=d124.solverFlag;
        info.solverUsed=d124.iter>0;
        info.nominalFeasible=nom124;
        if ~ok124
            info.status=['PAPER_ANGLE_SD_' d124.status];info.solverExitflag=-2;
            info.elapsedMs=1000*toc(start);return;
        end
        z=w124./S;exitflag=1;
    elseif isempty(bz)||all(bias+B*(S.*zbox)>=0)
        z=zbox;exitflag=1;
    elseif numel(bz)==1
        % Whiten the diagonal objective for the existing one-row solver.
        D=sqrt(W);
        [zz,exitflag]=one_row_box_qp(bz,-Az./D.',D.*zNom,D.*zlo,D.*zhi);
        if isempty(zz),z=[];else,z=zz./D;end
    elseif exist('quadprog','file')==2 || exist('quadprog','file')==6
        persistent qopts
        if isempty(qopts),qopts=optimoptions('quadprog','Display','off');end
        info.solverUsed=true;
        [z,~,exitflag]=quadprog(diag(W),-W.*zNom,Az,bz,[],[], ...
            zlo,zhi,[],qopts);
    else
        info.status='MULTI_OBSTACLE_QUADPROG_REQUIRED';info.elapsedMs=1000*toc(start);return;
    end
    info.solverExitflag=exitflag;
    if isempty(z) || exitflag<=0 || any(~isfinite(z(:)))
        info.status='PAPER_QP_INFEASIBLE';info.elapsedMs=1000*toc(start);return;
    end
    % Round-off after scaling must not escape certified actuator box.
    w=min(hi,max(lo,S.*z(:)));
    if angleSD124,w=w124;end % preserve the very input that was certified
    if any(~isfinite(w)) || ...
         any(bias+B*w < -1e-7)
        info.status='QP_RESIDUAL_FAILED';info.elapsedMs=1000*toc(start);return;
    end
    nu=w(1);
    Tend=T0+dt*q0+0.5*dt^2*nu;
    qEnd=q0+dt*nu;
    if any(~isfinite([Tend,qEnd])) || ...
        Tend<cfg.paperThrustBounds(1)-1e-8 || ...
        Tend>cfg.paperThrustBounds(2)+1e-8
        info.status='EXTENDED_UPDATE_OUT_OF_BOUNDS';info.elapsedMs=1000*toc(start);return;
    end
    u=[T0;w(2:3);tauZ]; % T applied at START; plant varies it inside dt.
    info.paperNu=nu;
    info.paperThrustEnd=Tend;
    info.paperRateEnd=qEnd;
    info.paperViabilityAtEnd=[Tend+dt*qEnd/2-cfg.paperThrustBounds(1);cfg.paperThrustBounds(2)-Tend-dt*qEnd/2];
    if ~CBF_REAL_D2T_INPUT_KERNEL(T0,q0,dt,cfg.paperThrustBounds,nu)
        info.status='INTERNAL_VIABILITY_RESIDUAL_FAILED';info.elapsedMs=1000*toc(start);return;
    end
    info.paperHOCBFResidual=bias+B*w;
    info.barrierResiduals=info.paperHOCBFResidual;
    info.stageValues=[rows.lowerStages;info.paperHOCBFResidual(four).'];
    for j=1:numel(info.paperAllStages),info.paperAllStages{j}(end)=info.paperHOCBFResidual(j);end
    % Preserve the violated lower stages in diagnostics even when the QP
    % finds a feasible psi4 control and that control is applied.
    info.maxViolation=max([0;-info.paperHOCBFResidual(:);-info.paperAllLowerStages(:)]);
    info.input=u;
    info.paperHold=struct('active',true,'T0',T0,'q0',q0, ...
        'nu',nu,'dt',dt,'Tend',Tend,'qEnd',qEnd);
    info.success=true;
    info.modified=norm([Tend;w(2:3)]-raw(1:3),inf)>1e-9;
    if angleSD124
        info.paperAngleSDCertified=true; % conditional ideal-model hold proof, not global flight guarantee
    end
    if rows.lowerStagesValid
        info.status='PAPER_CT_QP_FEASIBLE_SAMPLED_UNCERTIFIED';
    else
        info.status='PAPER_CT_QP_RECOVERY_LOWER_STAGE_NEGATIVE_UNCERTIFIED';
    end
    if angleSD124
        if rows.lowerStagesValid
            info.status='PAPER_ANGLE_SD_HOLD_OK_OTHER_SAMPLED_UNCERTIFIED';if isDirect169(),info.status='PAPER_BODY_DIRECT_BQ_HOLD_OK_OTHER_SAMPLED_UNCERTIFIED';end
        else
            info.status='PAPER_ANGLE_SD_HOLD_OK_OTHER_LOWER_NEGATIVE_UNCERTIFIED';if isDirect169(),info.status='PAPER_BODY_DIRECT_BQ_HOLD_OK_OTHER_LOWER_NEGATIVE_UNCERTIFIED';end
        end
    end
catch ME
    info.status='PAPER_EVALUATION_ERROR';
    info.errorIdentifier=ME.identifier;
    info.errorMessage=ME.message;
end
info.elapsedMs=1000*toc(start);
end

function margin=cable_margin(halfL,a,b)
c=a*a-b*b;t=[0,1];
if c>halfL*halfL
    sq=halfL*halfL*b*b/(c*(c-halfL*halfL));
    if sq>0 && sq<1,t(end+1)=sqrt(sq);end
end
margin=min(sqrt(b*b+c*t.^2)-halfL*t);
end

function [z,exitflag]=one_row_box_qp(b,a,desired,lo,hi)
% Exact 3-var isotropic box QP with one affine safety halfspace.
% Constraint b+a'*z>=0; objective 0.5*||z-desired||^2.
a=a(:);lo=lo(:);hi=hi(:);desired=desired(:);
z=min(max(desired,lo),hi);exitflag=1;
if b+a.'*z>=-1e-10,return;end
best=lo.*(a<0)+hi.*(a>=0);
if b+a.'*best<-1e-9 || norm(a)<1e-13
    z=[];exitflag=-1;return;
end
L=0;H=1;
for it=1:96
    zh=min(max(desired+H*a,lo),hi);
    if b+a.'*zh>=0,break;end
    H=2*H;
end
for it=1:64
    mid=(L+H)/2;
    zm=min(max(desired+mid*a,lo),hi);
    if b+a.'*zm>=0,H=mid;else,L=mid;end
end
z=min(max(desired+H*a,lo),hi);
if b+a.'*z<-1e-8,z=[];exitflag=-1;end
end


function [u,fb]=paper_bounded_continuation(cfg,raw,dt)
% Actuator-only fallback; no fake rate reset, no CBF claim.
raw=double(raw(:));B=cfg.paperThrustBounds(:);tb=cfg.paperTorqueBounds;
assert(numel(B)==2&&all(isfinite(B))&&B(1)>=0&&B(2)<=20&&B(2)>B(1),'CBF60:PhysicalBox','Invalid thrust bounds');
assert(isequal(size(tb),[3,2])&&all(isfinite(tb(:)))&&all(tb(:,1)>=-1)&&all(tb(:,2)<=1)&&all(tb(:,1)<tb(:,2)),'CBF60:PhysicalBox','Invalid torque bounds');
state=cfg.paperThrustState;
if state.initialized,T0=double(state.T);q0=double(state.q);else,T0=min(B(2),max(B(1),raw(1)));q0=0;end
K=CBF_REAL_D2T_INPUT_KERNEL(T0,q0,dt,B);
if ~K.ok,error('CBF60:NoActuatorContinuation','Cannot certify actuator continuation: %s',K.status);end
[nuNom,~,~,~]=thrust_objective69(cfg,T0,q0,raw(1),dt);
nu=min(K.nu(2),max(K.nu(1),nuNom));
Tend=T0+dt*q0+.5*dt^2*nu;qEnd=q0+dt*nu;
if ~CBF_REAL_D2T_INPUT_KERNEL(T0,q0,dt,B,nu)
    % Try the mathematical stopping input, not an unmodelled reset.
    nu=K.stop;Tend=T0+dt*q0+.5*dt^2*nu;qEnd=q0+dt*nu;
    if ~CBF_REAL_D2T_INPUT_KERNEL(T0,q0,dt,B,nu),error('CBF60:NoRoundedContinuation','No certified rounded continuation');end
end
u=[T0;min(tb(:,2),max(tb(:,1),raw(2:4)))];
fb=struct('status','ACTUATOR_ONLY_CONTINUE_UNCERTIFIED','success',false, ...
    'paperThrust0',T0,'paperRate0',q0,'paperNu',nu,'paperThrustEnd',Tend,'paperRateEnd',qEnd, ...
    'rateReset',false,'rateResetReason','','paperHold',struct('active',true,'T0',T0,'q0',q0, ...
    'nu',nu,'dt',dt,'Tend',Tend,'qEnd',qEnd));
end
function [nu,W,Tref,rho]=thrust_objective69(cfg,T,q,rawT,H)
% REV67 SOFT_R1: J proportional to ((Tend-Tref)^2+rho*(H*qEnd)^2)
% with original nu normalization S(1) and original relative torque weights.
rho=1;
if isfield(cfg,'paperThrustRateRho'),rho=double(cfg.paperThrustRateRho);end
validateattributes(rho,{'numeric'},{'scalar','real','finite','nonnegative'});
Tref=rawT;
if rho>0,Tref=min(cfg.paperThrustBounds(2),max(cfg.paperThrustBounds(1),rawT));end
nu=(2*(Tref-T-H*q)-4*rho*H*q)/((1+4*rho)*H^2);
W=[1+4*rho;1;1];
assert(all(isfinite([nu;W])),'CBF69:ObjectiveNonfinite');
end
function report=paper_viability_selftest()
report=CBF_REAL_D2T_REV60_SELFTEST();
end
function report=paper_continuation_selftest()
report=CBF_REAL_D2T_REV60_SELFTEST();
end


function [z,ord]=project122(A,b,lo,hi,z0,W)
% Exact real-arithmetic KKT candidate for weighted Euclidean projection.
% Box faces included as halfspaces. A,b already row-scaled. No optimizer
% call. At most four two-row candidates; return failure for normal QP.
z=nan(3,1);ord=0;W=W(:);sw=sqrt(W);zb=min(hi,max(lo,z0));
if all(A*zb+b>=-1e-10),z=zb;ord=1;return;end
G=[A;eye(3);-eye(3)];d=[b;-lo;hi];
G=G./sw.';d=d+[A;eye(3);-eye(3)]*z0;
n=sqrt(sum(G.^2,2));valid=n>0;
if any(~valid&d< -1e-10),return;end
G=G(valid,:)./n(valid);d=d(valid)./n(valid);
[v,j]=max(-d);if isempty(v)||v<=0,return;end
p=v*G(j,:).';[yes,zz]=projectcheck122(p,z0,sw,A,b,lo,hi);
if yes,z=zz;ord=2;return;end
% Any pair with positive multipliers and feasible full solution satisfies KKT.
viol=-(G*p+d);viol(j)=-inf;[~,ix]=sort(viol,'descend');
for k=1:min(4,numel(ix))
 i=ix(k);if viol(i)<=0,break;end
 B=G([j,i],:);Gram=B*B.';if rcond(Gram)<1e-12,continue;end
 lam=Gram\(-d([j,i]));if any(lam<0),continue;end
 p=B.'*lam;[yes,zz]=projectcheck122(p,z0,sw,A,b,lo,hi);
 if yes,z=zz;ord=3;return;end
end
end

function [yes,z]=projectcheck122(p,z0,sw,A,b,lo,hi)
z=z0+p./sw;tol=32*eps(max(1,max(abs([lo;hi;z]))));
yes=all(isfinite(z))&&all(z>=lo-tol&z<=hi+tol);
if yes,z=min(hi,max(lo,z));yes=all(A*z+b>=-1e-10);end
end

function [z,flag]=centered_qp(A,b,lo,hi,z0,W,anchor,opt)
% z=anchor+D.*x, anchor is the physical box projection. Bijective on box,
% including fixed coordinates via D=1 and xlo=xhi=0. Original objective
% is exactly reproduced up to an additive constant and positive scale.
D=max(anchor-lo,hi-anchor);D(D==0)=1;
xl=(lo-anchor)./D;xh=(hi-anchor)./D;
C=A.*D.';d=b+A*anchor;
rs=max([sum(abs(C),2),abs(d),realmin*ones(size(d))],[],2);
C=C./rs;d=d./rs;
q=W.*D.^2;f=W.*D.*(anchor-z0);os=max([q;abs(f);realmin]);
[x,~,flag]=quadprog(diag(q/os),f/os,-C,d,[],[],xl,xh,[],opt);
if numel(x)~=numel(anchor)||any(~isfinite(x)),z=nan(size(anchor));else,z=anchor+D.*x;end
end


% ---- REV169 research additions (test-local only) ----
function v=relativeExcess169(e,c)
% Relative speed excess, no global flight-speed bound. Continuous radial
% feedback in the transverse subspace (all axes when reference stops).
r=norm(e);v=zeros(3,1);if r>c,v=(1-c/r)*e;end
end

function [beta,grad]=signedBern169(t,w)
% BQ(s) >= B0 + s*Bdot0 + s^2*C for 0<=s<=H.
% The degree-2 Bernstein coefficients below certify that polynomial.
% Full-box angular bounds O, Od, Odd are derived from rotational energy.
% |R33'''| <= O^3+3*O*Od+Odd; omega Taylor remainder <= Odd*s^2/2.
% Squared XY angular speed error <= K*s^2, with the K below.
om=t.om;H=t.H;J=t.J;c=t.cQ;R=t.R;e=[0;0;1];
od=[w(2:3);t.tz]./J+t.g.*om([2 3 1]).*om([3 1 2]);
D=[zeros(3,1),[1/J(1);0;0],[0;1/J(2);0]];
rd=R(3,:)*cross(om,e);rdd=R(3,:)*(cross(om,cross(om,e))+cross(od,e));
B0=R(3,3)-cos(t.limit)-c*dot(om(1:2),om(1:2));
Bd=rd-2*c*dot(om(1:2),od(1:2));
K=t.Odd*(norm(om(1:2))+H*t.Od)+.25*H^2*t.Odd^2;
M3=t.O^3+3*t.O*t.Od+t.Odd;
C=.5*rdd-c*(dot(od(1:2),od(1:2))+K)-H*M3/6;
% Practical roundoff padding, not validated interval arithmetic.
beta=[B0;B0+.5*H*Bd;B0+H*Bd+H^2*C]-1e-11;
gd=-2*c*om(1:2).'*D(1:2,:);gc=.5*R(3,:)*[cross(D(:,1),e),cross(D(:,2),e),cross(D(:,3),e)]-2*c*od(1:2).'*D(1:2,:);
grad=[zeros(1,3);.5*H*gd;H*gd+H^2*gc];
end

function t=signedTube169(a,t)
J=t.J;tm=[max(abs(a.lo(2:3)),abs(a.hi(2:3)));abs(a.tz)];
t.Od=norm(tm./J)+norm(t.g)*t.O^2/2;t.Od=t.Od+128*eps(max(1,t.Od));
t.R=rot169(a.y(1:4));
end

function [w,ok,qp,nom,res,d,extra]=signedSolve169(r,a,d0,extra,maxIt)
if nargin<5,maxIt=6;end
% Only additional candidate certificate. Every original sample/cable row
% retained. Tangents to concave Bernstein conditions are necessary cuts.
% Full actuator box at every solve; success ONLY after direct certificate
% and original-row verification. Max 6 QPs; failure is NOT an infeasibility proof.
start=tic;qp=0;w=nan(3,1);ok=false;nom=false;res=NaN;d=d0;d.status='SIGNED_BQ_NOT_CERTIFIED';d.iter=0;d.fastPoint=false;
[A,b,m]=rows169(r,a);L=r.cableHold;keep=m.nb+m.nc;A=A(1:keep,:);b=b(1:keep);S=a.S(:);lo=a.lo(:)./S;hi=a.hi(:)./S;z0=a.wn(:)./S;anchor=min(hi,max(lo,z0));
if ~m.tube.enabled||~d0.angleInitialOK,d.ms=1000*toc(start);return;end
t=signedTube169(a,m.tube);[bt,~]=signedBern169(t,S.*anchor);
if bt(1)<0,d.ms=1000*toc(start);return;end
persistent opt;if isempty(opt),opt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-12,'OptimalityTolerance',1e-10);end
z=anchor;flag=1;
for it=0:maxIt
 if numel(z)~=3||any(~isfinite(z)),break;end
 z=min(hi,max(lo,z(:)));ww=min(a.hi(:),max(a.lo(:),S.*z));z=ww./S;
 [bt,G]=signedBern169(t,ww);rr=b+A*z;base=r.b(:)+r.A*ww;
 cableOK=isempty(L)||all(L.b(:)+L.A*ww>=5e-8*L.scale(:));
 if all(bt>=0)&&all(rr>=-1e-9)&&all(base>=-1e-7)&&all(base>=-1e-8*m.scale)&&cableOK
  w=ww;ok=true;nom=all(r.lower>=-1e-10)&&isequal(w,a.wn(:));res=min(rr);d.status='CERT_SIGNED_BQ_BERNSTEIN';d.solverFlag=flag;
  d.v(2)=min(bt);d.v(5)=a.hi(1)-a.lo(1);extra(1)=min(bt);extra(2)=r.b(m.j)+r.A(m.j,:)*ww;extra(3)=minOrNaN169(rr(1:m.nb));extra(4)=minOrNaN169(rr(m.nb+(1:m.nc)));extra(5)=m.bodyRows;
  if ~isempty(L),cc=L.b(:)+L.A*w;d.cablePsiLB=min([L.psi0;cc(L.psiMask)]);d.cableTerminalLB=min(cc(~L.psiMask));d.cableELB=L.B0*exp(-8*a.H);d.v(1)=d.cablePsiLB;end
  vv=d.v(1:2);vv=vv(isfinite(vv));d.v(6)=min(vv);d.fastPoint=it==0;break;
 end
 if it==maxIt,break;end
 for j=2:3
  if bt(j)<1e-9
   gg=G(j,:).*S.';bb=bt(j)-gg*z-1e-10;sc=max([abs(bb),abs(gg),1e-12]);A=[A;gg/sc];b=[b;bb/sc]; %#ok<AGROW>
  end
 end
 if any(b+sum(max(A.*lo.',A.*hi.'),2)<-1e-10),break;end
 [z,ord]=project122(A,b,lo,hi,z0,a.W(:));
 if ord==0,tt=tic;use=any(A~=0,2);[z,flag]=centered_qp(A(use,:),b(use),lo,hi,z0,a.W(:),anchor,opt);qp=qp+1000*toc(tt);d.iter=d.iter+1;end
end
d.ms=max(0,1000*toc(start)-qp);
end

function [w,d]=refinedAuto169(r,a,oldW)
% All uncontrollable constant rows, including a=0,b=-1 diagnostic markers,
% are logged separately. They cannot guide the variable-input optimization.
% Use the original normalized row scales. Finite, explicitly feasible LP
% slack upper bound and centered full-box coordinates improve conditioning.
start=tic;[A,b]=rows169(r,a);S=a.S(:);lo=a.lo(:)./S;hi=a.hi(:)./S;constant=~any(A~=0,2);
d=struct('slack',NaN,'oldMin',NaN,'newMin',NaN,'flag',NaN,'ms',NaN,'why',"REFINED_NO_CANDIDATE",'constantCount',sum(constant),'constantMin',minOrNaN169(b(constant)),'unproven',0);w=[];
A=A(~constant,:);b=b(~constant);J=a.P.J(:);om=a.y(5:7);om=om(:);tau=cross(om,J.*om)-J.*om/a.H;
target=[-a.y(21)/a.H;tau(1:2)]./S;anchor=min(hi,max(lo,target));old=min(hi,max(lo,oldW(:)./S));mid=lo+(hi-lo)/2;
d.oldMin=minOrNaN169(b+A*old);
% Explicit candidates also guarantee a feasible LP slack bound. They are
% not called optimal if the LP fails. Tie-break in favor of rate arrest.
corners=zeros(3,8);for k=0:7,mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end;corners(:,k+1)=lo+mask.*(hi-lo);end
candidates=[anchor,old,mid,corners];viol=max([zeros(1,size(candidates,2));-(A*candidates+b)],[],1);[sl,k]=min(viol);zz=candidates(:,k);d.slack=sl;
persistent lpopt qpopt
if isempty(lpopt),lpopt=optimoptions('linprog','Display','none');qpopt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-12,'OptimalityTolerance',1e-10);end
if ~isempty(b)&&sl>1e-10
 D=max(anchor-lo,hi-anchor);D(D==0)=1;xl=(lo-anchor)./D;xh=(hi-anchor)./D;C=A.*D.';bb=b+A*anchor;
 upper=sl+1e-8*(1+sl);
 try
  [x,~,flag]=linprog([0;0;0;1],[-C,-ones(size(b))],bb,[],[],[xl;0],[xh;upper],lpopt);d.flag=flag;
  if flag>0&&numel(x)==4&&all(isfinite(x))
   z=min(hi,max(lo,anchor+D.*x(1:3)));snew=max([0;-(A*z+b)]);tol=1e-8*(1+sl);
   if snew<=sl+tol&&snew<=max(0,x(4))+tol,zz=z;sl=snew;else,d.unproven=1;end
  else,d.unproven=1;end
 catch,d.flag=-99;d.unproven=1;end
else,d.flag=1;end
% A candidate with zero slack is globally minimal; otherwise only a
% successful LP with verified residual establishes its reported optimum.
tol=1e-8*(1+sl);
if isempty(b)||all(A*anchor+b>=-sl-tol),zz=anchor;
else
 try
  [z,~]=centered_qp(A,b+sl+tol,lo,hi,target,a.W(:),anchor,qpopt);
  if numel(z)==3&&all(isfinite(z)),z=min(hi,max(lo,z(:)));if all(A*z+b>=-sl-2*tol),zz=z;end,end
 catch
  % Keep already verified explicit/LP candidate.
 end
end
w=min(a.hi(:),max(a.lo(:),S.*zz));d.newMin=minOrNaN169(b+A*(w./S));d.slack=sl;
if any(~isfinite(w))||any(A*(w./S)+b<-sl-3*tol),w=[];d.why="REFINED_RESIDUAL_REJECT";
elseif d.unproven,d.why="REFINED_EXPLICIT_CANDIDATE_UNCERTIFIED";else,d.why="REFINED_MINIMAX_UNCERTIFIED";end
d.ms=1000*toc(start);
end

function n=latestSnapshot169(inputZip,work,data)
n=0;R={};if ~isfile(inputZip),writeText152(fullfile(data,'REV167_SNAPSHOT_SKIPPED.txt'),['Missing ',inputZip]);return;end
zf=java.util.zip.ZipFile(java.io.File(char(inputZip)));closeZip=onCleanup(@()zf.close()); %#ok<NASGU>
entries=zf.entries();while entries.hasMoreElements(),ent=entries.nextElement();name=char(ent.getName());
 if ~endsWith(name,'/FIRST_CBF_FAILURE.mat')||~contains(name,'_COMBINED/'),continue;end
 file=fullfile(work,'latest_snapshot.mat');if isfile(file),delete(file);end
 try
  stream=zf.getInputStream(ent);cl=onCleanup(@()stream.close());jf=java.io.File(file);java.nio.file.Files.copy(stream,jf.toPath(),javaArray('java.nio.file.CopyOption',0));clear cl
  v=load(file,'firstFailure');f=v.firstFailure;if isempty(f.policyContext),continue;end;r=f.policyContext.r;a=f.policyContext.a;
  [~,oldOK,~,~,~,d,ex]=direct169(r,a);[w,ok,qp,~,~,sd,sx]=signedSolve169(r,a,d,ex);
  dense=NaN;if ok,[dense,~]=bodySample169(a,w);assert(dense+1e-8>=sx(1),'REV169:SignedBoundFalsified');end
  old=[f.diagnostics.paperNu;f.applied(2:3)];[~,fa]=auto169(r,a);[wf,fb]=refinedAuto169(r,a,old);Tend=NaN;qend=NaN;
  if ~isempty(wf),Tend=a.y(20)+a.H*a.y(21)+.5*a.H^2*wf(1);qend=a.y(21)+a.H*wf(1);end
  R(end+1,:)={string(name),f.time,oldOK,string(d.status),ok,string(sd.status),sx(1),dense,qp+sd.ms,fa.slack,fb.slack,fb.constantCount,fb.constantMin,fb.flag,fb.unproven,Tend,qend,string(fb.why)};n=n+1; %#ok<AGROW>
 catch ME,writeText152(fullfile(data,['REV167_SNAPSHOT_ERROR_',num2str(n+1),'.txt']),getReport(ME,'extended','hyperlinks','off'));end
end
if ~isempty(R),writetable(cell2table(R,'VariableNames',{'file','time','oldOK','oldStatus','signedOK','signedStatus','signedBQBound','denseBQMin','signedMs','oldSlack','refinedSlack','constantRows','constantMin','LPFlag','LPUnproven','Tend','qEnd','fallbackStatus'}),fullfile(data,'REV167_SNAPSHOT_AUDIT.csv'));end
end

function selftest169next(data)
% Random full-box angular trajectories, including arbitrary azimuth and
% near-boundary attitudes. Independent dense RK witnesses, not proof.
rng(169,'twister');c=CBF_REAL_D2T_ANGLE_ROWS('config');N=100;maxerr=-inf;cert=0;gradErr=0;
for k=1:N
 a=struct('y',[1;0;0;0;randn(3,1)*2;zeros(12,1);8;0],'P',struct('J',[.02237568;.02985236;.0480374]),'H',.025,'tz',2*rand-1,'lo',[-1000;-1;-1],'hi',[1000;1;1],'o',struct('bodyDeg',40));
 axis=randn(3,1);axis=axis/norm(axis);th=deg2rad(45)*rand;a.y(1:4)=[cos(th/2);axis*sin(th/2)];[~,~,t]=bodyRows169(a,c,true);t=signedTube169(a,t);w=a.lo+rand(3,1).*(a.hi-a.lo);
 [beta,G]=signedBern169(t,w);[mn,~]=bodySample169(a,w);maxerr=max(maxerr,min(beta)-mn);assert(min(beta)<=mn+1e-8,'REV169:SignedWitness');cert=cert+double(all(beta>=0));
 for j=2:3,h=1e-5;dw=zeros(3,1);dw(j)=h;bp=signedBern169(t,w+dw);bm=signedBern169(t,w-dw);gradErr=max(gradErr,norm((bp-bm)/(2*h)-G(:,j),inf));end
end
assert(gradErr<1e-7,'REV169:Gradient');err=0;minDiss=inf;
for k=1:1000,e=randn(3,1)*rand*5;[Q,~]=qr(randn(3));v=relativeExcess169(e,.35);err=max(err,norm(relativeExcess169(Q*e,.35)-Q*v));minDiss=min(minDiss,e.'*v);end
assert(err<1e-12&&minDiss>=-1e-12,'REV169:RelativeRotation');
writetable(table(N,cert,maxerr,gradErr,err,minDiss,'VariableNames',{'denseWitnesses','certifiedWitnesses','maxBoundMinusDense','maxGradientError','relativeRotationError','minDissipation'}),fullfile(data,'REV169_SELFTEST.csv'));
end

function motionCoverage169(D,folder,H,o)
% Distinguish moving-reference physical stall, stopped goal and blocked
% off-goal low speed. No artificial injected stall; report NOT_EXERCISED.
active=D.phase~="NOMINAL";moving=D.referenceSpeed>=o.fullDirectionSpeed;slow=D.actualSpeed<=o.stallSpeed;off=D.originalPError>.005;blocked=D.returnGeometryBlocked==1;
mask=moving&slow&off&active;stall=moving&slow&off&blocked&active;stop=~moving&slow&off&active;nom=~moving&slow&~off&~active;
longest=0;count=0;for k=1:numel(mask),if mask(k),count=count+1;longest=max(longest,count);else,count=0;end,end
coverage="NOT_EXERCISED_SUSTAINED";if longest*H>=o.stallTime,coverage="EXERCISED_SUSTAINED";end
writetable(table(sum(mask),sum(stall),sum(stop),sum(nom),longest*H,sum(moving&D.stallStart==1),coverage,max(D.actualSpeed),max(D.originalPError), ...
 'VariableNames',{'movingRefLowActualOffGoalCycles','movingRefBlockedLowActualCycles','lowRefLowActualOffGoalCycles','lowRefOnGoalNominalCycles','longestMovingRefLowActualSeconds','movingRefStallStarts','movingRefStallCoverage','maxLoadSpeed','maxOriginalPositionError'}),fullfile(folder,'MOVING_STALL_COVERAGE.csv'));
end

function cases=validateCases169(cases,existing)
assert(isstruct(cases)&&all(isfield(cases,{'name','points','scene','duration','route','speed'})),'REV169:CustomCaseFields');
assert(numel(fieldnames(cases))==6,'REV169:CustomCaseFields');cases=orderfields(cases,{'name','points','scene','duration','route','speed'});cases=reshape(cases,1,[]);
for k=1:numel(cases),C=cases(k);C.name=char(C.name);C.scene=char(C.scene);C.route=char(C.route);
 assert(~isempty(regexp(C.name,'^[A-Za-z0-9_]+$','once'))&&~any(strcmp(C.name,existing)),'REV169:CaseName');existing{end+1}=C.name; %#ok<AGROW>
 assert(any(strcmp(C.scene,{'FULL','A_ONLY','E_ONLY','CLEAR_MEMORY'}))&&any(strcmp(C.route,{'STRAIGHT','WAYPOINT','STATIONARY'})),'REV169:CaseType');
 assert(isnumeric(C.points)&&size(C.points,2)==3&&size(C.points,1)>=2&&all(isfinite(C.points(:)))&&all(C.points(:,3)>2),'REV169:CasePoints');
 if ~strcmp(C.route,'WAYPOINT'),assert(size(C.points,1)==2,'REV169:TwoEndpoints');end
 assert(isscalar(C.duration)&&isfinite(C.duration)&&C.duration>=.025&&abs(C.duration/.025-round(C.duration/.025))<1e-7,'REV169:CaseDuration');
 assert(isscalar(C.speed)&&isfinite(C.speed)&&((strcmp(C.route,'STATIONARY')&&C.speed==0)||(~strcmp(C.route,'STATIONARY')&&C.speed>0)),'REV169:CaseSpeed');cases(k)=C;
end
end

function fallbackSelftest169(data)
% Mutation: a constant diagnostic row must not change the variable solution.
% Exercise fixed thrust-coordinate and unavoidable contradictory rows.
a=struct('y',[1;0;0;0;zeros(15,1);8;0],'P',struct('J',[.02237568;.02985236;.0480374]),'H',.025,'tz',0,'lo',[0;-1;-1],'hi',[0;1;1],'S',[100;.42725;.57001],'W',ones(3,1),'wn',zeros(3,1),'o',struct('bodyDeg',40));
r=struct();r.A=[0 1 0;0 -1 0];r.b=[-.5;-.5];r.names={'TEST_POS','TEST_NEG'};r.cableHold=[];
[w,d]=refinedAuto169(r,a,zeros(3,1));assert(numel(w)==3&&abs(w(2))<1e-6&&abs(d.slack-1)<1e-7,'REV169:ContradictoryRows');
r.A=[0 1 0];r.b=-.5;r.names={'TEST_POS'};[w0,d0]=refinedAuto169(r,a,zeros(3,1));
r.A=[r.A;0 0 0];r.b=[r.b;-1];r.names={'TEST_POS','TEST_DIAGNOSTIC'};[w1,d1]=refinedAuto169(r,a,zeros(3,1));
assert(numel(w0)==3&&numel(w1)==3&&norm(w0-w1,inf)<1e-7&&w1(2)>=.5-1e-7&&d1.constantCount==1&&d1.constantMin==-1&&d1.slack<1e-7,'REV169:ConstantRowMutation');
writetable(table(d.slack,w0(2),w1(2),d1.constantCount,d1.constantMin,d1.slack,d0.unproven,d1.unproven,'VariableNames',{'contradictorySlack','noMarkerTauX','withMarkerTauX','markerCount','markerMin','controllableSlack','noMarkerUnproven','markerUnproven'}),fullfile(data,'REFINED_FALLBACK_SELFTEST.csv'));
end

% ---- REV171: bounded numerical successor/recovery experiments ----
function [w,C]=rotateCase171(w,C)
th=C.yawRotationDeg;R=obs_rpy_matrix([0 0 th]);C.points=C.points*R.';
for key={'objects','baseObjects','sourceObjects'}
 name=key{1};v=w.(name);for k=1:numel(v),assert(~v(k).isDynamic);v(k).position=v(k).position*R.';v(k).R=R*v(k).R;v(k).rpyDeg(3)=v(k).rpyDeg(3)+th;end;w.(name)=v;
end
for key={'parts','baseParts'}
 name=key{1};v=w.(name);for k=1:numel(v),v(k).center=v(k).center*R.';v(k).R=R*v(k).R;if ~isempty(v(k).vertices),v(k).vertices=v(k).vertices*R.';end;if ~isempty(v(k).H),v(k).H=v(k).H*R.';end;end;w.(name)=v;
end
end

function v=geoTerm171(parts,p,pD,ev,n,w,o)
% Damp only excess relative motion tangent to nearby support normals.
% Local guidance only: not true signed distance, not a braking guarantee.
% All observed nearby normals simultaneously; no prescribed avoidance axis.
v=zeros(3,1);if isempty(parts),return;end
mid=(p+pD)/2;half=(pD-p)/2;N=zeros(3,0);
for k=1:numel(parts)
 q=parts(k);d=mid-q.center(:);r=norm(d);if r<1e-10,return;end;z=d/r;
 if strcmp(q.kind,'ellipsoid'),sup=norm(q.params.axes(:).*(q.R.'*z));elseif strcmp(q.kind,'sphere'),sup=q.params.radius;else,return;end
 gap=r-sup-abs(dot(z,half));
 if gap<=o.margin+o.forwardLook,N(:,end+1)=z;end %#ok<AGROW>
end
if isempty(N),return;end
[U,~,~]=svd(N,'econ');r=sum(svd(N)>1e-9);P=eye(3)-U(:,1:r)*U(:,1:r).';
% Include nominal longitudinal axis when well-defined to avoid changing its progress.
% Project again jointly, not sequentially, to keep every normal orthogonal.
if w>=1-1e-12,[U,~,~]=svd([N,n],'econ');r=sum(svd([N,n])>1e-9);P=eye(3)-U(:,1:r)*U(:,1:r).';end
v=relativeExcess169(P*ev,o.crossReturnCap);
end

function w=arrest171(a)
J=a.P.J(:);om=a.y(5:7);tau=cross(om,J.*om)-J.*om/a.H;
w=min(a.hi(:),max(a.lo(:),[-a.y(21)/a.H;tau(1:2)]));
end

function dy=rhs171(y,w,tz,P)
% Exact first-order equations of the installed D2T_JET rhs_taylor(k=0).
% No simplified fourth-order translational model.
q=y(1:4);om=y(5:7);v=y(11:13);d=y(14:16);ol=y(17:19);T=y(20);R=rot169(q);b=R(:,3);dv=cross(ol,d);
acc=(T*dot(d,b)-P.m*P.cableL*dot(dv,dv))*d/(P.m+P.mL)-[0;0;P.gravity];
if isfield(P,'dstx'),acc(1)=acc(1)+P.dstx;end;if isfield(P,'dsty'),acc(2)=acc(2)+P.dsty;end
J=P.J(:);dy=[rotRhs169([q;om],J,[w(2:3);tz]);v;acc;dv;-T*cross(d,b)/(P.m*P.cableL);y(21);w(1)];
end
function y=flow171(a,w,n)
y=a.y;h=a.H/n;
for k=1:n
 k1=rhs171(y,w,a.tz,a.P);k2=rhs171(y+h*k1/2,w,a.tz,a.P);k3=rhs171(y+h*k2/2,w,a.tz,a.P);k4=rhs171(y+h*k3,w,a.tz,a.P);y=y+h*(k1+2*k2+2*k3+k4)/6;
end
if any(~isfinite(y))||max(abs([norm(y(1:4))-1;norm(y(14:16))-1]))>1e-5,error('REV171:FlowDomain');end
y(1:4)=y(1:4)/norm(y(1:4));y(14:16)=y(14:16)/norm(y(14:16));
y(20)=a.y(20)+a.H*a.y(21)+.5*a.H^2*w(1);y(21)=a.y(21)+a.H*w(1);
end

function [witness,score,why]=successor171(a,w,doSolve)
% One completed hold; next input independent. Same observed static geometry,
% fixed next yaw chosen equal to current yaw as an existence witness only.
% Numerical flow and sampled rows; no claim of robust successor membership.
witness=false;score=-inf;why="NO_WITNESS";
try
 if numel(w)~=3||any(~isfinite(w))||any(w<a.lo(:)|w>a.hi(:))||~CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,w(1)),why="ACTUATOR_REJECT";return;end
 y=flow171(a,w,2);K=CBF_REAL_D2T_INPUT_KERNEL(y(20),y(21),a.H,a.thrustBounds);if ~K.ok,why="NEXT_THRUST_SET";return;end
 an=a;an.y=y;an.lo(1)=K.nu(1);an.hi(1)=K.nu(2);an.wn=arrest171(an);an.o.angleInput=struct('lo',an.lo,'hi',an.hi,'wn',an.wn);
 r=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),an.tz,an.P,an.G,an.parts,an.o);
 % Explicit dimensionless physical/entry margins. One metre for geometry,
 % hover thrust for tension, BQ/E divided by their upright static margin, psi by
 % 8 times the static cable margin. No raw HOCBF stage-unit mixing.
 j=find(strcmp(r.names,'BODY_TILT'),1);l=r.cableHold;h=r.h(:);keep=~strcmp(r.names,'BODY_TILT')&~strcmp(r.names,'CABLE_TILT');
 sc=[h(keep);r.tensionN/max(1,(a.P.m+a.P.mL)*a.P.gravity)];
 if ~isempty(j),sc=[sc;r.stages{j}(1)/(1-cosd(a.o.bodyDeg))];end
 if ~isempty(l),c=1-cosd(a.o.cableDeg);sc=[sc;l.B0/c;l.psi0/(8*c)];end
 score=min(sc);if ~isfinite(score),score=-inf;return;end
 if ~doSolve,why="ENDPOINT_ONLY";return;end
 if score<0,why="NEXT_ENTRY_NEGATIVE";return;end
 [wnext,witness,~,~,~,dn]=direct169(r,an);why=string(dn.status);
 if witness,witness=CBF_REAL_D2T_INPUT_KERNEL(y(20),y(21),a.H,a.thrustBounds,wnext(1));if ~witness,why="NEXT_ACTUATOR_REJECT";end;end
catch ME,why="ERROR_"+string(ME.identifier);end
end

function [w,ok,qp,nom,res,d,extra,lg]=nextPolicy171(r,a,w,ok,qp,nom,res,d,extra,useLevel)
if nargin<10,useLevel=false;end
% Keep the existing certified normal action unless numerical successor
% evidence suggests trouble. At most 2 current alternative solves; at most
% 2 successor checks. No strict lookahead veto of an already certified action.
lg=[0,0,0,NaN,NaN,0,0];
% Trigger on angle/entry reserve, not route labels. Values are trial risk
% thresholds (quarter of upright BQ/E, and quarter of upright cable Psi).
j=find(strcmp(r.names,'BODY_TILT'),1);L=r.cableHold;risk=~ok;
if ~isempty(j),risk=risk||r.stages{j}(1)<.25*(1-cosd(a.o.bodyDeg));end
if ~isempty(L),c=1-cosd(a.o.cableDeg);risk=risk||L.B0<.25*c||L.psi0<2*c;end
if ok&&isfinite(extra(1)),risk=risk||extra(1)<.25*(1-cosd(a.o.bodyDeg));end
if ~risk,return;end
t=tic;lg(1)=1;oldQP=qp;orig=w;oldOK=ok;oldD=d;oldScore=-inf;oldWitness=false;
if ok,[oldWitness,oldScore]=successor171(a,w,true);lg(2)=1;lg(4)=oldScore;lg(5)=oldScore;lg(3)=oldWitness;if oldWitness,lg(7)=1000*toc(t);d.ms=d.ms+lg(7);return;end;end
% Prefer an arrest-centred current certified action. If the conservative
% direct proof fails, try signed proof from the arrest centre, NOT raw HLC.
an=a;an.wn=arrest171(a);if useLevel,an.wn=level174(a);end;[v,vok,vqp,~,vr,vd,vx]=direct169(r,an);qp=qp+vqp;
if ~vok&&vd.angleInitialOK,[v,vok,vqp,~,vr,vd,vx]=signedSolve169(r,an,vd,vx,2);qp=qp+vqp;end
if vok
 [yes,score]=successor171(a,v,true);lg(2)=lg(2)+1;
 if yes&&( ~oldOK||~oldWitness )&&CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,v(1))
  w=v;ok=true;nom=all(r.lower>=-1e-10)&&isequal(w,a.wn(:));res=vr;d=vd;extra=vx;lg(3)=1;lg(5)=score;lg(6)=1;d.status=[d.status,'|NEXT_NUMERICAL_WITNESS'];if useLevel,d.status=[d.status,'|LEVEL_CENTER174'];end;d.fastPoint=false;
 end
end
% A failed successor search is not proof of impossibility. Preserve current
% certified action when present; otherwise existing fallback will run.
if ~lg(6),w=orig;ok=oldOK;d=oldD;end
lg(7)=1000*toc(t);d.ms=oldD.ms+max(0,lg(7)-(qp-oldQP));d.iter=max(d.iter,double(qp>0));
end

function [w,d,lg]=recovery171(r,a,oldW,useLevel)
if nargin<4,useLevel=false;end
% Failure-only finite comparison. Keep old automatic fallback as a candidate
% (actual legacy behavior), refined controllable rows, and rate arrest.
% Prefer nonnegative worst numerical endpoint entry margin. If negative,
% maximize recovery; if nonnegative, prioritize current controllable row
% violation before extra positive reserve, then rate arrest.
% No certificate or global optimality claim. Every selected hold rechecked.
t=tic;legacy=[];refined=[];d0=struct('slack',NaN,'oldMin',NaN,'newMin',NaN,'flag',NaN,'ms',NaN,'why',"RECOVERY_NO_CANDIDATE");
try,[legacy,d0]=auto169(r,a);catch,end
d=d0;d.constantCount=NaN;d.constantMin=NaN;d.unproven=1;
try,[refined,d]=refinedAuto169(r,a,oldW);catch,end
C=[legacy,refined,arrest171(a),oldW(:)];if useLevel,C=[C,level174(a)];end
[A,b]=rows169(r,a);constant=~any(A~=0,2);A=A(~constant,:);b=b(~constant);S=a.S(:);target=arrest171(a);w=[];best=-inf(1,5);lg=[NaN,NaN,0];
% No duplicate computations. Maximum four (legacy) or five (LEVEL) candidate endpoint evaluations.
% No extra next QP in the recovery branch; distinct from NEXT policy.
C=unique(C.','rows','stable').';
for k=1:size(C,2)
 v=C(:,k);if any(~isfinite(v))||any(v<a.lo(:)|v>a.hi(:)),continue;end
 [~,score]=successor171(a,v,false);lg(3)=lg(3)+1;
 if ~isempty(legacy)&&isequal(v,legacy),lg(1)=score;end
 if ~isfinite(score),continue;end
 slack=max([0;-(A*(v./S)+b)]);key=[double(score>=0),min(0,score),-slack,score,-sum(a.W(:).*((v-target)./S).^2)];
 if lexBetter171(key,best),best=key;w=v;end
end
if isempty(w),w=legacy;d=d0;d.constantCount=sum(constant);d.constantMin=NaN;d.unproven=1;d.why="RECOVERY_NO_ENDPOINT_CANDIDATE_LEGACY";
else,lg(2)=best(4);d.slack=-best(3);d.newMin=minOrNaN169(b+A*(w./S));d.oldMin=minOrNaN169(b+A*(oldW(:)./S));d.unproven=1;d.why="RECOVERY_FINITE_PHYSICAL_MARGIN_UNCERTIFIED";if useLevel&&isequal(w,level174(a)),d.why=d.why+"|LEVEL_CANDIDATE174";end;end
d.ms=1000*toc(t);
end
function yes=lexBetter171(a,b)
yes=false;for k=1:numel(a),if a(k)>b(k)+1e-10,yes=true;return;elseif a(k)<b(k)-1e-10,return;end;end
end

function selftest171(data)
% Derivative equivalence to installed generated jet; integration convergence;
% geometric tangent projection under arbitrary horizontal rotation.
rng(171,'twister');P=struct('m',.762,'mL',.14,'cableL',2,'gravity',9.81,'J',[.02237568;.02985236;.0480374],'dstx',0,'dsty',0);mx=0;flowerr=0;geoerr=0;normalerr=0;
for k=1:30
 q=randn(4,1);q=q/norm(q);c=randn(3,1);c=c/norm(c);a=struct('y',[q;randn(3,1)*.2;randn(6,1);c;randn(3,1)*.2;9;randn*.1],'H',.025,'tz',.2,'P',P);w=[randn*20;.2*randn(2,1)];
 J=CBF_REAL_D2T_JET(a.y(1:19),a.y(20),a.y(21),w(1),[w(2:3);a.tz],P);mx=max(mx,norm(J.extendedTaylor(:,2)-rhs171(a.y,w,a.tz,P),inf));
 y=flow171(a,w,2);z=flow171(a,w,8);flowerr=max(flowerr,norm(y-z,inf));
 o=directionOptions158();p=[0;0;1];pd=[0;0;3];e=randn(3,1)*2;n=[0;1;0];part=struct('kind','sphere','center',[1.1,0,2],'params',struct('radius',1),'R',eye(3));v=geoTerm171(part,p,pd,e,n,1,o);normalerr=max(normalerr,abs(v(1))+abs(v(2)));R=obs_rpy_matrix([0,0,rand*360]);part.center=part.center*R.';vv=geoTerm171(part,R*p,R*pd,R*e,R*n,1,o);geoerr=max(geoerr,norm(vv-R*v));
end
assert(mx<1e-10&&geoerr<1e-10&&normalerr<1e-10,'REV171:Selftest');
% Synthetic gate-only exercise, not physical moving-reference stall evidence.
o=stallOptions162(directionOptions158(),.025);o.smoothReturn=true;o.adaptiveCurve=true;o.trackingCap=false;o.geoDamping=true;
s=phaseInit151();s.mode=1;part=struct('kind','sphere','center',[0;0;2],'params',struct('radius',1),'R',eye(3),'obstacleName','test','componentIndex',1);
p=[-1.5;0;1];pd=p+[0;0;2];started=false;evt=struct('active',false,'returnGate',true);j=zeros(28,1);j(5:7)=[0;.1;0];
for k=1:o.stallSamples
 j(1:3)=[1.5;.1*.025*(k-1);1];[s,after,d]=candidateStep164(s,evt,p,zeros(3,1),pd,j,part,-expm1(-.025/.15),o,'GUARDED_XYZ');started=started||d.stallStart;
 assert(d.blocked&&all(isfinite(after))&&isequal(after(9:28),j(9:28)),'REV171:MovingStallGateSynthetic');
end
assert(started&&d.detourWeight>0,'REV171:StallSynthetic');writetable(table(mx,flowerr,geoerr,normalerr,started,'VariableNames',{'rhsVsGeneratedJet','RK4_2_vs_8_Max','geoRotationError','geoNormalAndProgressError','syntheticStallGateOnly'}),fullfile(data,'REV171_SELFTEST.csv'));
end

function audit171(inputZip,work,data)
% Re-evaluate first failure from each REV169 policy/route, using its exact
% observed-world parts (not full scene). No change to real controller.
if ~isfile(inputZip),writeText152(fullfile(data,'REV169_AUDIT_SKIPPED.txt'),['Missing ',inputZip]);return;end
zf=java.util.zip.ZipFile(java.io.File(char(inputZip)));cl=onCleanup(@()zf.close()); %#ok<NASGU>
E=zf.entries();R={};while E.hasMoreElements(),en=E.nextElement();name=char(en.getName());if ~endsWith(name,'/FIRST_CBF_FAILURE.mat'),continue;end
 file=fullfile(work,'rev169_first.mat');if isfile(file),delete(file);end
 try
  stream=zf.getInputStream(en);cs=onCleanup(@()stream.close());jf=java.io.File(file);java.nio.file.Files.copy(stream,jf.toPath(),javaArray('java.nio.file.CopyOption',0));clear cs
  q=load(file,'firstFailure');f=q.firstFailure;if isempty(f.policyContext),R(end+1,:)={string(name),f.time,false,NaN,NaN,NaN,NaN,"NO_CONTEXT"};continue;end
  r=f.policyContext.r;a=f.policyContext.a;a.parts=f.observedWorld.parts;a.thrustBounds=f.config.paperThrustBounds(:);old=[f.diagnostics.paperNu;f.applied(2:3)];
  [ow,ok,qp,nom,res,d,ex]=direct169(r,a);[~,newOK,~,~,~,~,~,ln]=nextPolicy171(r,a,ow,ok,qp,nom,res,d,ex);[v,~,lr]=recovery171(r,a,old);[~,oldScore]=successor171(a,old,false);[~,newScore]=successor171(a,v,false);
  R(end+1,:)={string(name),f.time,newOK,ln(3),oldScore,newScore,lr(3),"EVALUATED"}; %#ok<AGROW>
 catch ME,R(end+1,:)={string(name),NaN,false,NaN,NaN,NaN,NaN,"ERROR_"+string(ME.identifier)};end
end
if ~isempty(R),writetable(cell2table(R,'VariableNames',{'file','time','currentCertified','numericalNextWitness','appliedEndpointScore','recoveryEndpointScore','recoveryCandidates','status'}),fullfile(data,'REV169_FIRST_FAILURE_AUDIT.csv'));end
end


% ---- REV174: screening candidate, not a backup safety certificate ----
function [w,raw,K,t]=level174(a)
% Gravity-aligned thrust target. Inertia-weighted rotational PD, gyro
% compensation. Trial time scale sqrt(2*cQ), not tuned to any flight case.
% For unsaturated continuous feedback, V=.5*omXY'*Jxy*omXY+K*(1-R33)
% has dV=-2/t*omXY'*Jxy*omXY. ZOH and saturation do not inherit that proof.
c=CBF_REAL_D2T_ANGLE_ROWS('config');t=sqrt(2*c.cQ);J=a.P.J(:);om=a.y(5:7);R=rot169(a.y(1:4));g=cross([0;0;1],R(3,:).');K=min(J(1:2))/t^2;
tau=cross(om,J.*om)+K*g-2/t*(J.*om);
Th=(a.P.m+a.P.mL)*a.P.gravity;nu=(Th-a.y(20))/t^2-2*a.y(21)/t;
raw=[nu;tau(1:2)];w=min(a.hi(:),max(a.lo(:),raw));
end
function selftest174(data)
% Exact algebra for the unsaturated continuous rotational trial centre.
% No flight or intersample guarantee. Ramp mutation tests include gate loss
% and stationary equivalence, and retain higher derivatives and yaw.
rng(174,'twister');P=struct('J',[.02237568;.02985236;.0480374],'m',.762,'mL',.14,'gravity',9.81);err=0;hover=0;
for k=1:50
 Q=randn(4,1);Q=Q/norm(Q);om=randn(3,1);a=struct('y',[Q;om;zeros(12,1);9;.1],'P',P,'lo',[-1e6;-100;-100],'hi',[1e6;100;100]);[~,raw,K,t]=level174(a);R=rot169(Q);g=cross([0;0;1],R(3,:).');gyro=cross(om,P.J.*om);dV=om(1:2).'*(raw(2:3)-gyro(1:2))-K*dot(g,om);err=max(err,abs(dV+2/t*sum(P.J(1:2).*om(1:2).^2)));
end
a.y=[1;0;0;0;zeros(15,1);(P.m+P.mL)*P.gravity;0];hover=norm(level174(a));assert(err<1e-10&&hover<1e-12,'REV174:LevelAlgebra');
o=stallOptions162(directionOptions158(),.025);o.returnRamp174=true;o.geoDamping=false;blend=-expm1(-.025/.15);q=emptyPartial164();s=phaseInit151();s.mode=1;s.quiet=o.quietSamples-1;ep=[1;.3;.2];ev=[.5;-.2;.1];n=[1;0;0];
[~,s,~,v1]=generalCore(s,false,true,true,ep,ev,n,1,blend,o,zeros(3,1),0,q);assert(s.mode==2&&abs(s.returnAuthority174-blend)<1e-12,'REV174:RampStart');
[~,s]=generalCore(s,true,false,false,ep,ev,n,1,blend,o,zeros(3,1),0,q);assert(s.mode==1&&s.returnAuthority174==0,'REV174:GateLoss');
s0=phaseInit151();s0.mode=1;s0.quiet=o.quietSamples-1;old=o;old.returnRamp174=false;[c0,~]=generalCore(s0,false,true,true,ep,ev,zeros(3,1),0,blend,old,zeros(3,1),0,q);[c1,~]=generalCore(s0,false,true,true,ep,ev,zeros(3,1),0,blend,o,zeros(3,1),0,q);stationary=norm(c1-c0,inf);assert(stationary<1e-12,'REV174:StationaryEquivalence');
writetable(table(err,hover,stationary,norm(v1),true,'VariableNames',{'levelEnergyIdentityError','hoverCentreNorm','stationaryReturnDifference','rampedDemandNorm','gateLossResetsAuthority'}),fullfile(data,'REV174_SELFTEST.csv'));
end
function n=audit174(inputZip,work,data)
% Read only the small failure-context entries, never extract full flight ZIP.
% Compare identical exact snapshots; old and new candidate rankings.
assert(isfile(inputZip),'REV174:MissingReplayZip','Place REV172 result ZIP next to test or pass its path.');
zf=java.util.zip.ZipFile(java.io.File(char(inputZip)));cl=onCleanup(@()zf.close()); %#ok<NASGU>
E=zf.entries();rows={};n=0;
while E.hasMoreElements()
 en=E.nextElement();name=char(en.getName());if ~endsWith(name,'/FAILURE_CONTEXTS.mat'),continue;end
 file=fullfile(work,'rev174_context.mat');if isfile(file),delete(file);end
 stream=zf.getInputStream(en);cs=onCleanup(@()stream.close());jf=java.io.File(file);java.nio.file.Files.copy(stream,jf.toPath(),javaArray('java.nio.file.CopyOption',0));clear cs
 v=load(file,'failureContexts');
 for i=1:numel(v.failureContexts)
  f=v.failureContexts{i};if isempty(f)||isempty(f.context),continue;end
  try
   a=f.context.a;r=f.context.r;old=[f.hold.nu;f.applied(2:3)];
   [~,score0]=successor171(a,old,false);
   [w0,ok0,qp,nom,res,d,ex]=direct169(r,a);
   [~,ok1,~,~,~,~,~,l1]=nextPolicy171(r,a,w0,ok0,qp,nom,res,d,ex,false);
   [~,ok2,~,~,~,~,~,l2]=nextPolicy171(r,a,w0,ok0,qp,nom,res,d,ex,true);
   [u1,d1,lr1]=recovery171(r,a,old,false);[u2,d2,lr2]=recovery171(r,a,old,true);
   if isempty(u1)||isempty(u2),error('REV174:MissingRecoveryCandidate');end
   y1=flow171(a,u1,2);y2=flow171(a,u2,2);R1=rot169(y1(1:4));R2=rot169(y2(1:4));
   rows(end+1,:)={string(name),f.time,ok0,ok1,ok2,l1(3),l2(3),score0,lr1(2),lr2(2),d1.ms,d2.ms,acosd(max(-1,min(1,R1(3,3)))),acosd(max(-1,min(1,R2(3,3)))),y1(20),y2(20),norm(y1(11:13)),norm(y2(11:13)),string(d2.why),"EVALUATED"};n=n+1; %#ok<AGROW>
  catch ME
   rows(end+1,:)={string(name),f.time,false,false,false,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,"", "ERROR_"+string(ME.identifier)}; %#ok<AGROW>
  end
 end
end
assert(~isempty(rows),'REV174:NoSavedFailureContexts');
writetable(cell2table(rows,'VariableNames',{'file','time','oldDirectOK','oldNextCurrentOK','levelNextCurrentOK','oldNextWitness','levelNextWitness','appliedEndpointScore','oldRecoveryScore','levelRecoveryScore','oldRecoveryMs','levelRecoveryMs','oldBodyTiltEnd','levelBodyTiltEnd','oldThrustEnd','levelThrustEnd','oldLoadSpeedEnd','levelLoadSpeedEnd','levelRecoveryStatus','status'}),fullfile(data,'CBF_SNAPSHOT_COMPARISON.csv'));
end


function n=auditDT175(inputZip,work,data,out,start)
% Numerical DTCBF screening on exact saved failure states. No flight and
% no claim of global infeasibility or interval/recursive safety certificate.
if ischar(inputZip)||isstring(inputZip),inputZip=cellstr(inputZip);end
assert(iscell(inputZip),'REV175:ZipInput');
assert(exist('fmincon','file')~=0,'REV175:MissingFmincon');
rows={};detail={};errors={};n=0;
for iz=1:numel(inputZip)
 src=char(inputZip{iz});[~,srcName,ext]=fileparts(src);srcName=[srcName,ext];
 if ~isfile(src),errors(end+1,:)={string(srcName),"",NaN,"MISSING_ZIP"};continue;end %#ok<AGROW>
 zf=java.util.zip.ZipFile(java.io.File(src));cl=onCleanup(@()zf.close());
 E=zf.entries();
 while E.hasMoreElements()
  en=E.nextElement();name=char(en.getName());if ~endsWith(name,'/FAILURE_CONTEXTS.mat'),continue;end
  file=fullfile(work,'rev175_context.mat');if isfile(file),delete(file);end
  stream=zf.getInputStream(en);cs=onCleanup(@()stream.close());jf=java.io.File(file);java.nio.file.Files.copy(stream,jf.toPath(),javaArray('java.nio.file.CopyOption',0));clear cs
  v=load(file,'failureContexts');N=numel(v.failureContexts);
  % At most three recorded states per flight, first two and final saved.
  % No full-flight ZIP extraction or closed-loop replay.
  for i=unique([1,min(2,N),N])
   if i<1||i>N,continue;end
   f=v.failureContexts{i};if isempty(f)||isempty(f.context),continue;end
   try
    a=f.context.a;r=f.context.r;old=[f.hold.nu;f.applied(2:3)];old=old(:);
    [hp,ha,labels,scale,t0]=dtValues175(a,r,a.y);np=numel(hp);
    assert(numel(r.h)==np&&norm(hp-r.h(:),inf)<1e-8,'REV175:PhysicalHMatch');
    j=find(strcmp(r.names,'BODY_TILT'),1);if ~isempty(j),assert(abs(ha(np+1)-r.stages{j}(1))<1e-8,'REV175:BQMatch');end
    if ~isempty(r.cableHold),assert(norm(ha(end-1:end)-[r.cableHold.B0;r.cableHold.psi0],inf)<1e-8,'REV175:CableEntryMatch');end
    [ct,ctOK,~,~,~,ctD]=direct169(r,a);
    methods={'APPLIED_LOG','CT_DIRECT','DT_ENDPOINT','DT_DECAY','DT_AUGMENTED','DT_AUG_ENDPOINT','DT_AUG_LEVEL','APPLIED_AUG'};
    for im=1:numel(methods)
     clock=tic;method=methods{im};aug=im>=5;rate=4;rho=exp(-rate*a.H);if ismember(im,[3,6,7,8]),rho=0;end
     h0=hp;sc=scale(1:np);ln=labels(1:np);if aug,h0=ha;sc=scale;ln=labels;end
     flag=NaN;calls=0;status="NUMERICAL_ONLY";w=[];
     if im==1||im==8,w=old;status="ACTUAL_RECORDED";elseif im==2,if ctOK,w=ct;end;status=string(ctD.status);
     elseif any(h0<0)||t0<=0,status="INITIAL_SET_NEGATIVE_SKIP";
     else
      [w,flag,calls,status]=solveDT175(a,r,old,h0,sc,rho,aug,im==7);
     end
     solveMs=1000*toc(clock);kernel=false;endOK=false;decayOK=false;denseOK=false;hEnd=NaN(size(h0));hMin=hEnd;diff=NaN;tenMin=NaN;epScore=NaN;decayScore=NaN;denseScore=NaN;body=NaN;cable=NaN;speed=NaN;T=NaN;Tq=NaN;denseMs=NaN;
     if numel(w)==3&&all(isfinite(w))
      try
       kernel=all(w>=a.lo(:)&w<=a.hi(:))&&CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,w(1));
       td=tic;hMin=h0;tenMin=t0;
       for k=1:8
        an=a;an.H=a.H*k/8;y=flow171(an,w,max(2,2*k));
        [h1,h2,~,~,ten]=dtValues175(a,r,y);if aug,h=h2;else,h=h1;end
        hMin=min(hMin,h);tenMin=min(tenMin,ten);
       end
       hEnd=h;[h1,h2]=dtValues175(a,r,flow171(a,w,2));if aug,hFast=h2;else,hFast=h1;end
       diff=max(abs((hEnd-hFast)./sc));epScore=min(hEnd./sc);decayScore=min((hEnd-rho*h0)./sc);denseScore=min(hMin./sc);
       endOK=kernel&&all(h0>=0)&&t0>0&&all(hEnd>=0)&&ten>0;
       decayOK=endOK&&all((hEnd-rho*h0)./sc>=-1e-9); % numerical residual tolerance only
       denseOK=endOK&&all(hMin>=0)&&tenMin>0;
       R=rot169(y(1:4));body=acosd(max(-1,min(1,R(3,3))));cable=acosd(max(-1,min(1,-y(16))));speed=norm(y(11:13));T=y(20);Tq=y(21);denseMs=1000*toc(td);
      catch ME,status=status+"|CHECK_ERROR_"+string(ME.identifier);end
     end
     nextOK=NaN;nextMargin=NaN;nextMs=NaN;nextInput=nan(3,1);nextStatus="NOT_CHECKED";
     if aug&&endOK&&denseOK
      tnext=tic;[nextOK,nextMargin,nextInput,nextStatus]=dtNext177(a,r,w);nextMs=1000*toc(tnext);
     end
     if isempty(w),w=nan(3,1);end
     rows(end+1,:)={string(srcName),string(name),i,f.time,string(method),a.H,rho,ctOK,string(status),flag,calls,solveMs,denseMs,all(h0>=0),kernel,endOK,decayOK,denseOK,min(h0./sc),epScore,decayScore,denseScore,diff,tenMin,w(1),w(2),w(3),T,Tq,body,cable,speed,nextOK,nextMargin,nextMs,nextInput(1),nextInput(2),nextInput(3),nextStatus}; %#ok<AGROW>
     for j=1:numel(h0),detail(end+1,:)={string(srcName),string(name),i,f.time,string(method),string(ln{j}),h0(j),hEnd(j),rho*h0(j),hMin(j),sc(j)};end %#ok<AGROW>
    end
    n=n+1;
   catch ME,errors(end+1,:)={string(srcName),string(name),f.time,string(getReport(ME,'basic','hyperlinks','off'))};end %#ok<AGROW>
   % Save after each state; retain completed states if the user interrupts.
   dtWrite175(rows,detail,errors,data);
   checkpoint172(data,out,struct([]),'dt_audit',0,n,0,start,'RUNNING','');
  end
 end
 clear cl
end
dtWrite175(rows,detail,errors,data);assert(n>0,'REV175:NoUsableSnapshots');
end

function dtWrite175(rows,detail,errors,data)
if ~isempty(rows),writetable(cell2table(rows,'VariableNames',{'zip','file','savedIndex','time','method','period','rho','ctDirectOK','status','solverFlag','endpointCalls','solveMs','denseCheckMs','initialSetOK','inputKernelOK','sampleEndpointOK','sampleDecayOK','denseSamplesOK','initialMargin','endpointMargin','decayMargin','denseMargin','rk4NormalizedDifference','minSampleTensionN','nu','tauX','tauY','Tend','qEnd','bodyEndDeg','cableEndDeg','loadSpeedEnd','nextAugEndpointWitness','nextBestMargin','nextWitnessMs','nextNu','nextTauX','nextTauY','nextStatus'}),fullfile(data,'DT_COMPARISON.csv'));end
if ~isempty(detail),writetable(cell2table(detail,'VariableNames',{'zip','file','savedIndex','time','method','constraint','h0','hEnd','requiredEnd','sampleMin','scale'}),fullfile(data,'DT_ROWS.csv'));end
if ~isempty(errors),writetable(cell2table(errors,'VariableNames',{'zip','file','time','status'}),fullfile(data,'DT_ERRORS.csv'));end
end

function [hp,ha,labels,sc,ten]=dtValues175(a,r,y)
% Use actual installed geometry evaluator, fixed current plan and parts.
% Legacy angle stage path selected only to avoid building CT angle rows.
% Its h values are identical; verify this against every saved state.
o=a.o;o.angleSDRevision=0;
g=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),a.tz,a.P,a.G,a.parts,o,r.plan);
assert(isequal(g.names,r.names),'REV175:ConstraintOrder');hp=g.h(:);ha=hp;labels=g.names(:);sc=ones(numel(hp),1);ten=g.tensionN;
R=rot169(y(1:4));q=y(14:16);ol=y(17:19);om=y(5:7);v=cross(ol,q);b=R(:,3);
if any(strcmp(labels,'BODY_TILT'))
 c=CBF_REAL_D2T_ANGLE_ROWS('config');m=1-cosd(o.bodyDeg);sc(strcmp(labels,'BODY_TILT'))=m;
 ha(end+1,1)=R(3,3)-cosd(o.bodyDeg)-c.cQ*dot(om(1:2),om(1:2));labels{end+1,1}='AUG_BODY_BQ';sc(end+1,1)=m;
end
if any(strcmp(labels,'CABLE_TILT'))
 % Exact coefficient and derivative used by installed cable angle source.
 % The archived generated CT source fixes cL and lambda. Refuse to compare
 % different parameterizations silently. DT trial uses actual model values.
 cL=a.P.m*a.P.cableL/(2*(a.P.m+a.P.mL)*a.P.gravity);
 assert(abs(cL-.762*2/(2*(.762+.14)*9.81))<1e-12,'REV177:GeneratedCableCoefficientMismatch');m=1-cosd(o.cableDeg);sc(strcmp(labels,'CABLE_TILT'))=m;
 l1=-cross(q,y(20)*b)/(a.P.m*a.P.cableL);ac=cross(l1,q)+cross(ol,v);
 B=-q(3)-cosd(o.cableDeg)-cL*dot(v,v);psi=-v(3)-2*cL*dot(v,ac)+8*B;
 ha=[ha;B;psi];labels=[labels;{'AUG_CABLE_E';'AUG_CABLE_PSI'}];sc=[sc;m;8*m];
end
sc(strcmp(labels,'TENSION_MIN'))=max(1,(a.P.m+a.P.mL)*a.P.gravity);
assert(all(isfinite([ha;sc;ten]))&&all(sc>0),'REV175:NonfiniteH');
end

function [w,flag,calls,status]=solveDT175(a,r,old,h0,sc,rho,aug,useLevel)
% Full saved actuator box; variables scaled to [0,1]. No local search
% restriction, but nonlinear local SQP cannot prove global infeasibility.
lo=a.lo(:);hi=a.hi(:);span=hi-lo;free=span>0;w=[];flag=NaN;calls=0;status="NO_NUMERICAL_WITNESS";
W=a.W(:);S=a.S(:);wn=a.wn(:);if useLevel,wn=level174(a);end;objScale=max(1,sum(W.*(max(abs(lo-wn),abs(hi-wn))./S).^2));
map=@(z) mapDT175(z,lo,span,free);obj=@(z)sum(W.*((map(z)-wn)./S).^2)/objScale;
if ~any(free),C=lo;else,C=[min(hi,max(lo,wn)),min(hi,max(lo,old)),arrest171(a)];end
C=unique(C.','rows','stable').';best=inf;bestBad=inf;bad=[];badFlag=NaN;
opt=optimoptions('fmincon','Algorithm','sqp','Display','off','MaxIterations',15,'MaxFunctionEvaluations',60,'ConstraintTolerance',1e-9,'OptimalityTolerance',1e-8,'FiniteDifferenceStepSize',1e-4);
% Check all cheap centres first, then at most ONE bounded local NLP if needed.
for i=1:size(C,2)
 z=(C(free,i)-lo(free))./span(free);[c,~]=con(z);consider(z,c,NaN);
end
if ~isempty(w)&&isequal(w,min(hi,max(lo,wn)))
 status="NUMERICAL_ENDPOINT_BOX_OPTIMUM";return;
end
if any(free)
 z0=(min(hi(free),max(lo(free),wn(free)))-lo(free))./span(free);
 if ~isempty(w),z0=(w(free)-lo(free))./span(free);elseif ~isempty(bad),z0=bad;end
 try
  [z,~,ef]=fmincon(obj,z0,[],[],[],[],zeros(sum(free),1),ones(sum(free),1),@con,opt);z=min(1,max(0,z(:)));[c,~]=con(z);consider(z,c,ef);flag=ef;
 catch ME,status="NLP_ERROR_"+string(ME.identifier);end
end
if ~isempty(w),status="NUMERICAL_ENDPOINT_WITNESS";elseif ~isempty(bad),w=map(bad);status=status+"|BEST_TRIED_NOT_FEASIBLE";if isnan(flag),flag=badFlag;end;end
 function [c,ceq]=con(z)
  calls=calls+1;ceq=[];
  try
   v=map(z);y=flow171(a,v,2);[hp,ha,~,~,ten]=dtValues175(a,r,y);h=hp;if aug,h=ha;end
   c=[(rho*h0-h)./sc;-h./sc;-ten/max(1,(a.P.m+a.P.mL)*a.P.gravity)];
  catch,c=1e6*ones(2*numel(h0)+1,1);end
 end
 function consider(z,c,ef)
  v=map(z);if ~CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,v(1)),return;end
  viol=max([0;c]);if viol<bestBad,bestBad=viol;bad=z;badFlag=ef;end
  val=obj(z);if viol<=1e-9&&val<best,w=v;best=val;end
 end
end
function w=mapDT175(z,lo,span,free)
w=lo;w(free)=lo(free)+span(free).*z(:);w=min(lo+span,max(lo,w));
end


function [after,s,log]=govern177(hlc,a,after,s,v,before)
% At most two pure HLC formula evaluations in addition to actual HLC.
% Only the local first derivative is changed. No HLC lifecycle call.
% Candidate 1: existing GEO. Candidate 2: half its local velocity error.
% Reject an alternate unless raw physical-input violation strictly improves.
% This is a necessary input-box screen, not an invariant admissible set.
raw=rawPreview177(hlc,a,after);score=rawViolation177(raw);selected=raw;best=score;alpha=1;
if score>1e-10
 trial=after;trial(5:7)=v+.5*(after(5:7)-v);
 try
  r=rawPreview177(hlc,a,trial);q=rawViolation177(r);
  if isfinite(q)&&q<score-1e-10,after=trial;selected=r;best=q;alpha=.5;end
 catch ME
  % Do not mask an invalid original preview. Alternate failure is rejection.
  warning('REV177:AlternatePreview','%s',ME.message);
 end
end
if alpha~=1
 s.corr(:,2)=after(5:7)-before(5:7);s.trackingError(:,2)=after(5:7)-v;
end
log=[alpha,score,best,selected(:).',NaN];
end
function v=rawViolation177(u)
lo=[0;-1;-1;-1];hi=[20;1;1;1];sc=hi-lo;
if numel(u)~=4||~isreal(u)||any(~isfinite(u)),v=inf;return;end
v=max([0;(lo-u(:))./sc;(u(:)-hi)./sc]);
end
function raw=rawPreview177(obj,a,xd)
% Exact formula sequence from archived HLC_SUSPENDED_LOAD_CBF_REAL.do.
% Generated methods are arithmetic only. No obj.result/pending/dispatch writes.
m=a.estimator.result.state;P=[a.parameter.get(["mass","jx","jy","jz","gravity","loadmass","cableL"]),0,0];
x=[m.getq('compact');m.w;m.pL;m.vL;m.pT;m.wL];
yaw=wrapToPi(m.q(3));yd=xd(4);yu=[cos(yaw);sin(yaw);0];du=[cos(yd);sin(yd);0];
dy=sign(cross(du,yu))*acos(du.'*yu);xd(4)=-dy(3)+yaw;xd=[xd(:);zeros(28-numel(xd),1)];
par=obj.param;vf=obj.Vfd_SuspendedLoadxyDst(par.dt,x,xd',par.F1);
vs=obj.Vs_SuspendedLoadxyDst(x,xd',vf,P,par.F2,par.F3,par.F4);
uf=obj.Uf_SuspendedLoadxyDst(x,xd',vf,P);b=obj.Beta2_SuspendedLoadxyDst(x,xd',vf,P);
a2=obj.V2_alpha2_SuspendedLoadxyDst(x,xd',vf,vs',P);raw=[uf(1);b\a2];
assert(numel(raw)==4&&isreal(raw)&&all(isfinite(raw)),'REV177:PreviewNonfinite');
end
function [ok,best,witness,status]=dtNext177(a,r,w)
% Independent next input, same frozen yaw and geometry. At most 3 centres.
% Numerical endpoint witness only (no interval or recursive proof).
ok=0;best=-inf;witness=nan(3,1);status="NO_FINITE_CANDIDATE_WITNESS";
try
 an=a;an.y=flow171(a,w,16);K=CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),a.H,a.thrustBounds);
 if ~K.ok,status="NEXT_THRUST_SET";return;end
 an.lo(1)=K.nu(1);an.hi(1)=K.nu(2);
 [~,h0,~,sc,t0]=dtValues175(an,r,an.y);if any(h0<0)||t0<=0,status="NEXT_ENTRY_NEGATIVE";return;end
 C=[arrest171(an),level174(an),.5*(an.lo(:)+an.hi(:))];C=unique(C.','rows','stable').';
 for j=1:size(C,2)
  v=C(:,j);if ~CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),an.H,an.thrustBounds,v(1)),continue;end
  [~,h,~,~,ten]=dtValues175(an,r,flow171(an,v,16));q=min([h./sc;ten/max(1,(an.P.m+an.P.mL)*an.P.gravity)]);if q>best,best=q;witness=v;end
 end
 if best>=0,ok=1;status="NUMERICAL_WITNESS";else,witness=nan(3,1);end
catch ME
 ok=NaN;witness=nan(3,1);status="CHECK_ERROR_"+string(ME.identifier);
end
end
