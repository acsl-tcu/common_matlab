function result=CBF_ID3_TRAJ_GEOMETRY_TEST_REV239
% REV239: actual GUI-derived wrapper parity, unchanged T kernel; compact archive.
root=fileparts(mfilename('fullpath'));out=fullfile(root,'CBF_ID3_TRAJ_GEOMETRY_REV239_RESULTS.zip');
work=tempname;[ok,msg]=mkdir(work);assert(ok,'REV196:TempCreate','%s',msg);
cl=onCleanup(@()remove179(work)); %#ok<NASGU>
bundle=fullfile(work,'results');mkdir(bundle);t0=tic;
writeText152(fullfile(bundle,'BUILD_ID.txt'),'REV239_GUI_WRAPPER_T_PARITY_COMPACT');
writeText152(fullfile(bundle,'SCOPE.txt'),'REV239 test-only GUI-derived wrapper, T law unchanged, actual physical packet and state copy, unity waypoint command; post-SLOAD flight-equivalent input, true state. Original kernel shadow after measured interval. No installed GUI or plant/HLC/CBF edits. Negative h/tilt continued; physical-domain stops retained. No safety certificate.');
cases=struct('name',{},'points',{},'scene',{},'duration',{},'route',{},'speed',{});
cases(end+1)=struct('name','VX_T_239','points',[-8 0 23;-8 0 23],'scene','FULL','duration',110,'route','VCIRCLE_XZ221','speed',0.8);
cases(end+1)=struct('name','VX_HEAVY_LONG_T_239','points',[-8 0 23;-8 0 23],'scene','FULL','duration',110,'route','VCIRCLE_XZ221','speed',0.8);
cases(end+1)=struct('name','VE_WEIGHT_T_239','points',[0 -8 23;0 -8 23],'scene','FULL','duration',110,'route','VELLIPSE_YZ221','speed',0.8);
cases(end+1)=struct('name','Y_FULL_T_239','points',[0 0 3;0 40 3],'scene','FULL','duration',120,'route','STRAIGHT','speed',0.5);
cases(end+1)=struct('name','FLOOR_DESC_T_239','points',[-2 5 3;2 15 2.08],'scene','A_ONLY','duration',125,'route','STRAIGHT','speed',0.2);
cases(end+1)=struct('name','STATIC_T_239','points',[1.628826 15.313332 3.003421;0 19 3],'scene','FULL','duration',25,'route','STATIONARY','speed',0);
method=repmat({'MOTION_LAYER_BLOCK236'},1,numel(cases));
planes=repmat({'CENTER'},1,numel(cases));planes(strcmp({cases.name},'FLOOR_DESC_T_239'))={'SHAPE'};
sections={cases.name};routes=sections;windows=[cases.duration];
profile234=[1 1 1 1 1;1.5 1.15 1 1 1;1 1 1 1 2;1 1 1 1 1;1 1 1 1 1;1 1 1 1 1];
P234=array2table(profile234,'VariableNames',{'loadScale','cableScale','massScale','inertiaScale','testRscale'});
P234=addvars(P234,string(sections(:)),string(method(:)),windows(:),'Before',1,'NewVariableNames',{'section','method','windowSeconds'});
writetable(P234,fullfile(bundle,'FLIGHT_PLAN_SUMMARY_238.csv'));
try,commonSource238(root,bundle);inputBoxSelftest235(bundle);preflightSelftest234(bundle);blockSelftest236(bundle);hierarchySelftest233(bundle);issuedGuardSelftest231(bundle);progressGuardSelftest229(bundle);progressCarrySelftest228(bundle);transverseSelftest227(bundle);groundSelftest226(bundle);partialSelftest225(bundle);resetSelftest224(bundle);swingSelftest223(bundle);curveSelftest221(bundle);verticalSelftest222(bundle);dwellSelftest222(bundle);kinematicSelftest190(bundle);planeSelftest191(bundle);partialReversalSelftest192(bundle);slowFixture193(bundle);supportSelftest194(bundle);scaleSelftest195(bundle);progressSelftest196(bundle);generalityFixtures197(bundle);reserveSelftest199(bundle);returnSelftest200(bundle);identitySelftest202(bundle);corridorSelftest203(bundle);continuationSelftest204(bundle);commonSelftest205(bundle);chordSelftest207(bundle);mixSelftest208(bundle);previewSelftest209(bundle);guardSelftest210(bundle);trackSelftest211(bundle);theorySelftest212(bundle);motionSelftest217(bundle);resumeSelftest218(bundle);dampingSelftest219(bundle);catch ME,writeText152(fullfile(bundle,'GEOMETRY_SELFTEST_ERROR.txt'),getReport(ME,'extended','hyperlinks','off'));end
R=struct('section',{},'plane',{},'status',{},'completedRuns',{},'cycles',{},'seconds',{},'fatal',{});
abort235=isfile(fullfile(bundle,'GEOMETRY_SELFTEST_ERROR.txt'));
for k=1:numel(sections)
 if abort235
  R(end+1)=struct('section',string(sections{k}),'plane',string(planes{k}),'status',"SKIPPED_INITIALIZATION_FAILURE",'completedRuns',0,'cycles',0,'seconds',0,'fatal',"Earlier shared initialization/selftest failed; not executed."); %#ok<AGROW>
  continue
 end
 folder=fullfile(bundle,sections{k});mkdir(folder);tt=tic;rr=struct('completedRuns',0,'fatal','');cycles=0;
 opt=struct;opt.caseNames=routes(k);opt.methods=method(k);opt.windowSeconds=windows(k);opt.wallSeconds=600;opt.fullLogs=false;opt.plane194=planes{k};opt.profile234=profile234(k,:);
 try,rr=runSection179('select','',cases,opt,folder);catch ME,rr.fatal=getReport(ME,'extended','hyperlinks','off');writeText152(fullfile(folder,'SECTION_ERROR.txt'),rr.fatal);end
 stopped218=false;if isfile(fullfile(folder,'SUMMARY.csv')),try,T=readtable(fullfile(folder,'SUMMARY.csv'),'TextType','string');cycles=sum(T.cycles);stopped218=any(T.stopReason=="SAMPLED_LIMIT_STOP_218");catch ME,rr.fatal=sprintf('%s\nSUMMARY_READ: %s',rr.fatal,ME.message);end,end
 status="FINISHED";if rr.completedRuns~=1||cycles~=round(windows(k)/.025),status="INCOMPLETE";end;if stopped218,status="SAMPLED_LIMIT_STOP";end;if ~isempty(rr.fatal),status="ERROR";end
 R(end+1)=struct('section',string(sections{k}),'plane',string(planes{k}),'status',status,'completedRuns',rr.completedRuns,'cycles',cycles,'seconds',toc(tt),'fatal',string(rr.fatal)); %#ok<AGROW>
 if k==1&&cycles==0&&status=="ERROR",abort235=true;end
end
writetable(struct2table(R),fullfile(bundle,'SECTION_SUMMARY.csv'));
status="FINISHED";if any([R.status]~="FINISHED")||isfile(fullfile(bundle,'GEOMETRY_SELFTEST_ERROR.txt'))||~isempty(dir(fullfile(bundle,'**','PLANE_AUDIT_ERROR_194.txt')))||~isempty(dir(fullfile(bundle,'**','GENERALIZATION_AUDIT_ERROR_193.txt')))||~isempty(dir(fullfile(bundle,'**','REGRESSION_AUDIT_ERROR_192.txt')))||~isempty(dir(fullfile(bundle,'**','PROGRESS_AUDIT_ERROR_195.txt')))||~isempty(dir(fullfile(bundle,'**','THEORY_AUDIT_ERROR_212.txt')))||~isempty(dir(fullfile(bundle,'**','MOTION_AUDIT_ERROR_217.txt'))),status="FINISHED_WITH_INCOMPLETE_OR_ERROR";end
% Matched N/T flights were already completed in REV238; no cross-case pair required here.
if ~isempty(dir(fullfile(bundle,'**','SWING_AUDIT_ERROR_223.txt')))||~isempty(dir(fullfile(bundle,'**','SYSTEM_AUDIT_ERROR_224.txt')))||~isempty(dir(fullfile(bundle,'**','LOW_SPEED_AUDIT_ERROR_225.txt')))||~isempty(dir(fullfile(bundle,'**','GROUND_AUDIT_ERROR_226.txt')))||~isempty(dir(fullfile(bundle,'**','TRANSVERSE_AUDIT_ERROR_227.txt')))||~isempty(dir(fullfile(bundle,'**','PROGRESS_CARRY_AUDIT_ERROR_228.txt')))||~isempty(dir(fullfile(bundle,'**','CONTINUATION_AUDIT_ERROR_230.txt'))),status="FINISHED_WITH_INCOMPLETE_OR_ERROR";end
% Fail the overall run explicitly if any planned T comparison is missing.
try,coverage238(bundle,sections,method,windows);catch ME,writeText152(fullfile(bundle,'COMMON_PARITY_ERROR_238.txt'),getReport(ME,'extended','hyperlinks','off'));status="FINISHED_WITH_INCOMPLETE_OR_ERROR";end
result=struct('status',status,'completedRuns',sum([R.completedRuns]),'expectedRuns',numel(sections),'cycles',sum([R.cycles]),'wallSeconds',toc(t0),'output',out,'sections',R);
writeText152(fullfile(bundle,'REPORT.txt'),sprintf('REV239 %s\nCompleted windows %d/%d; intervals %d/%d\nElapsed before ZIP %.3f s\nNo production changes or safety certificate.\n',char(status),result.completedRuns,result.expectedRuns,result.cycles,round(sum(windows)/.025),result.wallSeconds));
ablationSummary217(bundle,sections,method,windows);
try,continuationBundle230(bundle,sections);catch ME,writeText152(fullfile(bundle,'CONTINUATION_BUNDLE_ERROR_230.txt'),getReport(ME,'extended','hyperlinks','off'));end
compactArchive231(bundle,out);fprintf('[REV239] %s: %s\n',char(status),out);
end

function remove179(w)
try,if isfolder(w),rmdir(w,'s');end;catch ME,warning('REV179:Cleanup','%s',ME.message);end
end

function report=runSection179(mode,inputZip,extraCases,settings,data)
% REV178: stall-only trajectory trial, CT LEVEL comparison, full physical DT audit with state-only evaluator.
% GUI stopped. dt_audit (default); optional inherited REV174 modes.
% select: settings.caseNames and settings.methods, optional windowSeconds,
% wallSeconds (per flight, checked between cycles), fullLogs (logical).
if nargin<1||isempty(mode),mode='dt_audit';end
mode=char(mode);assert(any(strcmp(mode,{'dt_audit','dt_all','traj','traj_slow','cbf','cbf_audit','quick','isolate','stall','smoke','audit','select'})),'REV172:Mode');
if nargin<4||isempty(settings),settings=struct;end
assert(isstruct(settings)&&isscalar(settings),'REV172:Settings');
assert(all(ismember(fieldnames(settings),{'caseNames','methods','windowSeconds','wallSeconds','fullLogs','plane194','profile234'})),'REV172:SettingName');
root=fileparts(mfilename('fullpath'));H=.025;
if nargin<2||isempty(inputZip),inputZip=fullfile(root,'CBF_ID3_COMBINED_REV167_RESULTS.zip');if strcmp(mode,'cbf_audit'),inputZip=fullfile(root,'CBF_ID3_COMBINED_REV172_RESULTS.zip');end;end
if any(strcmp(mode,{'dt_audit','dt_all'}))&&(nargin<2||isempty(inputZip)||isequal(inputZip,fullfile(root,'CBF_ID3_COMBINED_REV167_RESULTS.zip')))
 inputZip={fullfile(root,'CBF_ID3_SPLIT_REV174_TRAJ_RESULTS.zip'),fullfile(root,'CBF_ID3_COMBINED_REV172_RESULTS.zip'),fullfile(root,'CBF_ID3_SPLIT_REV177_TRAJ_RESULTS.zip')};
end
if nargin<3,extraCases=struct([]);end
out=''; % REV179: section outputs are private folders; no section ZIP.
global REV178_TEST_STATE
assert(isempty(REV178_TEST_STATE),'REV169:GlobalInUse','Clear previous REV172 test state before rerun.');
REV178_TEST_STATE=struct('useOverlay',false,'bodyDirect',false,'autoFallback',false,'signedBody',false,'refinedFallback',false,'next171',false,'recovery171',false,'nextLevel174',false,'recLevel174',false,'last',[],'diag',emptyDiag169());
REV178_TEST_STATE.plane194='CENTER';if isfield(settings,'plane194'),REV178_TEST_STATE.plane194=char(settings.plane194);end
assert(any(strcmp(REV178_TEST_STATE.plane194,{'CENTER','SHAPE','PW','FIXED_SHAPE','SELECTIVE'})),'REV194:PlaneMode');
oldpath=path;oldrng=rng;work=tempname;
[ok,msg]=mkdir(work);assert(ok,'REV164:TempCreate','%s',msg);
cleanup=onCleanup(@()cleanup169(oldpath,oldrng,work)); %#ok<NASGU>
assert(isfolder(data),'REV179:SectionFolder');
start=tic;S=struct([]);fatal='';expectedRuns=0;auditN=0;newAuditN=0;
try
 project=root;if ~isfile(fullfile(project,'DRONE.m'))&&isfile(fullfile(root,'project','DRONE.m')),project=fullfile(root,'project');end
 % Only known production dependency roots are added temporarily. Existing
 % generated functions are read, not re-created. No recursive project clone.
 preparePaths156(project,data);
 verifyBaseline190(data);
 writeText152(fullfile(data,'BUILD_ID.txt'),sprintf('REV238_COMMON_T_PARITY_COMPACT\nSource: %s\n',mfilename('fullpath')));
 fprintf('[REV200_RETURN_PHASE] %s\n',mfilename('fullpath'));
 adapter=prepare169(work,data);
 if strcmp(mode,'traj')
  names184={'CBF_TRAJ_CORRECTION_STEP','CBF_TRAJ_REFERENCE'};want184={'f40f3cbe6311e0c03311f40872287e9ba44c8053c0bc112da6e2150684cd94c8','252f750a0b874eecf88489acfb50ba38d60da953015c1fbc5799f17c958be90f'};actual184=cell(2,1);paths184=actual184;
  for k184=1:2,paths184{k184}=which(names184{k184});actual184{k184}=hash169(readUtf8169(paths184{k184}));end
  match184=strcmp(actual184,want184(:));writetable(table(names184(:),paths184,actual184,want184(:),match184,'VariableNames',{'name','path','actualHash','expectedHash','match'}),fullfile(data,'TRAJECTORY_PATCH_HASH_185.csv'));
  assert(all(match184),'REV185:TrajectoryPatchMissing','Install REV185 two COMMON files into common_matlab/reference before running. CBF/DT sections remain independent.');
  commonContract185(data);
 end
 packetSelftest151();failureSelftest224(data);stallGateSelftest162(data);
 if any(strcmp(mode,{'dt_audit','dt_all'}))
  auditN=auditAll178(inputZip,work,data,out,start,mode);
  if strcmp(mode,'dt_audit'),boundaryReplay181(data,work);end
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
 % Existing analytic CLOSED_LOOP generator: radius 8, centre (0,15,3). Start=goal; completion requires reference finished.
 cases(end+1)=struct('name','CLOSED_LOOP206','points',[0 7 3;0 7 3],'scene','FULL','duration',110,'route','CLOSED_LOOP','speed',.8);
 if ~isempty(extraCases),cases=[cases,validateCases169(extraCases,{cases.name})];end
 for i=1:numel(cases),cases(i).yawRotationDeg=0;if strcmp(cases(i).name,'REPEAT_E_ROT197'),cases(i).yawRotationDeg=37;end;end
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
 for k234=1:numel(cases),cases(k234).profile234=ones(1,5);if isfield(settings,'profile234'),cases(k234).profile234=settings.profile234;end;end
 expectedRuns=numel(cases)*numel(methods);
 writeText152(fullfile(data,'CASES_EXECUTED.txt'),strjoin({cases.name},newline));
 writeText152(fullfile(data,'SCOPE.txt'),['REV217 A/B/C/D physical motion ablation, selected CBF plane, fixed COMBINED test-local solver, no HLC preview. Original plant, 25ms, original reference generator. ', ...
 'Short windows are screening only, not completed routes or safety proof. Per-flight wall budget checked between completed cycles, not a hard process timeout. ', ...
 'Full sample DETAIL, STATES and POLICY_DETAIL retained; compact mode keeps exact jets, first failure and first 8 plus last failure contexts (failure count not capped), no per-cycle named stages. ', ...
 'Source hash checks and sample safety/settling/timing/stall metrics retained. Historical snapshots in DT audits, plus exact REV180 boundary replay. No production promotion.']);
 if any(strcmp(mode,{'dt_audit','dt_all'})),writeText152(fullfile(data,'SCOPE.txt'),['REV181 numerical offline audit. dt_audit replays exact saved states and original enabled rows. dt_all uses explicitly synthetic states with all three geometry shapes, ground, body, cable and tension rows enabled; not flown states. Fixed plan and yaw per hold. State-only evaluator checked against CT h values; exact physical thrust kernel. Endpoint/dense sample checks, two-period finite witness, no interval or recursive safety certificate. Positive tension required; tension minimum is actual configured value (may be zero). Padded objective uses numerical trial buffer, not rigorous error bound. Local SQP failure not proof of infeasibility.']);end
 if ~isempty(cases)
  plan=table(string({cases.name}).',[cases.duration].',[cases.testSeconds].',[cases.wallBudget].',[cases.compact].','VariableNames',{'scenario','originalDuration','testWindowSeconds','wallBudgetSeconds','compactLogs'});
  writetable(plan,fullfile(data,'PLAN.csv'));writeText152(fullfile(data,'METHODS.txt'),strjoin(methods,newline));
 end
 % First archive even before a flight. Refresh at each attempted flight.
 checkpoint172(data,out,S,mode,expectedRuns,auditN,newAuditN,start,'RUNNING',fatal);
 for c=1:numel(cases)
  w=world;
  if strcmp(cases(c).scene,'A_ONLY'),w=subsetWorld156(world,{'a'},'A_ONLY');elseif strcmp(cases(c).scene,'B_ONLY'),w=subsetWorld156(world,{'b'},'B_ONLY');elseif strcmp(cases(c).scene,'E_ONLY'),w=subsetWorld156(world,{'e'},'E_ONLY');elseif strcmp(cases(c).scene,'CLEAR_MEMORY'),w=subsetWorld156(world,{},'CLEAR_MEMORY');end
  if cases(c).yawRotationDeg~=0,[w,rotated]=rotateCase171(w,cases(c));cases(c)=rotated;end
  if endsWith(cases(c).name,'193'),w=world193(world,cases(c).name,data);end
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
if any(strcmp(mode,{'dt_audit','dt_all'}))&&auditN==0&&isfile(fullfile(data,'DT_COMPARISON.csv'))
 try
  AT=readtable(fullfile(data,'DT_COMPARISON.csv'),'TextType','string');
  [~,~,grp]=unique(AT(:,{'zip','file','savedIndex','time'}),'rows');
  auditN=sum(accumarray(grp,1)==10);
 catch
  % Keep original error and do not claim any completed snapshot.
 end
end
n=0;if ~isempty(S),n=sum([S.completed]);end
report=struct('mode',mode,'completedRuns',n,'attemptedRuns',numel(S),'expectedRuns',expectedRuns,'snapshotAudits',auditN,'latestSnapshotAudits',newAuditN,'wallSeconds',toc(start),'fatal',fatal,'output',out);
state='FINISHED';if n<expectedRuns,state='FINISHED_WITH_INCOMPLETE_WINDOWS';end;if ~isempty(fatal),state='ERROR';end
try
 checkpoint172(data,out,S,mode,expectedRuns,auditN,newAuditN,start,state,fatal);
 fprintf('\n[REV185] %s: %d/%d windows completed.\n',mode,n,expectedRuns);
catch ME
 report.fatal=sprintf('%s\nRESULT OUTPUT ERROR: %s',report.fatal,ME.message);
 fprintf(2,'[REV181] Section output error (%s): %s\n',mode,ME.message);
end
end

function [cases,methods]=select172(cases,mode,settings,H)
allMethods={'MOTION_LAYER_BLOCK236','MOTION_PREFLIGHT234','MOTION_HIERARCHY233','MOTION_ISSUED_PROGRESS231','MOTION_GUARDED_PROGRESS229','MOTION_PROGRESS228','MOTION_PROGRESS_PARTIAL228','MOTION_FINAL227','MOTION_GROUND226','MOTION_PARTIAL225','MOTION_RESET224','MOTION_DWELL222','MOTION_DAMP219','MOTION_RESUME218','CBF_ONLY217','MOTION_ONLY217','MOTION_RETURN217','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_CHORD207_TRACK211_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_CHORD207_PREVIEW209_TRACK211_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_TRACK211_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_CHORD207_GUARD210_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_CHORD207_PREVIEW209_GUARD210_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_CHORD207_PREVIEW209_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_CHORD207_MIX208_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_CHORD207_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_CONT204_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_LINEZERO203_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_LOCAL200_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_BOTH200_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_STEER198_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_RET195_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_GUIDE195_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_BOTH195_HALF','GEO_STALL_CONT_FREE_SHAPE187_KEEP191_HALF','GEO_STALL_CONT_FREE_SHAPE187_GATE191_HALF','GEO_STALL_CONT_FREE_SHAPE187_RESUME191_HALF','REV162_BASELINE','GEO_STALL_CONT_FREE_SHAPE187_OFF','COMBINED','GEO','NEXT','RECOVERY','GEO_NEXT','GEO_RECOVERY','NEXT_RECOVERY','ALL171','GEO_RAMP','GEO_STALL','GEO_STALL_CONT','NEXTLEVEL_RECOVERY','NEXT_RECOVERYLEVEL','NEXTBRAKE_RECOVERY','NEXTENERGY_RECOVERY','NEXTBRAKE_SIGNED_RECOVERY','GEO_STALL_CONT_FREE','GEO_STALL_CONT_FREE_LEVEL','GEO_STALL_CONT_FREE_GEOM','GEO_STALL_CONT_FREE_LEVEL_DAMP3D','GEO_STALL_CONT_FREE_LEVEL_HALF','GEO_STALL_CONT_FREE_LEVEL_OFF','GEO_STALL_CONT_FREE_SHAPE187','GEO_STALL_CONT_FREE_SHAPE187_HALF','GEO_STALL_CONT_FREE_SHAPE188_HALF','GEO_STALL_CONT_FREE_SHAPE187_RAY_HALF','GEO_STALL_CONT_FREE_SHAPE187_RAY_NORM_HALF'};
window=[];wall=45;methods={'COMBINED','ALL171'};fullLogs=false;
switch mode
 case 'traj',names={'HEADON_SLOW','WAYPOINT_3D','HEADON_MOVING'};window=[100,80,60];methods={'GEO_STALL_CONT_FREE_LEVEL'};wall=90;
 case 'traj_slow',names={'HEADON_SLOW'};window=65;methods={'GEO','GEO_STALL'};wall=45;
 case 'cbf',names={'Z_PLUS_ROT113'};window=32;methods={'NEXTBRAKE_SIGNED_RECOVERY'};wall=60;
 case {'cbf_audit','dt_audit','dt_all'},names={};methods={};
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
if ~any(strcmp(mode,{'audit','cbf_audit','dt_audit','dt_all'})),assert(~isempty(names)&&~isempty(methods),'REV172:EmptySelection');end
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
writeText152(fullfile(data,'REPORT.txt'),sprintf(['REV183 regression / discrete snapshot audit. Mode %s; status %s.\n', ...
 'Completed WINDOWS %d/%d; attempted %d; actual intervals %d.\n', ...
 'Primary snapshot audits %d; secondary snapshot audits %d; elapsed before ZIP %.3f s.\n', ...
 'Screen window completion is not full route success. One final archive.\n%s\n'],mode,state,n,expected,numel(S),cycles,audits,newAudits,toc(start),fatal));
if isempty(out),return;end
archive179(data,out);
fprintf('[REV172 checkpoint] %s: %d/%d windows; %d intervals; %.1fs\n',state,n,expected,cycles,toc(start));
end

function archive179(data,out)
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
req={'DRONE','DRONE_PARAM_SUSPENDED_LOAD','MODEL_CLASS','STATE_CLASS','HLC_SUSPENDED_LOAD_CBF_REAL','Controller_HL_Suspended_Load','CBF_REAL_INIT','CBF_REAL_DISPATCH','CBF_REAL_SCHEME_03_PAPER_EXTENSION','CBF_REAL_SIM_INPUT_ADAPTER','CBF_TRAJ_CORRECTION_STEP','CBF_TRAJ_REFERENCE','CBF_TRAJ_PHYSICAL_PACKET','CBF_TRAJ_PHYSICAL_EVENT','WAYPOINT_REFERENCE','CBF_SIM_SPHERICAL_SENSOR','DRONE_OBSTACLES','gen_ref_waypoint_smooth','with_load_model_euler_for_HL','Model_Suspended_Load','TIME','state_copy','ra_sim_sensor_config','scene_cylinders_high_side','ground_z0','FUNCTION_CLASS_PROPERTY','PARAMETER_CLASS','wp_governor_step','CBF_REAL_D2T_INPUT_KERNEL','CBF_REAL_ANGLE_SD','CBF_REAL_D2T_JET','CBF_REAL_D2T_OBSTACLE_EVAL','CBF_REAL_D2T_SAMPLED_EVAL','CBF_REAL_D2T_ALL_EVAL','CBF_REAL_D2T_ANGLE_ROWS','CBF_REAL_D2T_CABLE_ANGLE_ROWS','wp_progress_law','wp_pack_reference','wp_compose_scalar','wp_smoothstep13','obs_rpy_matrix'};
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
runStart=tic;budgetHit=false;limitStop218=false;N=round(C.testSeconds/H);straight=strcmp(C.route,'STRAIGHT');stationary=strcmp(C.route,'STATIONARY');
routeN=zeros(3,1);if straight,d=(C.points(end,:)-C.points(1,:)).';assert(norm(d)>0);routeN=d/norm(d);end
method219=method;block236=strcmp(method,'MOTION_LAYER_BLOCK236');preflight234=block236||strcmp(method,'MOTION_PREFLIGHT234');hierarchy233=strcmp(method,'MOTION_HIERARCHY233');if hierarchy233||preflight234,method='MOTION_PROGRESS_PARTIAL228';end;issuedGuard231=strcmp(method,'MOTION_ISSUED_PROGRESS231');progressGuard229=issuedGuard231||strcmp(method,'MOTION_GUARDED_PROGRESS229');progressCarry228=progressGuard229||any(strcmp(method,{'MOTION_PROGRESS228','MOTION_PROGRESS_PARTIAL228'}));ground226=progressGuard229||any(strcmp(method,{'MOTION_GROUND226','MOTION_FINAL227','MOTION_PROGRESS228','MOTION_PROGRESS_PARTIAL228'}));partial225=progressGuard229||any(strcmp(method,{'MOTION_PARTIAL225','MOTION_FINAL227','MOTION_PROGRESS_PARTIAL228'}));reset224=strcmp(method,'MOTION_RESET224');dwell222=strcmp(method,'MOTION_DWELL222');noGuide219=strcmp(method,'MOTION_DAMP219')||dwell222||reset224||partial225||ground226;if noGuide219,method='GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_CHORD207_TRACK211_HALF';end
opts=directionOptions158();opts.trackingCap=false;opts.returnCap=true;opts.smoothReturn=true;opts.adaptiveCurve=true;opts.detourEnabled=true;opts=stallOptions162(opts,H);opts.relativeDamping=false;opts.geoDamping=contains(method,'GEO')||strcmp(method,'ALL171');opts.returnRamp174=strcmp(method,'GEO_RAMP');opts.stallAssist178=strcmp(method,'GEO_STALL')||startsWith(method,'GEO_STALL_CONT');opts.stallContinuous180=startsWith(method,'GEO_STALL_CONT');opts.freeDamping182=contains(method,'_FREE');opts.levelDetour182=startsWith(method,'GEO_STALL_CONT_FREE_LEVEL');opts.geomDir186=strcmp(method,'GEO_STALL_CONT_FREE_GEOM');opts.damp3d186=false;opts.shapeGuide187=startsWith(method,'GEO_STALL_CONT_FREE_SHAPE187')||startsWith(method,'GEO_STALL_CONT_FREE_SHAPE188');opts.commonReturn188=startsWith(method,'GEO_STALL_CONT_FREE_SHAPE188');opts.dampScale187=1;if endsWith(method,'_HALF'),opts.dampScale187=.5;elseif endsWith(method,'_OFF'),opts.dampScale187=0;end
opts.screen203=0;if contains(method,'_LINEZERO203_'),opts.screen203=1;elseif contains(method,'_SHAPEZERO203_'),opts.screen203=2;end
opts.cont204=contains(method,'_CONT204_');opts.common205=true;opts.chord207=contains(method,'_CHORD207_');opts.mix208=contains(method,'_MIX208_');opts.preview209=contains(method,'_PREVIEW209_');opts.guard210=contains(method,'_GUARD210_');opts.track211=contains(method,'_TRACK211_');
opts.local200=contains(method,'_LOCAL200_')||contains(method,'_BOTH200_');opts.phase200=contains(method,'_PHASE200_')||contains(method,'_BOTH200_');
opts.reserve199=contains(method,'_RESERVE199_');opts.steer198=contains(method,'_STEER198_');opts.keepPlane191=contains(method,'191_');opts.resume191=contains(method,'_RESUME191_');
opts.returnScale195=1;opts.guideScale195=1;opts.progress196=contains(method,'_PROGRESS196_');
if contains(method,'_RET195_')||contains(method,'_BOTH195_'),opts.returnScale195=1.5;end
if contains(method,'_GUIDE195_')||contains(method,'_BOTH195_'),opts.guideScale195=1.5;end
if contains(method,'_GATE191_'),opts.stallAssist178=false;opts.stallContinuous180=false;end
opts.vector189=contains(method,'_RAY');opts.norm189=contains(method,'_RAY_NORM');
opts.motion217=0;if strcmp(method,'CBF_ONLY217'),opts.motion217=1;elseif strcmp(method,'MOTION_ONLY217'),opts.motion217=2;elseif strcmp(method,'MOTION_RETURN217'),opts.motion217=3;elseif strcmp(method,'MOTION_RESUME218'),opts.motion217=4;end
if opts.motion217>0
 % A/B/C share the actual geometry provider and retained recovery scales.
 % No detour, autonomous damping, preview, new HLC or additional input solve.
 opts.geoDamping=false;opts.detourEnabled=false;opts.stallAssist178=false;opts.stallContinuous180=false;opts.progress196=false;
 opts.screen203=2;opts.phase200=true;opts.chord207=true;opts.track211=false;
end
% REV228: closed gate uses the existing REV162 longitudinal velocity-error
% demand only. Do not re-enable the geometric damping removed by TRACK211.
opts.progressCarry228=progressCarry228;opts.progressGuard229=progressGuard229;opts.issuedGuard231=issuedGuard231;opts.hierarchy233=hierarchy233;opts.preflight234=preflight234;
if progressCarry228,opts.track211=false;opts.geoDamping=false;end
opts.noGuide219=noGuide219;opts.dwell222=dwell222;opts.reset224=reset224;opts.partial225=partial225;opts.ground226=ground226;method=method219;
if noGuide219,opts.detourEnabled=false;opts.stallAssist178=false;opts.stallContinuous180=false;opts.progress196=false;end
s=emptySummary152(C,method,H);rng(152,'twister');
if strcmp(method,'REV162_BASELINE'),f227=which('CBF_TRAJ_CORRECTION_STEP');writeText152(fullfile(folder,'LEGACY_STEP_SOURCE_227.txt'),sprintf('%s\n%s',f227,hash169(readUtf8169(f227))));end
a=DRONE;a.parameter=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");a.parameter.set("loadmass",.14);a.parameter.set("cableL",2);
 profile=C.profile234;assert(numel(profile)==5&&all(isfinite(profile))&&all(profile>0),'REV235:Profile','Invalid test profile.');
 % Deliberate test variations, applied before model and controller initialization.
 a.parameter.set("loadmass",a.parameter.loadmass*profile(1));a.parameter.set("cableL",a.parameter.cableL*profile(2));
 a.parameter.set("mass",a.parameter.mass*profile(3));a.parameter.set("jx",a.parameter.jx*profile(4));a.parameter.set("jy",a.parameter.jy*profile(4));a.parameter.set("jz",a.parameter.jz*profile(4));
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
par=Controller_HL_Suspended_Load(H,a);par=weightVariant234(par,profile(5),folder);hlc=HLC_SUSPENDED_LOAD_CBF_REAL(a,par,3);a.controller.set_function_class('hlc_suspended',hlc);
checkOverlay169(hlc,method);
 if opts.hierarchy233||opts.preflight234,checkHierarchySource233(folder);end
 writeFlightConfig234(folder,a,hlc.param,profile);
 if opts.preflight234,opts.calibration234=prepareFlight234(a,hlc,folder);opts.calibration234.block236=block236;end
 if opts.vector189,checkVectorSource189(folder);end
assert(norm(hlc.cbfConfig.paperControlScale(:)-[100;.42725;.57001],inf)<1e-4&&hlc.cbfConfig.paperThrustRateRho==0,'REV164:WeightMismatch','Current INIT differs from the agreed center weights [100;.42725;.57001] or rho=0. Nothing has been changed.');
assert(hlc.cbfConfig.paperBodyTiltEnabled&&hlc.cbfConfig.paperCableTiltEnabled&&hlc.cbfConfig.paperGroundEnabled&&hlc.cbfConfig.paperCableObstacleEnabled,'REV164:ConstraintConfig');
global REV178_TEST_STATE
assert(strcmp(hlc.cbfConfig.paperPlaneMethod,REV178_TEST_STATE.plane194)&&hlc.cbfConfig.paperBodyTiltMaxDeg==40&&hlc.cbfConfig.paperCableTiltMaxDeg==60,'REV164:ConstraintConfig');
config=hlc.cbfConfig;physicalParameters=a.parameter.get();opts=geometryOptions186(opts,config,L,world);
% REV238: independently initialize the external candidate from ACTUAL flight data.
% Old test options remain the reference, never passed to the new initializer.
useT238=block236;shadowXZ238=false; % REV238 already measured same-state N/T differences
if useT238
 commonFolder238=fullfile(folder,'COMMON_INIT_238');mkdir(commonFolder238);
 commonSource238(fileparts(mfilename('fullpath')),commonFolder238);
 wrapper239=CBF_TRAJ_REFERENCE_T239(a,struct('dt',H,'cbfId',3,'referenceMethod',1,'waypointRef',wp,'hlc',hlc,'world',world,'preflightFolder',commonFolder238));
 commonOpts238=wrapper239.opts;commonSt238=wrapper239.st;commonBlend238=wrapper239.blend;
 assert(isequaln(opts,commonOpts238),'REV238:InitParity','Extracted initialization differs from REV236 options/calibration.');
 assert(isequaln(commonSt238,phaseInit151())&&isequaln(commonBlend238,-expm1(-H/.15)),'REV238:InitParity','Initial state or blend differs.');
 assert(isequaln(CBF_TRAJ_T238_COMMON('reset'),commonSt238),'REV238:ResetParity','Reset differs.');
 migrationFixture238(commonOpts238,commonBlend238,commonFolder238);
 wrapper239.reset();assert(isequaln(wrapper239.st,commonSt238)&&isempty(wrapper239.lastFlightTime),'REV239:Reset','Wrapper reset differs.');
end
save(fullfile(folder,'RUN_CONFIG.mat'),'config','physicalParameters','par','C','H','init','opts','routeN','routeDuration','goalLoad','-v7');
sensor=CBF_SIM_SPHERICAL_SENSOR(a,world,ra_sim_sensor_config(5));
st=phaseInit151();blend=-expm1(-H/.15);evt=struct('valid',false,'active',false,'gate',false,'why','FIRST_SAMPLE');
tm=TIME(0,H,C.duration);a.cha='t';
assert(ismethod(hlc,'confirmApplication')&&ismethod(wp,'completeProgressCommand'),'REV164:CurrentInterface');
wp.deferProgressCommand=true;
useCommon185=false;parity185=0;parityMs185=0;previous185=[];precursor185=[];
if opts.preview209
 opts.previewReference209=wp.generator.evaluate;opts.previewEnd209=routeDuration;opts.previewOffset209=[0;0;L];
end
if useCommon185,common185=CBF_TRAJ_REFERENCE(a,struct('dt',H,'referenceMethod',1,'waypointRef',wp,'hlc',hlc));end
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
ProgressGuard229=nan(N,3);Return200=nan(N,12);Chord207=nan(N,7);Ground226=nan(N,5);Mix208=nan(N,5);Preview209=nan(N,9);Progress196=nan(N,9);Vector189=nan(N,14);Geom186=nan(N,10);Plane191=nan(N,7);Damp187=nan(N,11);boundary180=cell(3,1);groundBoundary182=cell(3,1);Gov177=nan(N,8);ReturnAuthority174=nan(N,1);Phase=strings(N,1);Reason=Phase;CBFStatus=Phase;EventReason=Phase;names=cell(N,1);stages=cell(N,1);n=0;err='';
HlcState212=nan(N,19);HlcJet212=nan(N,28);
P212=[a.parameter.get(["mass", "jx", "jy", "jz", "gravity", "loadmass", "cableL"]), 0, 0];
parity238=nan(N,4);shadow238=nan(N,19);wrapperParity239=nan(N,5);
hlcCalls190=0; evidence202=cell(N,1); Cont204=nan(N,6); Identity204=strings(N,1);known204=strings(0,1);
for k=1:N
 try
  tm.t=(k-1)*H;tm.k=k;
  % Causal order: sensor, true state, waypoint/SLOAD equivalent, correction, HLC+CBF, plant.
  allStart=tic;tt=tic;a.sensor.result=sensor.do(tm,'f');sensMs=1000*toc(tt);
  % The previous interval was confirmed at the end of the preceding iteration.
  a.estimator.result.state=a.plant.state;tt=tic;
  base=wp.do(tm,'f');base=flightOffset152(base,L);before=base.state.xd(:);wpMs=1000*toc(tt);
  if opts.preview209,opts.previewTime209=wp.virtualTime;end
  prevEvt=evt;tt=tic;
  parts=[];if evt.gate||opts.geoDamping||(opts.progressGuard229&&(evt.active||st.mode~=0)),parts=a.sensor.result.cbfObservedWorld.parts;end
  evp=struct('active',evt.active,'returnGate',evt.gate,'same204',false);
  if opts.cont204
   if st.mode==0,known204=strings(0,1);end
   Identity204(k)="NO_PREVIOUS_ACTIVE";
   if k>1&&evt.active
    [known204,evp.same204,Identity204(k)]=continuationEvidence204(known204,evidence202{k-1},evt.valid,Diag(k-1,9)==1&&Diag(k-1,10)==0,Raw(k-1,:));
    if evp.same204&&(isempty(parts)||~any(string({parts.obstacleName})==known204)),evp.same204=false;Identity204(k)="SAME_SET_NOT_OBSERVED";end
   end
  end
  pd=a.plant.state.p(:);p=a.plant.state.pL(:);v=a.plant.state.vL(:);
  partial=emptyPartial164();
  if strcmp(method,'REV162_BASELINE')
   [st,after,g]=CBF_TRAJ_CORRECTION_STEP(st,evp,p,v,pd,before,parts,blend,opts);
  else
   if useCommon185
    % Compare the actual production wrapper, not only its step function.
    % Reference law is test-only; do not apply its governor a second time.
    pt185=tic;[refSt,refAfter,refG,refPartial]=candidateStep164(st,evp,p,v,pd,before,parts,blend,opts,trajMethod);pm185=1000*toc(pt185);parityMs185=parityMs185+pm185;
    a.reference.result=base;actual185=common185.do(tm,'f');st=common185.st;after=actual185.state.xd(:);log185=actual185.cbfTraj;
    assert(isequaln(st,refSt)&&isequaln(after,refAfter)&&isequaln(log185.returnGeometryBlocked,refG.blocked)&&isequaln(log185.returnAllowed,refG.allowed)&&isequaln(log185.partialMask,refPartial.mask)&&isequaln(log185.partialApplied,refPartial.applied)&&isequaln(log185.stallStart,refG.stallStart)&&strcmp(log185.sourceStatus,refG.reason)&&isequaln(log185.physicalPrevious.active,evp.active)&&isequaln(log185.physicalPrevious.returnGate,evp.returnGate),'REV185:TrajectoryClassParity','Actual production class differs from REV183 reference.');
    parity185=parity185+1;base=actual185;g=refG;g.geometryMs=log185.geometryMs;g.detourMs=log185.detourMs;partial=refPartial;partial.ms=log185.partialMs;
   elseif useT238
    % Only the external common kernel is used for the applied trajectory.
    priorSt238=st;
    baseSnapshot239=base.state;clockBefore239=[wp.virtualTime;wp.rateState(:)];a.reference.result=base;
    actual239=wrapper239.do(tm,'f');st=wrapper239.st;after=actual239.state.xd(:);
    g=wrapper239.lastGuide239;partial=wrapper239.lastPartial239;
    log239=actual239.cbfTraj;base=actual239;
   else
    [st,after,g,partial]=candidateStep164(st,evp,p,v,pd,before,parts,blend,opts,trajMethod);
   end
  end
  if opts.vector189&&st.mode~=0
   [st,after,Vector189(k,:)]=vectorStep189(st,after,before,a.estimator.result.state,par,a.parameter,opts);
  end
  if ~useCommon185&&~useT238&&any(after~=before),base.state=state_copy(base.state);base.state.xd=after;base.state.p=after(1:3);base.state.v=after(5:7);end
  phase=phaseName151(st.mode);a.reference.result=base;ReturnAuthority174(k)=st.returnAuthority174;
  correctionMs=1000*toc(tt);
  blocked=g.blocked;returnAllowed=g.allowed;geometryMs=g.geometryMs;directionWeight=g.directionWeight;curveAllowance=g.curveAllowance;
  detWeight=g.detourWeight;detGuide=g.detourGuide;detTangent=g.detourTangent;detMs=g.detourMs;desiredTracking=g.desiredTracking;
  blockerName=string(g.blockerName);blockerComponent=g.blockerComponent;stallStart=g.stallStart;reason=g.reason;
  if useT238
   % Wrapper owns the only governor command and state copy. Included in correctionMs.
  elseif ~useCommon185,tt=tic;wp.completeProgressCommand(before(1:3),true);
   wpMs=wpMs+1000*toc(tt);
  else,wpMs=wpMs+log185.governorMs;end
  resetDiag169();tt=tic;hlcCalls190=hlcCalls190+1;cr=hlc.do(tm,'f');a.controller.result=cr;ctrlMs=1000*toc(tt);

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
  % Existing controller outputs; copy only, no new calculation of inputs.
  HlcState212(k,:)=double(cr.x(:)).';HlcJet212(k,:)=double(cr.xd(:)).';
  xx=a.plant.state.get();assert(numel(xx)==24&&isreal(xx)&&all(isfinite(xx)),'REV164:PlantNonfinite');
  assert(numel(after)==28&&all(isfinite(after))&&isreal(after),'REV164:ReferenceNonfinite');
  assert(isequal(after(9:28),before(9:28))&&isequal(after([4 8]),before([4 8])),'REV164:HighOrderChanged');assert(~strcmp(phase,'RETURN')||(prevEvt.gate&&returnAllowed),'REV164:ReturnGateLost');
  [tmin,tmax]=thrustRange152(h,H);[dh,dg,dd,sl,so,sg]=barriers152(c);
  X(k+1,:)=xx.';B(k,:)=before.';J(k,:)=after.';U(k,:)=u.';Raw(k,:)=raw.';Hold(k,:)=[h.T0,h.q0,h.nu,h.Tend,h.qEnd,tmin,tmax,tmax-tmin];
  T(k,:)=[sensMs,wpMs,correctionMs,packetMs,correctionMs+packetMs,1000*cr.controllertime,getnum152(c,'elapsedMs'),ctrlMs,plantMs];
  G(k,:)=[wp.virtualTime,wp.rateState(6),wp.heldRateCommand,wp.lastPositionError];
  Diag(k,:)=[loopMs,offlinePacketMs,double(prevEvt.valid),double(prevEvt.active),double(prevEvt.gate),double(evt.valid),double(evt.active),double(evt.gate),double(c.success),getnum152(c,'appliedWithoutCertificate'),getnum152(c,'nominalFeasible'),getnum152(c,'observedParts'),getnum152(c,'paperCurrentTensionN'),dh,dg,dd,sl,so,sg,getnum152(c,'solverUsed'),double(any(strcmp(a.sensor.result.cbfSensorReport.detectedObjectNames,'d')))];
  Guide(k,:)=[blocked,double(returnAllowed),geometryMs,directionWeight,curveAllowance];Det(k,:)=[detWeight,detMs,detGuide.',detTangent.'];Demand(k,:)=desiredTracking.';Blocker(k)=blockerName;BlockerComponent(k)=blockerComponent;
  if isfield(g,'progressGuard229'),ProgressGuard229(k,:)=g.progressGuard229;end
  if isfield(g,'return200'),Return200(k,:)=g.return200;end
  if isfield(g,'chord207'),Chord207(k,:)=g.chord207;end
  if isfield(g,'ground226'),Ground226(k,:)=g.ground226;end
  if isfield(g,'mix208'),Mix208(k,:)=g.mix208;end
  if isfield(g,'preview209'),Preview209(k,:)=g.preview209;end
  if isfield(g,'cont204'),Cont204(k,:)=g.cont204;end
  if isfield(g,'progress196'),Progress196(k,:)=g.progress196;end
  if isfield(g,'geom186'),Geom186(k,:)=g.geom186;end
  if isfield(g,'plane191'),Plane191(k,:)=g.plane191;end
  if isfield(g,'damp187'),Damp187(k,:)=g.damp187;end
  Peak(k,:)=peak.';Phase(k)=string(phase);Reason(k)=string(reason);CBFStatus(k)=string(c.status);EventReason(k)=string(evt.why);
  if ~C.compact&&isfield(c,'constraintNames')&&isfield(c,'paperAllStages'),names{k}=c.constraintNames;stages{k}=c.paperAllStages;end
  Stall(k,:)=[st.stallCount*H,double(st.stallLatched),double(stallStart)];
  [Policy(k,:),PolicyStatus(k)]=readDiag169();
  Partial(k,:)=[partial.applied,partial.ms,partial.checks,partial.mask(:).',partial.f(:).',partial.projectedError(:).',double(partial.localEvaluated),double(partial.fullEvaluated)];n=k;
  if isempty(firstFailure)&&~c.success,firstFailure=struct('time',tm.t,'state',X(k,:).','originalJet',before,'modifiedJet',after,'nominal',raw,'applied',u,'diagnostics',c,'config',hlc.cbfConfig,'observedWorld',a.sensor.result.cbfObservedWorld,'policyContext',lastContext169());end
  if ~c.success,failureCount=failureCount+1;lastFailureContext=struct('time',tm.t,'context',lastContext169(),'status',string(c.status),'applied',u,'hold',h,'state',X(k,:).');if failureCount<=numel(failureContexts),failureContexts{failureCount}=lastFailureContext;end,end
  % Record first lower-stage loss, near-boundary, negative h even if solver reports success.
  if isfinite(so)&&so< -1e-8&&isempty(precursor185)&&~isempty(previous185),precursor185=previous185;end
  if isfinite(so)&&so>=-1e-8&&isfinite(dh)
   lc185=lastContext169();if ~isempty(lc185),previous185=struct('context',lc185,'u',[h.nu;u(2:3)],'time',tm.t);end
  else,previous185=[];end
  flags180=[isfinite(so)&&so< -1e-8,isfinite(dh)&&dh<=.02,isfinite(dh)&&dh<0];
  for j180=1:3
   if flags180(j180)&&isempty(boundary180{j180}),lc180=lastContext169();if ~isempty(lc180),boundary180{j180}=struct('time',tm.t,'context',lc180,'status',string(c.status),'applied',u,'hold',h,'state',X(k,:).','obstacleH',dh,'stage',so);end;end
  end
  % REV182: first ground lower-stage loss, near boundary, negative h.
  flags182=[isfinite(sg)&&sg< -1e-8,isfinite(dg)&&dg<=.02,isfinite(dg)&&dg<0];
  for j182=1:3
   if flags182(j182)&&isempty(groundBoundary182{j182}),lc182=lastContext169();if ~isempty(lc182),groundBoundary182{j182}=struct('time',tm.t,'context',lc182,'status',string(c.status),'applied',u,'hold',h,'state',X(k,:).','groundH',dg,'stage',sg);end;end
  end
  % Outside measured control/plant window: actual applied one-hold model audit.
  if false % REV190: omit redundant one-hold model replay
   try
    lc=lastContext169();yp=flow171(lc.a,[h.nu;u(2:3)],2);
    PredictionCheck(k,:)=[norm(yp(8:10)-reshape(xx(13:15),3,1)),norm(yp(11:13)-reshape(xx(16:18),3,1))];
   catch
    % NaN explicitly means unavailable, never a successful prediction.
   end
  end
  % Diagnostic snapshot after measured control interval; no new evaluation.
  if evt.active||~evt.gate,evidence202{k}=captureEvidence202(c,raw,lastContext169());end
  % All comparisons below occur AFTER the measured online/plant interval.
  % They are diagnostic only; do not publish any shadow state/jet or run HLC.do.
  if useT238
   tp238=tic;
   [refS238,refJ238,refD238,refP238]=candidateStep164(priorSt238,evp,p,v,pd,before,parts,blend,opts,trajMethod);
   stateOK238=isequaln(st,refS238);
   jetErr238=max(abs(after(:)-refJ238(:)));
   diagOK238=isequaln(stripTime238(g),stripTime238(refD238))&&isequaln(rmfield(partial,'ms'),rmfield(refP238,'ms'));
   sameEvent239=isequal(log239.physicalPrevious.valid,prevEvt.valid)&&isequal(log239.physicalPrevious.active,evp.active)&&isequal(log239.physicalPrevious.returnGate,evp.returnGate);
   if k==1,sourceOK239=isnan(log239.sourceIntervalStart);else,sourceOK239=abs(log239.sourceIntervalStart-(tm.t-H))<=1e-10;end
   baseOK239=isequaln(baseSnapshot239.xd(:),before)&&isequaln(log239.before28,before)&&isequaln(log239.after28,after);
   clockOK239=isequaln(clockBefore239,[wp.virtualTime;wp.rateState(:)])&&wp.heldRateCommand==1&&abs(wp.virtualTime-tm.t)<=1e-8;
   publishedOK239=isequaln(actual239.state.p(:),after(1:3))&&isequaln(actual239.state.v(:),after(5:7));
   wrapperParity239(k,:)=[sameEvent239,sourceOK239,baseOK239,clockOK239,publishedOK239];
   diagOK238=diagOK238&&all(wrapperParity239(k,:)==1);
   parity238(k,:)=[double(stateOK238),jetErr238,double(diagOK238),1000*toc(tp238)];
   assert(stateOK238&&isequaln(after,refJ238)&&diagOK238,'REV238:StepParity','External T differs from REV236 at t=%.9g.',tm.t);
   % Same state, same previous filter, same original jet, N vs T demand.
   % Only for closed-gate corrected VX ticks: test causal contribution without
   % conflating it with a separately flown N history.
   if shadowXZ238&&~evp.returnGate&&(evp.active||priorSt238.mode~=0)
    shadow238(k,:)=sameState238(priorSt238,evp,p,v,pd,before,parts,blend,opts,trajMethod,after,g,hlc,par,P212,HlcState212(k,:).',HlcJet212(k,:).',raw);
   end
  end
  recordedCycleMs=1000*toc(allStart);ExtraTime(k,:)=[controlCycleMs,recordedCycleMs-loopMs,recordedCycleMs,syncMs];
  if mod(k,400)==0,fprintf('  t=%6.1f/%g, phase=%s, load=(%.2f,%.2f,%.2f), wall=%.1fs\n',tm.t,C.testSeconds,phase,xx(13),xx(14),xx(15),toc(runStart));end
  % REV230 simulation-only: negative reported h and tilt crossings are logged
  % offline, NOT a test stop. Keep model-domain/physical-input stop guards.
  % Current reported h and next sampled physical angles/heights. No extra plant solve.
  body218=acosd(max(-1,min(1,cos(xx(4))*cos(xx(5)))));
  cable218=acosd(max(-1,min(1,-xx(21)/max(norm(xx(19:21)),realmin))));
  flag218=[body218>config.paperBodyTiltMaxDeg+1e-8,cable218>config.paperCableTiltMaxDeg+1e-8,min(xx([3,15]))<0,isfinite(dh)&&dh<0,isfinite(dg)&&dg<0,tmin<-1e-8||tmax>20+1e-8,any(abs(u(2:4))>1+1e-8)];
  if any(flag218([3,6,7]))
   limitStop218=true;writetable(array2table([tm.t,tm.t+H,double(flag218),body218,cable218,dh,dg],'VariableNames',{'intervalStart','intervalEnd','bodyLimit','cableLimit','heightBelowZero','reportedObstacleHNegative','reportedGroundHNegative','thrustLimit','torqueLimit','nextBodyTiltDeg','nextCableTiltDeg','currentObstacleH','currentGroundH'}),fullfile(folder,'SAMPLED_LIMIT_STOP_218.csv'));break;
  end
  if k<N&&toc(runStart)>=C.wallBudget,budgetHit=true;break;end
 catch ME
  err=getReport(ME,'extended','hyperlinks','off');fprintf(2,'[REV169] %s t=%.3f: %s\n',method,tm.t,ME.message);break
 end
end
% Every completed interval, including the last, is already confirmed.
if useT238
 writeParity238(folder,parity238,n,N,H);
 A239=wrapperParity239(1:n,:);
 oldMode239=wrapper239.st.mode;wrapper239.reset();
 resetOK239=isequaln(wrapper239.st,commonSt238)&&isempty(wrapper239.lastFlightTime)&&isempty(wrapper239.lastGuide239)&&isempty(wrapper239.lastPartial239);
 writetable(table(oldMode239,resetOK239,'VariableNames',{'priorMode','resetParity'}),fullfile(folder,'WRAPPER_RESET_SUMMARY_239.csv'));
 if ~resetOK239,err=sprintf('%s\nREV239: final wrapper reset mismatch',err);end
 names239={'event','sourceTime','baseJetUnchanged','unityClock','publishedPV'};
 writetable(table(string(names239(:)),repmat(N,5,1),repmat(n,5,1),sum(A239==1,1).',sum(A239~=1,1).','VariableNames',{'check','planned','recorded','matched','notMatched'}),fullfile(folder,'WRAPPER_PARITY_SUMMARY_239.csv'));
 if shadowXZ238,writeShadow238(folder,shadow238,n,H);end
end
if useCommon185,writetable(table(parity185,n,parityMs185,parity185==n,'VariableNames',{'matchedClassCycles','completedIntervals','referenceComparisonMs','allCompletedMatched'}),fullfile(folder,'TRAJ_CLASS_PARITY_185.csv'));end
if ~isempty(precursor185)
 save(fullfile(folder,'PRECURSOR_185.mat'),'precursor185','H','-v7');
 % Save precursor only in focused trajectory test; no extra offline CBF optimization.
end
if ~isempty(err),writeText152(fullfile(folder,'ERROR.txt'),err);end
s.cycles=n;s.completed=n==N&&isempty(err)&&~limitStop218;s.stopReason="FULL_HORIZON";
if C.testSeconds<C.duration-1e-9,s.stopReason="SCREEN_WINDOW";end
if limitStop218,s.stopReason="SAMPLED_LIMIT_STOP_218";elseif budgetHit,s.stopReason="WALL_BUDGET";elseif ~s.completed,s.stopReason="EXECUTION_ERROR";end
s.lastTime=n*H;s.flightWallSeconds=toc(runStart);s.fullHorizonCompleted=s.completed&&C.testSeconds>=C.duration-1e-9;
% Save raw diagnostics including final integrated state. A completed interval is counted only after plant advance.
X=X(1:n+1,:);B=B(1:n,:);J=J(1:n,:);U=U(1:n,:);Raw=Raw(1:n,:);Hold=Hold(1:n,:);T=T(1:n,:);Diag=Diag(1:n,:);G=G(1:n,:);Peak=Peak(1:n,:);Guide=Guide(1:n,:);Det=Det(1:n,:);Demand=Demand(1:n,:);Blocker=Blocker(1:n);Phase=Phase(1:n);Reason=Reason(1:n);CBFStatus=CBFStatus(1:n);EventReason=EventReason(1:n);names=names(1:n);stages=stages(1:n);ExtraTime=ExtraTime(1:n,:);Stall=Stall(1:n,:);BlockerComponent=BlockerComponent(1:n,:);Partial=Partial(1:n,:);
if ~isempty(firstFailure),save(fullfile(folder,'FIRST_CBF_FAILURE.mat'),'firstFailure','physicalParameters','H','-v7');end
if failureCount>0,failureContexts=failureContexts(1:min(failureCount,numel(failureContexts)));if failureCount>numel(failureContexts),failureContexts{end+1}=lastFailureContext;end;save(fullfile(folder,'FAILURE_CONTEXTS.mat'),'failureContexts','failureCount','H','-v7');end
if any(~cellfun(@isempty,boundary180)),save(fullfile(folder,'BOUNDARY_CONTEXTS_180.mat'),'boundary180','H','-v7');end
if any(~cellfun(@isempty,groundBoundary182)),save(fullfile(folder,'GROUND_CONTEXTS_182.mat'),'groundBoundary182','H','-v7');end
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
writetable(table(n,hlcCalls190,'VariableNames',{'completedIntervals','HLCInvocations'}),fullfile(folder,'CALL_COUNTS_190.csv'));
if n==0,return;end
if opts.vector189,vectorReport189(folder,Vector189(1:n,:),X,B,J,Raw,U,Phase,G,H,a.parameter,opts);end
GT=array2table(Geom186(1:n,:),'VariableNames',{'guideSelected','candidatesChecked','latchedReuse','groundHStart','groundHPreviewEnd','groundRequired','obstaclePreviewSlack','returnChordScore','goalDistance','guideVz'});GT.time=(0:n-1)'*H;writetable(GT,fullfile(folder,'GUIDE_GEOMETRY_187.csv'));
PT=array2table(Plane191(1:n,:),'VariableNames',{'existingPlane','fullPreviewOK','testedLookM','oldNewAxisDot','resumeEligible','resumeApplied','speedAtStallCheck'});PT.time=(0:n-1)'*H;writetable(PT,fullfile(folder,'PLANE_DETAIL_191.csv'));
DT=array2table(Damp187(1:n,:),'VariableNames',{'rawX','rawY','rawZ','scaledX','scaledY','scaledZ','scale','actualSpeed','referenceSpeed','detourOverride','prevActive'});DT.time=(0:n-1)'*H;writetable(DT,fullfile(folder,'DAMPING_TERMS_187.csv'));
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
D=[D,array2table(Cont204(1:n,:),'VariableNames',{'sameEligible204','screenChecked204','screenClear204','oldAuthority204','used204','screenMs204'})];D.identity204=Identity204(1:n);
D.phase=Phase;D.reason=Reason;D.returnAuthority174=ReturnAuthority174(1:n);D.returnEffective174=zeros(n,1);ix174=Phase=="RETURN";D.returnEffective174(ix174)=1-Guide(ix174,4).*(1-D.returnAuthority174(ix174));D.cbfStatus=CBFStatus;D.currentEventReason=EventReason;
if opts.phase200,D.returnEffective174=ReturnAuthority174(1:n);end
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
assert(~any(D.partialApplied>0 & (D.prevGate~=1|D.prevActive==1|D.returnGeometryBlocked~=1|D.phase~="CARRY"|(D.detourWeight>0&~opts.mix208))),'REV164:PartialGate');
assert(all(D.controlCycleMs<=D.loopMs+1e-9&D.loopMs<=D.recordedCycleMs+1e-9),'REV164:TimingOrder');
D=[D,array2table(Progress196(1:n,:),'VariableNames',{'progressWindowReady196','actualChord196','referenceChord196','referenceMonotone196','progressRatio196','progressLow196','sameObservedBlocker196','progressStart196','progressAssist196'})];
if opts.progress196
 writetable(D(:,{'time','phase','prevActive','prevGate','referenceSpeed','actualSpeed','originalPError','blockingObstacle','blockingComponent','returnGeometryBlocked','stallStart','stallLatched','detourWeight','progressWindowReady196','actualChord196','referenceChord196','referenceMonotone196','progressRatio196','progressLow196','sameObservedBlocker196','progressStart196','progressAssist196'}),fullfile(folder,'STALL_PROGRESS_196.csv'));
 assert(~any(D.progressStart196==1 & (D.progressWindowReady196~=1|D.progressLow196~=1|D.sameObservedBlocker196~=1|D.returnGeometryBlocked~=1|D.stallStart~=1)),'REV196:ProgressGate');
end
D=[D,array2table(Chord207(1:n,:),'VariableNames',{'chordTest207','chordClear207','chordGap207','chordGround207','chordLocal207','chordLocalSlack207','chordUsed207'})];
D=[D,array2table(Ground226(1:n,:),'VariableNames',{'groundTest226','groundStart226','groundFullSlack226','groundCandidateSlack226','groundVeto226'})];
D=[D,array2table(Mix208(1:n,:),'VariableNames',{'mixTest208','mixUsed208','mixGuideRate208','mixSelectedRate208','mixComponentRate208'})];
D.activeStallAssist178=opts.stallAssist178 & (D.prevActive==1|opts.stallContinuous180) & D.prevGate~=1 & (D.referenceSpeed>=opts.fullDirectionSpeed | opts.resume191 | D.progressAssist196==1) & D.detourWeight>0;
validDetourGate=(D.prevGate==1 & D.prevActive~=1)|D.activeStallAssist178;
assert(~any(D.detourWeight>0 & (~validDetourGate | D.returnGeometryBlocked~=1 | D.phase~="CARRY" | D.stallLatched~=1)),'REV178:DetourGate');
assert(~any(D.stallStart==1 & (D.stallDwellSeconds<opts.stallTime-1e-12 | (D.actualSpeed>opts.stallSpeed+1e-12 & D.progressStart196~=1) | (D.detourWeight<=0 & ~opts.shapeGuide187))), 'REV164:StallStart');
D=[D,array2table(Gov177(1:n,:),'VariableNames',{'govSelectedScale','govOriginalViolation','govSelectedViolation','govPreviewT','govPreviewTauX','govPreviewTauY','govPreviewTauZ','govActualRawDifference'})];
D.bodyBQNegative174=P169.bodyInitialBQ<0;D.cableBNegative174=P169.cableInitialB<0;D.cablePsiNegative174=P169.cableInitialPsi<0;
D=[D,array2table(ProgressGuard229(1:n,:),'VariableNames',{'progressGuardChecked229','progressScale229','progressChordSlack229'})];
D.lowerOrUncertified=contains(CBFStatus,'UNCERTIFIED')|D.uncertified==1|D.minObstacleStage<-1e-8|D.minGroundStage<-1e-8;
% Distinguish lower-stage loss, numerical decision failure and geometry intersection.
safetyEvents157(D,ST,folder);
writetable(D,fullfile(folder,'DETAIL.csv'));
try,continuationAudit230(folder,D,ST,H,config);catch ME,writeText152(fullfile(folder,'CONTINUATION_AUDIT_ERROR_230.txt'),getReport(ME,'extended','hyperlinks','off'));end
% Exact original and modified target jets and each named barrier stage for later analysis.
if C.compact,save(fullfile(folder,'JETS.mat'),'B','J','H','-v7');else,save(fullfile(folder,'JETS_AND_STAGES.mat'),'B','J','names','stages','H','-v7');end
try,swingAudit223(D,X,world,folder,H);catch ME,writeText152(fullfile(folder,'SWING_AUDIT_ERROR_223.txt'),getReport(ME,'extended','hyperlinks','off'));end
try,systemAudit224(D,X,world,folder,H,opts);catch ME,writeText152(fullfile(folder,'SYSTEM_AUDIT_ERROR_224.txt'),getReport(ME,'extended','hyperlinks','off'));end
if straight,try,transverseAudit227(folder,D,X,B,J,H,opts,world,routeN);catch ME,writeText152(fullfile(folder,'TRANSVERSE_AUDIT_ERROR_227.txt'),getReport(ME,'extended','hyperlinks','off'));end,end
try,groundAudit226(folder,D,X,B,J,H,opts,goalLoad);catch ME,writeText152(fullfile(folder,'GROUND_AUDIT_ERROR_226.txt'),getReport(ME,'extended','hyperlinks','off'));end
try,lowSpeedAudit225(folder,D,X,B,J,H,opts);catch ME,writeText152(fullfile(folder,'LOW_SPEED_AUDIT_ERROR_225.txt'),getReport(ME,'extended','hyperlinks','off'));end
returnAudit200(folder,D,X,B,J,Return200(1:n,:),H,opts);
phaseEpisodes201(folder,D,X,B,J,H,opts);
identityAudit202(folder,D,X,evidence202(1:n),H);
corridorAudit203(folder,D,opts);
continuationAudit204(folder,D,opts);
if strcmp(method,'REV162_BASELINE')
 writeText152(fullfile(folder,'COMMON_GEOMETRY_PARITY_205_NOT_APPLICABLE.txt'),'Legacy STEP does not use REV205 common return screen.');
else
 commonAudit205(folder,D,X,opts,world);
end
try,progressCarryAudit228(folder,D,X,B,J,H,opts);if opts.hierarchy233,hierarchyAudit233(folder,D,H,hlc,par,P212,HlcState212(1:n,:),HlcJet212(1:n,:),Raw);end;if opts.preflight234,preflightAudit234(folder,D,X,B,opts);end;catch ME,writeText152(fullfile(folder,'PROGRESS_CARRY_AUDIT_ERROR_228.txt'),getReport(ME,'extended','hyperlinks','off'));end
routeCoverage206(folder,D,X,B,J,H);
chordAudit207(folder,D,H,opts);
mixAudit208(folder,D,H,opts);
previewAudit209(folder,D,Preview209(1:n,:),opts);
guardAudit210(folder,D,J,Return200(1:n,:),opts);
trackAudit211(folder,D,X,B,J,H,opts);
try,motionAudit217(folder,D,X,B,J,H,opts);resumeAudit218(folder,D,X,B,J,H,opts);dampingAudit219(folder,D,X,B,J,H,opts);catch ME,writeText152(fullfile(folder,'MOTION_AUDIT_ERROR_217.txt'),getReport(ME,'extended','hyperlinks','off'));end
try,theoryAudit212(folder,D,X,B,J,Raw,H,opts,hlc,par,P212,HlcState212(1:n,:),HlcJet212(1:n,:));catch ME,writeText152(fullfile(folder,'THEORY_AUDIT_ERROR_212.txt'),getReport(ME,'extended','hyperlinks','off'));end
try,regressionAudit192(folder,D,X,B,J,H,opts,a.parameter);catch ME,writeText152(fullfile(folder,'REGRESSION_AUDIT_ERROR_192.txt'),getReport(ME,'extended','hyperlinks','off'));end
try,generalizationAudit193(folder,D,X,B,J,H,opts,config,world,L);catch ME,writeText152(fullfile(folder,'GENERALIZATION_AUDIT_ERROR_193.txt'),getReport(ME,'extended','hyperlinks','off'));end
try,planeAudit194(folder,boundary180,config.paperPlaneMethod);catch ME,writeText152(fullfile(folder,'PLANE_AUDIT_ERROR_194.txt'),getReport(ME,'extended','hyperlinks','off'));end
try,progressAudit195(folder,D,X,B,J,H,opts,world,goalLoad);catch ME,writeText152(fullfile(folder,'PROGRESS_AUDIT_ERROR_195.txt'),getReport(ME,'extended','hyperlinks','off'));end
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
if endsWith(kind,'221'),ref=curveRoute221(kind,speed);return;end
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
if isfield(o,'motion217')&&o.motion217>0
 [s,after,d,partial]=motionStep217(s,evt,p,v,pD,before,parts,blend,o,d,partial);return;
end
useProgress196=isfield(o,'progress196')&&o.progress196;
d.progress196=nan(1,9);progressLow196=false;d.cont204=[0,0,0,s.returnAuthority174,0,0];
if useProgress196
 [s,progressLow196,d.progress196]=progressWindow196(s,p,before(1:3),before(5:7),parts,o);
end
if ~evt.active&&s.mode==0,return;end
vb=before(5:7);ep=p-before(1:3);ev=v-vb;
[n,d.directionWeight,sp]=localDirection(vb,o);w=d.directionWeight;
stallChecked=false;veto210=false;
o.referenceDirection182=n;o.referenceWeight182=w;
continuous=isfield(o,'stallContinuous180')&&o.stallContinuous180;
resume191=isfield(o,'resume191')&&o.resume191;hasPlane191=norm(s.detourAxis)>1e-10&&~isempty(s.detourName);
assist=isfield(o,'stallAssist178')&&o.stallAssist178&&s.mode==1&&(evt.active||continuous)&&~evt.returnGate&&(sp>=o.fullDirectionSpeed||(resume191&&hasPlane191))&&(norm(v)<=o.stallSpeed||s.stallLatched);
if useProgress196
 % A complete displacement window is a dwell test in its own right. Keep
 % existing absolute-speed and static-reference behavior, add moving case.
 progressAssist196=o.stallAssist178&&s.mode==1&&(evt.active||continuous)&&~evt.returnGate&&sp>o.zeroDirectionSpeed&&(progressLow196||(s.stallLatched&&isfield(s,'progress196')&&s.progress196.activated));
 assist=assist||progressAssist196;d.progress196(9)=double(progressAssist196);
end
d.plane191=nan(1,7);d.return200=nan(1,12);d.chord207=nan(1,7);d.mix208=nan(1,5);d.preview209=nan(1,9);
local200=isfield(o,'local200')&&o.local200;
% Only return-gated corridor/partial checks use the new options. Keep guide
% geometry, outward demand, and active-CBF stall logic unchanged.
og=o;screen203=0;if isfield(o,'screen203')&&evt.returnGate&&~evt.active,screen203=o.screen203;end
if evt.returnGate||assist
    d.blocked=false;
    useCommon=isfield(o,'commonReturn188')&&o.commonReturn188;
    if ~isempty(parts)||useCommon||screen203==2||(local200&&evt.returnGate&&~evt.active)
        gt=tic;
        if useCommon,[o.pairs188,o.ground188,o.normal188]=guideGeometry187(p,pD,parts,o);end
        og=o;
        if screen203>0,og.margin=0;end % remove only extra return reserve; keep curve allowance
        if screen203==2
            if isfield(o,'geometrySpec205'),o.geometryPacket205=geometryFromSpec205(o.geometrySpec205,p,pD,parts);og=o;og.margin=0;end
            [og.pairs188,og.ground188,og.normal188]=guideGeometry187(p,pD,parts,o);
        end
        % REV226: obstacle corridor and physical-plane screen have different
        % semantics. The plane uses the actual selected translation and
        % actual candidate velocity chord, not the artificial tangent strip.
        useGround226=isfield(o,'ground226')&&o.ground226&&isfield(og,'normal188')&&~isempty(og.normal188);
        if useGround226
            og.floorNormal226=og.normal188;og.floorGaps226=og.ground188;
            og.normal188=[]; % obstacle geometry unchanged; explicit plane test below
        end
        [d.blocked,d.curveAllowance,ib]=returnBlocked(parts,p,pD,ep,n,w,sp,before(9:11),og);
        % Alternative only after the existing full transverse corridor blocks.
        % Use the SAME packet and extent; do not allow a short local chord alone.
        if screen203==2&&d.blocked&&isfield(o,'chord207')&&o.chord207&&w>0
            [vc207,~]=returnCandidate200(s,ep,ev,v,n,w,blend,o);
            [ok207,d.chord207]=fullTarget207(og.pairs188,og.ground188,og.normal188,ep,n,w,d.curveAllowance,vc207,og);
            if ok207,d.blocked=false;ib=0;end
        end
        if useGround226
            [vc226,~]=returnCandidate200(s,ep,ev,v,n,w,blend,o);
            sf226=groundSlack226(og.floorGaps226,og.floorNormal226,-ep);
            sc226=groundSlack226(og.floorGaps226,og.floorNormal226,partialChord225(vc226,o));
            veto226=sf226< -1e-10||sc226< -1e-10;
            d.ground226=[1,min(og.floorGaps226),sf226,sc226,double(veto226)];
            if veto226,d.blocked=true;if d.chord207(7)==1,d.chord207(7)=0;end;end % vetoed chord not admitted
        end
        % Keep legacy screen for stall-only evaluation. When return gate is
        % open, LOCAL200 replaces it with the actual candidate direction.
        if local200&&evt.returnGate&&~evt.active
            legacyBlocked=d.blocked;
            [B200,h200,n200]=guideGeometry187(p,pD,parts,o);
            [vc200,alpha200]=returnCandidate200(s,ep,ev,v,n,w,blend,o);
            [clear200,ib,slack200,floor200,delta200]=returnScreen200(B200,h200,n200,vc200,o);
            d.blocked=~clear200;
            d.return200=[double(legacyBlocked),double(d.blocked),slack200,floor200,vc200(:).',delta200(:).',alpha200,norm(vc200)];
        end
        d.geometryMs=1000*toc(gt);
        if d.blocked&&ib>0
            d.blockerName=parts(ib).obstacleName;d.blockerComponent=parts(ib).componentIndex;
            if s.mode==1&&~(isfield(o,'noGuide219')&&o.noGuide219)
                dt=tic;stallChecked=true;
                if useProgress196&&isfield(s,'progress196')&&(~strcmp(s.stallName,parts(ib).obstacleName)||~isequal(s.stallComponent,parts(ib).componentIndex)),s.progress196.activated=false;end
                [s,engaged,d.stallStart]=stallGate(s,parts(ib),ep,v,o);
                if useProgress196&&progressLow196&&norm(ep)>.005
                    same196=progressSamePart196(s,parts(ib));d.progress196(7)=double(same196);
                    if same196&&~engaged
                        s.stallCount=o.stallSamples;s.stallLatched=true;engaged=true;d.stallStart=true;d.progress196(8)=1;s.progress196.activated=true;
                    end
                end
                % Resume only a genuinely re-stalled, off-goal encounter with
                % the SAME blocker after an earlier selected orbit. Do not
                % turn ordinary CARRY into guidance at high measured speed.
                canResume191=resume191&&hasPlane191&&strcmp(s.detourName,parts(ib).obstacleName)&&isequal(s.detourComponent,parts(ib).componentIndex)&&norm(v)<=o.stallSpeed&&norm(ep)>.005;
                resumed191=canResume191&&~engaged;
                if resumed191,s.stallLatched=true;s.stallCount=o.stallSamples;engaged=true;end
                d.plane191(5:7)=[canResume191,resumed191,norm(v)];
                if engaged
                    if isfield(o,'shapeGuide187')&&o.shapeGuide187
                        [d.detourGuide,d.detourWeight,d.detourTangent,s,d.geom186,pa191,d.preview209]=detourGuide187(s,parts,ib,p,pD,ep,v,o);d.plane191(1:4)=pa191;
                    elseif isfield(o,'geomDir186')&&o.geomDir186
                        [d.detourGuide,d.detourWeight,d.detourTangent,s,d.geom186]=detourGuide186(s,parts,ib,p,pD,ep,v,o);
                    else
                        [d.detourGuide,d.detourWeight,d.detourTangent,s]=detourGuide(s,parts(ib),p,pD,ep,v,o);
                    end
                end
                d.detourMs=1000*toc(dt);
            end
        end
    end
    d.allowed=evt.returnGate&&~d.blocked;
    % REV210: supplement the established corridor; never replace it with a
    % local chord. CHORD207 already applied the same local witness when used.
    % Use the current packet, no dynamics replay or new clearance reserve.
    if screen203==2&&d.allowed&&isfield(o,'guard210')&&o.guard210&&d.chord207(7)~=1
        t210=tic;
        [vc210,a210]=returnCandidate200(s,ep,ev,v,n,w,blend,o);
        [ok210,i210,sl210,fl210,dp210]=returnScreen200(og.pairs188,og.ground188,og.normal188,vc210,og);
        d.return200=[0,double(~ok210),sl210,fl210,vc210(:).',dp210(:).',a210,norm(vc210)];
        veto210=~ok210;
        if veto210
            d.allowed=false;d.blocked=true;
            if i210>0,d.blockerName=parts(i210).obstacleName;d.blockerComponent=parts(i210).componentIndex;end
        end
        d.geometryMs=d.geometryMs+1000*toc(t210);
    end
end
if ~stallChecked,s.stallCount=0;if assist,s.stallLatched=false;end;end
% Only modify the blocked, gated carry demand. Preserve detour precedence and low-speed behavior.
if evt.returnGate&&~evt.active&&d.blocked&&d.detourWeight==0&&~veto210&&~strcmp(method,'REV162_BASELINE')
    ts=tic;
    if strcmp(method,'GUARDED_XYZ')
        partial=chooseGuarded169(parts,p,pD,ep,ev,vb,n,w,d.curveAllowance,og,s,blend);
    elseif strcmp(method,'LOCAL_XYZ')
        partial=chooseLocal164(parts,p,pD,ep,ev,vb,n,w,d.curveAllowance,og,s,blend);
    elseif w==1
        partial=choosePartial164(parts,p,pD,ep,n,w,d.curveAllowance,og,method);
    end
    partial.ms=1000*toc(ts);
end
% Evaluate partial candidates on top of the actual retained guide demand.
% Only gated CARRY, same full protected shape packet, no new phase transition.
if isfield(o,'mix208')&&o.mix208&&screen203==2&&s.mode==1&&evt.returnGate&&~evt.active&&d.blocked&&d.detourWeight==1
 ts=tic;[partial,d.mix208]=guidePartial208(ep,ev,vb,n,w,d.curveAllowance,og,s.trackingError(:,2),blend,d.detourGuide);
 partial.ms=1000*toc(ts);
end
if isfield(o,'geoDamping')&&o.geoDamping&&~evt.returnGate
 raw=geoTerm171(parts,p,pD,ev,n,w,o);scale=1;if isfield(o,'dampScale187'),scale=o.dampScale187;end
 o.geoTerm=scale*raw;d.damp187=[raw(:).',o.geoTerm(:).',scale,norm(v),sp,double(d.detourWeight>0),double(evt.active)];
end
% REV204: only a decaying carry-over of an already requested return.
% The normal gate and CARRY/RETURN state machine remain unchanged.
% Do not change the legacy stall screen or override a selected detour.
o.continue204=false;
if isfield(o,'cont204')&&o.cont204&&isfield(evt,'same204')&&evt.same204&&evt.active&&~evt.returnGate
 d.cont204(1)=1;
 if s.returnAuthority174>eps&&s.mode~=0&&d.detourWeight==0&&~partial.applied
  t204=tic;d.cont204(2)=1;
  o204=o;o204.margin=0;[o204.pairs188,o204.ground188,o204.normal188]=guideGeometry187(p,pD,parts,o);
  [blocked204,~,~]=returnBlocked(parts,p,pD,ep,n,w,sp,before(9:11),o204);
  d.cont204(3)=double(~blocked204);o.continue204=~blocked204;d.cont204(6)=1000*toc(t204);
 end
end
% REV229: constrain ONLY the additional longitudinal demand, not the plant
% velocity or a future trajectory. Current observed geometry, one scalar.
if isfield(o,'progressGuard229')&&o.progressGuard229
 d.progressGuard229=[0,1,NaN];o.progressScale229=1;
 if ~evt.returnGate||evt.active
  da=-.5*w*dot(n,ev);if ~evt.active,da=min(0,da);end
  demand=n*da;
  if any(demand~=0)
   [BG,hG,nG]=guideGeometry187(p,pD,parts,o);
   if isfield(o,'issuedGuard231')&&o.issuedGuard231
     % EXACT same pre-filter anchor as generalCore, including first onset.
     anchor231=s.trackingError(:,2);if s.mode==0,anchor231=-ev;end
     [o.progressScale229,slack229]=issuedProgressScale231(BG,hG,nG,v,anchor231,demand,blend,o);
    else
     [o.progressScale229,slack229]=progressScale229(BG,hG,nG,partialChord225(demand,o));
    end
   d.progressGuard229=[1,o.progressScale229,slack229];
  end
 end
end
[corr,s,d.reason,d.desiredTracking]=generalCore(s,evt.active,evt.returnGate,d.allowed,ep,ev,n,w,blend,o,d.detourGuide-v,d.detourWeight,partial);
if o.continue204,d.cont204(5)=double(s.returnAuthority174>0);end
if s.mode~=1,s.stallCount=0;s.stallLatched=false;end
if useProgress196&&isfield(s,'progress196')&&~s.stallLatched,s.progress196.activated=false;end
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
if isfield(o,'returnScale195'),o.alongReturnCap=o.alongReturnCap*o.returnScale195;o.crossReturnCap=o.crossReturnCap*o.returnScale195;end
% A convex blend of two attractive fields, independent of CBF details.
% e'*f <=0, strictly negative for e~=0, in ideal velocity tracking.
if w==0,f=-smoothSat(o.returnGain*ep,o.alongReturnCap);return;end
ea=dot(n,ep);ec=ep-n*ea;
f=-n*smoothSat(o.returnGain*ea,o.alongReturnCap)-smoothSat(o.returnGain*ec,o.crossReturnCap);
if w<1,f=w*f-(1-w)*smoothSat(o.returnGain*ep,o.alongReturnCap);end
end

function [corr,s,reason,ve]=generalCore(s,active,gate,allowed,ep,ev,n,w,blend,o,detError,detWeight,partial)
% Common correction, depends only on current PV reference and physical event.
old=s.mode;oldAuthority200=s.returnAuthority174;reason='NONE';ve=nan(3,1);gate=gate&&~active;allowed=allowed&&gate;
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
 if (gate&&~allowed||(~gate&&(active||(isfield(o,'stallContinuous180')&&o.stallContinuous180))&&isfield(o,'stallAssist178')&&o.stallAssist178&&detWeight>0))&&detWeight>0,ve=ve+detWeight*(detError-ve);end
 if gate&&~allowed&&partial.applied,ve=ve+partial.P*(-ev+partial.f-ve);end
 % REV211 isolation: with closed return gate and no selected guide, do
 % not request additional reference-relative acceleration/deceleration.
 % ve is desired TRACKING error, not absolute velocity. The existing
 % filter drives it toward zero, preserving its state and physical CBF.
 if isfield(o,'track211')&&o.track211&&~gate&&detWeight==0,ve=zeros(3,1);end
 if isfield(o,'progressScale229')&&~gate&&detWeight==0,ve=o.progressScale229*ve;end
  if isfield(o,'hierarchy233')&&o.hierarchy233&&~gate&&detWeight==0,ve=hierarchyDemand233(n,w,ev,active);end
   if isfield(o,'preflight234')&&o.preflight234&&~gate&&detWeight==0,ve=preflightDemand234(n,w,ev,active,o.calibration234);end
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
% PHASE200: during the existing quiet dwell begin gradual return rather
% than waiting for a discrete change of demand. On gate loss the return
% demand is withdrawn; the existing tracking-error filter remains intact.
if isfield(o,'phase200')&&o.phase200
 if allowed&&s.mode~=0&&(~isfield(o,'dwell222')||~o.dwell222||s.mode==2)
  [ve,s.returnAuthority174]=returnDemand200(oldAuthority200,ep,ev,n,w,blend,o);
 else
  s.returnAuthority174=0;
  if isfield(o,'continue204')&&o.continue204&&s.mode==1&&active&&oldAuthority200>eps&&detWeight==0&&~partial.applied
   ret=-ev+returnField(ep,n,w,o);a204=(1-blend)*oldAuthority200;
   % Only retain a component that improves instantaneous commanded error descent relative to carry.
   if a204>eps&&dot(ep,ret-ve)<0
    ve=ve+a204*(ret-ve);s.returnAuthority174=a204;
   end
  end
 end
end
anchor=s.trackingError(:,2);if old==0,anchor=-ev;end
% Blend the tracking error, without clipping.
err=anchor+blend*(ve-anchor);
% REV224 diagnostic candidate: actual previous physical intervention, not
% obstacle detection or QP failure alone. Preserve the original first onset.
% No extra demand/direction. This deliberately removes ALL retained velocity
% tracking residual in already-corrected CARRY after a confirmed intervention.
if isfield(o,'reset224')&&o.reset224&&active&&old~=0,err=zeros(3,1);end
cv=ev+err;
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
blocked=false;extra=0;ib=0;
if isfield(o,'pairs188')
 if w>0,[extra,~]=curveAllowance(n,w,speed,ab,o);end
 shift=-ep+w*n*dot(n,ep);
 [clear,ib]=commonShift188(o.pairs188,o.ground188,o.normal188,shift,n,w,o.margin+extra,o);
 blocked=~clear;return;
end
if isempty(parts),return;end
if w>0,[extra,~]=curveAllowance(n,w,speed,ab,o);end
o.margin=o.margin+extra;
if w==1,[blocked,ib]=returnBlockedFullDirection(parts,pL,pD,ep,n,o);return;end
mid=.5*(pL+pD);half=.5*(pD-pL);shift=-ep+w*n*dot(n,ep);ss=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);
 if ss>1e-16,u=min(1,max(0,-dot(d,shift)/ss));d=d+u*shift;end
 r=norm(d);if r<=1e-12,blocked=true;ib=j;return;end
 z=d/r;
 rz=partSupport194(part,z);
 % Along z, compare the obstacle support to the full translation segment,
 % cable half-vector, and asymmetric longitudinal lookahead support.
 along=dot(z,n);look=w*max(o.backLook*along,-o.forwardLook*along);
 if r<=rz+segmentSupport194(half,z)+look+o.margin,blocked=true;ib=j;return;end
end
end

function [blocked,ib]=returnBlockedFullDirection(parts,pL,pD,ep,n,o)
% Conservative directional SCREEN, not a safety certificate. On straight
% routes, consider transverse return of the cable midpoint to the local
% path and longitudinal overlap with current cable plus a short lookahead.
% Only current sensor approximation parts are used. Any separating support
% direction excludes that part from this guide screen; otherwise block.
blocked=false;ib=0;if isempty(parts),return;end
mid=.5*(pL+pD);half=.5*(pD-pL);longHalf=segmentSupport194(half,n);halfPerp=half-n*dot(n,half);
shift=-(ep-n*dot(n,ep));shift2=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);along=dot(n,d);
 rn=partSupport194(part,n);
 % obstacle projection vs cable interval enlarged in forward/back direction
 if along-longHalf-o.backLook>rn+o.margin || along+longHalf+o.forwardLook<-(rn+o.margin),continue;end
 d=d-n*along;
 if shift2>1e-16,u=min(1,max(0,-dot(d,shift)/shift2));d=d+u*shift;end
 r=norm(d);if r<=1e-12,blocked=true;ib=j;return;end
 z=d/r;
 rz=partSupport194(part,z);
 % Exact support along z for the transverse projection of the ellipsoid
 % and cable half-vector. Overlap does NOT prove collision.
 if r<=rz+segmentSupport194(halfPerp,z)+o.margin,blocked=true;ib=j;return;end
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
% REV182: task-plane preference only for a defined level reference. Not a
% new constraint or a forced X/Y side. Vertical/oblique tasks retain old guide.
levelTask=isfield(o,'levelDetour182')&&o.levelDetour182&&isfield(o,'referenceWeight182')&&o.referenceWeight182>=1-1e-12&&abs(o.referenceDirection182(3))<=1e-8;
outward=rad;
if levelTask
 h=cross([0;0;1],rad);rh=rad;rh(3)=0;
 if norm(h)>1e-8
  h=h/norm(h);if dot(h,tangent)<-1e-10,h=-h;end
  tangent=h;outward=rh/norm(rh);
  axis=cross(rad,tangent);s.detourAxis=axis/norm(axis);
 end
end
if strcmp(part.kind,'ellipsoid'),support=norm(part.params.axes(:).*(part.R.'*rad));
elseif strcmp(part.kind,'sphere'),support=part.params.radius;
else,error('CBFTraj:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
% A local support-gap estimate, NOT the actual signed distance. Outward
% radial component is nonnegative; tangent is orthogonal to radial.
gap=max(0,support+abs(dot(rad,half))+o.margin-r);
vt=smoothSat(o.returnGain*norm(ep),o.crossReturnCap);
vr=smoothSat(o.returnGain*gap,o.crossReturnCap);
guide=vt*tangent+vr*outward;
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
if isfield(o,'pairs188')
 [clear,~]=commonShift188(o.pairs188,o.ground188,o.normal188,shift,n,w,margin,o);return;
end
clear=true;ss=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);
 if ss>1e-20,d=d+min(1,max(0,-dot(d,shift)/ss))*shift;end
 r=norm(d);if r<=1e-12,clear=false;return;end
 z=d/r;along=dot(z,n);look=w*max(o.backLook*along,-o.forwardLook*along);
 support=partSupport194(part,z);
 if r<=support+segmentSupport194(half,z)+look+margin,clear=false;return;end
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
text=strrep(text,needle,[needle,newline,'global REV178_TEST_STATE',newline, ...
 'if cbfId==3 && REV178_TEST_STATE.useOverlay',newline, ...
 '    cfg.executeFcn=REV178_TEST_STATE.schemeFcn;',newline, ...
 '    cfg.paperPlaneMethod=REV178_TEST_STATE.plane194;',newline,'end']);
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
global REV178_TEST_STATE
REV178_TEST_STATE.useOverlay=true;
REV178_TEST_STATE.bodyDirect=true;REV178_TEST_STATE.autoFallback=true;
REV178_TEST_STATE.signedBody=strcmp(method,'NEXTBRAKE_SIGNED_RECOVERY');REV178_TEST_STATE.next171=contains(method,'NEXT')||strcmp(method,'ALL171');
REV178_TEST_STATE.refinedFallback=false;REV178_TEST_STATE.recovery171=contains(method,'RECOVERY')||strcmp(method,'ALL171');
REV178_TEST_STATE.nextLevel174=double(strcmp(method,'NEXTLEVEL_RECOVERY'))+2*double(any(strcmp(method,{'NEXTBRAKE_RECOVERY','NEXTBRAKE_SIGNED_RECOVERY'})))+3*double(strcmp(method,'NEXTENERGY_RECOVERY'));REV178_TEST_STATE.recLevel174=strcmp(method,'NEXT_RECOVERYLEVEL');
REV178_TEST_STATE.schemeFcn=@scheme169;REV178_TEST_STATE.last=[];REV178_TEST_STATE.diag=emptyDiag169();
if any(strcmp(strsplit(path,pathsep),adapter)),rmpath(adapter);end
if REV178_TEST_STATE.useOverlay,addpath(adapter,'-begin');end
clear CBF_REAL_INIT;rehash;
if REV178_TEST_STATE.useOverlay,assert(strcmpi(which('CBF_REAL_INIT'),fullfile(adapter,'CBF_REAL_INIT.m')),'REV169:AdapterResolution');end
end
function checkOverlay169(hlc,method)
global REV178_TEST_STATE
f=hlc.cbfConfig.executeFcn;assert(isa(f,'function_handle'),'REV169:SchemeHandle');
if REV178_TEST_STATE.useOverlay
 assert(isequal(f,REV178_TEST_STATE.schemeFcn),'REV169:OverlayNotActive','%s',method);
else
 assert(strcmp(func2str(f),'CBF_REAL_SCHEME_03_PAPER_EXTENSION'),'REV169:BaselineNotOriginal');
end
end
function cleanup169(p,r,w)
try,path(p);clear CBF_REAL_INIT;rehash;catch ME,warning('REV169:AdapterCleanup','%s',ME.message);end
clear global REV178_TEST_STATE
cleanup156(p,r,w);
end
function d=emptyDiag169()
d=struct('values',[0,nan(1,5),0,0,nan(1,5),0,0,nan(1,3),0,NaN,0,0,0,0,NaN,NaN,0,0,NaN,NaN,0],'status',"NOT_INSTRUMENTED");
end
function n=diagNames169()
n={'angleCalled','bodyBQHoldLB','bodyFQSample','minBaseNormalized','minCableNormalized','bodyExtraRows','fallbackAttempt','fallbackApplied','fallbackSlack','fallbackOldMinNormalized','fallbackNewMinNormalized','fallbackMs','fallbackLPFlag','signedAttempt','signedAccepted','bodyInitialBQ','cableInitialB','cableInitialPsi','fallbackConstantRows','fallbackConstantMin','fallbackLPUnproven','nextTriggered','nextCandidates','nextWitness','nextOldScore','nextSelectedScore','nextChanged','nextMs','recoveryOldScore','recoverySelectedScore','recoveryCandidates'};
end
function resetDiag169()
global REV178_TEST_STATE
REV178_TEST_STATE.diag=emptyDiag169();REV178_TEST_STATE.last=[];
end
function resetContext169()
resetDiag169();
end
function [v,s]=readDiag169()
global REV178_TEST_STATE
v=REV178_TEST_STATE.diag.values;s=REV178_TEST_STATE.diag.status;
end
function l=lastContext169()
global REV178_TEST_STATE
l=REV178_TEST_STATE.last;
end
function yes=isDirect169()
global REV178_TEST_STATE
yes=REV178_TEST_STATE.bodyDirect;
end
function [w,ok,qp,nom,res,d]=angleHook169(r,a)
global REV178_TEST_STATE
REV178_TEST_STATE.last=struct('r',r,'a',a);REV178_TEST_STATE.diag.values(1)=1;
if isDirect169()
 [w,ok,qp,nom,res,d,extra]=direct169(r,a);
 j=find(strcmp(r.names,'BODY_TILT'),1);if ~isempty(j),REV178_TEST_STATE.diag.values(16)=r.stages{j}(1);end
 if ~isempty(r.cableHold),REV178_TEST_STATE.diag.values(17:18)=[r.cableHold.B0,r.cableHold.psi0];end
 if ~ok&&d.angleInitialOK&&REV178_TEST_STATE.signedBody
  REV178_TEST_STATE.diag.values(14)=1;
  [ws,oks,qps,noms,ress,ds,exs]=signedSolve169(r,a,d,extra);
  qp=qp+qps;
  if oks,w=ws;ok=oks;nom=noms;res=ress;ds.ms=ds.ms+d.ms;ds.iter=ds.iter+d.iter;d=ds;extra=exs;REV178_TEST_STATE.diag.values(15)=1;
  else,d.ms=d.ms+ds.ms;d.iter=d.iter+ds.iter;d.status=[d.status,'|',ds.status];end
 end
 if REV178_TEST_STATE.next171 && isfield(a,'parts')
  try
   [w,ok,qp,nom,res,d,extra,logNext]=nextPolicy171(r,a,w,ok,qp,nom,res,d,extra,REV178_TEST_STATE.nextLevel174);
   REV178_TEST_STATE.diag.values(22:28)=logNext;
  catch ME
   % MATLAB multiple assignment does not commit on a thrown exception.
   d.status=[d.status,'|NEXT_TRIAL_ERROR:',ME.identifier];REV178_TEST_STATE.diag.values(22)=1;
  end
 end
 REV178_TEST_STATE.diag.values(2:6)=extra;
else
 [w,ok,qp,nom,res,d]=CBF_REAL_ANGLE_SD('solve',r,a);
end
REV178_TEST_STATE.diag.status=string(d.status);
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
global REV178_TEST_STATE
if ~REV178_TEST_STATE.autoFallback,return;end
start=tic;d=REV178_TEST_STATE.diag;d.values(7)=1;last=REV178_TEST_STATE.last;
if isempty(last),d.status=d.status+"|AUTO_NO_CURRENT_ROWS";d.values(12)=1000*toc(start);REV178_TEST_STATE.diag=d;return;end
a=last.a;r=last.r;state=cfg.paperThrustState;
% Context must be this exact failed call, not last cycle. Reset occurs at
% start of each test-local scheme invocation; independently match hold.
if ~state.initialized||abs(a.y(20)-state.T)>1e-10||abs(a.y(21)-state.q)>1e-10||abs(a.H-H)>1e-12||norm(a.wn(2:3)-raw(2:3),inf)>1e-10
 d.status=d.status+"|AUTO_CONTEXT_REJECT";d.values(12)=1000*toc(start);REV178_TEST_STATE.diag=d;return;
end
try
 if REV178_TEST_STATE.recovery171&&isfield(a,'parts')
  [w,z,lr]=recovery171(r,a,[fb.paperNu;u(2:3)],REV178_TEST_STATE.recLevel174);d.values(19:21)=[z.constantCount,z.constantMin,z.unproven];d.values(29:31)=lr;
 elseif REV178_TEST_STATE.refinedFallback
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
d.values(12)=1000*toc(start);REV178_TEST_STATE.diag=d;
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
 if isfield(o,'partial225')&&o.partial225
  % Test the displacement actually selected for return, not -w*E (which
  % vanishes at zero nominal speed). Verify selected-component descent.
  if dot(E,V-vb)>=0,continue;end
  shift=-E;chord=partialChord225(V,o);
 else
  if norm(V)<=1e-12,continue;end
  shift=-w*E;chord=o.forwardLook*V/norm(V);
 end
 q.checks=q.checks+1;
 if isfield(o,'floorNormal226')&&~isempty(o.floorNormal226)
  if groundSlack226(o.floorGaps226,o.floorNormal226,-E)< -1e-10|| ...
     groundSlack226(o.floorGaps226,o.floorNormal226,partialChord225(V,o))< -1e-10,continue;end
 end
 if ~clearShift164(parts,mid,half,shift,n,w,margin,o),continue;end
 if ~clearShift164(parts,mid,half,chord,zeros(3,1),0,margin,o),continue;end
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
 assert(any(strcmp(C.scene,{'FULL','A_ONLY','B_ONLY','E_ONLY','CLEAR_MEMORY'}))&&any(strcmp(C.route,{'STRAIGHT','WAYPOINT','STATIONARY','CLOSED_LOOP','ELLIPSE221','SADDLE221','HELIX221','FIGURE8221','COMPOUND221','VCIRCLE_YZ221','VCIRCLE_XZ221','VELLIPSE_YZ221'})),'REV169:CaseType');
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
v=zeros(3,1);free=isfield(o,'freeDamping182')&&o.freeDamping182;
if free,v=o.crossDamping*(ev-w*n*dot(n,ev));end
if isempty(parts),return;end
mid=(p+pD)/2;half=(pD-p)/2;N=zeros(3,0);
for k=1:numel(parts)
 q=parts(k);d=mid-q.center(:);r=norm(d);if r<1e-10,v=zeros(3,1);return;end;z=d/r;
 if ~any(strcmp(q.kind,{'ellipsoid','sphere'})),v=zeros(3,1);return;end;sup=partSupport194(q,z);
 gap=r-sup-segmentSupport194(half,z);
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
an=a;an.wn=arrest171(a);if useLevel==1,an.wn=level174(a);elseif useLevel==2,an.wn=brake180(a);elseif useLevel==3,an.wn=energy181(a);end;[v,vok,vqp,~,vr,vd,vx]=direct169(r,an);qp=qp+vqp;
if ~vok&&vd.angleInitialOK,[v,vok,vqp,~,vr,vd,vx]=signedSolve169(r,an,vd,vx,2);qp=qp+vqp;end
if vok
 [yes,score]=successor171(a,v,true);lg(2)=lg(2)+1;
 if yes&&( ~oldOK||~oldWitness )&&CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,v(1))
  w=v;ok=true;nom=all(r.lower>=-1e-10)&&isequal(w,a.wn(:));res=vr;d=vd;extra=vx;lg(3)=1;lg(5)=score;lg(6)=1;d.status=[d.status,'|NEXT_NUMERICAL_WITNESS'];if useLevel==1,d.status=[d.status,'|LEVEL_CENTER174'];elseif useLevel==2,d.status=[d.status,'|COM_BRAKE_CENTER180'];elseif useLevel==3,d.status=[d.status,'|ENERGY_CENTER181'];end;d.fastPoint=false;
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


function [hp,ha,labels,sc,ten]=dtValuesCT178(a,r,y)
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
 m=1-cosd(o.cableDeg);sc(strcmp(labels,'CABLE_TILT'))=m;
 l1=-cross(q,y(20)*b)/(a.P.m*a.P.cableL);ac=cross(l1,q)+cross(ol,v);
 B=-q(3)-cosd(o.cableDeg)-cL*dot(v,v);psi=-v(3)-2*cL*dot(v,ac)+8*B;
 ha=[ha;B;psi];labels=[labels;{'AUG_CABLE_E';'AUG_CABLE_PSI'}];sc=[sc;m;8*m];
end
sc(strcmp(labels,'TENSION_MIN'))=max(1,(a.P.m+a.P.mL)*a.P.gravity);
assert(all(isfinite([ha;sc;ten]))&&all(sc>0),'REV175:NonfiniteH');
end

function [w,flag,calls,status]=solveDT175(a,r,old,h0,sc,rho,aug,useLevel,pad)
if nargin<9,pad=0;end
% Full saved actuator box; variables scaled to [0,1]. No local search
% restriction, but nonlinear local SQP cannot prove global infeasibility.
lo=a.lo(:);hi=a.hi(:);span=hi-lo;free=span>0;w=[];flag=NaN;calls=0;status="NO_NUMERICAL_WITNESS";
W=a.W(:);S=a.S(:);wn=a.wn(:);if useLevel==1,wn=level174(a);elseif useLevel==2,wn=brake180(a);end;objScale=max(1,sum(W.*(max(abs(lo-wn),abs(hi-wn))./S).^2));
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
   c=[(rho*h0-h)./sc+pad;-h./sc;-ten/max(1,(a.P.m+a.P.mL)*a.P.gravity)+pad];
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


function [ok,best,witness,status]=dtNext177(a,r,w)
% Independent next input, same frozen yaw and geometry. At most 3 centres.
% Numerical four-sample witness only (no interval or recursive proof).
ok=0;best=-inf;witness=nan(3,1);status="NO_FINITE_CANDIDATE_WITNESS";
try
 an=a;an.y=flow171(a,w,16);K=CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),a.H,a.thrustBounds);
 if ~K.ok,status="NEXT_THRUST_SET";return;end
 an.lo(1)=K.nu(1);an.hi(1)=K.nu(2);
 [~,h0,~,sc,t0]=dtValues175(an,r,an.y);if any(h0<0)||t0<=0,status="NEXT_ENTRY_NEGATIVE";return;end
 C=[arrest171(an),level174(an),.5*(an.lo(:)+an.hi(:))];C=unique(C.','rows','stable').';
 for j=1:size(C,2)
  v=C(:,j);if ~CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),an.H,an.thrustBounds,v(1)),continue;end
  q=inf;for m=1:4,aa=an;aa.H=an.H*m/4;[~,h,~,~,ten]=dtValues175(an,r,flow171(aa,v,4*m));q=min([q;h./sc;ten/max(1,(an.P.m+an.P.mL)*an.P.gravity)]);end;if q>best,best=q;witness=v;end
 end
 if best>0,ok=1;status="NUMERICAL_4_SAMPLE_WITNESS";else,witness=nan(3,1);end
catch ME
 ok=NaN;witness=nan(3,1);status="CHECK_ERROR_"+string(ME.identifier);
end
end

function selftestStall178(data)
% Direct guide unit test; does not manufacture a flight or claim safety.
o=stallOptions162(directionOptions158(),.025);o.smoothReturn=true;o.adaptiveCurve=true;o.trackingCap=false;o.geoDamping=true;
part=struct('kind','sphere','center',[0;0;2],'params',struct('radius',1),'R',eye(3),'obstacleName','test','componentIndex',1);
p=[-1.5;0;1];pd=p+[0;0;2];j=zeros(28,1);j(1:3)=[1.5;0;1];j(5:7)=[0;.1;0];evt=struct('active',true,'returnGate',false);b=-expm1(-.025/.15);
started=false(2,1);guide=zeros(2,1);maxHigher=0;early=false;
for k=1:2
 o.stallAssist178=(k==2);s=phaseInit151();s.mode=1;
 for i=1:o.stallSamples
  [s,after,d]=candidateStep164(s,evt,p,zeros(3,1),pd,j,part,b,o,'GUARDED_XYZ');
  if i<o.stallSamples,early=early||d.stallStart;end
  started(k)=started(k)||d.stallStart;maxHigher=max(maxHigher,norm(after(9:28)-j(9:28),inf));
 end
 guide(k)=d.detourWeight;
end
assert(~started(1)&&started(2)&&~early&&guide(2)>0&&maxHigher==0,'REV178:ActiveMovingStallUnit');
% Static references retain exactly the gated law, even with feature enabled.
j(5:7)=0;s=phaseInit151();s.mode=1;o.stallAssist178=false;[s0,u0]=candidateStep164(s,evt,p,zeros(3,1),pd,j,part,b,o,'GUARDED_XYZ');o.stallAssist178=true;[s1,u1]=candidateStep164(s,evt,p,zeros(3,1),pd,j,part,b,o,'GUARDED_XYZ');assert(isequal(u0,u1)&&isequaln(s0,s1),'REV178:StaticEquivalence');
writetable(table(started(1),started(2),guide(2),maxHigher,~early,isequal(u0,u1),'VariableNames',{'baselineActiveStall','trialActiveStall','guideWeight','higherJetDifference','noPrematureTrigger','staticSame'}),fullfile(data,'REV178_STALL_SELFTEST.csv'));
end

function [hp,ha,labels,sc,ten]=dtValues175(a,r,y)
% State-only evaluator: no CT jets, row derivatives, or angle-row builders.
% Same gap and frozen plan as production ALL_EVAL. All active physical rows.
o=a.o;P=a.P;G=a.G;y=y(:);p=y(8:10);q=y(14:16);R=rot169(y(1:4));b=R(:,3);om=y(5:7);ol=y(17:19);v=cross(ol,q);
linked=isfield(o,'cableObstacleEnabled')&&isfield(o,'offset');if ~isfield(o,'cableObstacleEnabled'),o.cableObstacleEnabled=true;end;if ~isfield(o,'offset'),o.offset=0;end
sh=dtShapes178(P,G,o);sg=sh;if ~linked,og=o;og.cableObstacleEnabled=true;og.droneSphereEnabled=true;og.loadSphereEnabled=true;og.offset=0;sg=dtShapes178(P,G,og);sg=sg([3,2,1]);end
hp=zeros(0,1);labels=cell(0,1);k=0;mode=char(o.mode);
for m=1:numel(sh)
 C=p-sh(m).f*P.cableL*q;Q=sh(m).s^2*eye(3)+(sh(m).l^2-sh(m).s^2)*(q*q.');
 for j=1:numel(a.parts)
  k=k+1;[oc,Qo,label]=dtPart178(a.parts(j),j);D=C-oc;assert(dot(D,D)>=1e-12,'REV178:CoincidentGeometry');eta=r.plan.eta(k);
  if strcmp(mode,'FIXED_SHAPE'),n=r.plan.normal(:,k);elseif strcmp(mode,'CENTER'),n=D/norm(D);else,z=((1-eta)*Q+eta*Qo)\D;n=z/norm(z);end
  hp(end+1,1)=dot(n,D)-sqrt(n.'*Q*n)-sqrt(n.'*Qo*n);labels{end+1,1}=sprintf('%s_%d_%s',sh(m).type,j,label); %#ok<AGROW>
 end
end
assert(k==numel(r.plan.eta),'REV178:PlanSize');
ten=-P.mL/(P.m+P.mL)*(y(20)*dot(q,b)-P.m*P.cableL*dot(v,v));
if o.extras
 if o.bodyEnabled,hp(end+1,1)=R(3,3)-cosd(o.bodyDeg);labels{end+1,1}='BODY_TILT';end
 if o.cableEnabled,hp(end+1,1)=-q(3)-cosd(o.cableDeg);labels{end+1,1}='CABLE_TILT';end
 if o.groundEnabled
  for j=1:numel(sg),hp(end+1,1)=p(3)-sg(j).f*P.cableL*q(3)-o.groundZ-sqrt(sg(j).s^2+(sg(j).l^2-sg(j).s^2)*q(3)^2);labels{end+1,1}=sg(j).ground;end %#ok<AGROW>
 end
 if o.tensionEnabled,hp(end+1,1)=ten-o.tensionMin;labels{end+1,1}='TENSION_MIN';end
end
assert(isequal(labels(:),r.names(:)),'REV178:RowOrder');ha=hp;sc=ones(size(hp));
if any(strcmp(labels,'BODY_TILT'))
 c=CBF_REAL_D2T_ANGLE_ROWS('config');m=1-cosd(o.bodyDeg);sc(strcmp(labels,'BODY_TILT'))=m;ha(end+1,1)=R(3,3)-cosd(o.bodyDeg)-c.cQ*dot(om(1:2),om(1:2));labels{end+1,1}='AUG_BODY_BQ';sc(end+1,1)=m;
end
if any(strcmp(labels,'CABLE_TILT'))
 cL=P.m*P.cableL/(2*(P.m+P.mL)*P.gravity);m=1-cosd(o.cableDeg);sc(strcmp(labels,'CABLE_TILT'))=m;
 l1=-cross(q,y(20)*b)/(P.m*P.cableL);ac=cross(l1,q)+cross(ol,v);B=-q(3)-cosd(o.cableDeg)-cL*dot(v,v);psi=-v(3)-2*cL*dot(v,ac)+8*B;
 ha=[ha;B;psi];labels=[labels;{'AUG_CABLE_E';'AUG_CABLE_PSI'}];sc=[sc;m;8*m];
end
sc(strcmp(labels,'TENSION_MIN'))=max(1,(P.m+P.mL)*P.gravity);assert(all(isfinite([ha;sc;ten]))&&all(sc>0),'REV178:NonfiniteStateRows');
end
function sh=dtShapes178(P,G,o)
sh=struct('type',{},'f',{},'s',{},'l',{},'ground',{});
if o.cableObstacleEnabled,sh(end+1)=dtShape178('CABLE',G.cableCenterFromLoad,G.cableAxisShort,G.cableAxisLong,'GROUND_CABLE');end
if o.droneSphereEnabled,sh(end+1)=dtShape178('DRONE_SPHERE',1,G.droneSafetyRadius,G.droneSafetyRadius,'GROUND_BODY');end
if o.loadSphereEnabled
 assert(o.offset>=0&&o.offset<P.cableL,'REV178:Offset');r=G.loadSafetyRadius+o.offset;name='LOAD_SPHERE';if o.offset>0,name='LOAD_PROTECT_SPHERE';end
 sh(end+1)=dtShape178(name,o.offset/P.cableL,r,r,'GROUND_LOAD');
end
end
function s=dtShape178(t,f,b,a,g),s=struct('type',t,'f',f,'s',b,'l',a,'ground',g);end
function [c,Q,label]=dtPart178(part,j)
c=part.center(:);kind='ellipsoid';if isfield(part,'kind'),kind=char(part.kind);end
switch kind
 case 'sphere',if isfield(part,'params'),a=part.params.radius;else,a=part.radius;end;a=repmat(a,3,1);R=eye(3);
 case 'ellipsoid',if isfield(part,'params'),a=part.params.axes;else,a=part.axes;end;R=eye(3);if isfield(part,'R'),R=part.R;end
 otherwise,error('REV178:PartKind','Unknown part kind');
end
a=a(:);assert(numel(a)==3&&all(a>0)&&all(isfinite(a))&&norm(R.'*R-eye(3),'fro')<=1e-5&&det(R)>0,'REV178:PartDomain');Q=R*diag(a.^2)*R.';
label=sprintf('obstacle%d',j);if isfield(part,'obstacleName'),label=char(part.obstacleName);elseif isfield(part,'name'),label=char(part.name);end
end

function n=auditAll178(inputZip,work,data,out,start,mode)
% Load only selected saved contexts. dt_all uses one template for synthetic
% boundary cases, no HLC claim, no trajectory replay, no installed edits.
if ischar(inputZip)||isstring(inputZip),inputZip=cellstr(inputZip);end
assert(iscell(inputZip)&&exist('fmincon','file')~=0,'REV178:AuditInput');
C={};errors={};rows={};detail={};eq={};n=0;template=[];
for iz=1:numel(inputZip)
 src=char(inputZip{iz});[~,sn,ex]=fileparts(src);sn=[sn,ex];
 if ~isfile(src),errors(end+1,:)={string(sn),"",NaN,"MISSING_ZIP"};continue;end %#ok<AGROW>
 zf=java.util.zip.ZipFile(java.io.File(src));cl=onCleanup(@()zf.close());E=zf.entries();
 while E.hasMoreElements()
  en=E.nextElement();name=char(en.getName());if ~endsWith(name,'/FAILURE_CONTEXTS.mat'),continue;end
  file=fullfile(work,'rev178_context.mat');if isfile(file),delete(file);end
  st=zf.getInputStream(en);cs=onCleanup(@()st.close());jf=java.io.File(file);java.nio.file.Files.copy(st,jf.toPath(),javaArray('java.nio.file.CopyOption',0));clear cs
  v=load(file,'failureContexts');N=numel(v.failureContexts);
  for i=unique([1,min(2,N),N])
   if i<1||i>N,continue;end;f=v.failureContexts{i};if isempty(f)||isempty(f.context),continue;end
   a=f.context.a;r=f.context.r;old=[f.hold.nu;f.applied(2:3)];old=old(:);
   if isempty(template)&&~isempty(a.parts),template=a;end
   C{end+1}=struct('source',sn,'name',name,'idx',i,'time',f.time,'a',a,'r',r,'old',old,'synthetic',false); %#ok<AGROW>
  end
 end
 clear cl
end
if strcmp(mode,'dt_all'),assert(~isempty(template),'REV178:MissingTemplate','Place a previous result ZIP with saved failure contexts beside the test.');C=synthetic178(template);end
assert(~isempty(C),'REV178:NoSnapshots');
save(fullfile(data,'DT_SELECTED_CONTEXTS.mat'),'C','-v7');
for i=1:numel(C)
 f=C{i};a=f.a;r=f.r;old=f.old;
 try
  [hp,ha,labels,sc,ten]=dtValues175(a,r,a.y);np=numel(hp);
  [hpc,hac,lc,scc,tc]=dtValuesCT178(a,r,a.y);delta=max(abs([hp-hpc;ha-hac;ten-tc]));assert(delta<=1e-8&&isequal(labels(:),lc(:))&&norm(sc-scc,inf)<1e-12&&norm(hp-r.h(:),inf)<1e-8,'REV178:InitialEvaluatorMismatch');
  jj=find(strcmp(r.names,'BODY_TILT'),1);if ~isempty(jj),assert(abs(ha(np+1)-r.stages{jj}(1))<1e-8,'REV178:BQMatch');end
  if ~isempty(r.cableHold),assert(norm(ha(end-1:end)-[r.cableHold.B0;r.cableHold.psi0],inf)<1e-8,'REV178:CableEntryMatch');end
  tt=tic;for j=1:20,dtValues175(a,r,a.y);end;fastMs=1000*toc(tt)/20;tt=tic;for j=1:20,dtValuesCT178(a,r,a.y);end;legacyMs=1000*toc(tt)/20;
  eq(end+1,:)={string(f.source),string(f.name),f.idx,f.time,f.synthetic,delta,fastMs,legacyMs,np,numel(ha),a.o.tensionEnabled,a.o.droneSphereEnabled,a.o.loadSphereEnabled,a.o.cableObstacleEnabled,a.o.groundEnabled}; %#ok<AGROW>
  methods={'APPLIED_OR_TRIAL_CENTER','CT_DIRECT','CT_SIGNED_LEVEL','CT_NEXT_LEVEL','DT_PHYS_ENDPOINT','DT_AUG_ENDPOINT','DT_AUG_LEVEL','DT_AUG_PAD_LEVEL','DT_AUG_DECAY','DT_AUG_BRAKE'};
  for m=1:numel(methods)
   method=methods{m};aug=m~=5;rho=0;pad=0;if m==8,pad=1e-6;elseif m==9,rho=exp(-4*a.H);end
   h0=hp;scale=sc(1:np);ln=labels(1:np);if aug,h0=ha;scale=sc;ln=labels;end
   clock=tic;w=[];flag=NaN;calls=0;ctOK=NaN;status="NO_WITNESS";
   switch m
    case 1,w=old;status="BASE_INPUT";
    case {2,3,4}
     an=a;if m==3,an.wn=level174(a);end
     [z,ok,qp,nom,res,d,ex]=direct169(r,an);
     if m==3&&~ok&&d.angleInitialOK,[z,ok,~,~,~,d,~]=signedSolve169(r,an,d,ex,2);end
     if m==4,[z,ok,~,~,~,d,~,~]=nextPolicy171(r,an,z,ok,qp,nom,res,d,ex,true);end
     ctOK=ok;status=string(d.status);if ok,w=z;end
    otherwise
     if any(h0<0)||ten<=0,status="INITIAL_SET_NEGATIVE_SKIP";else,[w,flag,calls,status]=solveDT175(a,r,old,h0,scale,rho,aug,double(m==7||m==8)+2*double(m==10),pad);end
   end
   solveMs=1000*toc(clock);kernel=false;endOK=false;rowOK=false;denseOK=false;nextOK=NaN;nextMargin=NaN;nextMs=NaN;nextStatus="NOT_CHECKED";hEnd=nan(size(h0));hMin=hEnd;ep=NaN;dr=NaN;dm=NaN;minT=NaN;T=NaN;rate=NaN;speed=NaN;body=NaN;cable=NaN;err=NaN;eqEnd=NaN;checkMs=NaN;bodyLB=NaN;endEnergy=NaN;
   if numel(w)==3&&all(isfinite(w))
    clock=tic;kernel=all(w>=a.lo(:)&w<=a.hi(:))&&CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,w(1));hMin=h0;minT=ten;
    for k=1:8
     an=a;an.H=a.H*k/8;y=flow171(an,w,2*k);[hh,haa,~,~,t1]=dtValues175(a,r,y);h=hh;if aug,h=haa;end;hMin=min(hMin,h);minT=min(minT,t1);
    end
    hEnd=h;[hfc,hfa,~,~,tfc]=dtValuesCT178(a,r,y);eqEnd=max(abs([hh-hfc;haa-hfa;t1-tfc]));assert(eqEnd<=1e-8,'REV178:EndpointEvaluatorMismatch');
    [hf,haf]=dtValues175(a,r,flow171(a,w,2));if aug,hf=haf;end;err=max(abs((hf-hEnd)./scale));
    ep=min(hEnd./scale);dr=min((hEnd-rho*h0)./scale-pad);dm=min(hMin./scale);endOK=kernel&&all(h0>=0)&&ten>0&&all(hEnd>=0)&&t1>0;rowOK=endOK&&dr>=-1e-9&&t1/max(1,(a.P.m+a.P.mL)*a.P.gravity)>=pad-1e-9;denseOK=endOK&&all(hMin>=0)&&minT>0;
    R=rot169(y(1:4));body=acosd(max(-1,min(1,R(3,3))));cable=acosd(max(-1,min(1,-y(16))));T=y(20);rate=y(21);speed=norm(y(11:13));JJ=a.P.J(:);endEnergy=.5*sum(JJ(1:2).*y(5:6).^2);[~,~,tube]=bodyRows169(a,CBF_REAL_D2T_ANGLE_ROWS('config'),~isempty(jj));bodyLB=pointBQ169(tube,w);checkMs=1000*toc(clock);
    if aug&&denseOK,clock=tic;[nextOK,nextMargin,~,nextStatus]=dtNext177(a,r,w);nextMs=1000*toc(clock);end
   % Additional offline full-domain successor NLP only for failed finite search
   % on DT_AUG_BRAKE. No online cost or infeasibility proof claim.
   if m==10&&denseOK&&nextOK==0
    try,successorAudit180(a,r,w,f,data);catch ME,writeText152(fullfile(data,sprintf('SUCCESSOR_ERROR_%02d.txt',i)),getReport(ME,'extended','hyperlinks','off'));end
   end
   end
   if isempty(w),w=nan(3,1);end
   rows(end+1,:)={string(f.source),string(f.name),f.idx,f.time,f.synthetic,string(method),a.H,rho,pad,ctOK,status,flag,calls,solveMs,checkMs,all(h0>=0),kernel,endOK,rowOK,denseOK,min(h0./scale),ep,dr,dm,err,eqEnd,minT,w(1),w(2),w(3),T,rate,body,cable,speed,bodyLB,endEnergy,nextOK,nextMargin,nextMs,nextStatus}; %#ok<AGROW>
   for k=1:numel(h0),detail(end+1,:)={string(f.source),string(f.name),f.idx,f.time,f.synthetic,string(method),string(ln{k}),h0(k),hEnd(k),rho*h0(k)+pad*scale(k),hMin(k),scale(k)};end %#ok<AGROW>
  end
  try,backupAudit180(a,r,f,data);catch ME,writeText152(fullfile(data,sprintf('BACKUP_ERROR_%02d.txt',i)),getReport(ME,'extended','hyperlinks','off'));end
  if strcmp(mode,'dt_all')||strcmp(mode,'dt_audit'),stopping181(a,r,f,data);end
  if any(strcmp(f.name,{'BODY_OUTWARD','CABLE_OUTWARD','OBS_LOAD_060'}))||(~f.synthetic&&abs(f.time-25.600)<1e-9),filteredSwing183(a,r,f,data);filteredSwing184(a,r,f,data);end
  if strcmp(f.name,'BODY_OUTWARD')||(~f.synthetic&&abs(f.time-25.600)<1e-9),filteredPair185(a,r,f,data);end
  n=n+1;
 catch ME,errors(end+1,:)={string(f.source),string(f.name),f.time,string(getReport(ME,'basic','hyperlinks','off'))};end %#ok<AGROW>
 if ~isempty(rows),writetable(cell2table(rows,'VariableNames',{'zip','file','savedIndex','time','synthetic','method','period','rho','trialPad','ctCurrentOK','status','solverFlag','endpointCalls','solveMs','denseCheckMs','initialSetOK','inputKernelOK','sampleEndpointOK','sampleConditionOK','denseSamplesOK','initialMargin','endpointMargin','conditionMargin','denseMargin','rk4NormalizedDifference','stateOnlyVsCTEnd','minSampleTensionN','nu','tauX','tauY','Tend','qEnd','bodyEndDeg','cableEndDeg','loadSpeedEnd','directBodyLB','angularKineticEnd','nextAugDenseWitness','nextBestMargin','nextWitnessMs','nextStatus'}),fullfile(data,'DT_COMPARISON.csv'));end
 if ~isempty(detail),writetable(cell2table(detail,'VariableNames',{'zip','file','savedIndex','time','synthetic','method','constraint','h0','hEnd','requiredEnd','sampleMin','scale'}),fullfile(data,'DT_ROWS.csv'));end
 if ~isempty(eq),writetable(cell2table(eq,'VariableNames',{'zip','file','savedIndex','time','synthetic','initialMaxDifference','stateOnlyMs','CTValueMs','physicalRows','augmentedRows','tensionEnabled','bodySphereEnabled','loadSphereEnabled','cableShapeEnabled','groundEnabled'}),fullfile(data,'DT_EVALUATOR_EQUIVALENCE.csv'));end
 if ~isempty(errors),writetable(cell2table(errors,'VariableNames',{'zip','file','time','status'}),fullfile(data,'DT_ERRORS.csv'));end
 checkpoint172(data,out,struct([]),mode,0,n,0,start,'RUNNING','');
end
assert(n>0,'REV178:NoCompletedAudits');assert(n==numel(C),'REV178:IncompleteAudits','One or more snapshots failed; see DT_ERRORS.csv.');
end

function C=synthetic178(a)
% Stress configurations, explicitly NOT historical flight snapshots.
% Same P,G, limits, gains and geometry types, all constraint switches on.
a.o.extras=true;a.o.cableObstacleEnabled=true;a.o.droneSphereEnabled=true;a.o.loadSphereEnabled=true;a.o.bodyEnabled=true;a.o.cableEnabled=true;a.o.groundEnabled=true;a.o.tensionEnabled=true;
a.o.angleSDRevision=125;a.o.angleSDPeriod=a.H;a.tz=0;P=a.P;G=a.G;hover=(P.m+P.mL)*P.gravity;
part=a.parts(1);part.kind='sphere';part.params=struct('radius',.25);part.R=eye(3);a.parts=part([]);base=[1;0;0;0;zeros(3,1);0;0;3;zeros(3,1);0;0;-1;zeros(3,1);hover;0];
sh=dtShapes178(P,G,a.o);C={};names={'OBS_CABLE','OBS_BODY','OBS_LOAD','GROUND_APPROACH','BODY_OUTWARD','CABLE_OUTWARD','TENSION_LOW','INTERIOR_HOVER','OBS_CABLE_EARLY','OBS_BODY_EARLY','OBS_LOAD_EARLY','GROUND_EARLY','OBS_CABLE_030','OBS_BODY_030','OBS_LOAD_030','GROUND_030','OBS_CABLE_060','OBS_BODY_060','OBS_LOAD_060','GROUND_060'};
for k=1:numel(names)
 an=a;an.y=base;an.parts=part([]);
 kk=k;gap=.02;if k>=9,kk=mod(k-9,4)+1;gaps=[.15,.30,.60];gap=gaps(floor((k-9)/4)+1);end
 if kk<=3
  an.parts=part;center=base(8:10)-sh(kk).f*P.cableL*base(14:16);an.parts.center=(center+[sh(kk).s+.25+gap;0;0]).';an.y(11)=.5;
 elseif kk==4
  floorNeed=max([sh.l]-[sh.f]*P.cableL);an.y(10)=a.o.groundZ+floorNeed+gap;an.y(13)=-.5;
 elseif k==5
  th=deg2rad(.9*a.o.bodyDeg);an.y(1:4)=[cos(th/2);0;sin(th/2);0];an.y(6)=.8;
 elseif k==6
  th=deg2rad(.8*a.o.cableDeg);an.y(14:16)=[sin(th);0;-cos(th)];an.y(18)=-.25;
 elseif k==7
  an.y(20)=max(.15,(a.o.tensionMin+.01)*(P.m+P.mL)/P.mL);
 end
 K=CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),an.H,an.thrustBounds);assert(K.ok,'REV178:SyntheticThrust');an.lo(1)=K.nu(1);an.hi(1)=K.nu(2);an.wn=min(an.hi(:),max(an.lo(:),zeros(3,1)));an.o.angleInput=struct('lo',an.lo,'hi',an.hi,'wn',an.wn);
 r=CBF_REAL_D2T_ALL_EVAL(an.y,zeros(3,1),an.tz,an.P,an.G,an.parts,an.o);
 C{end+1}=struct('source','SYNTHETIC_ALL_CONSTRAINTS','name',names{k},'idx',k,'time',NaN,'a',an,'r',r,'old',an.wn,'synthetic',true); %#ok<AGROW>
end
end

function paths=embedded179(folder,data)
names={'CBF_ID3_SPLIT_REV174_TRAJ_RESULTS.zip','CBF_ID3_COMBINED_REV172_RESULTS.zip','CBF_ID3_SPLIT_REV177_TRAJ_RESULTS.zip'};
paths=cell(size(names));
% Exact source MAT members only, embedded subset archive 1.
chunks={ ...
 'UEsDBBQAAAAIAC+TgV1d5bgj8o8AAPaPAAApAAAAV0FZUE9JTlRfM0RfR0VPX1JBTVAvRkFJTFVSRV9DT05URVhUUy5tYXSMuFNwJQzQrZ1MNLFtTzSxsWPbtm1jJpjYE2MnE0xsa8e2zYmNHWfnf7//fFXn9qyq'; ...
 'rtUXfdfVVasfJTFNRTFxCu7vbBRKYpos1naOVswUqo5mntYu7k4CFKoSOnLKPFzMFBLuVmaeVpYULs4CFDr/uaSVBQUFBwUbhwA7nwAHLwUHGwcPxf+jtBOg/o+g5ZTQ/zO6/8o398DC1LQOypyH4ujHPEUv0iFn'; ...
 'Pzt1GELSUXjMTDYi/CMUJywc1/9M28b/z/SkHrIutg5ePqymqBjs4SEMnBTOzp8/wOk8USq1VAKYwD9GSDCEEhSs90m7Z69fHIa0vIMW9ouae86QTYzsuZO1zJhY0tNw62NuyhdxGRn/yA5NhStykGKTLTy+PQbu'; ...
 'TOV6HOV+5gdM5wk+WQtRfMVqYS/IL62MLWcv8D4zSzZiEegCczfTlmmWalioyUfgLThwJ0XK6fDjNrxyMkBQ1B1WBA3A2IpKTGkWbSIlpBjztmrVyjBiZfK0qebm37QYsA+e3ISdo57woddez9fkQmrwurN+/aJu'; ...
 '+5yV24pdGaM6ELHXsE2iTUAN64zk7KVCVgLoKxYmM+J+iVJkHkWj3dAYV41/DCrhgNHQSCt/3FRa+21KVGHFnM2goQ6FU/YuLCFLK4F7bcb4256fseibBluzdseg5iiBZk2KmTlPhRQlYulvC32vo1pmtQjJX0N1'; ...
 'UqscDPkEsYLZzAO6z6QipUpaMU7yNVbGGJI+xrYSejXyjyHQV8CNn6DGcn6191RFFtPLpkMYejziKD5JjwQdAKM/wvnCflfiL95Q3P7ervlOkdGHlIvSkcPueAT3yhyCgWMCPPkQBk8RoUHdnAyDdBhuoh6lLCLI'; ...
 'qT21rytHw/M55nSB+j7ET2wQGYYsoy61reyAyN5+9Ok28e9fVlGhK/Z2lV9CnFWvZ0vLEy9DolE0k6Tt1NAv1G68nj82NtCcu8pZ/DyXhxxqmNz/tnfJ/iaLi2qV685uaUz2KLHva2g/lbV19hoIhQn4ab5SAR+S'; ...
 'oX4zfH49ydvBKwpEy63Nt6LakQqGXNbzqEjm4uq3WEh/U1fn9Ij1RMl55Iv2ddbWJEVfMIIpCkvsNtJQc7pEHzGa+kFSk4OCxaNMlu4mEFMUmccn3pmE7yB8s+75Y6Yp7Dr6yWyMSU2FJHIDOiGVlASgUbQckYnv'; ...
 'ObKlZzR2f3lzrYsAz0AX4LV6rbaBtb9DLIdE1Ok+i/vrduEGsbBng55whCUeMpEXzC7d8TwoZHE4tN19/tnPxvDnGZBdBmWhPDgM2hZZJF9jY76GqMC7hH8XYQ/hNhHJEw5KnbsJXOj+NjyEN/Aj0XmwGOUVwRV5'; ...
 '7btvjR337BD9mZejxdyV1wlpmMnP1JBcgKVl4CMzxKyqVY2res53bwzK433TeRmZcujAcWQ7zfLaLrlIN1lIeX9Q8oF3X3LahlU+Lm8g9hI+gRhuZIooEbWMiS/oG18bCUs2Ob0pffbeVxKAukhnA/qpVfLtR5Qh'; ...
 'w3CrVuZy7rcNwdxXkWZ8ExX5wDaSIcxBd8lLCHZBwjEm//fSiKJOiKbstFP2iqFZUnu4s2y7scsNoXEOOdc5wo3MbvLI4fjFa9vNvudf5Ss8wh08e04tAklVJOt1ZmziZjiMaBr7EmVK6xLbkgm22LrMQJCCFy1g'; ...
 'Jx8vK9PV8z5a2eDzo+ph5dfw+uYuNzoCBXQ0E3UD09bk+c8ebKGzHuRrEEr0qm7jOxRBq9PySVK11s2llAnOpMdj8zg2IGCOR+gE4+Yz5sXf485OdJP+Xx7C3UHyprQ+2FIU5BTss+JSkte1UZnDWuLcRjKGiWhu'; ...
 'zu8BG735IuT953Tt3wxmna91F9bM1ZSMubC/02t0LpRedKA4JbmZpiUZ7a09x05wzUA0ufPCvdxzYIqwSWHjnVqxxFeDhLPqd8kcjJJdBqdHQ4Y+D7r1QP5U2XdLLBWiOHnqZmkasUP3xdLjomxPztphrkx/Qjqa'; ...
 'W2Ys1tk1X0wRe2RAXyh2bAUtQXDFQfgG/AxiK1wfMEV8f4nGWGy5Uq4rlBXXwA+TkW6kXdQmhZuhLG4UhNRMWp7ipZ6VuRN8l8pAS2Ul3Zl/xR+7Sr4PeRO4eao7SJwpOqtLFbOK4y04Q+L8XMzGU3V7eNkZ1u6G'; ...
 'T37zrkaz94Vr+Sy39d67st4d/d7a5Fxps8D0g8wvTc2zfq0DEPRNyhiPOFZsPSaCQzqIXZQnF+N6/AW/4Or6ckjOKCM83JQKWDw7QY1u/LNxmPSymVRzIM1LB2C7uva1U/LJ3Qh8zbOavNXT27pgBeDqXRI5SWf/'; ...
 'yDbbF9JbvbntmVxwqoO9I5qMcg7DDl2RGTnf0Xcjo8D0CtKHEX0Ht1GNjbnOOiCea3tjIEj+2jIFvlhBn1SQuol4edK6vgZU72QF7k3Toi9HRgbHBfrZKaS69D/3k8E/iUzrfiDVft/APDaS0RGakSOdxDdHF6+B'; ...
 'gTxgHCdlfV9fXqCU+qXxPYPz1+I/4op77Hh+Sjh456afrHy0UGYH2d5t8ajsTxYXxeT23R6FT3YFxkaqqstfyB093QEjAVBvvlbgJ6exsMvMbDuPE4EZYDBO6DcPyBu0jDfsbQ1wjZOvBtg3kAu6U1h887w/jFLW'; ...
 'pnt0qqmNUGHdvlwh6B4RSNjpJA+dnUduTxWS/pFW6QXOxtdi2wKX0pyKBzs4QsXWfAL13DyQ8TKoPT9SP3K75F0YbN8U0i0r4XEfSy+v89M7Spt6I1pC5GgD8sO1kE9eJ1ROA3r7wk6fQmqVQfbSJT9rPnM6rLu9'; ...
 '5aEuITasVUJzPFVJ3p8nglthvUrb0h2Qg0cSARCvb3594wfPlYxRxs3Ho9IL5G50zkasf2F+qwi/nRKB2FimFQxSBgDTwb+v3nIKWmXy0+5TKWfpjfjiSE/Q4VlzO7bfJtR2TZ0+ALRpGqI+lySY4EClrRWNA0ss'; ...
 'AaY115N/57P/IotEhIw3T18W1D44fLO1yTPtgshTdyI99wlPYhQn+IJTH/07DDzC/ppyzT3W1pIaN2r4x3q/F8Sct1ym0q1DOtSNw5toEAsNEnvSwVw8ReancmYt7C6X9SjGQTiXYNqpbhpvlTrA5VOqq+LB8jH1'; ...
 'zMLVjo+t6nAwPrfT596TyYUTvITdW+MbLq0Cq3Gp0YzFTlR/w4vJwqMPOGfDn+E4R++T9Ti55TDD+Bc3AM6HptWjLwzYd9Tf23H7Cuz7OaZktz+A2rSydX01s7PhTk0M4XOGxC3p8ghB5qjVHKzwujylJ28papmf'; ...
 '14d37+1YV/oTLjIp6o7aXfBIhDxE+/G3z3dFCHe3shoOb1pmbW9TR7LqTrSqcxtpsaf5C5lC/ExUAoJ809Wz2RI3IEYlnZ+JDy1xwA3g9qeDjOKlDjl1hCVlNvO3sVBvfrndlOvRUe9y9RQMCR4DWTyOUaCmVpm+'; ...
 'w8dFhZLWOde67PuMUOX0+xapey79vgEn/0zkral3eUvc8wlDWbv2mQnXGeMz+X/p6/NzUy9AV0MGDwgbWFwjlM7Y0aK5Yu923nFmA9fs6/JPze2nbAHTH1yXFIWvNO2U7eEUiyWd6x1gNX1yoLRnNRJwOaKZcani'; ...
 'EvVqYLxlvaJO30usEi/cyIjc5KCowecKxvl7clLl3UjCDluWx7GP9VEuJ+cxSS2KtrCGY5mkfAok0EHpDwy7cs9uYKc5hf6fBiAdcoI6Uwgvt4XVIaIlb73QZNZxqXk/GuSxMj5sNtslsUPFJKloz+yM/NbJC8eX'; ...
 'tpACIDx6+FxTN0UYlLBez8QsRUikzN102b3guClRjerke9Lhnae+tb1qHPAMDc7w1zqDD0CdT2qwXxqbNLd/2MzpZNqfoer8bLvM4T7VMBKD+iHLDxV02gIwOgUqng6ArULH52EET+Y8ud0e9AwrW829YfRgFeUc'; ...
 'TWLt4vg+DGyoSetUWqXqUPdv3ruCgiYrd0/QvSFPlg2lhD+fs7Z2Ybp2I2fB8dxjEWks50lScwYhqw8Q638CZ9vcLh9okmf+xrrr2f6m97KajD0sYNHB+WV9a8ht8O7hAys/vUyI2y6721zw+kSjITnRj3Q2IlQe'; ...
 'GDNlOk8+3l/1mCUDpgoTlFXFUemSmeB+t/q2rMFqRO3+35KmAgWNWNZCqBPDY1TcpZw4qydu0q9hUYNVxLgXvLMTHWFw52h7r5O5enzdtrHxbCc0G9UeMMwjNBtZRNlyZ6hjvi1ccsM2nCViHPlbn1Lw11fHwA+U'; ...
 '/deRU0CpcuMpcxWmrrsrE5nLL6QF6GkkSa4fgrJM1th9hKSVXDxYC0SC8Nhrazy5OPGLGB1U0LzQhopLBtFfGpUlad04uYJUGAvrac3o4tGwVRYjxrdLqBgFk6PGlf7JRQgduArffENRYU87zDrlTznIcmRDjsrU'; ...
 'cxlc2F9sy+NfJBtca1sSPRGSpstmgcvnwN1IbfVYw/fNV1hNjFeRS9Tx6R7Buat5zt8MUcGmD1DMfbh/tMvwKeFd3jDg24WjT1cxxTekSEJ4RL+NSPXpm/v8N3+UOhY0s7Jx/kA3M0o2ukB8pRXNNzvRxtt3kP8X'; ...
 '9eKN/v76Yz9IbXRC9gcJzLeLNomS13ovOPB5cLsV7bi6i2ogU9rO2MpxkLpAW/Rx5E21ZvBg69tnfnkQQve84TKRz59Fbisb6rY7L5qz2u0vtoitrQDC7g/AeBaLx1yOpyZOihsaYb2/1Mt8poLIASI7gF8pecwy'; ...
 '5bJeMIgX7tnH2BcQSGp0j2L9sxKuKe5pZ04LJtG8ryqzfKGz8UB7vmDIr19xpo9o5nvfSwhDJqJAJl3u5Kmn8UndkGVhkCJnlu3yHlvCqZxQIcYFU/i5jzSW4y2tSxQ6lNHh5XtTy0vLPQFWSSLhX3jWP9D0E/Sf'; ...
 'YvAEfoIde/i7EeS5IXLLBhbMV+ejvythUmDItFVBJh/86YHycqR+GJ1S0k9emRVJEOVutTymnMUQAnUh8znXfy0p61kEFUKBt3rjDT2lFd0fAh7fx3+EvF4NgM1i+W8SfJViDNOd8pptnRdJi8OzO8D5d2jzkMfI'; ...
 'VM5yaJFrUor9kdo3u31L4V6/RibK7+GQiJ/5axZfb5pkdJ3gTzJ84NvUt7VcIAYq7ziZBD/a1KG/a1IQt6DCjtVXcImg1SVrwyh+jbq0KLAVEbHefekV8TExxqiJqE3auXBeZn2cKehG/csEVHkDT+zZPMIFhjUd'; ...
 'ws60qwBhvHHelJ9zTM5HwPSzuAsp8IJo8yOcJvdrw4a9XAI8v+VHspg4AMa+Go/eXX0TYozGmYm/Q1n1h3oWVAZBqT/Ig/2m78L+tsoO8zoRCtZIzUWufcY730h07RolXX3fDOFfUbr0bGWB3OiEzYVXWDhMgAtP'; ...
 '6l48gMAsvcQuOGdg+1mVWFTwmkYlK38ygNBhmIVlVXmMOLT/ClhW5G4x093UdokELr6bL8f+m/MIF6FxXlRxGd8eUBaMHx3DsAMQYEV9EqaR1ycjWue3M813ei0sJYVFkNvBJkDkDMkcMufaFUiSIMhagD51LdAU'; ...
 'PjUjcnygGZ7GU/6NhyCKcjnQ65CjF3nuZ/dSt9aQUKWIhIFHe6POtR0lPUk37dZHUKK6a+FGO0Kcm15Khv93wX2+noqa0ty0dIvxVtSU3dyaHTUTsRKRMyZK/2TcaiFGcUARj7omdkAW5cQt1HuhSoqMutu6eNWR'; ...
 '4z1l83SFfTAr1+hGqsIIB32TkzII9e0Ty2prd0+Q6tEAbx58Xsm0z7HYjANKYJ+TUQ7iF8FgV6IBEGG+k9OsfKyf4jZnYHQygK/agLDt8qoRAcrGfLje5icpMR0Omuo8xiBRryh5koCCC6FnMv7gh/nM9HePhcPU'; ...
 's1jwetDvxafL2Go/4Mf+hLyO9FJdInXN1t9g5sqOF+d+/NHheXTtWnKtGBGlnomOPcFe5B2UjuAWXcz7m/QvTptXg5/WpNHaOio6x6TZP/98Jqy2dbuR6UNmyLksX3jO2uF4p3cMH9GLB5vsVo50tmSXOZ+eEr5n'; ...
 'FI1cVoRY8YnPRq2p1ap0ciPBzaVhX1Zay23Tg/Lv8NFhQzafvmLhB7Lu2VjFk96zQxKrUmsVB3XodlEVMFpnZKrDnkoizqMufhr6BkV9yJoEk/xD/5A1rukSKRlONu++8ab02ul5YGxqJVVRRQ8Uuv8mPLoy5ed8'; ...
 '4oPUdNFc9sGSE2pUE+DS435zwrUSnlwUHMx8xvu9/N1P0OB97jiSTu9a/TpvKtCEn7pfi78bl2tPYtYOfsjk3MBEvOTu+JJ3J6/D+6RcwN5W718C8sa1esHnC62NAjolwKjBTtVqwgz46o8TYmwyMXGsk0X9Xd2m'; ...
 'n4Ra42nc8D6nGped3LAUL86Ib58Jd+hI4X0Rn1FXReUArHsYV/xchai3anH38n8Cx6Qesia2Dd60REEUlRF5WzVFS2W6PTSuwcPiywD1j+ybFlktV/FfSdxjohyYGE6Yc4+7r71ablZWcCyVz8Mj6g6EBSJfngVE'; ...
 'VvMr4HBxfxthlPyR6sySoyOUxnh2CHjMv7e56vYAvQGuPq4VIbfIqFHRsdkM0ftZo3OrksPWDo4uBBtQjdvDzPfxTgUv8smpeo9P4NQovYTXfRuMEXRaBKnwaUTEqKIt9mDpu+pg2K3nvcb3VYKABs6JgXil+An2'; ...
 'Azhq1bMa+JUKNdyDlb8Zt2vuwzJjkP2kb27hiNdD/RuPHN9/ZhW59tX2IvLzBdhDhtMNfmdSdnmmTXYk6/xY5k6Fk8gIaq3Zo3pmea8/tmI9eesq232gVw6baqitx7STI0gs9FWUMNVvxJi2SBaPPed23/EVbyfg'; ...
 'RAY2XD8x1PB01biVWNLtma54/BsgrEdXFxitJSpSOE5Dwc8jTRWGelsRxTxkbcYPEU8AVHxOsJbuTCvuIDIeByg7CB/AaVaiXYE8UJtHAdLGbSfVGzDOdIiklY+BDu0zoy6kSF2qf5wjYuiBT+d3naA2q62qAB83'; ...
 'j6PB+JSPQUzKZLX9LEq3vsKUH3wH27+nUW7TMu9upyCH1BqJAnGAYGMh5LEq5rxKFNp6v99DDmtC8mzRLOCWsxLmT/X0bs2i1hsIUaWIaHyp/rOcdp8JdV/1Y5/8L3yVBvOhVL13HLyZbMUUZTvC5C9alWqVxjFn'; ...
 'eHNdeAtm60O6BLFPVreU/kzkYlPrkwFZH5KF+nDSqh/+BvSsjy1o4gLc+UMOel2/qlcafOM1GVpvMMtyhaddu9WWh4oYrT9SJ58YUk7TGNs1Ze4ZDTF//s182HydM4Cs54CLzA1qW4P0JK5bjWp70U/hVUbumgxi'; ...
 'd9Lod29pP0aRhrBd6Y8TvMW3VHZ7+I6aMjZUTMXH/84VkWyIqXiT0orM5BNdWl8Am63uyNf77sFv6w0wqKa3/zbRRTKtoOh5P0YC9hxhKHgmJbZf5qE2V8ZTDBO0Fg62+kPAvu1ghmTMuH+axVlBLC3wbg2CLjL7'; ...
 'qKNJq8OjTzAbyT9zlnM7+Qy++jcIupZTMjtAqAcvSQObIZXKg1t/7+70aqF3TU+yUwsFw01Dw1fpV7/B8nLSWAHhkMS6DO7MVtR/DpEDXLrZjmWF5wXspi/DnVSS2x5cd0aw4UNV5vFICTD5/sx4K0g9ks7F5o5t'; ...
 '18QBdHD1zDJ0VI9cQ8CPnKwJGVuA39msm5oa3navrAEH8xCjZZ3Oexvndl5aEwn/TvVbveeYQPNttdXbQu8VdXCL8Au5z4+XaQVPD/HxsTBKhWurdKvkmH/jv9iV3kaJRbDxO1pGUn0mrqx02kVK3xiuS8idyaqO'; ...
 'uxWXDkbQsl54yEnkjDS6XdZILZP2bmBqMf1keUu5tDQxoGVc0GDmPIXsA5osbB2TbORwQS0XHN0J7Vabb3XnS9hB7LCK2+Vtsat4ZvfaXPi6w08db2a27qPb9X7xBz9vMhNX+qsBVHXgMrsQ16EdI8NAs1vg4Ndh'; ...
 'FgIfLdhYfHLv713JWSjxtfdCOmuZJ7Dx6N+qW1RE3uC5RJ7kJRz7f3dC4e0siysq6rSLP33q3iXSH8IYyOm+3y3Rill8jwu9AnEy8XaKaqNufW7hXOgvw0e6676Hi2n0TAMBTV2tT25II9X/PfzPbwlDB8iJ5Aj1'; ...
 '5CUuOdjemI6OtxAmHgYEfxFF4YjgnpzTl6vIjGIOMoKmb46KvSeALxkn6DqoWwdoMc7cIX+fgxlPao1cBj/Ip4M+jxN0ek+YLcEwjc4N2X+ejmCJ/T+A6xokxyJbyUZ65g5+yo3AWLYDROMM8NSNXfPs80NBRTp+'; ...
 '9eWsb75H5a78ndZJh7u4W+Nqdw8qEbk/l31qLSpVaHwkqL1GGhY3oHQlIv2vybaXq/NhzqyXdWNqpMUWcOdXsDJ3JfsgBUPEFchWMLNidFnsICOQ5N3z87dP4a2IzLt0PpEfnkD+L/QVaV6Xmh/DNvl6RoH9B//i'; ...
 'PjM+WQBxIoWbdr6w3rHadwgUib2GQ+31LfmJvfMI/dUSLq0/vbA5Z5zinMNqBq7sXqP3j5kwImHC3FTbvkQ7jJF2r3jAqVflf8z89sqSNZoK+sjemkjOv2hZURnZWrahAkj6xUH8rt2LW5wPElhbLCnYEbqnZ541'; ...
 '4NUdZHV1L3J/WgK7egpPe4+jbGS8lT7KZwrOh9hcX1/noI2pMj1wEfLLnSNRwwQzNpwc7YTwIuojKFp+NMKZIyp8td5Rq7/ESmOmTHHCm8JT1/1LMQy60Re3OaVXq1zBDF6kLJCSmXoKMJ45l8xD9FjJGi9y45l/'; ...
 'tJFFxoi4zHP7KCJylT2Zz9LQ+tr/++96KM7tLmujOR3/11xJeCAQDo69+t+aE9phvQ9rSn78iCERp8BoUXz2a8BCZKzzCm5IWD5W1NVEjpPwfeWYG9hSeZNr5K5rr1Io+LSKPsP3/WnPRkVNfRUxv9nkM525yeDx'; ...
 'ylQCud15s9rR2I7+5cXAARu/SgjJW+6JP05Onn6L6I8OOaiBdNEFeDJn6SIBQu9emfHQllY5BK5XAa16GJtOzGmThzUUFN2FGDXMpI1rqE8unbpK2c+RwGRyoBEucaAG6+o3JQb7dZT0ZxyRtfRUdH1J0oAjpzU4'; ...
 'o2vp2kAM42x0k9qcAQUjHZEy31PDZtY3td63oBktwlwVwL1Vpl4pFgWZTvlvAdqa5GyRYlXJ4yiXCnX8rCgHxATlUAccR8GQV2aAamwlLR/j8VhzG3ysJDYbFcuXNCbw4rAWoYurZtBr8OCib0zuJMeWDYk1iWcK'; ...
 'ms544b33+c63itDpxq+MSv0Ghbd0FZHD9LOayPG8U5908dd15yYQNu5HoZ27j2qmrBQKBswFc3NUXLYzw/TpLwkJkSVY+pojPxfY0dJOv3IZW7EPY2N5EvTV/96740rnxcut5A5S2LdFVJQoCdZh+b4gp9qsmOAu'; ...
 '6C/nUFFCUl1OnbC8qabDcsgJpXHTgXGZWnl5JUFwoFFhCQCoxYtHSMFLmsaeKm1JEf6yS2vrij1UVErpOc/uubou/XjpeQ7YewZhIYB2eoKdds5fY97+L4PB1sEDpd5gqA5qDcp4OQSZaeFI3UBvImLAZUDBd+B2'; ...
 'EkRaIpWP0dDsUYrMfu+xWwl1WgJ360sBiitjy5iUcU6OK6uvRzqM1C/t073StJpkP8anFa1HMaiS5l5HyHpy+I+nhUH8HtPtT/mCz1+ghjWmwuy3yo5ov6C0N3L0O3BFf0s4CoI7gab3JyuozjcQFOalcD8/WsnK'; ...
 'L8sjA9NjPQpJLr7cG7fmTb8TrsKFCCwg45chGDdum2u7NCD7Gzt+lsajiEmT15/HCsz5/N3/Zm1FpFAEk2WfpFDXShhgLlgng7K+sZBo7+92+MXqnWRxeUPUXafQF0BaunfGJzRqFLF/iM7q37JdNNh17f56k4Zu'; ...
 'MRnCubyj1/nOjnP2eXP3a22Jtya1lir4MxHSosb4epLCvOXyyMJXXGx7fxe1Udfotx9F/8cfAxYzN4N0aIvK22n7wfJwpozHRKnsR95vPrN+1Oo/JE2Uwta9TcPa7Ai8mYvyuedRToJ83dVlCrzZbCXwKr1NfLT2'; ...
 'bhql0xDLEuX/Dn1x4OArbj6C4z3+4cvY1FiA3+32RGKaW7x0Ne/ZIomnDaQUPFTQDeIlFbZz2vSE/2UlCTvWx6YZaOdxYg9bwGVsjOBrTu/7cI+MOyF9mkPWz+ATZLkP9EkFsfL/HPuuMKoxU9RK/buqH8uj/M1y'; ...
 '/Sd6UpIzzF4/5YtLvzSiHtGKgvv7m0hxsISUnsKEhLVxFUzN0EZe2ilTuk1shiqoap2fE8B9gWgoqby1xuz3xUD74muexGtB3hTC7o+RtQ+FM0qjWY90nUBhQMyA6MrdHHrTlEwH4ZLkL3idptKSpI8lPdKVNH+4'; ...
 'h/pTlsNT8P7LsLcXTMPJoGU4qQUX4bfYjWMZ9MhjPz6hxPQ18J1gDwuJygGtlynIIk/6eCPH821vq3mkxjFyfIzeIzGXH5W+dfYB4+6pWjTZ4b4vNS2s/BeD0hkJSXGczZX12ndJHg+1rEwFpGnmZD11iDxDcc3R'; ...
 'O4Ul8PCdQnOnIUhxFtS1OSUOblwNek1b9PvyYMdxLRvnSxikAC5k1AcVwnwEKz9MaSKnSU4GKnIlU/YYsFC6PEmpkJXXbLJeRyw7hDRXv6UYuNqF2Wn0/gi7odM7OzXpJNvmvxmisRr9zsF64n+d5TGTLEqI0AVG'; ...
 'H/2TVd4nQgV4ePgHlBRUJx69Nwic9Lg2phjRQ0dv+O5ExVQVfritGfKgvNUDMm+majL22rHYXG789xX5Jdo8pvYlEcIUqp9vIKtgZnX6h5zdfesk3qF1q4qq9hu5EXOZnyzEbPCSe3fUo8G0dyTLboJp11gvawbj'; ...
 'Q9w6/zminUelLVhgRsneeqOUx75CdJRT7RzWerzUG0uxdqXMDXd00S5zTexpASZi+PT8Hice0ezOcRvW7BhaP7LC7MQqp35AaJSbJERb+U+wIp+Z5nkUbC89oqv46bQAd+bcYo9GxkRlve64Z6myHycMr0CCYh+e'; ...
 'rScaFKyWNj8arD+qNN8jtLjNrDlRpDKt0Xi3ChwH4cIZdxsjPKcZBcyKmlW2mVhOMkE3kHZk9JaE+5JAm1RhZRfrNWHSeIU9r97R2JWGi7VjqUP4dtGg0OLjwJHcrcrgSM1pdaNUTIXJOzWX9IkNOJHT1dmXaGlM'; ...
 'PSJSFqlUCCp/5gEvREk+VYla6qjc3+T9MdE5WibJ+J1HwPlUWa21bH7Nvf4laInXeo24sqHCzNnysxlchDSQqkxq0DbkZJw2+8FyPdzxAh0TZu1311i+UG1+H300Fe+lUGGmSY2piZeeCElpqxToBbuFCubYTzF9'; ...
 'crirRPN20M+6bmCTxkCc9R7TU/SjQu/aA3pfCo9YVQDNdBlaKezcEGE87byIgXxgrq7gDYPh3R5oRhcvdvYXluV4k0vAHwVFCXv7gcjCLXTUZxmFW5S+67G1VJ991QT7TUxfknyRh4+yjuVjdjC6+YgUiSsmGY9S'; ...
 'z0VAzyhaTfrRBuYqHMj11rWKWrDywDawI+Hf+/iQxgn/PPt3Q+OvQdfT++Mzrd21bGibfkdSbqsGVZn+t7/oBfS2DiBCVSC/2cX7GSJvhUmGbex54fe/ORH7Hn7pAc5KIM5PuKP6RADj6i73aqCj90VmRxrE9p/r'; ...
 'kwPYOEyt8NkQUhPMhAnq2ceyezHtaPa95bxTcV1r/om6pEoyq9KR2rZk12UcPjPkID4leP9G/v6z69HrY6SCbjAQXzio5nop1hKcfzMe4155+RYbeyvu9+gJ7iJjiY7JYAzFXVXYl6QdLmZU39/XMOy99e69dW4e'; ...
 'QVvEzb1C42sSksh/VhaPC/154Pp6+346zh9RI9MkgGukvUc3rPYovOkG8LIGItg6kLPIKGCrF99lvCkzW34wiBTIfxa/M9ohpmewOHapJCC+vtyXhSKHgma8wukfPsl6h+4t0bVLJ8QXvgij8dnfczvh7ar9EstQ'; ...
 'KqNpGfirlDkA2ilpuztuJWfyQKRfBHqBpla1DFcljYmNcEq/3cggY/t3NxeOGtz4sLpNAgBpLNtwEp8ey/Ofs566bGfrMEr+2pWGnd/2XU8vWff4m0KM9gK4q5/424na1VcD9MMKfN2PL1c+QjB6dvKGWHopnZtI'; ...
 'aNPoaf7KHmDh1EffsiPZO4/vY9HctgReHOqLuJ+rYYOxucmasD7D+wH9Jy9CwweogdveNUVyeObXGbc3Vl23HI/ESEpzXRKycXgTDodhl+JcmLWNiYlaHl1cqzVMeb0H9He+2xMn8WfasRxs1XiNTxNsB4G/eHel'; ...
 'N5PC6G99ERNVRlvu3V+r9YKFYlNDCTlcXzXpUetBXVyDzuGOKSkjxL5Cfde8N77iw8H1pX78pfsb/Ew5KfHyigMvJolriZqna/bx8taCL3aehO5GNdUmJ/yxlehZ/tUwH/nKD6e66XTo52s+n9hte4yY2LiPsNvv'; ...
 'jW/RMaxEe4qzBgxvV+y51saYN1e3MjdSBymrbnYXfDUiH4IBRsEP9nrT8/a+rBe7ScUuFXtVTVXyY8O1BAG8FKQb520iVu5fpCR4E/NzrLsxTjfet4frEJZltU5enfoUgFLKoGNB3ZYZmB7bXNuL7bu+608Cfgt1'; ...
 'O+Bg9Nd/02l9OXIg0zB6kqxPeHemKewrwDqvmXojAkm9+/RYga2gcW/2UUVd25+bpaDZD+IJn0jW1LbqGGQhkuBJi5mUd4O//e1unzD/y5t0cWSwyPCWZaLgYSRf3mGl3qn8sbCxd4Uy9fKRYnbdIxHDT/rR6qCt'; ...
 'TX18EZKl+B5o6IYpZHHCQrH+GJLtUscOhPrTq0mwFYjF08xhw4qhUqhhuVh7p+flwemsx+7gmixoKn1oCW8tLS0NPEw9nRu+t7Q5NWBp4epkdFoFZB6+TdV6CfKYfb4+KKA634/DekdqKJfFgTEUHv0k0J1fa1RZ'; ...
 'NGmRWr3ktBgnahpB4fTli5HjQxPG6iItxkiO94k5CcRbcWANBoPzMp6f9qmr+XSUkbxmxEqp5S2Z9mgDZ7T0NmhUyEkN1Hu09ligW+trQV28dqoiNbb7FXt3fIFd4U5VaZGy02kWvvbEWw2XwUSGmZmAJEqWyfJq'; ...
 'youIKCc/DWs6b1LIU4vGPhnQ3BdH65c2bsU6EVrFGli1I77kb8nybhzTvk2jFuqkkH/F84zYsQMzY2YBj0PFeejT0JUjxHmkJ/np2eRtLiVkPnxAWAQ5yY5p2erS9uqHHaAm8cbiC+Fr4aH1c0XEVaE3WcGzivAl'; ...
 'CMJzFfoVJ8Ti9DeajS50nEn9d2r+zg8/0/d8lomtYg/6LwepqfMbIpsLET/2rZBjGgyCW+Aed8J6GNyAb8SIMUA9tY4gOZK2z6q1nycRXXimnw2KO9NOWannYrfELOeLCXmtmS8mzrAzMwqcZenafG1lBnqJhu80'; ...
 '6Duq2Xsi7+1SHSPbJV4FB3NHGkQhu5jPx9J9f8UFXqvvlBVEYcOFiIm5Rjam4bOah/lnGsYxy5/L/7K/7juM+oLjMIWNMW26UuESyWpFmYgp80iT/AQdOis/z16ld72qBPyvtE8BQLGmY7YnQ1jCRHe1rPfdUuRd'; ...
 'P+7NkHSNZWHTLs9nFEVnYfRcncnzUnkDoyuoAybj96tYk1b+KNEViRwdFdZbd/144bJObxZAZYbQEZpA/ls3Ic/18PQXkb/K7d4r+RhkMNMeMJHH33VDwqGGgVvJAocxYCHT9yyLj1patJ8jEqybOb5l17BsZONj'; ...
 'uXNs9WOkXLVa8IJCT+JLUOqLMX4BHSgUOyF0QsYac4nPEunJ0DrBYjTXv+Dh19GpLE7h6v33wH4LK2VXVMhOTsaICqBI3bWIrcl2kaimIIsgr8/WMNm3iXwNExUCSZ7BJpJv5cRQ0wM5eDPlkAkq2lwnRrJMbzri'; ...
 '4FlzwkXm6V/3CzbhxjWbUCsCTdz910x79Q9Iut0wCzv9/nXMfC81M8B1wMTPaI376U+IPZqjhj0Vitvoz880rN+PVrFY6QY5rMKnpbDT+FPVlMKsQV4//XaGDnqRy0CTlErbaA3ze7DSruKjKNn9d2maCmF8OINW'; ...
 '6W6EuRMYpyTW/E9yJDqs0sNmoe32Dm2KSMNmWDTu4uz79NL5xRRCtzSKAlRFO09UXI9CehK/7hVH1Ix/j9wy6Pgny+8YHyeVWlvWcVNVdYXw7gc8Ts+u+41ZOmk9x/cq4P3xkFxcGu42SVUWmVgXqe5RtG7y7d7X'; ...
 '5JPcNiRZw9xwpl3fN1gkbTGh6CiB5HR4OmDbpRVoWwMAzSKOY9t7SbkO/6pT4ibgaKP/Lbt2nrtci4hBTH0u3zY23kZ/qPS4MfMLKWrHOtNs/FuicMqDuxSOJqQRHn5NhNk67Sm6RS4NzmIl2PG3P/R8H2p0D2lJ'; ...
 'TFdIsZIkwgGpD8jIU+2rnrmUh5qO41WoLEwzyb6jcXop/p273/HEEQraDndBly0/YZScN5q4uvQP4Z2nJ6pAYhKAyr2+cO/UIV8Txu/6bhI0yNNqgNpEDnchlICPIEw57ZV7az505wklue/mxhGBMvLFlWH8jI19'; ...
 'P5lRA3Zk1z2U3iDaYs5QmBWHWrW9liTRJFqhOEkzwcK2jgaJdn4Qq5w5ervNbREmf7TAmZvYanOdRCUVboJTZOXPYgE2zn9rIWkVjLUTQCWxMRdQ1N6BB2QQnkENy7AvwsetdH0mogTb7j/vy+RYzKiB9r3MiqiV'; ...
 'MGgGC9wXEYrwFZHq1XpTxWwZKTO++bpax8NQ44TTcDhLEibGqBfAqnB+ySh1q3LbDbRryhWR9lX/MnQyu5KxjxmTlvL8tTz8elS0YqxEqHwYU2VcYD5jnqd7zlY2kSAnsHzYuqyHzoFTdFgYQKvrSUJ0wSKdmqVU'; ...
 'TY8ifshhWPH3NJKW5nSGAZAvvZGx7mLCpVfXlTFTAXqNQr0n+BR5bXu5ThzMEqJECwSRcvPp5A/7AvHQiOBGgOScMLmENGw5lmYo9Gy9aoAvbCF0Xw4g+Y98MjkzL4nswKK9TSi3WY1hK3GVDmAM9zFw7Hma1YlF'; ...
 'fuOPM/OisJQPAnS1hV07OCN19ZN8k65ZuKy71lbaU2twXazpvx4Ua+J81ryqc83yIJxBvq8PahF+son9Lb17DdK+03jM4f28CQfLsN+8vYNmWn9tY2yVOMvg1ZqIHwXWHRYZPgHjtpmeH2F/h0Nk32SqAiJPnx/j'; ...
 'W8hYi/WrUA5+G6rSeCATmA0lkam1+st11YwrSB+GM2MtIaWfM8mcNPIZINSkDC5EWAvJD57EEJy9YgFFl7IJ9iLl1F5F7vmeYsZynxpM/bbixSUKdlR8yLR8Hq+F4tskOwWjKRGS7SZkpnMUKY5Esl+/BpQWrRZ9'; ...
 'uBjmXGayLUa+vwCOoEtBGan85CQZsLlPFMS/uh8zVbs0sTLFhekH0Lud7s6Ks2SHcx/WZEEIeqe8UxLgItwsVU2Pm70BEevunbDh1m3x9L8BcowC7i4wWRnvHJ8PvIbwST6jJVZPwvBJkX7kgpEpR1QWb9D7awsJ'; ...
 'BrFvrP8/ihnUQzbEliHaoenClOy7XxNPbvR1CroRwJ36Hv5tE1P0KxJjJLKehbwx3d7huU1Q8fL9WJ4+cNW8PopMGNpEjOc3GS6ulPDPs3JZ3OQ/Bbk2mosbSt5jHbBUDm/3bx9091MX75/3U4GcjfdOF1BQrr0p'; ...
 'pKZYBn/ikBEUmMVtsNuZ0ukwLgMG6rehbCQG6m35eBXDEEks4Y4fiaZ/L2K168bQUKuXS5Zry0ouX5Q+zQxzLRPHZWzBRC75ZroyfWsT+93Ofsjz4wc+6QjVehk346Q59vfcUI9CsI3MOTorOmf5SnlLUs/Ai/lr'; ...
 '3c6v4eMoWlbxlRBc4cs0tfW5cxF6wNJlF4p/WUXXSnUn9H6XsSMna86wAlDFoIo+4I8QpoJrhXTKT6h+xOG/sYpZQluZ0VzDilGjUs+cPezU4VfoMt47H+offOWJfgUHJND3/sPHe0438WlDf7fhd1T3e61idtoH'; ...
 'vlEcQCze2de40sYgfXAjXg8/ia0LTYTTvxBbNhqXoZysFqSBpURAYePCO+RutLYYTTPHdUqIrsjvTPQ9/Wq6sPkYXmTvLyqEphsjI8jE749FNcc43Pdn039giMMS7EEnkol4dFvxPUfweSvMbXpZPnikI0A1n7IT'; ...
 'wEmKghDIbQPF9jx8cbipkmz29dQEwvEERdxhgmmS3HmKclZYpfuyZqrzYfjZVaNX6Vy0vpGdde7NLH6c5kwKcH1Ct63fHSXYS/fWdL3pXzUa6ZilOnEednVi0F1p2LPf+ENb5kaucrUDoTi/9VuWtfxqDKxIckhi'; ...
 'RvUW6c325G5x+S1fDosJjYyrflDTe4754+UVrXfrnBxq7zkI+qMxQ8jCNQ6JjWxFWvAGphggJBHljvJYJPbPPlqcDE6VFraOgiGdsaROf6FRPTm67CQNmaWvfg2H2t5fgTKXRWv267+6KhkJUYaIQ2G+Q6Q0lPR5'; ...
 'Rg3MNOkGKA9LEmYNeUw1gqqf0Ox/kiiJtB4dWMzehfHw8WItZW+iKXddY3AQ+4BfMabEI0YNCZWrkNUza2Jzv+SMPI7jHbTXt6MLQSC7szf39b/XFjXr/NYRk5qobzvc7Vaaf5r6mYnfVw/5iBVyWVk5Kg9oKstE'; ...
 '8yI3rezkGAf0B7vosBVMMZABPSsVq3614A5npE+hGuoQYjTAH24z7HxTPfE6hxeu1dtOMRh+6Oapgl1bOmpWCQFXVqfoBf8QsWg/U7PoQHt4dTtBW3OmfTC4q7kMW1n74vIlXfpZ+7BBWlACwO8LgGLsLqT1OzjQ'; ...
 'PqMTy2nuMc7Pv329w0cWn2iKnD06zX1slFraDS0uglxr+YRWn9e6udA0UGpvflUKrmFq0hf2b5iw2Z6V9naoUeBLvOWTC+i5f/WVJ3iD0g0GbY4wXEv7hAwHoE9MTvy5bfi22daGdXAxhWaA7P3c09eVBCnYIa/e'; ...
 '2nENfofITjOdqrx2x00P1PeGgTZOgilX4BbcDO6ZvLqD3phef0rVj6WQ0xkH58NpronylLshGAt/in6acrg8vLLJhhD1zJqVyYVm3qWex9EjzoDc2pEjphsRtjtOKljdfUDEbYg/NiWBkJNRl0YBYPdt6nlG6nXI'; ...
 '579p/wfzsQnoHs78P+Y54EtHN26+t8Wimz7oFYL7VEgMSTlZKsZC6CuReXHRcAO4L6S2mam6SuJcetBqOGjLvIP1YcEEY4hMwS2ZuqSbWO0oIlz6LpWebsBlDJuIND2TOS4K5zFsJHr4YNEpMetEyRd+1vfmLm71'; ...
 '5LmszpKadIwzjgP4Ea1y8xalSNlfqxU1zKd25MP3EWQ/JiK46/V2w5FITvtvRD+R/q1DhpM/BKcG/2lr0xeORZ5JuHPuVMR/n7iAbqwE753l+ZU4I/ngyyuhTAeG1bt+2Zg2FRRD+VdvPTpWe07omCitGM/2b4M4'; ...
 'ntlIHmUzO6O1ix+X0r/H4EY8RWYYVt4HXGKht1oGIa9Xo5SqxwrVkyx9Y77G1np7RTudNxDusKMRd50LBGTqpU+NmjgE5IJCw+P3i6sGttvbA/0N9TpPnkqnf/VnV8eWax5X3ZQhAavTo0DL3CnPoCf81sn+LoO7'; ...
 'DdXsnRv3bwAeRuXRxCh5tMQEFIXhx1IKKkaaeU9I25OLcMpxMvQbYh6UJzK3eOEvNvkKNA1PXC3eIa+2r18mwV+QQD/mjUUDBfsiZBDF+y1dtVtF5gx3x6hxjx73sNSPVbgsXoJxtoB/NOCLNBU6WLAGOAgda/B7'; ...
 'z7iKasQXoxhhogtPKHGEGbeqRvaL6B4QYRMxtKMxhSoOEDIRZtDZiCm/KpacMMZ8/7tc+a3DkALT67y+Lsr+eNKzqko5ouTfO5OZh2xayvfkGNjSUZUKjBFGDiWw4gHzXXDUAWrQbqRBL3B4PpdLArIA8Akdcenu'; ...
 'KAC8fa3KB6au7D59jbP9BmpSvMNwXDYGaBDuQPdUev8LyphETzcMw7M8770kqxU3CDGB5wk2d318L+vngzRf9IyoAK6xRqeix9IJgZtRkH2Op35c0hB9J4QVq4Lgf8UkaL7rQZrPAIAnQoDD8f3W4+Y1b31ftwy1'; ...
 'UyzA53xu+vL0wO9wY6Otq8tv2oHVy62WjLBbiXOyfsU79oqv87rcb3iJSLvTittVlOPKKIVL2F4lHHu1efYlORKEXfbZBdbbQ08w9Q0I0jvQiHQWCV7CzPG/PDVdzgjL11nigpNJ3PSQJFokFHIGtw+0Yv8sv64g'; ...
 'JQQaTMiJyCn2TYbJLJ9pXwqAbIPfVjoONCAcpVSFurzdaoRcjBq1ATqXo9dfl90DhaevLQDzoIGDc0xA3ijfdV/5ACuPY5lkLKuXJNdnAP+689OgGbVqlP3v6u2dC2nVeeMu8u604JPzYM5ZjXkfElBKxhHUdqNR'; ...
 'i/TV/ODH9S9+PydCfkNkpXj1DL97k3NQkNyzDvmmgaC69qWPC942M/2RW0QCJPc0EEz3N6PGif9hTvjqN6c3vWDXk0/iwcpVJA7XRaHNY1P9bimCQw/ww4z64PrSu6oivPJYJoJtCP/vIr6UpsmvzP0QpC7sYqMK'; ...
 '8zh84ehHvVKCSQIT++v1ruvvvQQh9T3ex+R4n/3PnzGlySreb3e/OK92uv0U5PexE/IZet7Xqi5DgTJsV0ClwEjTmFruYJCrpWMIzt9ewGLJgn1g1MHJMRbZDNfH3I17mQxtm895i02kYKKSUeqPYZZgQGVcufA/'; ...
 'v/GHYMnx2NDIDFgGKD4KlqMwtpm93YDGsKarCIu+99IWeTcJiueaDT3s1yd9fyFpckBOVSOF5vb/MhxdZE2cFcJ8IwpRqihcarJq+X3+Pp4RW3u/b1eTMTRChv+WJJ1wbLLMCNe29LxtMnRE43op5/ap08IGXRcX'; ...
 'Cc7FciRVzyzYSvHYq6PdGfv+/ajHQrFTvYFOlz+enm5oHOjvpy384M8Q/AR9+pB/flx3f4YEYcIiHo5jG95i2YuSfWHFxhXdDt1071vdshaJeHXfUft+44wVCKWTv1kvAjHRCJrdYA0yPtZbAmm6nTtmxdQADpH5'; ...
 '89enjCc2lnkYTG8R/v79/vo04GwbWOe+l4GbAxI1u41lzCE77XmGJmJ9qq4Gz00OmK4UDS+0Bu20fm05HEw+Q2cV5usOfsvySEMFIUaSJgqw0HNcvXPRMovsEvodwOihwseCtraPMTezEONZBbzN8lr2CW0DN5ud'; ...
 'zjhfTPprbRaYaiUpjgtva1PSV/sdgCwwz9uYN5y5u8RtDTxFTx89q2QP/+J/ToAzOuZiib27V97NefWNeA7UD6rIuHioLa5eDtwd+bo/YVsU6Y68ixB3hEOabck4qow979eYXhaNPD91tFh4eZ7+1DxUGHxhx7oW'; ...
 'Ow5Pv3DM5v7xHWBW1uFXjM6SmdEf2NiJHrQw0Wlzx/o6G1ZN3CgcZYzjDXF53qk68StU3VuzHyaS52UQl78OLyyBiwGbkX8IDVWqsnd6hEzVLm3gDpxaEYyLJPxBwvGCO/qXZGcQudS5yLYjQZ5b61tzYj9z2UCV'; ...
 '4Q9UBDRVauiVPZ9UJxCA41px6nughx/nzaWMbcKZF9SrooSL9T58rev3k2sCBlaOqE7uL/xN+oYXJlm2g5FHfmR4mCy0Ee3uf1zytSPnIuwnPH99N6v5R0EVg8/JGkuoP8nWTkUn/x6rXZWhHJ1JU79eaU6nwGqO'; ...
 '0pbMjvqY6syVk3nYpKeCMt4bmJO8dwnrSNV8j2BYjmY0+1x+i/CQZxO2lb8RhLuli13/aqyN+/rsO1BT7fK7Dlm8htwWsoh8zxJU/ajtSlhxH/daJxeUzIK4tS1Fcmo18PcJO8f9o77kp5HYSMtoPT+CUupqlbS3'; ...
 'tuo9jVKlSpAT+OPuVzkp88cxyJ/JZNIqw3lpPEGKq6E6/TcQl96znj2kS+gzD/vjYmS1NZ2QlvsEIBi8chdkTRY7+BlTdLm3/wI3NtKSz8N/A8ijSMS0j8dsVVVE+2Ngd6jh1pz+rwcROxXVt2a6Hox8APqIvDZW'; ...
 'Kxc0HKZ3Vr7ZFTF8CtBafmudmNuchUHf2dKL8Dbrlgk2uIV+8BP628a5Z7nUOPs09oRIb4Pvkx+2nujel2AxRHkwGJEwZ/IOR8Ynyli9pE4Xs1xpG4rj6UuuZq1RWuy5PipryWTXLV2FL3ZGOP+ckrxcXez2hTKu'; ...
 'KV+xf0GWjh6T/hvnapv+FUJ0FDkvXXZtZ6qbCl78hsrui4iGrPMsPLYS5mywQTvCrJQtQAHWOcUVgcilhMc2kEjl88ewwXHIgL9LQMJUiKPNxU57iEDnxurYGewvz3lZ6bO+UMyoXTgsQnFrTulNmp/3Dl3yTuY3'; ...
 'mpcFHHnp1lSE0aXZdO6S1dG76uXDX2swo39TgnvBpCVN601YK+WIhutzGOVg5jTZalK5YnGZBPXZIyT1MD6MnVJNeyeP6qLS2dIYrB1gm3ERbao2TQpesIbg1wM5ailstOw5/7C1uVL1EPcWVqAoyRPtLjXVQQo1'; ...
 'dmS+xfZd4fNcbgiAVplHmeQ9uJLYvVZx0JceKZKvT+7yQAT2OGF0q/vdcO+fhOsmkKQGkLXpFYItrGzziEIUIZy310/pNgp7cJd8e/VXePlNhaflbQIvNrSlLS5iQuOC/6sjSc4T15OLxAlh5QOaQ6XZRgBbL+Z6'; ...
 'DOJlQQtRS7dGzOrD+nsROCDxPORFa/KP/1p2x0TW24au7ht9mqIJB39jUO7tCNnJyztoY0Peoc75u+CdQRApamDAxva+1U7bJFPx5Rh/tCJd2ONE8nL3lJPj2zBeYoYHbdh8rPh3mrSZL/BrkoM/26rIVtaKhJDt'; ...
 'LMs05+mi3DW1BRuaMBCG9wQwbM9k6bbIBl1PY6d7h7L96fRVkiiAhErGeyzZGcDeDU4kpr6ea+3lvPM2HT9M1Dlmg6SoyYHNmgvUYI1fNy+2j18v2/nt0B9Mfjf49RS2IqM6hMgfPj5TdB5eNradVaR8FAPMgXEH'; ...
 'iIFaeE+CnVcn0mvmtVm2xqZXhg/5KcIkwlJ+r78ADmVl5WQEJ/srAQgcLeBHDF/Vg7V/ptvwFhnzMOztDuJXRbWNCmhC6tsyCPKPCLVWwH7DSwTJ+Xynzf9ZGlIuJwjr4L2NlYQwD/BKmQD5GhP95bZdeC6i3SRv'; ...
 'yK0oWqcXBroXN8ZVQ7KlfvkqitFcK4WFnI1dGkkIRfZjQGYeyOJT1wzju9f1ri+EZ/A+BHJJYAu2y4V/d/r+jLG9BO97Zu7ThffbfbErH3fHANoikPcW51nKsE+DcFycagz5xYSzOm17Uiecu0Se7oWag1M9UF3Z'; ...
 'c9uscaBtO8P0tVl9LxFr5yPxKMgG1vBHavB5+917OigiwArcIDXW5w7iV7Egm0sdt3lV6bOGlPS83yfknGTlgZVKaUPE7/MXnf2D5IiI571AVkPzgLoNtGrbrcK3uLwP9zOj/dcB8kvh9WP9yysr1n8Nh6XlG2gW'; ...
 '8Y73RdPIO+W/QhKPnlwINt846zglble4fNg9oMV4BvKQ+WCM313DxBSSYVOUHV62oP7RcEw/AxzZQ0IuDFDwP2FQ8Bt3W8DwCAiTgrpdjjfcdGiYqfOQF5P/RTaIutgreGQ8mDixBVbJMQUUIuFUsfrUHjA0Mdl1'; ...
 'sIFU3/no2I+yppi/tcybarkeB83MdBg013z7JhWIkQ+jz5IeQ3UmgSFpuP6HQgRTStIEnnPMU1b07+N94I7ZdDf/Meh42+N4Uhj/a7+diGW4ZJT4WrdGRzgrvc93LusaVaovPaFVhInFUcU0UIhUV6VfxySjiolL'; ...
 'JRnxqanU6TNYdZDwv7508UkyY9/6oUhGi37p0ZzUGdeAFETLwlIFk4QNqOAxhquTCuFnse5HmoHqXsYj1PMLOdUZ9zGnEGz9utLfbNtrr6KT02qcpE3jHD0/ZnkmbJYbdqCsgWth3SXpLLKP902BdP4jrNsNSD/e'; ...
 'zHR6utb1rNDv8Mp1tve2YZa5m5mw/nFj85pUKITk7URDAspX+lJmvfVlDje7ZmNRpQSnvi+2fouNEXkbGdOY/8LtL1BYtw9Ys+He5fYExXR2fr1nKsUHjd4TlR5eZqSEXWy6nzal/X8AS0C0v3fcFRPb0ApGCUMz'; ...
 'Jhuk+n1+d69vIv2vxM3oAbefEdwELeeLOssydvSjI9ubG6e/8aDv25D9XUZhIF3d9nDZyKYJxWePQ53XSvai/le+XSxESoE6+vbrS+OfgGG8zg6bAHP6lbgnx39A7OjZTvW3c3KG0X3GLdgs3hRKeZ64P+rYnyyf'; ...
 'zFoGON42D6o6avXjYbhqMwOuGQnXjICN0QDdPE35YWXED593WBc8Hhg+vQd8cyP49lrG1xWPJ4YT2QOOhREcZy2T44LvC6rz7i2uxP12+APGwYzgk7E4OGeijpMuQHTvdUML81RexRGZlwQjv/UqHtTxTaz33+V0'; ...
 'qvj4PrPdk78+2LIV/V3o33ok9QV6aHbQMdfkOuBml7rCz7Gt1/U0hY/v33zzhp/F+26hy/fth3Is2tGqV/2Oll0pB2mzj6arHlZTxsfjVVzh5ZPW/hCttHDhHOKbF//tngfYmVODOq9Te9zf/Nvb/fWe8aIT/LE0'; ...
 'om9D0LfXtSPCwlnMpDFJyJ/ECY9mzEyKn8KKfw8cWxKOrd4fA9C74PQn4WDtyZzo6VGMpC44HMeZsJ7mRnCI75eVdiRrXXuwlsVSHl/74Cu7FsrwDSd/T43514fkH9aOYEbFMzlv7QOgnvcR0S9znUQ1/3j6BFVf'; ...
 'k15H96bTqlUeTWgyy/MqNPQy+CvwiPOyMX/3eWHBeZ842enaYVpWpsj4EE5cvkSpP+nFQgQSyKUqCS+MqxQm83WNROLv7xRX4vttr2vjG47qes5e05lauusFOmJxooOX62B6yMmEWWddbLvy5dJe8MjnLmz8saJY'; ...
 'bvTK74HnjU+5DiwEJFvLDlZWqvXt3y1mnk53LQQtI0Wdu2vL9b/jbY8rx0droh5TiqcZ9Of29/vaLTey7sbi5kSKG9YOZ3Ki4uKZU6KSIqNZjCTtu8meEhXGept/HN9vP+L56IX2T3gApCdihRJGkGVEGSHIcqKM'; ...
 'KPGNzQ429LMJ+GyCPlui0ssRhCKEIUaW6uUxhkaEhCU16EcKcZk5xmDLDCTIQQSZMBmZQqj3SICIxYihn40oFnXJcr6CL0/mxxDkMIIcpTLIHGzWOjlAhxOPyAV8rKpjBhsmzww2OMEO4RJkOUGWEPvlBFnCFvL0'; ...
 'MgfhEf2MVWnbCi4iwtdfhhhKqvkqoYjHflv5iaQCjnTJ236qdRZ+PsTsX/Rg72LEvlTLWecbjybntICiOQAaMrwF5B9aG+5l9Rg8Fg2Z1KFqApll37uukT4EH0sPP+/iT9mG65YuX2SD54rTpbb7coDPxs/HLpqa'; ...
 '3zX/DPOe50/Odwn4y4nFwj+pPnfOdfhB247Sk6+ewCNDvr75WG0JDu7qGzjtpCMwpTexonrMoo0WoHbbOSd0wsBueseGTEIr/B7DrXfMfGf5vYE1irad436xNann7lpQExvZCY8SiRa637YCeN2blf/fgz7T+4N6'; ...
 'QQB9S2h/sCVwS87gn/sBuTjPseWZAY81bQJrQNp5WuDJ0W1rv6qnNR7xC5pW1ULTFLDtHY+9on0sPbw+7+2J420SRG4NLFmj2bpi3KPSM/s1q06Pf5A1Ok9jywywX+JbovlYevg9Qm9PbD/O6+F9xM94xP2IZSe8'; ...
 'zotUhQw9oDqPci1yR3B9U1Ef/7xOpfwAOii4XLDKF0Fxf7FxinsZh7zvM6HuZP0yeav7KVvwtOnHm0M31MG3n9E2yZ3WwkZUu8i9LvJ27J2XuvgW0Uzp4VRA99uDOhfr1jFNQ/6d6nqZoh2uBS4323+Fv4r8afJk'; ...
 '//36eXzocXBqLrFLas0eCWYuX9+6OaYOpprPW++ZNcX0cQ2jal9dcXWVTHaZTtV+zb92d+xPWEzZvsNhxorUTQMp249f1ZA27u5zQNU+cPrQG7u2P6Jsz/GubVI1O1D2P7GhKALxsy6man/xh8vzWRlOlMfH7yGo'; ...
 '2qd23V/YUPZ/b2cGutXtea/1IWZHzktYPRP/1C1HXfsjSG+StVlDpyYOO5W/MMs7pYiqP3g+pXo+wqnzyJOr7PkQ6L8oxoPh7gI+mzF2tWPWKHCw4dE5QVUI+Nh6vRH5vpZcj5Hnb473GSEyLpW4VFwz3GNS2SeF'; ...
 'lfCD6u8GAPzcQPzuUvFHFrpuWMuNK5Tz9mmpW1ZqvybK9pnu4bZlKeWU85abkz9tVGUjZXvkPOq1NWAEnWo88Lztf2GNTbzX06IWP//2yQ0nKL+3jbvsWAmv7Ch/B8dOLa2aN/gE5TwKn8j+X9sBMWX7r9dtnHH9'; ...
 'jRtl+7mzBi1ZF1xHOZ63Aj058K0zlO0F92kr+44uD/3QdWXDFwsmNFq1gmbhLclwmgXdlF7UiZzsQS5PwUTLkF1zKyGTentuvLGeJm8Gr45FRkt8X/ZaV2670551b9YzEFwzl5noANETDzfnjsrqAAuZOYUjNneA'; ...
 'uceX+s0c3gFuBsKK0fEvKX830ENb9sS9/hLOqw+fWuXwJZzhH2u10moZ7BNdUN1UpoYP35vzqNIjEzalN25Eo2u4lRre+81q739OWG9Sz32bf27c2hS4jLnh2t2nq0zqaRx+DTqWvxQeAiV4XmpMg/ddK3ld1LYW'; ...
 'Dos7e+BiSDr83MKbscwzHbZ2OZxbc241zIsexRj46Wrq+eyTZWOz4Mpu94Dvci+H3Z93fa8GUbvXPaLlP/wTPMYg/h8AAP//zFkPVBTHGZ87kD8l6JmHPo01aOprwRijKU/RoruIyv//KGpizB633F252z3vFuQg'; ...
 'pliFSp5WiXkEiFL0mRRjTO2LvuILZg4TTaM1JpJYihgxNlGEBrRiaUpCZ/Z2ub3l5M+itJ9vmPu+nd83M998M/N9IwDRQEKslOEKJEyM9ItJ2s5glDDp0maZUmYTI2EslJWz9fdjsObauGVsLqPrl41HpQkVH1T8'; ...
 'hBrTOIGfhIpKKJj8UalFZX7Fj7wyg78ldiVXt39U9AXBOspmLVlZTfTNfOoeUb8dTj6bk5h6qI9Y/ETxsYgzvyGiylKDe1JOE0lFc5u2OXrg3nVNP8ROCyJzdry2NHqdmjz/0velL68+C6cvboiYUBPoYN74/NzW'; ...
 'd9rho/bCijnPb4Hgs2UW7eULMHSPt63j+29h3FsXQl//Uy98l7yRN7XkOPH3mzubOzYWQpDyc0S7IqTzC1G75qeWzU8lm9844N0vD0fFLMjjhFpvpfKMnB2YE5x8FqU10ei3zsblYx7VdrHf8EHsKu/XX5D3Hrp9'; ...
 'MVF7k8D4mEHwXh7wU1BZ/2ripjfbyomC8AP/2ldWTXSSPYefragllI4nuLg9ta76J6RSfEdq3ePF7Q18//NGgFejX2rBjiPFgVHiwkfoL0ECjx0gizWZjDYjyySyOlpow/tIZL7Rlm5grZxMlsAyemm7KJrhaOtK'; ...
 'K2tOYCkd0FlZhk6nsmnOnkbpjLl445rQB5mIHzcpma+3h3FPkIxbI/B8nxtoNGiLjTXqFPttVSWmjxX7WRp2k9QuxXgntSrGZ/N0STHeOf9rPL7Hd2T+I56xn6A/ZpfbuMjpBBYDbaVXMHjBdEDwApkM0PmclbLJ'; ...
 '4PwaJ2ttHJVl6m/MZmfbaE7WUsvq7BJtErhcqrfia0Qm5WgGu767lNXaEiizVkfJOxogdZ6lMqmzI5lU6MhdinUup/XAjXidcqlT5zr3loLORKP0/qQYvYlOX55G5/Gb2k2YQluNrM6tZSxjyXW3qdyfPO1LH+C+'; ...
 'LzEftSIpY0XawHPMXz0QP5zz72HiVKPEKd9vJwbcK2Mx3rHCAQ84uX28B+C8gdrbTzMUTj0Ah/6plfWnUg/d31iP05M9Q4ZhT0+4CIU4MMa4zWC0+6nSef+pRnZ/ibEo1oUyFpSnuHIQpXFs4WT054Xwk05pFxRr'; ...
 'pfru9SEirpKCHkKsleqb8eN/hj1x+JjjbuaZL8LbZjtakp6Jj59zGSq1v99H44+n+Xw5yvijUvF8/t/t7aS15B2UHWnWXCZm7tmxt3jJV0PmFXJ9aiRRqVSK/XKwdW/1Gtm+EePxclRyjIwk5AJZfBbQz6YBN0JZ'; ...
 'PWV2RXl5tJUzZtGiIMa9sdadZYU4MIky40DTTHMGVxCD0hezBcWaDBfL6Giczwwnr/CXzEsj8K6MwklD2RvjvcBAe1edaLh5t+pjYqF+ydw0MIv0urh3QakK8Plo/iD6vDzow/1v27Al1NLTSSz6JiDR64c34NY9'; ...
 '71OJjZHwVG9UjQrxOip5E/oO17/zS1WY3zSicGbBDOJuJDwUOzGy/loQtFQcP9LX18mv924wsvUeJ/C4pvLp/rxNiV22H4grWLuwm3gRLj7wXWQ30Veyf8E6GEAOtR+ATJ847oeJUw0D58mvpDgN+kWB4fmjBrj7'; ...
 'Iy42I47PXYmukvvVUxw3nHgFPxBgXJEEN1FiG2ftDRKjktPFfMDGWY34YUDuH4Gy/sTcQdSDeeG8vCIdi+h7WF/KIOOXx2nY32bgH8K7Wh9PnTDkab/YmuZyKL23pozw3cRX4OejQmVxxjwaZMzjv250VkwuX+mc'; ...
 'KVUGzR+RG1dIT8qxzjtEO4zqfUlJv04qeiDx3f9o3l2D4KZ46NeBSkuj/9ZJhT0wvoFIS5o6mfxP64dRBbc05OP/+GTzoq6vifPdvw+zrz5KPNn3wbiSV/Tw04alIeVxB+Gl0NCl90LOw+YMTXbKnN4H9h49lz4X'; ...
 '9+RzW+DW6KNtx/56AR6JfHvzmu/u/x7N799Fyt6fsZ05I39No4sZBQT5HDoXKA6/+FEWi8lI64CBNfG7ActpMEr/IsP4+6MmTFn8jzEoZqHE9cYHh5J3sBRV/2tMEpBSJPBAWk9CE2WTv23h3GSTJKYSyOAJjqyp'; ...
 'p+XPaIYMym5iZQoYFEbJGwKLiWLkMsCwVjNlkgmzcOiWjRYynTJbTLRuOcVRQE+zKCyz2t1aenyJcr4i4y+JrjiOF8YIfiGSUr/Y+ZJ3t6/F+f8RuwfB43tDHqe8gMrFqr1/9He0EOI4oh0tf152QkOc2hdWF3/j'; ...
 'GnH91oGi5oIrEQGlKysPXW2DPhOt5xLa7/3i7qWAhjuvXa9nHPE3dGtO1f/69b8tPV6QAAPaV6/Mfvr0e+F/ATvXL6isV3qfae8UG3p/Bkm4/7MbO2K+hiWflob8tvtFoqSpYcNUvxTHw9S7fRC9AR70rkHF92D5'; ...
 '6Uf+HUB2Fk+vrX5sJumd+6sIa948cnzslslUzAbyp2Vrc9qaKmDQl1czQOMZYtofGtNXNXUQ+pffX5gM1OTtiBT7/qBHyIpnIqdE75pORtTusy8Odu53JfMUx9Na9XbrnSu7ofqxI5kHw67098fHOyqXXpVMr0qi'; ...
 'G9N4YZ73G4cYv0jHETIMu4jrIY8bh4rbsH4cN4p2FddTad4oXxfRL5TOe6h1lfpb7QNcB2ks6Wkdnvtd2exTXT3E6bOBa6+3zHKEvtK0p/DofPL5k5VUXZeJVKpf9LOyz4lG5qmv4OxbmTV1vo0w7GT8m47kk8Sj'; ...
 '+3y+Wb/gxJD2vJ9+0X8DAztWHT7fCoPfaqyOe7cHTsjpUK+adJEo7SzfdvvVZsX6/wsAAP//xBkJVFNX9oOAgCCxREUtUuU4gDuNLIr9LwFSURMkIVjH2saEhJAxJGkS1g5WlE0LVscKFkQsLsPiMuNuYQwcrMsI'; ...
 'VMGFOmqxw6YBQXFhBO3kh/zkNxKR1854z/n/3Xv/vfe9++5997//vmjTGb9liCVVyT3a2HO4Sy2Vvd/88qBl5YnCHL/1jCb1s+YK96sb29WjEQQJsUAQG21rq720qA6sCbQVgY/JUxGjvNUg8nYEeZKeDqIFMuhc'; ...
 'by7vN9oJXBb8Ry5nMYMzDDv2JnbsDeMxGnoTOw4mdjB6EXtZRGgwV2cOt+NCmE/LQexYIMR5tkJG6umx2itGJhBqG6FKN1FSmSKGJ8Ht+g8xPhuT8WF0ED2UQ2cP6M8l6NsMMS5LPabLj9fojTDRw2Lkor029U1v'; ...
 'imBfUx8MF71jN79TfcFjak22bR34X9gj+mVn+eZ+YcEZTpwc9TRNe6kS5UIEh0ihVCVU6AkWQgCRQhYrFdAiVeI4oZ5YSXz+RnG1Rn4dV4zGEw52Potv/2jDKu1VN9W2aEa2k6kO18pJ+67YUTF7CUPYG2FiD+tf'; ...
 'ND2/KmHjXnCsjJ7mRBWDgkLa2RVlqQb6xuoH7R6jKsHkhNo9Pj9fMTzH6Q0VCdu6Nj+AiqcF8tvye7h6yYPM+2BxG28SN4wOpLNDwzn0xaHckGWMYK52bTIXh9IYA/XHeXj5iNejXu0tcC5iAL4R1eUqDnIiziPg'; ...
 'CiLOU+GJzZxn5DMJ9pkEeaY01oAHSY384BheggH3NhJBUobMKB8ixnG6t1GX/j4BpxBwgjNypdgwIhEvJoZn5DN5yjU6XCFUChVxwjACTiPgobFGnI15rcfn6u1weAqRUIX1O8/oPH2ecRBMn0gCriDgUiJfQcCl'; ...
 'TLHAgLN5AuI4WbFaWhnJk+DzL9c/x4AfK5YImEodLpGJ2LL4Ab5p/Rgqf+30fPKdnzhIwzndeut9jf6EQfQvaK+Hbkv7ag5qgBKd9nx18n3Q6Hm37eyMe2DuDbfz3XltIHriXusppS3gbcmlX97oufnJnw1tPCuX'; ...
 'kuWdDK5+keOZszwV9M27He8XXKTzP9Py9f6b1rsV+OLUwoI17bW1X11Hc3KTvjlx6hHaT0nZmmJvDZIWT5FffegMzMlloaPqJkyzAg8F5dTVBWNekUvanpQ8LaYbLZ6TsvZlBALuZAQ6dl0fZVZOrhoXN+vuS7Tm'; ...
 'TNwhm9kjwaLKWxcCT5PAE9c9pdU7HcF2Vyvl2VRH0FVHPzzbyRFsunToOx8/B4M9J5Z9HolcHeCyOIPWSr0dsMPll/yj/+4MIEtOTR0n/0/A25KzGaO4xNA8HbLF7Qnjv/iAvzGrvNYthHWpaV/56P3yx1krT5QH'; ...
 'PeespdlUl78tuVGa5R9Gzfl+yBbLx9WvWY/4Ho+Yj1h1mnS4ITyisQMsmVR2fz/7vLpnz+53liqS1TeSs8KqnL5Vc+MyDl4O/1iNjxfrp3KIfkzzfgvyKtim82lVFAew/vH9EudJN1G7kLMVpGMp6CCiOghvyaok'; ...
 '//gsYKwuvqcDzMnhUFgqi7p9rao8WDePG8pNn8POlzlwHYu4lPW0os0kpClzVZHBj9+7Hxw0z1LHTRX9ATw/eEbae+AWClvP+SW5PoUXx9Ng9V8035l5y+oiFVb/68i18Ruj5dD6cU7ky/E/kKD1FZT6+gU+3QBW'; ...
 'P/1Qtm3B/E5o/QMXCjo8P3GAHj/FSu3LTrWrhNWvz7+Qeu4WGbp/R8eOiLLaJjWs/uTShl1LjtpCj3/Hbn7qL259Q34fYnqmdQn7njneS+6T2p4Dns5S3x3fHlmYmzS62+vO5xWw48HrKez+CIcXJQ/rmXwEOKwJ'; ...
 'mxLsNgG4fuSb7lzmBfb/3FEtavQBb1tuKMD8DyP4b/o9Zuq/Jc4bBEztQq3TsM26/RxsnjQVrzp/I9MJ4PsG4nsXqm5mp9tHhNVA1+3vqN+TGPdaofUZGbTNRWkXoetWCDPobx1xrdD6xZTP3I93uVNh44HX7U9T'; ...
 'qicterejoq/m05Qk11PQ63YnbYM0Ks0a+j1IVtd7neOWQNfRBTvGhF/uiIbW313s63t1yjho/edj53ucrmmCjic152k35eFJaP3cvatkrJN1H/ze35VnZrpkBmY9BuUp62K9kkZQzcmN7vOlBBzoAZsRv18OUyzM'; ...
 'ytmzyE5P2rrA/t5HipY5fWa/Kw90soStHg8A4yk3/VHRU1C5zcNfw0Go/kv3kMdr+sFNK3bjXxv6gcPM6bkNq/tBxZHQhPvZfdDvDbpvviviH49ObHEeUeQfh3rbj22WuMaiVZwSn90LU1CO1+j3jizfgpqT8414'; ...
 'ITmybh16e8oVrtetLLNyIIUSf746CQ0/c3gFvy7drNyM9f9q0SxNRDOzBQkeL9ajPWkrn/4p6ku05+yXKV6BmahTd0rfutmZaMsqTcGsugz0p6a/tFFdM6DrWeHCmVfzWq+8cg74Judy2Pm57n1FhjvXLdFeiQgB'; ...
 'wojEIiIhIxKqJAIRQnwiIcpFiwlEOFHsIyIRTzhFQ+Q8hUpp6CdaEatUBWKHyAYe5m8jYn6esDkxnedizJvn4nd3dnYCP5ftfPdt10Hb+Eb2xDs7AXuLZIJn7Xr1qt59x7Zu1YD8YtJka5QDNtS60W1CboIK/1Zl'; ...
 '+rVetW/htKZHFc7UGu9zaaQZltSG96a6k2b+U93w6EBTLsexMnKWncs/IrrUDptmpZ/IS1Pn3besCPt7vdoi+/oMdt4D9ZLSH7zyT/arj1Lb4iakHwfN7dk3Oz77XI2EUbTw1UKif57DPKfH+Vj+xej5S/StSMGL'; ...
 'E6sSkRjGAB3J40uEWlygVOmOKLVtIt4vTP726/Zd7dD/OT75mhm//14OSPIvelawdRfoovaWfbyjGLoeu6VpWKd2uUO/TzpYpyanaaqg1qMl8v89l8f1/IeZL2Q9jSVApEwiESvFMilz4EccBrocoSWIleHRMoXK'; ...
 'hMeQSUVEuSDdv6APFbIYhownQAQKmVQYzosSqhLZPIE4Flu4Eu0DE9Yb/X90IoybpKd1fXKF2kHLlTKxADpv877BAH4fycbShAX//T0A8PuWKB1ch9Yf8P/uwHt75PDyB6+xdRaG/7e/hoEkkEcLFUK6FAsYdq6v'; ...
 'ywITHiJMUCl4ShN1XYyX8ZUqXqTEICyLilIKVSaSfJkgcUDgvwAAAP//3FkPUBNXGn8b/ihQbDoq0umcQoUbOGtLrhRR0N1AYhOG8Dd66rSGTbKGYP6ZhH9yDlCREavjeV7rv17VVju053n+V8boRtrGs9PaO5S5'; ...
 'k/qH6p3ltJZCkWN6ivc22U02SwpkpXSmX+Zl3/ft+37v7fd9773v7WqBlzS42kBITdS/1ivUWc3lJi1HaidMNr3Z5C81q225uFGtxQGL1GZt9RCpuyOu1NMRR0p35C+lMCWEDviRG5Mr9WAu829JYyr0JpYQN+kM'; ...
 'RLGkiKjQUzf9hAWEVW/W+rWUmyzldj/USbCkwxIOy0RYQml5GM0j9D2ElgtpPluap5QWefRTWPoRgqH6CEtfQNfGUw95TD22fcID2IetF0HLd+6gqAX9KcY7XnoggB7XPqFD9EKBIHSicCQ9wRA9+BPw6w8RjNzf'; ...
 'eI8zkD2TRmHPQHqZPPXAOOutAY87n3a451M64tMXjKAfBv0YQvMUlsEMSvWg0ruGUniyYcYTAoaOJxaWmhj4V5J+xiP9lmSufPH6H0FCb2A0Dspc+eLNvPzCv9++3uI0/vdYu+iLRKfxvYvVLsl5kq/9D0+7Or21'; ...
 'eA86Fv77OdrbQ0ux3jaFWrjkCzR+68a31s2/OWT9HwlPACUIgvCOy+H83hkS3Lx5kubfhGWl3uRLrmDaQpjshNXLFgE/suBW3GjzshWE1a7XEIxA5t9Y7c/CdMyOawxEHm4kIGsk7KW+JAZozEaL2QQ7l5u0RBXw'; ...
 'zF+MZadA+UsE67mENE8YDHqLzaxnoEeyN6UfAobae2fLua6+nRfQObr5zxeBBCyk7a20JgRgFF7VMHghAfCo/htU9cmWgW507u0oRcjgfnLt1rO44pKYbH2QvQeBvBbPr4T3yVcPliGpE59Ba+JXx6F9YvJ9+VNi'; ...
 'x5dTSMv2439+9Kjb7e/fgeD8HUbz1BWv8viLr13Wv5Ozeumc++hvyXnvfC++jz5q3Ju2jIzCRpoPgIPHjPvH1ENGoRcorth6QljDwejiUQj845EqNj2Vn6u8Yclnfw2Ux40mXwFTPHp1LL2nWLbxXEOBIju/mDkP'; ...
 '2OxWOOKh8RHN6Y85OzA4FE+vl9fYY2HaUXgFw4yfm6dR8RZHVQpehLQ5c1ZbU+S+A13kycEXX1v4x3Uke9+KFQQ3HybQvAgWXGPXVxBAmeK+u8pzMZW7L1rPkUpJuJfIVVL2Sjne5w7GDo+T1/Hq10N1Y5Lf/UTP'; ...
 '/e0werEB+nXConLEbPhl7QDZZ4pp0kyOwRJbP57R0yLE0g8nF+6a+hWaUSy5G7XoINr+3ZbKefIV6KbXBPbWkn3k5D2XXS9NvEgm/umjNyIXAOcrA/uPbdlyF93VLJwetkCJrv1shjRc1oE60m/bGtsHyLTdiZ29'; ...
 'jsnYpyLXOuEsAXYp7tmZwuc+IS/1Hujcpox2amZHxJ5Z1E0e2Hr4ldTt68i5r6+fnviXNvJGev2Gj978hsz54PPkXScfkEexryqebjyO/qtrU8fXq2o8+dPc4OYFI6fsbNe7t2m4McOEoMoO1wXcXg53DtxiMegJ'; ...
 'LSg1G9yzgZITgH986VZAWpjq3j/2pPLL/ykdmLPgjL+phSMYnKk0X4B438bkATaJQQBSBxIacJt9qNBcycqpaCoNpA6tqSNs3JZKvNpg5gCYYBrFbQgsBtzElQGT2WrEDRyhhkrdVkBHFuNGi4HQSnA7DnSEGaZl'; ...
 '1mq/lgHfRLnfbompOwpfHucWyui4YIhvXMyqDL0/wdKFcvOdQPsGN08pgSVHnt2QNOEWyowjX7j45vm0SWj03SXhJU92ovPWPExe3HE988xZZXifqPvs8rSp01qX38+YVfarCHHvLceVNkfd3gSXo/Vq45WsvQTa'; ...
 'VdP4TPhD1+nSe/GWdzN+7+C7nzUskLWc+e4Udu7ON4VL4k+R0WtrBsP+2kzavkx499czTM4fE3f9MLhRAXCXwJIS/l7RvMwnsM5+9ZFQWRw2pWbl/2I+FGG6bbMjQpcbsddnXvtH7ezt5O2joGx52Mdo+NKsv+dc'; ...
 'uI3K9svvbP8EwXpd2X84dDISy1l0sP/c5qexgplN9U3lCRjf52TGU1Jff6cc9ruxdr76kuKqtz93voP4cBEOLsLCpmgS/Zw/NA4md2aPI2kUdmH8wc0bR8rbKHwqb2TsyviT77mR6xcmLvg+90h+Zcdb8xj6gTm/'; ...
 '/JAfJG/XyjLze9DyFWW9V/rjnEf+c3Lwb4MLsMgotVR1Iwvji8/EWckmzf6o/CTUuXFNd/PDfLLu+/brX79fhYKSE32ltlSULz4Tv65JpMAqvkXGI3JzwuIBMjN9jujeqcvoc6KXe46kdPDGZ/yVOWF3neB0D/ng'; ...
 'WFPPLwQhzgb7S8eXOW+SmOGDaa82dHniK0h/YazxjPZ8ni3OypWqRCr8MXGy8iVLVUp5rjIInEgOTqR3PD6g0eA8wcGh+JeL8hflSVRuOAYnlmXPYM4lVD5iNGuptIqwuw3l28PH+rtOMHk0n/Vn4Ly4WZrWTmYk'; ...
 '5GVOL7xH9ocnu97o+JT3+7jh8Ph+5wBBnh+jaZ5KC+3VFgIw5Pf2rBCwyPPlT+w5bAb6DDgav7Lnt5DmmYDja8+k+n8WXjgxQJ6KOk0qT0zBXNtWXjxcG8H7PZdhd8azhzbvQ41Zu9C6havQlUWrd+wtXO/lHRvu'; ...
 'Al3Fh6goouDaoZTL3vsM31Jm/o3j6L0x+74WTHzz/e7Btnsgv03j+I3is6RFecVKqTxPJcvPlajg3FTI88S5nvVncnDxyKxHA/AvKwV4iX1CYR9hLOw6zqpb2XXPuY4iRapPrmDhK1jtFfQ7E4qyWYcQiRGv8tZF'; ...
 'PibblGv2tZfpmfr/AQAA///EWAlYE9cWHsKqbKlgFbW1flhbfDwRQcRi5wYUQUqUxQI+LTAhQ4iGBCcJq9UiglSriA9fi1jqhyK4tJ/Uz4IPcaCWTXnuFVSqAgooIPAJggvyMllgCETKtdWT7+aec+b899zl3HPv'; ...
 'jKstMkCu82i8HY13HuQjxPy5Kp6HhYdjg3o2Jl4n5wlcjBORuBeNd6bxy6WDvA8mwVX8XGU7KzGCh0sov/YDrmT8YCfY80NoPEHjhXQ9QeOFbD53gPfBuPR+ektlsjgEE+CqsSifU8SR8gVctljOC0Q8H1GUQm8i'; ...
 'K46yoicrBsqaIl2lrEUrFI1T6htPIGsDdUsBhe99Bd5iBHyFrOy2q+/ZvPU+sEoJTOwH98D+qMT0hzfqQbHtorzOhXXgG8lLz+1bboO3ZZdY4qd78GIuqaqNE+Je6lbkkqY7t/xU5pNDXvrS2aXvj3+T1PiTGa8e'; ...
 'v7ba+AMYA8uCuKTdnFnDrkb3dROfBdk/Rv9x16nIIUIXXImsEm+1NQea7CZkW+ef3akDdi025K5pemeY3QXzx43TWjrQ1tawLGExAgSpT/0JjpFGu+yQE449Rf1o8+wox2kX9EFw5fndle1M4FCztPejFSZgBdOv'; ...
 'vtzBBHCvX430J43B0otr8p40DLa33mzGlkfLS5zC8udxJ2+76ZR72Y5x/r0Wp1YL6+PNZj1Ob8su0GHipF8Du0etVe1Ju/2/z9iTUrgn6wm7xyG3cAK75f6pooLCAwc+OcMzKS18W3bNcUlT9frKRq2peAx+xX7U'; ...
 'G2E/UtlJb5XLZY/KRjDhxubn+ywryfjyTXl9hzeQu5+I0ADDH0hs/aVJX9wOIFX9pfwUj+JHPe53IcPJZ+E7c5bPMAYpEaszg/yq0fjSSr/aJ9HoCKZyYgdYfXgkq1u5vvlOmuxUxH/q5xJfdLbwoHweEwvVn8PO'; ...
 'lyYaV/Gy9dvaRlSo129p5pE1MI6/2o+KIks3fOukMwvMCmkqCZ5Ti8Lm8+TvbDNC6t51hsVXSX+MTfutjAWL/6FenG3xQQQ0fnOG+dLUM0xo/NxnXU+1bjUCWHz+/xbsrMhug8abL6irPeetD93/6J6jxpwyw2JY'; ...
 'vPsnvomd6WbQ/stMSAbh3EDC4mdoLRPN9DOA7v+aa1cqQyb2y+fffRS8el6aLCvlkj4z3V/LwHNPgzbzpuOLfr6f02NRs/E0bH9U+RT2fqSivsOdV9gcBBit85qxZLoFeM/fIcnsqBU4VN96llczH7xtu9GIGr8X'; ...
 'bfzjGK8eP0OlG4HU24VZl0RbxX0ONk4s9XQqPIyYQHVvoJ+7MP0pv62T1Ot3DjpvTw5I+LSi9x40fp9X5yo3q9+g89YdnbJnvWfqoPF13G77pIOWLNj1UOXt2Pr/zn9o0nB62bxpBp67TkLv20O5XQ9/0deGPgfj'; ...
 'm5/NbliYA51H25l/VLbb8KDxofvt8tmbJkDj0wSHIpFG+PU8fszaJPXsCWi8R9eP7ivsLn76V79XNkRXSfa0dwHtYxPdAgu0WZrs/ple98E6sy7Q3f/zwo44LY12q6L2jm9d3QGe5z84bFnwXON7patNUHhC/yNw'; ...
 'J2hmihvoAVmM1Tdmb0NYU22kBuz0PnDP0MBuU3wfWHln/NpbRn0Ay7J/kOnwAvrcyK1ymcI1JdAbx4ym57yIQNsa7by27xehVWkf1namxKPVhVev3d22C9VkF2W/9hfn6q/QtpPE/eDPd2i0+2hZ6uXZRBxqcMXF'; ...
 '6xhrq0a7uOQpSeeQWNSdafLNZ18loJcyTo0vIbejpg2NzzyvJaPzk82nfF6cjI4/b9y4ITAZ5aTnviw9shU6n916unHtaclV+fzNHQOeIeMmIcrzynwQxxgFp4voIMZK+bCsxCA08qILbnRBRBcksTTBnf5EQLcL'; ...
 '49MEX7qZP12IEtKECIyQiAf8hBFSscRFJBVyB3TUeGsQzfM0ERk+z7mygr005aO320C8fpxvddN1oOd1lSVu3gsS54QyH9sQpPnUBK0dmR1ouXFZ0npSSB6ozLZp878FDjBzwjkPe0nrvI0L9geZsX5vsuT0dGux'; ...
 'UpZEmob1VpJVN39ysO4zKjasG/d1VWInyS5ya9pR9TVZllua4L7ud7KMfD/vwaxHpMeRi1YZ+S/IE6ymSIukk+Be846brevjSMTLTkYpi+jj+5gxtvVU6an4C1fqPZQ1j8Ai+ZIYJNxTIYdgHAEu47liSTQly+oY'; ...
 'lV+Y+H0hv3c1j3qP1R4BT52HX6Sxow49+A+Idczq+T41E7Szeo+u/i4XOh9PT2zxLsi0hD5PWr0L3k9sKYHajwzlPI4Vh7wmznGM8WKulKkACBEJBHwxXyRki7iq77DyGHGO5ot9w0SERE3nKRLy6HaLcaEEJ5YS'; ...
 'onBPEcZFuIRIiPtiobgkxgfj8qXUxhXIHqip5P1m0carM0K/TWn9Zipluc8gXNbpCLGIz4WO273pFFVCx5kPFSbeHdB4Bd2FxofK6To0XjF+xb2pV39s8aPKsRdkf+GDYTNIiiCICMMJ3FVILRj1XV8eBWo6BI+W'; ...
 'EJhYDS5f4xUcsQQLEQwYi0JDxbhEzZIj4sbQWqPB1bU8gjpG1LQSXEiF/lCtiCP2xMI5XEzd0TCtIpeqaRWO1LRKR0O1VJtLcB4yhORtqmsVbf5rqKWyTTaffn5iQp4A913ig0fKN/UQpRdO8EXcIZbLhBHSoXOq'; ...
 'Hk8j7UvVtz+KmEp5sevyla4+w/OY+vvzn81/fydO6zVx8Pvt1LBz5U30903hkBFw6vOjMwyngzB0DJij4RjDcLIfA86fFmN0f2+6nyPN58d/Yj5Hwi2CxCFvGPcl8rr7KV1x/mmN7fxS3UWptmRvLLL3lMF3ENh7'; ...
 'bNy7sr9gxyKFtoNU1Zra+z8AAAD//8RYCVgT1xaeYRMQFOqGzwUXtHVpkTYVKpoZliD4EUAIT9zACRkhNSQhCZtoHxVEtFq3quhTa0E/xKdY9VOqQSauFKvPrYqUJyiP1Q8UtShtEd7MJJMMQ1gyTz/P992599y5'; ...
 '97/nnnPm3nPGEgAAa7yY4wXUFYJs8OKEl1edOEFVsLa3BaLqQfjTHy9WuvlWunmWfeA9WNfqEu5erPFYlRZcVDJBc3HqgKo/GwtJPI9e8EAjeET/kDM/upaueYCxnb9nN0ms95M6HH8s8ziv0wtG1Wzx3ra+tbQQ'; ...
 'fnGHL3SIqIDGb9+4d+2cahJvhgl4ZngPCILAu7D7I3MDnhkDj2k3S8ACGKzjd+JlhVgqAgwUjUpVqELPhgJdSI4okDilnk1EFSpxNEp1+HcdLOzKyoRKFRItQYOQOBRn41BVrMywcrQsTi6T4osHSEVoMt5B7Aum'; ...
 '6cnCyL5saPty0PGoRCKWK2ViCrovfRPzzYHu+t5z9kLD73tKIfeYOZ+EAi6w+Z29M9eDAEzgJfeCZ24Ej1g/I+rrKfK2Z9AXdQP55h2HsPTtxQj/rhd2sd3nAIjzIiQ4CX+PLS34EuRYj4JSx68cB/3uheUHOHoV'; ...
 'PR6KybNPH+vsfEZ+F1sA0+xtqeOJGknW2outXrJy5q1c6N4KrcJm5fzp1Qp1Zv4wcxE2EO7rewAYeJTc73Ie2I95xvyKPs8BbyFA//zRAejqj0RRiqUxEjRK75Z9yc1c3wxvgf3Yr1m3eXjPUO28NNo8R5putLUF'; ...
 'wPcJDgN1Y5QqBS5xd/+wZ6xnxViP4HXn5UO6LAN0NYEX0ov8Fgw8wt/GEY2Qz3DaPPvkjG88/zprhflG1jXKFysg+r3lZGba90DJ5IYXJFolTkQBwQzybby2kiaQlUhFVgKUPCLjefSTkmkPG7Pe16Xbkc09S+mB'; ...
 'jf9Q8rJaV0tpbyM+eF/7bullnpORdTV4yfXJOjY7vQ2rPjIu299+ODxZPSg3Y40D/DpXzgmPr4fmfbiomnvhCFS24YFUtH0tNCYnX1O4+iA2L+zU/X/b3sQyj2VYwKiZZuiodHDT/hZuif3VzHhMiuWWHnJtXlAB'; ...
 '5TrkxQmftGHTT3zlfiBqCHyvfqLwdSsIb/ZNHBzbVopd/61g5vQ3dpqBj23WX1/7HOt8Vli2qXQ91vhHYvm12HuYq9TJNnbiU2zekZtT/lnYjp2C6xNHZp6Gaho2/dYUn6qNn74w7bug+gk9q8TkNY1fzHhAkKzC'; ...
 'zwVElYDfHIhcLhGjIiBWJiG/BqIfBdj7143rOAVyyPvjAMc0eal7gZiDxywIZW/i4DAFZ5iOD8EfKlSqFMukQQCdvAAjJDTWKUGUqu6dsiRaTKWjWGPTcW3GoErmSAGSIpExAKR4GMUcCMgliLQbplSmiEMkjM5o'; ...
 'InRbjhsyDImTS1CRL6JCgBhUhodlipQuIxHi/grzDUUTxYRidNMRoQT1It7wDXEc2emv8wuK2PrFPieL1gHyBogZ7xi7N5hxyjK81Hy4vCJIVAdRcuxpAg5rXg2CtrlfXX7N/CH0ZGHk568Kq2YfP14nzjj+gntn'; ...
 'G3/D9OiXnjeyi6w3OtYU/efNjo23wdKi1YM5iqlVSdzIyy94k/JK1OdDxwS0fZVVxPY+KxMWN59IPwHn5Dge7Zj2E3byYMfSSRFqzMYm3O157krNu8TN6gV3oBHcCLz8tL/0O0xsB4u28ne3+znD9Yd/eLksggP7'; ...
 'Faiu382Vw0VHhx2+Oz0bM7PSuCr+uAhZlVuf3zf3EeTXZOdx+VsQ1jz9oOVNgA1sxxu+VBY5DAaCWirbzl7A2O6TkifNypJcV/Pf0byHcyv065HxDmjABRm4IA2boEG6ffYkBxU70+X4qB96oezBjBv7itsIfCJu'; ...
 'pPRK2ZNt3si0C+UXbPfdl13p/nb4LdqByl96tMMOZ5eGxjoo71JFsOqckyYxbXxEed5s2Kdj4pAzYIiGLT7lZ+M+8v867fsnXDwqPDO3OhOvI1JiF9woxg/dXAv3Fi5bfMp/Oz5NyvH7Vy32ZeOlrZKm19go9ybh'; ...
 '7fll0HGrml3NxeUQW3zKXtl37YFheS+xvAJrczOhuca2NmnVKE4ttrf51IabWQ1a/zLRXjBNnv7m5z5e3oG8KLco5P/E8Q72XRglCAgUmIBjy8Cx1ctjAOoPjh0Dh+DnhgaHB/lGkXAUjhNNn6bkJUQ8EicTEWEV'; ...
 'qiIVZbjDmfepMfmsgK7yEbwPL0jAC+07j+wtjmZz/ljYTGrMGnUPy1CfmLxB3IxtXRgy1uW7X1j/j+sNz9R8jNoXYGL+aK/jibBQlSJHAYq6/D2bD9AoRiFLkIq8tMmmlllEf98vu9K/bwcdTzkcW31eKnrh8sml'; ...
 'NmyW26XDo9cOhdc6bYm8P9GG9X+u9gENdo07D0JnBWmVrzYnQmeuSdLGYd/o+RGgOP/53BLo53VHHq8Ov69/T/G7/Q6NrStuYmVPKr9m69+mzlttRO/G7DaCYTeC9+aFBoUJeAFBUf7Bgb5R+LfJDwjyCtSeP0NM'; ...
 '80fqPGrDH94zAD3RMxR6CiOntxFaW0Fva/M6gvgcQz+fhs+njefr/pkQ5ENLQnzjkGR9283A+EgDZYbx/mKqzXMzzOV9Smt/RmvTNiNXivUSxSBxcYihn48oV5BtBapEFYloCK3tRWsHJRjaocSude0ZOhwBoohB'; ...
 'iayOxzFsnscxCMH/PJrWVtDaUnq/gtaW8nV/qIl2KCKiyzk/AeeV0YiE0r8cMaRUwgSxRMTXZn4SWUyoLEnbzzbPouJDYn5bL/NHGpn/M17Sx9yYklL5EEpumXhyx4QKqGRJeY3f9AfQlckr7DJLfoX4uY5Nm9W3'; ...
 'oPc2rmIkOmKJGqNqKv49ObkUvLPzHLbklxfpSN4pMv7JMut9/8zzLoL6OHEK3tjhvr+8jHvx1tiA0bkvuU+hNUnrai2h0mxrF2T3UKincYJHroqR5pbQirvZq/IDP+g2bnnlStv8kOfc6sW15g0TQGhqCgeqBe17'; ...
 'HOffvq0jBQYg6VNBS0KsNeR9+a/UCF9HaEBt6j3AYTBE5cFNlze6WqUOgv5mM2vn5V0GvDTxr9MWHcM8AwqBrGkBDzzjnSfIwm41eIb7eYyZPbbV832No/LzvmoK78fX66uaK7eonW+POLq4Ml99puBRVqj0nHrH'; ...
 '98J/bPvqqvp9jaP+I/RVE/64rJfvkfn/nfBH8v7S5XlLzx6bsKv+GlbjvSa1+k4q1r6rs3bJt/uwooyPFx8sWIBR8hLraPpYh+n3W4DuJHTtuGJ5yx5qm/NxW9WGMq7z+fjIAlUy18hQklouiBZHXH/p+XfSvqc9'; ...
 'expH0d4EyYL84VfUO0k9ZqqZ79nqqyfKSYpRpHnUcxu2Obfu3p6j3wdznf8BAAD//2JjgABWIOYAYjYgZoRiEOAEYgMGwkAojLt1n4yavfdn71UHfO/Y8QHFLKDmwcxFtoeRAdMekLjUmRU3AhnEHcnVn3Lm547m'; ...
 'dUcdyNXfdbawi9eogGz9cidOCT9iFCRbf0viduXLyc/sydX/w1tqVZXVO7L1pyld9mvKZSPb/be3LY87n8VzgFz95zY7VsScEybb/n9G5YvcVj/dT67+7JeHJ+a8YSfb/cGahlyxtYxg93sQ0M+Mpl8CJDZ1XVOL'; ...
 '13F71vyzfF7v19k83O3js6WyYQ+57mG7ybF3rvsDcHr4gUe/JBb9JxgQ4O/Kj5d8kxjsebIDFF3kJe1lw83ahFdr2i979OZw+g1T+4FWRwiA/B+A5H9OJvz+Z4KJYQHo5pITL82TJVPFY3bvJzed/G+X5DuXJmB/'; ...
 'aZJvl07yZ+u4I59cVZcf3012uSXJ9e7/6pNkl9s9EWl8XKZPyNbPICNy6s+5PWSXWzyre9xrom+SrZ+Z9bWhkb8y2fkWVm6/yfst+SDg8Z4eAbMLH26vJDvfCq5K13z1m5HsejAto6dBKnEZ2eXoohPhy3JnppGt'; ...
 '/zh363MFLiGy9f+QF13QfOAR2fFp8ZH9DFvSZrL171rIf09I84ItueVms+xZzcp7d+0rPihvmqp02/66eMZ8T93H9hlGW73Ukr7a66Ua3D0hy+KASx33waabbK1f7Avt1jbfvceIoU7rr7XI0RcP7Lf+PjtZbM8H'; ...
 'ey+7nfdvBv+xx6Vuk4i567u97+0vfNikw3ztu/3iu8KZ++4wOMz/W3VhQeg/e9bnAio/bP7Zu1bkc6kc+Wt/a82WX6bP/pBdb3yd/GpRMF+mncsMl+3mh9Ps1iYmV5uKFdgl6y5czfOh0e5D9qnLn+9PsMOlTnv+'; ...
 'n+d9Zo12/eq26yJ/92Ko28biV1sRl2Onwm53r1G4xi7/8XYN78PtONVtf/UlrG1BlZ2ccYL+3n/NdpN3m4d7e/XYGRyR/uJe1GnHGnKmfkZsp13qugdHbX502D3YI7pe0K6D7PLMzGZv0DTFS+DwMyBBPxOQJc4A'; ...
 'ra9EEPqYCOhjZWBh4IXyVwJxJQMSCEDmuCNz8pE5JVVIHA9kmRxkdRmZSJxgZGXhyJzyPCROQWJRSTHcnoyi0uISp/zSvBS4GMi/Nxhwh5MoA2Y4rwBi3hLVstB7b+0nHbko1vPymn3xh7X7pifPtL9xo+wF/0OX'; ...
 '/ayJ0W8fvPi8b9X8t/cXfW/Y11PO+WiLzln7xTGmZoL/f+wvWtG1opJZ2IG35s3WW7sYHT6+741bsPvk/huM5QWvZvIc6N8hxa+d+Xn/lff+Czs+9u5v6OlgNpC6sf9BYd+id4vf7vdadV5z9vY/+zc7PC+TbNtq'; ...
 '/+RF7603hdX7GQKMgaDfBtl/GkykxSdMHJT+cqHiXlA6vSixLLOkkiHXB8JPTkzKSQWyU4pLKkB8IF0Js5ec9PsH3O56YU+oPmTGoh9UH8ZO8S1f9nKafZXFou9zJ86zf+/wY3X0jBVkl8fyra8Dd8xTJrs+eRO4'; ...
 'Q6719UGy8iMTNBxJ1cdAoT4LEtOLCJQPSgDJ+Tk5mcWZ+Xm++SmpUDXgNOJYkVkcnJFfVIIm5pOfl46szjk1ryS1yK0oP9cnPzGFIaUoPy81ODEttaQyKDElsxSUcXOAEmhCYHc7IPmXBYu7+ZHcLQDlg+2MTwU6'; ...
 'uqA4PzOF7HQ7ayYInCQ7nQWBkkngB7L1Q8AD8vvfYHCNbP0Q/z+E1NvspKUfWBl7DkjkIpINAkASQUFGalGqax4owlIYoKkATYwhtaKkKLEYTTs4jv2TiksSk3PgivPT0opTS9BUJuWnVCKZhqQdXTS9CFSNoImW'; ...
 'pOaBkj6qaH5SsU9iblJKIrpFGKKQshRNFGIRmijUIlRRkJkuqekMKABsJrooxMwoVJVQM30zkevPxLz0nNRgl6DUMnCmRhEMSC3KzE9BUemZV1CKGqbo6QlbvoSN/YGAAJTv7OoX4hqEWY6h95+JLf9oqY+RQn3k'; ...
 '57edGPUKPdxLL30MWPShhw8Lhj4WBiYWDgFC+pgw9AEhE3n2MTIRto/e7sQWnhpEhCc2fTZk6mOgs75aBkrz00xI/cdIWv0Fa4uCzAL2WID9FEQfhNx2bLUYkEiw2AsR/bAfRpNr3rf/QGB/3wFqjj2MJte8+bOu'; ...
 'Rt65f+CA0/qcVINEpQPN5/8+crl4mez2w9bXR9jKrR+TPX6OHH/DMbwhINLhE7B3JBBx215xcs+cVttHBPsV6OYxAUVAQ8m0iPcHzKTlG1h7fBoQZ2fmITW5GJLBvQA4N4gBBQB79Ym5iFZeWWpRSWZyKkzAA1Vx'; ...
 'Eio3H9oO9EvMBTU0c1NLMhCNGGD3JbcA2NbMK/HMS0kF9WeI6VdwIvlLAMpH9CgggNzx3Vk7D774MuukvXm6rV4Qg4oD86U5Zp2MDOD+aAUe85ixmAeyvyW+UbPgx3t7y2fcvsz/lu5vnrwv0fey4/5Df5wXMAL5'; ...
 'KYn+5UD5/bHrshhNOKTtqxWrFOy/OO5f6SnouOehyP6CGVvX/v//HpwvJjCQFt+sUD6ITqxIhffbyAmXjkVeVZHmX+1r9lst+uX41f5/20KzqP3cDoTyAwOaeTB301IfIxH6sKUrZH0CQFYiA3HpUYABNT2CcHEm'; ...
 'qH2O6OiSU79ia8cR014BDRCA9DUg6QMAAAD//8RZCVwTZxYP4RBEBQoqbAtI25WquIUqyk9xZjhigRJADkVEwkAGCIQkJOEquqVeUEUEj3IoYvFisXKo/FArTFxvtq6ItIuIiAKLRQ61VBGp7kySIdMhgEzdn+/3'; ...
 'm3zvffPe/3vf+843MWIoSGO41GKwXbz9cFkHeyRSMU8QyWBMw3g3ZZ0u9kxV6msrZR0lBoGDy6YK9i6T9E5XWeJ4PiQ8HQqeFgVPD3tm4YzPAox2OHK+M/M5dfMJ4FMYvM9zTzZQ+eiiTuLSNhTHNWWqcJkUXA0K'; ...
 'rjbW0iSlbIc9cLiUl4Aw/G3lb+MUhSBeXnCl8sIfEXDxdyx5oSS8XVtSf/SYY7fLxDgiDg5jxIFqp6esJ+JAbXc8e6aSo92uglLp2ufnyQl8l/1+PIadqZp2ZdhjGHHCZ3XaADp9MjTvmc4MyLptsfHfXA2hl8CZ'; ...
 '6KuSTtCaFR9Y/vgoqCUODO4czAIDAo7X8r87hDZ/cO3cYtM69O/7Oi3KtmnJtOE1Pa0Pf60pKey5V/Q8tSYjUe/BKZvr4MFg+0VGrwdQcfHW4mRNY2jquu7KprMa0JO+7SEHfriGNmokirrypsh2nP6LwTzer2h2'; ...
 'Wv/Mlz3b0RmBiZ1+MxtRg4NBXtEHelCPkhtz9lYNoSehzgSzLZVg+8PtTd1xKfJ1EbVkYuuCqMfjLOXFInh9uFAgRZKk2L4AS+Ml2HoRifg8hMuIEvLlqwGvRxh/cn61LoRw+9P2E/NXUynjNmLMNWK8Ta0mhjNd'; ...
 'KftgP1JEIOEJBV4MMjkx1FCYuko+LJGOrBQmImJqZZQ6cyyakYiEqukPJ/OFFAABHDtCkSHiw4IRmAKhOBbmUyrDEbGUF4ENpB8cK+IjXFdYCjMiEWEsIhUn/0ETFkTyET9XXySBhwdGaQ6H8REn/A0bkUYJuapK'; ...
 'N+W8IIjuvNgWfb7CKoQpnxdZY9jj54YmxT4Ue0xqkusCE1pRwo/i5pS8NYa3AM/+DeKC6G7Qc/kXeV+lbIR6hvKuBh/rAvXMUo+Elu5BC3/IvZlyfS4Uknn4RUc0R7YkafOgB7sFjUrq3fXKPRxM155U2l4rQ+me'; ...
 'Z9oSh/CWT4ugI8mieZ5nb6OXnRNa1pzoAB0kFlULKn1l/0/c9DFw9dXgBmIP872pjk5xhlDG+VPgpdtWULplX+7pXkeoP91vTq1fBLQ2Jvg38+hM8IB53b0Ym3+B6R76m5OjmNBcne6dPxb3gaHTTVkXQitBqEHi'; ...
 '4V99GU0Ny/nigxWPQbr9JPyRxZnofpW5D0yNmnkwa/ktkGgPx03VUOFqUHA1SNg4TVP2czQ/tNX48ckbxIUYDxwfGgOfqQbfEHuIuBLjSb2PUXE01eDgZxt1XIh5Qbff440reb4Vv8Vx0CD5pG4cige+XAKl/xdc'; ...
 'NNu14ViQoewBRA+78GTA+nUBZi/QbScrArdltI3b39HwiXnmnfjZJ7t33UW1Xm5pvdf6GM09aL3brf8KeudcxC2drpe08Yn5a8u9G/JT8QNQtzTn2eyEZtTchO3UVTyAxvsn3/0+SRuii0+MV8Om/BCZ7yv0gatP'; ...
 'Rf2SQbD8YU5jgfHP6Ef5se3rUBP5eLlNcLwgkj9aavT1SPqGStnFydmTxbHjwH8Sx9nbdTXH393TfwI4kyk4k4f9UQG9Cc4UCg4uf+7rHeDlypHDETimpHhOJC/B7yOxQi5+rUKk8kCpznDqearOPx3GH/3DZReW'; ...
 'lz/Ld2TeMpF7NJ39x2SueVHOpVtoUW3fnGUxvej6X75x1FtZSHs/GwtvovkY0S/GBPPHqUoZvxZKk0UIg6BwBLssExe1FQwSRYqF8QKukyLZVAhB5PdvNK7k9W2olIkJRzee7dFNolfnB9HmwxavXvcbQr7Wk/bD'; ...
 '+r/L97OkcfCo9y68/ePvD1haNhwCL8P2luv6d6Blj9zSVvL2oIR8dbdv19W42yAanLb1fkkLSLwnZKelh0/MbVCcT3Tza7rze6J269XEXd24zaSMGy47s3y9/PxZ7l4cN29PVw62NtnuXk6einPQZGLzkdiPBrAf'; ...
 'Z1vGMJEzFHIKIyLzMIkXk3lFXocTe6Gqnk3CZ5P02cpvJji5kJIQ11g4aZi3UwkuAk+hSt+NR/AsO5Ut6zMSv4DEkzojkvCGPYqEY2NhVT0blsTIeTEiQcQJiA+JdyLxXvEq3hfvtZK3VeL4w+JIBM/qWAtVnWct'; ...
 'VDnBtg8n8WISLyDXi0m8gM3jDvO+MJfs54p4TJaEw3wi/iJYlVKFxfP4XLYi8+MLI32FiYp6unkWcT/E7WdpjG5vocYe/67i5dB1b34ZE7KMyNWa8owJfa1rk3TUQROSGQxM/lisCYmsMxrtCzSh0fSAnzjH8jG9'; ...
 '3WudTu0vHF2PLh5x33X8WXPXN+UdoHG6lWlfaQf4pGklchorK3jZn1eRSs8PfTLwUnfvVkt7TD9841EoGisP3P/WQlih2JfwjW+sOFH3xTpiEWNU2lZ9te9mFBAYChl93FQE1HldPBtw458Ar8EsOS3nNjCa3r4f'; ...
 'u8Wv26oB25UxjzbMuDFCb2j5Ff3yryWA6L12g8pLOwCeRZbRkF35qHrl8YNaxwwya5q3MIbef11VQ+THTzmfsoOZt4BpLcbopZ56AKh1MZ/WWg94VkRKne7WA/ueL96ZyykCivIFofZBRYCs5Lp5QVka8DgtfA2k'; ...
 'vQVIvW22eUfYpuF2p/tt7JjlAqPOa68te534JdpRzf6Irb8NjTMra56nlYO+Kz0i339bJdHu0qddi02Pzwbn27Gyd4Y5gaU2+QO+F1aAXrmZHrMcQ8B3pUd8v3hbJb4OQhmjrwPq/wP4OsB3TyIP7Y4vQYJNL4Pp'; ...
 'RlVpVhYeYELns6wIi2/Rykn7/83nQOj8gyeCSs88B/B2ZOO0Q11vWYyRlBfcczZGpxDIsysIM/ytGnCvPT4/aHsioEZVTk3W7Ra/7NqjnC+r0NH0CLpW2sEKCQwGveXxtgCp7+nGazRaFXBmF2/TRSA58YpBLy91'; ...
 'uB9vux2C5vXMTl9trQsauAonl3fVAHTPmyXZIe3Pm55CdO0fVP+nQJZ1jrZ95QYH4/ryFbTtGeu4R59N7aX9f4bRULZQL6uDtn2KOKBzkF9F237A5nsJ2GNIu/8tvx8SNr2sQ+napy9N0WfceEHb//u9Gf7T3Nto'; ...
 '2+u7GwbUljBo97+kbr/5iaU2svHyLdyOui/h+dZKkd5crWWBoBX44azMOz6yDNHeI3p/nUHbH2I/pXt/I+j3fzypZ4cxwCkxPlaulmag+apFW4yPzQGPPOi+ENloD75rvbdF1O/O1LySGicmUaeGqLh0xm91VOMd'; ...
 'aZliP6Azn7wGe8/3FVwAiHsI+XxW58//AAAA///NWA1UFFUUnt0FRQzDk50oix/tHFFDzR/E0p1ZkYAC5a/MSGlgh2WInVlnB1w0NTNKTAP8BVQ0OvmTiVqoaOmsVh7tR/yJ6qgpoBioCZg/hIa9mZ2F2WFh2Udx'; ...
 'epzH3Xvnfve9uXPfe/c+VwRB3EBXSDrf+ojynMohHlyuWd0P/A4CvZco7yXquTrA1wQ2z0qougCN35v85LjV4ZUoLH4PvoT2/+w+NH5WmfmdAUtwM48Pc4BXyfBeoPe/n0f3ya1Bl+qH62J/nI9lDZ+OGUJ1GOx8'; ...
 'VpTUllSscNfA4jcvLw1d8fhH0OPvPR64qHHITGi8e92p28uiGqG/R8WXpr23KLIb+Mzu4dcdGzFyTsYkHu+r6BjvbQffAPrUoKsXA3YqMZ/kfJeH7iixRW7PmLYEqTDzw03uTzMqzDBk2a/jNqiwjvTUFQnbC4He'; ...
 'qpma0qKNHevB2js6OeNC/Oc16MSfVSuzd9Wgjyzx86ovqUEbz75ClAG6m8wL3SehEYOilvHUbd1Sn3FAP2nxFiwV0E1Va7zp3TUorJ98j6w+/curOeojf30XfrA8R128ZbzhkE+u+s6xl/LvTstVvzfJtMeLzVV3'; ...
 'pBcXMHRgfFSuOiX0m2HeGR3rwdpT/sDNe3kMo955uCz2xLOMegFa/nf6KEY9b1PqwDBA4/ftHh4qoQ1rXyd4qh/aMu99oP/1NcqjFNDkKSOqPxzNQO+P976/cfzryacEP49yAq8Evx4FlMdFDWjDKR3gXBEXxEPk'; ...
 't4GeiUhalJQJlTK0lGHnSpgw6ZM0qV4KKWFipWrTpcwcSsIYcIY1to6TwqQb2cl0OqVtlfHv+yvSsZ94n8j9vBX0K3mmsrUTb6B/rBvx8WXqJ66f+9hyc8smbkcI6no9Yxfnl0A0r0+9zpWMGV+0JbsGvR4dlbf9'; ...
 'xp9o1Oo/fAZPb+a+eClTV+DngY2O1KQfnNCADruy+dMLeYe48xtuvt6kuoqeq4tQJxS0cH2Jcc//tLcQ7Y94xhb6XeKw0g+iwz6u45qzwwInZ9ajmNvs5VWPHuP2Zb9Bjr79LXryYkBzvWEYtqvUa9D8D/2Fc8pf'; ...
 '6dz3tMr5+NOL8hdFqmPwDJLNRPQRFj4JT0wjwG+tkTXxPKCZVr/CxO/9bY2nIxNrUUfnq8oOnj9fZ66KnLO5bg06N6j47oa8IrQea9oen78Ven/3yboWXVY0GPp8ux5d5p117TDUelSKfnQWh3QTF+RkvAwQeT4A'; ...
 'kui0NNJI0lQkrSVEHSFGNCbSGJtCM6xMFkFTOqleMEGxBPMCQ+sjaFyLaBmaImLxZILNjMG1ZDq/cNPAA5lImDcmeV8XO/N+WDJvT5EXxkwgwKQNRprUQsdtYQHfjkPHWQwfJtEN0HhLg8+Lk4X2MzTe8v5VAr6p'; ...
 't3PxY91jT4B/+rawaWuWIDCkEAwRQvEfTIuIUSCTIYSJZXCjDC5842mJRhZPSmtVppOTjQQr00yktZkSaxK4XKpj+GNEJmUJig99WymdaIzA9YlaXD5QO6llL5VJLQPJpOJAtlLe5hRCh9g0waZcarH5mq2maDOS'; ...
 'lJ6fOKVLI2KnxBAZwqK2EUYRDElrbTTDKUO6rU/l8WRvXfZCbNclzweHTI0LiWm/j/VRtsd3Zf/7L3GKbuLg19v+dudKT8y3p3CIHZzcPy7tcC6I0sXN0xFO2Q4H/pRw4ymUjsfr6Xna86d/F/xpDzcREof0MG4+'; ...
 '0t31VGA5/xTOnV/WXJS3BSoWUKe01SCweezSp26d7NdwxmyRNnBWCmuv4pvHZlVvPIqJdlArhbV3no6+9PjWk+aYRVkpIxMq0aEHak9s9YDPHzxOBRw0xf3QzfyjAPp9/u/+trQZ2E1QHXm+eg71W7lsfdakaod1'; ...
 'hdyeEkgUCgV0XHb23StVzq0baz6+BvQ3SUqSciFJQhXQysYgNg1U9bi+LcvLIBiWTCKsgjBb5URblhbzwKm4nk809QSb0pbEgPJFbwC5JsWGU1qCr2e6Ulf0kbyXp8i3VRSWBntfXLj/cO2twuPoeN2kETHI05jq'; ...
 '9PrAbAUi1KOmTuyp7Njjx383YdFQQ1M9OuFK30hVyyfc4pWH8MgzGu7I/eBNCsBr8WlzwHNuZkmqYqzbQHSe31xf9JaG2xbeX/NV1QDOkL9nx4MH9cK6yEWc+96uIs9T3ES01m0wfllS/OLcGeNvo29xzxU3a26j'; ...
 'D977KPA1ri/maD0gMnvWef+XOEUXcPbiSorzBL9wpGvx6InYxiPfjSSfn7cVujDnq708riv5Cn9BwOPeluD6S3xjoS5IZPC0WGs9YGQZkr8YkMeHh2w8a+1gtcPz4n75m3Qu1jUq3G92Mn95nsbjfEG33qvdfWFV'; ...
 'TvW1OhRj3rgSXF7LSc8tXyfvTXqL/LOg40ksmUEgcaOEp7MthEoXiNZSUsURwhY5O0S6U/Z03WH1Ayxeei8Jgz9fVZT65OcLoMe3yfMg8IdzlwfGDxrmcJ/pLK9t6ATnZWdcM+hn3wpgdzxzj3Pn/F95c8Yj2Mba'; ...
 '/KoPal2w4s3BSQt3XuZueq99YnvRAe7O1WpWc3E/17Kj0uze6zKnSb1Z03dbLYcvjuYmNP7+r91L/xaYM7b3F4VoxeAzC6q8L3HV5eELizd2fC/9D4MuXk4PAAAAMAAAAHic42NgYHAAYjYg5oDSIMAK5TMiYR4g'; ...
 'TkvMzCktSnXOL80rAaljAsqIAGkAeV0Fhw8AAACYAQAAeJztVj1PAkEQfbcccCdyamdpb0NJi3zoJXwomEB3UhAlMYSgjZ2lP8GfYOnPsaS0pLR09m6PW1bmoLEgYZPZ2Tf7ZvftZnM3HoBSAciRd8hcRC2rsCVB'; ...
 'QXlqQmFYfksOPbK7gyRfrMmPLYrb4ZylOK1qpxevc6qtc6L41tLbIVfiIllj/Djqz4bT6WgWBCr/y03yk/0i7Bk6JC4J/tzyIDpfqM5W4zLZgGxBNifSt2YLsuHkBU/Ps/HkHmwTa2LmfVkpJgycMbBt4KyBcwbO'; ...
 'G9jhpS/1pY0FE88wcZuJZ5l4jonnmbjDxF3wTfJ+NLKn+U8k7+dI0xq/v2NtH/lmXzUc341l+HPlr1Ehq6OLgEZtXKJJKEAPNepr8GmmjipuCV3ghvouOuiHqEMvMyBGGw3iVCjHp6jMj3S/b9BdNHQ/bKH7bCvd'; ...
 'UpNPmn2aa/5h1Glmr2+vb69vt/Xt6nfxA3z9oP9rofhlpNc9WFnH/tf8ww16l3WNlr9r531Dep06wOo7GoQLJnXq1Yb9V++Lr1Nl+wXMOIoBUEsBAhQDFAAAAAgAL5OBXV3luCPyjwAA9o8AACkAAAAAAAAAAAAA'; ...
 'AIABAAAAAFdBWVBPSU5UXzNEX0dFT19SQU1QL0ZBSUxVUkVfQ09OVEVYVFMubWF0UEsFBgAAAAABAAEAVwAAADmQAAAAAA=='; ...
};
raw=matlab.net.base64decode([chunks{:}]);
assert(numel(raw)==37030,'REV179:EmbeddedLength');
assert(strcmp(bytesHash179(raw),'a1f24645adaada770b3d174794d11b9a6418452a7e72c38340fd6999e2481efa'),'REV179:EmbeddedHash');
paths{1}=fullfile(folder,names{1});
writeBytes179(paths{1},raw);
% Exact source MAT members only, embedded subset archive 2.
chunks={ ...
 'UEsDBBQAAAAIAC+TgV3uZvxsxSQAANAkAAAnAAAAWl9QTFVTX0ZVTExfQUxMMTcxL0ZBSUxVUkVfQ09OVEVYVFMubWF0jbpVUBsMGyyMU7xYgeKuxSE4pUhw2uIOxVvc3d1digSX4lDc3d0KFIIHK8EthJz3m3/m'; ...
 'n3N5dmZnb3ZnnrtnL1ZNRktV5hOdEDcvnZqM1gdrO3srLrrP9ubu1k6uDmJ0n2V1ldSFBbnoZF2tzN2tLOmcHMXodP9TOSsLOjp+Ol4+MQFRMUFhOn5efmG6/0eEMCL9f0BWUiP4T1j+o3fevoWZWQPSN2G6o+BF'; ...
 'un7sQ4FBPsYwzOSj8Ni5n1gY90gCaOiC/3OnMfzPPayHpUe89o5msI6hcOeag7SG1F+DkMuM1HyQSB/1DVvhO/Lxtwzr0wy5j6RfuL5VazQu14J6Idf9Ze9q2E5VtUjmQ9k4OArffN+VbFRGB2RmYVHwUxMxlJhK'; ...
 'gr0EIHl5N2ABSIGfm6MCKtJ8OjISxnVFiv8xEry0Pt1OmVpY9ZARec+5jOGPSn9WPzsRH69BXbWL7tOS4qtY+EL9GuW8+HhU+FAYX4C/NB1d5keiKnIkuqLkqRD9j8XBU4O9Y7fZ9MLgrODvUqgfbig478RbLQSz'; ...
 'Ep80sgHd3h4Z/EeMqVEYbPuKefwSVCplVAyI5H5/PmA/AUr0AXJlkYiHMjdTJq4Odqo5oX5O5axxgZowF4thpGyVETJWMMEVBgXKJ+5h2vAJsmjvt1ml8VHyROqh/vRDdAXJOM3d9FhoDebIBJnRXxGWWFfrRiLT'; ...
 '4iQmEwNEJe5Re+0NmPd4xJlM2HocZfVN3M7FBmT9udvwHVJqeeMXmzdB51Uq1xopSViR0vfLM/7xyhd/c3gSX2ljx/YhlL6xdgvh3o1kTACF38HS5VDv79+T1dtMCtZstqlYpqAqBG5Ga7GunL14N17qcvvqSX2m'; ...
 'bqsmo4kO+jdKurFcQF+XxTynRStWE3K0jlb3UElKsiTT7OTI9yQb0zsqmRMN3owtwyqBpuJPDas+6Z2+idVcYyb+omoVwdujtn1pfHWod8+/xPrgOqLto62TgDiXmFfdHYIMJ02hR71efZstm1ZuJ9RaXDSMiUSk'; ...
 'ANhUNComwfFSrSjOD6c8QBmoG1buG+4EeCx+bPSQGIuW+n4G9wX8oPQd2pzbMCCTvSUZugsikE5D5U48baUc4EGh/ntrDY53xOhqNdjiM7ZQ4elt2ftuvULVifi10oV7ynCs7cZz7X10xg5BTSJLmuIKsrACHnyZ'; ...
 'r3QdPlwzTCSYjtsFnNhKRXm8cTO77b2ynaTtDdS6ajmkrcfBBUmhSanh9VLooE7eDZ1hD11RowB18WbRnujqpU1AWmBDQ/jbs+3o+93VHHsNE8ibtfiV/dzTgU3mnCWvJMFMoWUKqh5fDRC+5Wa0E0vB4nPvz8sr'; ...
 'j1bXdU73s+4odVefL4NmXsWEyAQUVYz/TiwU/GZrn7NyVsUWw5OgxPuXz4uRY9S2D+yaINNz3wWPZ0jtUN8pUt+9r+fOvT7f4eMVHOB2lPGzrZlDZlSIE2RH0Nnf6rLFw5KjN0k1Gq5lWsm70gkV2t2/M0OkrbfG'; ...
 'R54Vyvp0ZvQs1R+f3/nadeBMW0q70/DlAHQ0UkAzQ38f3D9J+H4/T8C6t1ZenxoSSCbcJ0cNepu3zhcDjdmnOKcmJb4gI5fCzSNkyiNEvaoM3ka3IcHCTAv4FEaG7jPGtuNMhTnY2a0SZFOZ3iiVxGpmXhXJHOv4'; ...
 'ZYUyBUbicUWRvDdkyaPwWYRRi4Ls8gLCokYhekQmHg7iHiBjtDiUoFZKuCmfHQfCPFlJIQuc8+JgRZMK10AgwHCFTMQqvRA/xO/i8GQ5hOeBLn+B+d+xqSgBH8Ho76K1qPIDhQecIQNd4rL4FkiqFn1vRMOFTqDd'; ...
 'AOVRBFLIH4aQ9Lnr6CxnnUFlc6wrmNcv1L1egOakd8hX+BbxxnvhhxYQ6lh6mcTMT3D4alxXJre0RYUI5OvvnRSYqf1rcJYXGXqBP5qYVubzn4SMkBtkY5UbEOUXo22ijK3fbkt8l5oaaZOnlUQkCJqsKddJYbXG'; ...
 'Xryv+hrUH2GB5L/wI8+yiligp6sOEnZbvOtphO9J3s1e4sRe4eHfJqZArcpNk4GFKHMb37zvokGm9Qe0Bfj9SIROscPVpcnjsmgmcgcw6Bo5X76WLwsySKnB5roMtZtsl/94JuwrhjcwY2eEgKTyPEBUZM5Z64nf'; ...
 'mviR543ErlX4t9mPcvbRY2H/pZjUv14y6OHG6QzSo22H9WMqafuz3a8qb8vEEOPH/OH17LIWqTIp2C3FDj2h0tiRRyvQWI57IwGaMMe7LHobRw75VGX0bkzWSALxSdGjJSHNtZ3LGoGXx2kWhZ0Ku9OCdnmDqx9p'; ...
 '5YDNfRnvETpPvKWHWe8Qy7iuDrkC9z9/B+MBTbd6Cf+iuFqUkw0/twRbWfUgq2fMFLJ0vWec2tBN+bBzXj0/GtzXYvu7JBayL3I14PXhcIfMSryOeo4b8+Zv1yq84ReVJffbd2PEBe1SnL4OxoenrvO39hdDO0OH'; ...
 'QZ2YvxcjZwmeJCRinExEcxwrA/KFfFhTrSWED24LSqLzz2/YexAf5Ka/hn5NLYndElpn9jCufID3kvCdGF8xyRmEJP9zb+5Rd28rkFEfiQ4q46unL4L1EPhu9VQscHsjLOd9NvGGA53k53pnwckBrQlzVpuzjGQV'; ...
 '08oWK1n0HQTlSNbE3PS5k57NifImn1YNlh/Quh0+4jaxipw/lxK6pCmQerYLMfjRZgxvvMCkQhH1IXNtAC95XjKXj12xAQU21PeyuglhaWZrzMcfdHojfuihPDeeXyK0tx9i5siyu7tht95i7536rCxhu4q31gMb'; ...
 'Su5k+L4b9VYIypjbkvVdBE4PVNMQHPlQetCL1ycNWxOmWe9nQ4oYPEDbb5jZ4d6tANzqkhWeNPbwbL7s94+e3cVnBP1hv89QnZI4CGihIFcN5NbUJYV/CUMj0zljJYHHc0lnN62MEyksZ3OwQdgFti/ZcWo1l8cE'; ...
 'JfpMfzSB7DsuHIoy5HJsIDL3WjdlMdcCnHXGp7UuYMU0VVevaWoRWqlbCZEWUmoC95kmpKSZ6M3Wlf0m8RVwWr78VfLZKo2YNuJGN/FcEGysvh5kv9CksPZlIR3+IwjL3S3wFrv0FArvcazCa35XdgoiNnh+GvZL'; ...
 'SIcgKngFFJN/qD/BaS8qxdJdmqJcXyD1JlWB315DXV8+9mfNbYgupEN4xE7O/etak65fchK1XVYoJY83LjSzaZ+MBi80hXzqaYwMWpCNF/O8GgUmDVYfauYc2YMy479LPPoot0gPVVXsPHlYUyElKmM3XhVIEP6O'; ...
 'dZ6g8bMV8y58mkC/d7C5tNjs4TF/wkIWBJNNPBXtignJjZY1ObZmtHBm+q+BAV+rSrqTJxcyngGE3VC6V27NGIj+0XAZBSmEDXS2SZBo+PbSUMAqCEFc68hCwz8JW/RoGhmZ8wR8vjc9eh+Td/2ko+Ah6Z8OeRYM'; ...
 'oDWm7JFvEmz+BNh3OEl/uMPImdorxCAm+PWqaZyGX4boTboWRSwuIGgbc8KCWBH/1S8E4q8+3mcS4LsCY7OIG7rPFcgjtOkcJRlvmfUUVJt6xkFsnIOpX9v5Lc0wPPcuZjvF+z/FRMTq/HphVrAguusXd3Ut+Lmj'; ...
 'EV0YFitDdKn4cVfQd1CZaDauMCZEQLT9ZJ0imzoTRM3olVH+s+ChvG9Nsh58FlivG/InllJzK4eDWEtPQqT3DrqmXF5EEEx2051chZ1YT87cO1u9q5F0ysm0z7lVnn6oIcJAYbpcxPL62f2FNPohDS8BdIqE+KA5'; ...
 'NgEWddvzppyXXMrUPbdDN6U+s7OLbUYxnsxbXLOoKezs9Fp/2RDm1erDeIhJkKyu2YnoK9rMVGvFX9f41X28o1QrXiNEV/rcw6PuWIXsxBn0t9vJGO8zkEKjFMugoO+kJfRo405op6rZEDoMb8EIr++9nvVa+x6s'; ...
 'Bde6WA/NYE1RPlRI6j7cKm3yMLwfc5ONn0yr2ybjQafIyD8NVqPEVjz8DO819S1+fGYoaRKtvPNMHxSxlK669k21eGFFsHxZz/N4XEHPeF+2BjxYjiV+f3jS5XXm9cagAHy32wjC1rBLr37pKTdqL/rSaacj7HBs'; ...
 'sa3yu28JjKiYWHSJWIFKsF66HmGdUu2ZPFD3TwD7O+jrolmBWfxCmITppJ8YDBSTP4VOkr5VCXdyHww0+PTRNnxLBzvGPiyYt5hl8q904mq6Xfm7tByMGhBmXxs6hYEGccqAr9T0cod+3NzsZiDBC2wJhetx0We+'; ...
 'fZPH0k8f1ZisysiPpzM7cNajXEOhX1rmobGjWbbifsHJwDKIy/478jbmd55S723Uu6jaZok1oxILE5UVhfNAhcM6b8YftVlA7YjT59NUN+PbaX1uiJaMaehTwgIIXtKASiUJqfc7NsWzZoqIKO9eUbAZ5jJsrnuW'; ...
 'vbw8P/gZK4kX7KjBzc1Zg/Fck2aDSytdf7pqWCK1xl0fCgYYXvz1vfa3DfJN7Ev/IaBq+07mkO5ZjzI/svzU+YhCQPOdooADfr0u+z3M7QTOs1IFbrrvsiTvjkPtptXU7audfS204Bk39q6EfdyVma86Fb2GBUQx'; ...
 'QyFLAHACjzR5ZWosQtf/6feM15zKNVC0AmjjMm6x907MjodY5P37j++rlgitQwUrlXAhzw3CRNb00+8/2BXLdestJtOfkyVSsv0lsWK4a2SKpc+OEdx5L0hd4Ur0OX48PLHawiRa77xbOxTq4cELrUC7uT+y9Zwm'; ...
 'ycv5vaBKlG3ZFQA11vvOvKmPIpj2yD3hbdjxgQI0m/kj9aoV6mR1Jbmf10wbmNQz+LJEkD3zsZEi5Etc7qUiqhEv7m7Nx2FZZxyrTzMMIl2jLlXW2GpLd14sS0szIsynOcrfRFHsUNqzc81Dx6KjVXYxbJ/vjfhX'; ...
 'qOJONfm0JObp6hx4SF0cUGPa/368N2ITQJn7eI7NqTndMqHaCp2Y0CIevCEWsjx2VpNDKRgRa6F2Q3dkUJyus4kfyLar12yUFL1WQf8GzUrGTzIqIM/h9aa9SSYYTbJG+KWKrFvslcI2WcNmMxqzoXq7bzFFGgON'; ...
 'MHeNCDuqux4URZ7oqG5Ys4QLVKWuvS0kNYDPeZLYAWKDPVyEUfF83AQ+RkG+a56vE3nifY96JJPf+N+xaFCMy5SONsJMt1yMZIS119uNBcHKGQ9filuOZa6YSVkxL2u1fNZTDG2YAgwqrjvAX3Uz3XILEF07saoZ'; ...
 't365V/TUEGJHk/KgmDuY0OmmTqoWQfb5uN8KHq/FQys819SOkq/+7VSaAFWOKss6d5ThA/fIfCDj9lgh+PLq0aS8jh43NBlHyaI5OJAfuZFTVSfpFLO4m+uvHKGdyJzeN7DoSgFTh4iz6K+okHKait+oMrhpvccJ'; ...
 'qjV2hd9wyfFvchYOSGlCoddHxyHxgzoKi4DhLrqwu4CnNPeswiaDhqJuKTvI6ptkkOtVLTBAxl7qO4VCQRyqj/NL+6BbZSdfPD7ct3ujrC2cW3Gdd+zPklJf0C3eur9XUHCRy3py76Wbd0pNGxr5Q77YxtqaUtbo'; ...
 'Y7h2q3phSTkEI5h28M/ddoRIm0ani6D9F5xtUJvSwlRuVOYRS8/j25oSMmpfkvu3tw7sJsmqSboJBwTRijTSUNaYtAQUyHhduIjTERZQwSZpO7pHcvA7i5m/VPKxsqjpk4hj6RWoVNqeq9iJdOZ3aPDZISUqlo/2'; ...
 '2ZLMEhgYygyTDThKd1kVutoZjVvq/SWyhPVKJFyh1tiH7d2CmBdzwsI3uje7S3vQXRDv82PfI7mh6bj2sfIyZW2PdmiyPAQuuQUclvnwlC0hfgQ5+12kj7Iuq7XMvH1Er3PVRH/R0bB8nYTLxL0EPYY1X4l384a1'; ...
 '+yPPAgspDc9iK4f2BfnrknL4CS+LVe1pC4qvHo1+ZqHacQe2s+fhmBZ1kw5Nm+a1ffTDMeMImqPKBoI7fVoIw6nO/1nMYtHF7+f1eNGMLQyoyi+xMeAAiSCNTmsb72VZNs1aOSPl8vAoVhWwGaMaZ4d8JBVHcKAn'; ...
 'zFs89aCVH4ozGfFtU36lOwj/O9QPVzUH0CSDHpGGDtGC/KA1Xm9pzEeO8tFO+EGjzTdx4/nUk65AF/GAH9BSxhOvo0p12AVuj/Q/jnbdy5YW80OHTvqnXMx9UG35VCvtJRuWptbTxS+lroMbxvz6xfIV6u+YfctQ'; ...
 'ITxRGsjALH7DjtUQwItFO+z6BajZ5IUH98N7uZhShryEQ2TFK94Ix1uh6LKYtX6elgr5eqlAJfTeAy2R3uDrmC/mwc1V2AHssPizZz78nSiIFkH2v24wrI+lR6xP5FgcKhIbGxtKFlbsTU8XK6YMCIlvT3WOQKd+'; ...
 'KqR3iD4wcx3nw6XxxuPg7yyuBsWeTRQVoxQHegKpefqFolE4ojEbeFFx2EpCGXIjBU/siOY9PWugfu7aZadBK9rQnmUcDCQk8l9RJEhmd6i8X5J4q9WNg+7MkPKXNRgpkxUqenl4PzH6VSHGCRtV6QjdkPg7kMTY'; ...
 '5LK+vpk62MpIVZRT1o48cc2aMJdiKDFw3bUtCkehi5Tfwg15Q891EcmeqSjfkFyMK1/qOoCNPHgTIU/4KRyCMWUenKQoF230Ho6pojdNxtDrKDXOgVxAniBOxSBndKnxJ1pCdXCJY4v5E806df2Y0UdDAtkEE1PJ'; ...
 'eKFnyxuSKX8vpEG4xu1OkjTs80vJMuN1L5uIQBW2ePqeaGvfSD05oYbL8n5y/x7274t+/3u9FRxe6GM/dDRHQRbTk2XuttmaM01laQOOL2guC29+/y1Xx0zn158Ow9r89FyV8BABB112L0Ak67/+4gw+PPopbuNa'; ...
 '5Nr72S0fMTEM8Y4sD3/QOVRZYjvYZK+stz7BV2RVrYtetJXw2bxkeecBmWK+Wf8Kay9VzD6QGQBay8S8+GXq4CSEELvV3XlIhw6IXV750+I0/qNN08aJnYZzJ7rAkPBBlqxSqXPBoc0YeLhbgoTflKeUDaJ6MKsT'; ...
 'niO5fgmHFqaLwADyxEXBnSWI+N97MlA1hIfz8Kli8kONopjNnP6l946E4wc9rCacBK0OShZZjaGlnHgU1srpGg0xSIP0rQTZ+iODO+M//7dXRC7MVodJLx1M6LhueL9hh9V5dT4uLxUYBv6o2L3Idvh5UgCagCfG'; ...
 'UyBZX9sL8RnKWJRvv81xP20xjRw82iNiv/0heAmIOct2V7gK0gO5g7va7mRNHuAUQSb5VffLYkmB3Q86oTeSlxjn2sK+qSmuz/ereU02YUWEHPWdz0puvrXNUv7Fs3ta7Qfqs5rTg26LHUFx0G+aBP+cAvssxW55'; ...
 'JfbLGpcaTObYAx6HpUR9qugUMo2SVjKyuHsaX/vIf8/vzsYs2zsHTp13ZI5GkBv7f0MkZJJbr9nrhhCnqr5zgndi5ZWlixo84mtbl+saJWGo2kGi9AhGgL80uMBf3rBc/D2XeLlz4/phvqcLewFy5GL0gCfZrNwP'; ...
 'WE+IHyTlYivq8f0sUuFvE85PB2/N0Ncx6YOwE2U//7HZ45XcysRwIfNzlka2QUK3+agrYVCYNEChODBwKC9VEEjVVogvgjKWqJWVdAKNF+TfhsQwSUisRHeXGC7fKyxLyev6R6Y/Oq9njOw2+Qu6INMGOfILpuwH'; ...
 'Dkg+3tE/7VnW5NjM5eirSKGVmkvfiT49jtRu6ql7+C+JJ2HgkoTbq2y7Y6HurQnrWZKE7eb4tcE9i2hgnBB6yED2glsA+fvZUs3H0k78xXFvP+6kRLrWt9tbsYfG1G2Ajwy9WsVvb4w+HYZqRyvoKby+lKwi+4AJ'; ...
 'FsaHUcpgPZBXz19P8Y05O9kfrAhrcUDmR+qkJla6DmKzHZUml5VwHinEZNTmFgH7r/43Nz9K9uSVeYePltHVA0UVxvfeRfA1SxFraSMeKZeYyRilWA9Kr10yw4hVZMTuBJF8wQSStWEad7AvwG2PFQemMsf2acsn'; ...
 'Z/+OmpE8Oi8Ngja6OxNrnqN2b/cdfXzE7zvFPFOnlaBsz49kKU6xB9WWaDlRSt3p00Ou38ybqVt8hbFAak02caTG3Zwn/McsoSWd3n61Oxz3ybb/ttDR5prWnpuoFF+4iDR8c97kFHIySHERDRhIUmZGeF1+lYtU'; ...
 '1KU3YdqOGHYjMdjGDPqB51QxsDv4VSoUXKefuJFlI/o9zGwOn/nqKxEPy1kZk8n0u8tOb9psYOKSYVGmVVFD8ngQWk3PRiQb2iearhsM7vTLAKaUfN/OB+Ni6AgcSHH8QFs91KcgadJBMpi7yDkgLJ+vD2vn4PVW'; ...
 '7WvfXNA2S6iGth35/eoPW0Ffo3nSCnk+X/W2IejxqMEWdHKIc5OoBCdyb7eOUmtIaUFCBpoBoAmRXMyNgiyRFuuDkJbYoSb+xbR5nJ+428ZSGZiON7383gFK27QXyELxBTeykgRuMTPV5ZG9gZzaFfjF+/9AlodG'; ...
 '4lGtJh48yl+NP7pR6o6p5vqSr9iMjUfk7ZWbyuerrcVLm5WfWmflewqUX4mTOFSZCDp16tJPcvU56Vw8ytVvoWgKTMnzxM3XVHrwcJloF0FcTZhJyg+KflGqaMqvoh/nAo9RwjJR3HWmAAoCrNsyFi/auij9ru4a'; ...
 'LRNXGI6iz64BktllbMApXTF78a52FObANbqjZizD7O1AO5b74wvlM1IjL/uHuZfw0DFkPTTOC2uYJRrsq+cwlAMEYzrqeuy/mZ7GZtHhiFb6YK+XqI/7o+tORCm8sYzz7JWP+TlunbAPJ+Ciua034VipKoDSJaju'; ...
 'Q6fgaw0HsarfgecUBzNNd3zZZKZrklmrAlmF2PNVf8tqo5vqPovXOacVz83nB22i+XwF1c+8OV6x806SOrTXr8mxPw0inLK9WZBWzDdkjhrMX08xi/48UJ8N/RyHvg+4F36KeuhTSVw+8DEB+HU+LQKdNMAkrCNH'; ...
 'onPeHk5x045hN4gfNKGhxADDdbbIYMbMAOkKy3EPm04wK8CiY4Rw/yd95+teCTLWOyzljdcYeNrNfRJ+4T+CLtV2+EysLp1xUD04aTu/EYqhsBakqjPFnVQI/A1JqjVY8R/ZDr+HOdnRUgTZbv/YuBKvbaY26i5J'; ...
 '8XxJ7HvMXX9NVtgM6vhVzM+xGXwPgyqR6xNriqOf/pOKgH2ZY36R8lhrsFx6GpXjgsx0p3VtjrK7mWhsr3O5fl5MiBLROLm3QWspE96yiELa6Xeur98azQ2zgEPsqTKl0CXuuy/e97kLP5b9k8q6fPFGfobGLb/w'; ...
 'vsnHL95brNoUx0xkune1ASvaUBvHccbBTrz5Nu4QdIsP/Pneruo8HXq7ATn3HSZdO8ipJRwV/4KkhwpA8DPSDVhn07W5m+UndAeEDUFThUzFKsfJ6r7TT7cti0mHKYTgE4fG3z6Df0NYpT31Iw66RPhIcKPjZ1ZB'; ...
 'BXHWepWigNkWqO8+qeB3dgdEP8trklOJyWId8Cbes+pk037jNcT2/um3GtAWJq4mym+dqnT6qRNyikD6X5fa0sfTIlkhC+pqKLbFQExzqTwBqYeaLkvNP8EykUbw2Wgj9aPcMyn+TGxRZOfLZ8YKtmi8UGabRnwK'; ...
 'vBx7YRMiyKZtxk6vSzWn/akHHGYWqSxcH5DlmNnMj1g3f/rDV7W0L7H9V/zBC5wLuwhwg5477a782TScHaIsxxnaBK7v/IVpiwKnhf+8TRE53F4R1tMLqnlxD8V7XU34G/q49RoV53C53UopSozdlZVW7WSn8soD'; ...
 'OKt1vhj28rTfsotIylqkdzCsbVj4PeCtICj2dGA1QgtrM9xdfAzz4payi0ibm5OIBTcMFiEFE2IjYVzuf9wh/6KJdYvqr/uGukXG32kHVuSjkVCrNPmZtQ1/XcvgZxG+yr2o62rcF1P9Fm7bZ9R437xas/9eCK6H'; ...
 'lysljq7cOwy+70ayEfIY/FuTEyte7IBpgCCPErzh0P2Si0GJ+kX1ZdvKLW05KdG/Q0Lzv4tEez3EA1qUTu/N/RJ/kbFWAX9HsmlRpi2PS6V9fLj/0t5IsKeL4T97fP3r3z3ePVL9QX3yDKHjhWS+iBWPCOklhteb'; ...
 'W+ve3JDKkZiYqm+h74jtW6Oj34EX4g7dS6MVSeJmiIhv2AlTEvlqGi1oqC34m+YWWbChO0UQSfTOtqWtwup8lcdtMaHboE1QHxqY2rSBc6SPSl2Sst3ByUJIlyiQvvRgquVvK0FMjHaGrllAClTv388poyENgh4x'; ...
 'XyiWyI+p0da5I6GBvXrO6m2/Y5IshMHsbmyGhWDJqDctoE/sT5PryhVcVpnHTY3yqAIW8Pohj+ZmlMvUmNHf2QGeDW3T/Sg7sdPWhF+w71nwvuty/o7a2SHDA9xUHxjc/OP9vT+hJ3ngLYI21uOg5Cf7xBxGgQSF'; ...
 'k8zcQ/RiM9z9OgVBgfbqNpg9apbD9AMjkhwzP9TuDi0ogXKdS+6mZN1OV/TVL+DmkLhxA6MLofAQ/OAaRjvwcEBgASED1IWvp6221c0YYuYKrbV2/+5EmzSeO2ZWu7I6QxFyvSLbm1L4YCfGxkmTEUotORJiOKx2'; ...
 'PW8aiSXoGkxiUM+awKQ2sihCP/4ngEkiTpDl1DYy4/KbLYcaF5nMZ64BVXNbWdyEXSQb21jF4a9Yq3nBu6VY6HUFffTm62u1hJL1bbkeYHaDNtDHTUie7GWcOmCRiXvTSdogbINwPTAz+C9Tr7zw9sLs5GjFxmZS'; ...
 '01UipL5lv/7J+0h6VuCe8hVUtOQgljuEteiBJiv3xXbImc47JBwzmitzIJ6oPSDJxjaBK7MY+rZcUzMBjTNlebFdv1QNLct1ifz2fYqzfuinOuhkWcso+XThCN+JnHF7YrPWoIcq0y42cYdryqwiA167YJc6+1rR'; ...
 'jbyukowNF3tg0DetnwWK8ap0/P9k/g3GM5KnjhozVXw5YdHNVYZPGBvhI9W5xBxHV54IlBB1FliEpRtfBYgiHFnVXeJEnq5aK6b8yqRXN01FdjBYW5K8yPIAn30Jbs/wKs5D9xHp10eabH6g+r61k9mCpNuBggtn'; ...
 'c36XQpBLfZhhQoVQ4gNosPkhS4BMvvMxNqJeU+zH2w6f8/mDrtRJ2eoP+I44EKrD02YFeLotjbcq43HI7Je63vpaCEH6eu+SpaFwZV2QztiH2EtTl5piJc/XtzmEyUGDa5NwUtiD0++2kplVo91qxj6y7ztBWZB3'; ...
 'XD5HRvUeEVqgVAgbCfZ64PpSbxvusZRjKYQ8ltJGqjcVeqOonO4aQuJHOi/DgpQ1qnuXXSQwNcVEnqlKnxdvq2tey6mE47PjPh1MpIY6cCqWRt7rz1d608Eyol7ijLIiEFDFiRFTMKVRKM6JDTyb2X4DRe/cgF0W'; ...
 'aNW7iCf1R1hpN2f10GKRTbPPOf2gtakHNvvOQw4VaH8GKWwjc913OV+cPA80mgAALnEQLlzlvtXpgO5/pCPhIYz0iTPZSceya4yxJADAwO1KV1tLG8Att+IpClpNPapGkU+NVB+5+QBD3VkXrSKyFfymLwfcYhnj'; ...
 'htYEcft5jkMvhRyvn1svweYwQ5DEHQNAb8lQAilGCtLpxKq+gJkn3ke0//LIiXI7QwsPrpYudmT6Eritfzzp0yd207591Jd/dWlN+KCyEObBu+O+nhtSuvhV3P/vcdKA9/rVZ6tOcIWjiUQNFoWHNTRr5nLpstAN'; ...
 'FZvLufLfdwdnQeQenR3tB1K9disyWUavm4cBAPChpRUw5Or/RecotOov8QMboI/m5yR866rQ196rGLHEocZNqqdmq/UzmB5j8ZYnCZP60WY4rOJJ/Nks0hlHTiQoxYGqBBCdkJ1S+dYynku2mMDqK6Jdlh/UnOl5'; ...
 'KvM7WfqFyyTu5v1J3Jk5fLET/ckQCZwPzqH+m+iPFXvTjkTQx/j85ta714KdK0cpOGfgvosiMYR/HfPvVYw5i7kGBX/xcI5s39puKPXB3gj45HBH1xg+F2HRONIE8arys9xprga2krxDv/OdvdWCtNwGU+5am+CA'; ...
 'ORl5fmpUvEw68MPO2RZW3NIMw1h0THAXbbcBB4ebgeEusLus/muDuuWHNNO5F6OBD0k4eE/77UkR/vwzTmMTOuotASdFf39iPOrC1WXloSAzuve7yAzAvh8/0P291nA6oC5bCPUb1oXhxt3/TVN4//8hi/P/PWRh'; ...
 'MKehU1eZnmb/oOwxyzPDiVxlgTLJi2yH5EOK7vG/HBD5f7kVrS71IV4SyVYiGiK0P4+YgYU/TlAZFjA2lGesxbQqiX796h9cbQQNjI+Ps/Ly8/PfC4ioU+2VKm1GFOmKdUitPRwCz5EfnUMkT1H33sa0R+J822Ux'; ...
 'iBOkGoTaXhCqsMZlMV+xE3URz2HtL9mhwQXnqjMg049x0v+Ge3/SEv+b2PcmT7BudilNj+lr22v2xQLz3BbB5+TvOrPQg+zsEynWopOziUHDWRFO3wQDBpbcBHOkCr9axtS2mxYP67B8i3PRl9yEju0VlIFT/i3F'; ...
 'NG5C/L6vLNgIAAPB51JfA8xvP5zK4UiyJXa2D+LlfKJVC8y9FF36hIrapPL3alM22HwapSC4GEjm8LxMsb/0a9+rCwrQAlvErPgZDT0jCDokZvtGaR2OAS1DseCWO+6G1x7clD6geR6vH089YBl837N8jWMZICX2'; ...
 'fwBQSwMEFAAAAAgAL5OBXbKMJ9YYngAAMp4AACkAAABaX1BMVVNfRlVMTF9DT01CSU5FRC9GQUlMVVJFX0NPTlRFWFRTLm1hdIyaVVAcgNKlCe7uNlggBAvuENyDu7u7M7hDkASCy+Du7u7u7u6DO8Pe+//7sm97'; ...
 'qrr6pav6rc+pr1pBRE1eRJSCk/kHhYKIGpOFtZ05I4WSnbGbhaOLPR+FkpimzC8uDkYKMRdzYzdzMwpHBz4Kzf90cXNTCgo2ih+sfOy8fOxsFGw/2Lgo/j+VmAn1v/oio4Dxn0b7n/LK3Dc1MqqBMuGiOAqco+hB'; ...
 'PmTvY6UOQfhzFBo9nY4E/wjFDgvH8d/pwoz/Tg9ooWjhaOJni/+MRNSS6MFzcxb+W6hj8N0mIw3qrxGSUaRsORw8W6gROWFwYBXy96pGHQmtpCW6cge8a5EwxfIp8dlgqi4s2JvGmmskRNwzlMHJn+HyEbBm9+XH'; ...
 'bw5HG4muEOBRpqvjVCwcFBTGZmpg1JF1GRFqTkRMoyt7JSogOR0LTa4ASXZAilKTUqbMq0eUun0K3ucyDRcIb30/EutzWJWemzCCqUe+CIM4UG6kLioA1ePsrIJEBW2Cq4IFEWQexrt56IDa9KGFqbAsSvJUjSYI'; ...
 'XV+fIs3sFmtw3ZAsdUabecXa5+Ehtb0U0LrLFT24wQ4TwKTAQZgR+/saqsJjsKhZIi3+T804RshVgWNQWkBdFZFODg8XipfxPB9xQMbYGyDfKkofUohrjJunJpPHGYUaZO6sIn6AUm70M+abWaRs2juCghZzMhVl'; ...
 'F7RZKSxGzBJp3D8q0ncSobxo5Ug30ewmZsQ8XYKnNJSP9I/swJYPxY+V/WlK3DeayRWv1SdmTzUSDS8bGb+CCiTqd2VBzs0m60GxBXagGFnxJVbqMnbS3d1Xgm9cdra2JuqZfJW1hWxNO1Redc5LUVNWthfpl8o3'; ...
 'HbyHO9vTnEAa5uSSsIsLkMN2jNIy2cejx9i1pVGT39IISxmMyHBd0hVoSntOfzgX5lnOb1smfdb5hKi7zBhdzQU8jCbZbR9xRnI3AQDY9vJsvfR6Fi8EkcxbRIRPtF8X7zwROMoJPnt1LJsu4UAL/O7plx6r3INZ'; ...
 '7t3sHpPSbzOEg+7jVX/Ttl450VNM8oa4Og1tDM2wPxTNcHvSXsd0u4T3FSg+6XGih31XDUhryDVCWGH1jLbX9Mbz4qOmMJUVROE7tcDW3QfDmrca4LZ4KUSQ33SXT9WnYQymL7fKO+jL8ZOHdocasnDJ3WpCzglb'; ...
 'yFtv4btU4bDP954xiAJ7XVNFdGCKnx6Gld4j32cHAd8g4vo7z0rCz/KCzxrpIgfxJQykEcsYU5iCPE3pIpPCyiC3bWDOK+VyJ/1d/2FameKk6/li/6eT2uVwJqPAOPqto5GS6uxegh+w13xPijU+Ih0j1VLsWTxb'; ...
 'GGfAf/XBHUtLhTArW6cD8Aby7gV/NtkNTgQnAOpZVdeeB4R4BXndN1dLuC4IpjOlghlYal3b+UJId+Gdnid0CR5jvXiMulCHpNo/BcRMdZ4UDMM73cYmIU0teJk2nUB9whlUyHCK6v62Q1XRb8UFmB9xvbWjwnGV'; ...
 'HhseNo9s4W0cCkot4104vysqXwTC2Sv4hXThW8GUCcKSPveT0q8aa60Yw/yBJFf4cb6YpE/XqU8DN+i3H9/1TgAUpLDov4P7zx6kEO6ZeY5wSX2v6BDTCU5IttCkdloSbm+ZPzaVLknBd2bIWOQ24oubTGc+1Dag'; ...
 'vGlhnOiA540Ikm8HyA3+X8D+DmyN2fseWB8raJSre2ZF+nR+A41NbRKDFDVO5x/U299qR1jGiJ/ldGusO9Iy9WM4amZZ/EqsTdBOiofq4qIyaoRdyVxIJ1I/jiNKDxl9aEPGzp0uSR2n1UedB/D72nUnC8OsUo+h'; ...
 'abAZ8JBcsOhkv2pHW9EZJnYHFPNRgIEMl5nflNq6gbYG+kfGBDYiTU8zq56+8zXpYnJLpB7OV0IRCfA9+Y/dz6+ntjibfDpyPWrtYwME7FS1a9xMisnyZSdZ7aETVqS1NsIrU9/IKl/Zcp+AJg7J/kel+++0f34J'; ...
 'EfX0vOV28xFWbCILOi+ncJPIbl23cmtiElIdvCKE3wVD+/ZzAtPAgBGkkyESYRunB+lMQxYOwFbVT5a/jtEH5WakaREyHQkTTxvVznvAswNfbCFQwXQK3f2tUMF4TjXqr7PDTTccgHegaPF0IqbAsoLluDvdDTlN'; ...
 '9j2b802CQfxAjTz8+YEvj78zd7X4HtahCk3qgKu0r1FwHMGOY+WhfiOPqBa95PU657Lq062eYhbOe6kyjYHM3qFZa8LA+Au2MgtLoISZ8DGt1dGNcs2/yADSivY1SVrpAir/aTS9MkwU3ChBl7Yn/TzwJQQQaryy'; ...
 'ZRDvB9NVdeeasaCCH3rxvqmfPB68Fm94lt4UDhf1B8ldCML4LbF9bu04jMhM2nEVvXzCjBylba1mbaK0v4ZcvwM1RQaa4YlPyaOUwl9Tk8lrbwbaaGhc57qyjW3+3JvpW+3kQWtCNh7aHfcN5/RUXWfYQ7WtyK1g'; ...
 'TtBqgG/J8a6MyZ1N5Gmfnge1at+R+yFXI0NTzXT2Hy34jUlLEvWkbRaQX6y9NHggNzmEjolthZ8GHUEYSThQ5UGArDweXDEqZuo4cTq2rh0u+f6Vjm93Xgr+4b28mSaXknv2UOZYYRgZlCMQz/gZmweavYjyVuXb'; ...
 'WDgJVvagrrLEy12fTxmeqGcUKf4sanFaKobtZJSt3TnUzAcWVvrD4T8pSUpGGS5VEv97NgzRYim8f0l6LVYvCRjYvrDH8Mixf9iW+nEZU+t9hbD0OcMK/ablM/D5HfxGs6TqRxCxuLqca+rZTlPcCq31WHm32s6t'; ...
 'ZcxUnNP8lDnkzyG4F5D75Ie+0IwlSN/oSH01/S7xd6kucH/FgMbzL96fOOd3NkUQ0/bvxbIxTS5vp9o0Brs42Cm2MwMpwR6+Bb9GuBO5YxQNTeLutf4r7JRkier2MOJDr1WiUq58H7X20Yfe1IjeQ4211xaRk0LC'; ...
 'OQwh7GttHjZJkmOg3/3p0DimOmGsq4G2Ru9UpwMDo7n5fTYGwIcsmJRL6Nt7EivxRkprjVvyOB7X5naiLH/G7Y+nZkz9t2kmFHwUbwLr9Xj+zbE9fvGZJktv3gV2XNS1R12e9dzouWVCfeB+XzmtWNPDfbfbBXdr'; ...
 'XJtpY7LEeoBI4QFosplp0e2yEpm9+PDuu/UbQHPCWesqXXYdIiWZHdFaj2T/yf+Lm1vRd0oDww3Ud1lyjO0POqsDpTJfoMIpdnqgoxwYDtFyN7C4bLtmeAhiHtNvQmJyuCPWHG6pv8z4Ol8b+g2vBj2iFFWSpO2j'; ...
 'kvtuqNFUZSL723U+fRUQ6g3cfaPiFJIXLYooaXG7PdLa3eG4kGCSbo7LZOcCPAR44Hx9Rb8Fs5EFWGx6VHatR80JLbO0dAjpcFx0N1wOA7u7fKsqsps+yW25YqXWY61Atuoi/Zqxvuygx66tMsHl/h1Sj+WKvzaQ'; ...
 'p/Ihe98k6XVQhrFqdDkFDrr+W+KRaZxADe9PoF++x1Ga2nyY38Xnf2LX5+eGNpoa7jJe9kcQXiT8r/w5DkgYV/SQGadwXq9fSOCXfvgVzlorH7dkIiMzT4tVMv988pk/qZLlkhuYIhgPHJLv1uhcNAM+bDS0UlG9'; ...
 'ZdZlNI1wEjcswchhFEFTGVlhq8Yvq8rWiuTHN0dbrdt+jlftT5Od9V2R9S9Ofv/ZmoeeAerB4F8u9TbbYJlhvU4/74Le9kx9jmC3PE3vOw/S8+1DACga7pb8iw2w/mTYXAZVZGHc9EYH3eAI7LC4+slbvT0H70O+'; ...
 'Ka9xrddtAzr1lec/LvgCcOlEmSWHXvMlZm2HJD2ec2FGD/EQ8A+HnvPpmKsfMtb4ajL1/HQt5dlhp7oQGTmTHsk2Y3f6b7+ObABIRBQfVvNqHiV/whMMWknsp42zOC647met1cWntxGLDASHILkr6sG6XN4paNQ5'; ...
 'S2aLEbgObb+O46FvyjXQPsa+oOun5l6zaAKcToKPT1TW4+3n0Wg8LR8SmP8lkqg6Fe42siAkJ5Zj2LJIv59YhV8ZaY5rksixu1l6Fi9bRbO7ydmZ6iaQErUp7Q/8CrGy00/8lOTj9lfvPsmK+krUFgAycBZ7MA//'; ...
 'VfWZtXYr62lmyeRoWEng9dUTzh7dmWHoafef2I4vJiebTs54a/bvSJ3gVC8D+RmT4FEcLNY9fotaPWJ6qhiT2q8mVBnYWBoTQyvAY5l687U0ODfasKfbnbtsCfimea2C7qwnp81r/JUu32G0H72fr5Sf4Q+BKu6L'; ...
 '24xCkzafTjqdr6fLImphr2pX//IrrNtov1KWRmzyXl3nC+qbG4lOtdKu1yUaGT78e5VOzKrUapna6vL63mb/+ial2LQBu4CwuS7HbG+eYYdUTAr8vsJQXjYGk11iqkje2sVib8P1bPJY6GD/inGxBWAJVbRWRJBy'; ...
 'ZJJz+L6KuudQ3tyJCWEj+Sf6rxNEHBzeVW9rupg1/Ozqlj7X/uF2k/upDQuhMpZvNNamSfyttZfpxmbBhrPB6WDpQjEZ28rcPnazXXWbUfxQNN7xOYQarOndg+D64SnxerGpSUrBYqf5FsfEL8K+VuuofUO+evxS'; ...
 '0Gcbpc4vZtYdX0WnocDY8ZhW4aWG7HGPH7HxlXlCLsBbOicXhmbegt2azlpWcT+Uov9NWhzdmrtolkuy73d+qVqtHo0Ia6h9bmzTwCxh3A5XOlWMFnLvAfGPzInQINsjB2mt9zbl2bsywYo3kdk2GLh0kCtvL9Oa'; ...
 'TbGMXtO2QwBBE/Gqv0WgQ8IKFQnY7vYuG7frQ4xr6+UdTaBLbD/rs2VqBWdDWA60fs9ZjKM1j0iCpdCL1o/Vi0IjEDpibJeqD338xLNlZllj5lr9IyvBhI4wqiBqyFViTdyJnnsR3pAam1lMaeZhs7VhlDxCW56H'; ...
 'NqsEsOydLNsyFUWjZ0zlybxAJFFA5RC7TH/I587snoLrdiZz84aTrzIZyjr20+xG5HJInsKOJrZdZkhlSd4zQ/ZjVFXvlerKGel05ISAQIrkFWTqPwZ53s0MeMIpbpHLfPd6K9gGmtMs8avwDMD8sgG4C2cSK5dJ'; ...
 'waGHqT72OwfIet/R/xOb5p47vzebtu6vKabTa5EnZetrWRzZHJpvn3oC9bU/pTAQhLW1RIeVq77aYLZ6X6B8tvqUuIC3y7I28Jc4xxab5x3t7vMcFXOCyXeID8/e3sDcL9YB85FLhySX8zbo0EcH6aeO6Y7jUwBi'; ...
 'gm9ujiwVRuBByAfp5aWdzAlTFR/y++WT0dgSWmHY3TSGtqb0Az1vnGjun8uUkEvgb3CPM7XgsNFGy60zwvK8jOw/F8pRX7wZOWLM5iH1h9RClvFxKjvUNPkWQtarPlrPBPzbHgJWFHkOJtjEpZQBp8Pfg2OH6bg4'; ...
 'cruwFZbhqprPUdkMSjlv35EtSca2MKtFX9ffVujoy9IQbH+KqNvPFTXn/YTcUjt6Pk4cnM9mityXCpyE3A07vuDOB+D8xzNxczTdu4e7mjooFtZmJ5JJtUq9fBaqoeIGLcVe76pG2CSegD06et45xcVpTPFo0Twb'; ...
 '15jtTipbZjPEveAni4F21zmpnN3IQ8xO9wzS9ortxm8s1r9ItAan1heJZuF9DD736+VWodxKvH7SvOqdd4F4Bn84Zb/LxqAcVCGaeUEII1veqC88sI+O/cKqMp/KGeJJbCBvRBi24ysBSYI+X+QhVTb2iKUVDoTc'; ...
 'ripIbHIeAgsWQnmtf7IRu0DsN6AAwQXUR8nQ7CemSnhT5iYuK1PEnLXwZSE9nUmH193WEtkrIZe9593HbAsnWMOUxKRPgbcDL/OXs2OVlU93gWcBA2vU9PMQhxzRX1glGHwvX1DSXtjjIzgOPqnJOya3dxHYI8cJ'; ...
 'doPFm5zjbMQBRI5qiGweQ5J9GOYqn4RMadPqcu33P3VGAFNRy3tnSoZ9FOcpS0wz27T9D8jbaUkBBrqQ81jD+yPuPYGpdfAUcVD2oDtjGmU9olltcnfGLmmJvH9PFogQH8d37A8W0xSpZBu656oIs8F7lgE6RMPr'; ...
 '5+CVWHkZWGaTGma7bLUOUor8Mg22e9j1hfAgCq3AdKWfC28+X7d3Iuj0dCjkKsZyOVrgiArH+kjywig0CiY+aIlhlbSvvXxXD8heNMwwbDzbsMD8PGtpiktq7slYS9iPPf16cfVg/0W49Psq8AE4meWIknIF0h5O'; ...
 'nuTJR0pPR6uyzv+8Xx0LCqgOmvaTP9bPbHmemSZKUDRtHUiSS3UlvMrsIXyWIK3XmaQJorZuSItHH/E8xHB5LH20rbJH3H/i9cp+ergJ+PLffPB/iQw59PfeChZMgPQXJnXyyo4xBGY2HBmNlQRCTKzC9R+UptiT'; ...
 'MInXc2UlOzge7gTWmsL6BACGPZwBjHY+HG8rZwk4vC+NwVSS0dFrZbgLkz/DJ+KQTlYqn94crng9p17Aaa5Tna4OFVBQhHYnNlCBaDA/JmYKcYDHdmhZX+6bRCS3oheAx/aBs5IGRs+zVLKx8oUHMAdD8BMcf1tl'; ...
 'eCtmu3hLZSUWFmRKed1j8ZMpiMvMUDOZNZWh/tXsoYlQyKAzbPeolS0ga/1Kkxdf0FmFJqLKRmNIOIhMhbE1/hlcghupkQURTqhRoZKycM37i0t0RZjPx5hAbfeOhDErq24yb9Yiy0xbvn+DCC1/Q2iX2YyLUeSc'; ...
 '3T3RXhvpDhh4eHrIj49fwv3gEFO0WsE86MqHebOYfr7P670kNJ42rK9hPC1WnDGN5RolZ8joqc3syC8mfxWrZV+uTPNlkkmh5L+drj8kW/Ge9lr+GgBAxk+ST155Rz1xIJDTE+U7aHsfm2dnyI52Szsvcg/FXwwZ'; ...
 '9N+QqYrArPlG4zDvII22+ziEZsTy4FdM+HobUHndFsBJrlIXioYezKSk7tS333MxvrI3WXaUWrGeM/SUQ9XSsMfdC57e7p/c2YcI9bXN5bSqw0Nwd0kt5jXQsoE7wicHzQo5m9dgQqy8vzNXplsvzinZIesekpMM'; ...
 'fhYo7m3l2R8j94EaFeTTvlk4KC8tK/W3pnW9TfXGBlLN3MEVPgjnKCq0ahf62iQ9WagfkPcPcQdLCrcIw55sdyN0DuXdBl/wg/wahOLi6wX0vyR0Q3UwlHC2Ttv4lTm1dMXvfW7ttOvKb88aBZzXj12PWrcALOG2'; ...
 'Z5gX0AgKKeAMAWQMHxCai3NDfYs8jARGGF5DndISKx4CjSi2gQWVIH/utpJvzgfTvivG3v09NTDnrccw9fmYyEUoH/8B4G4XpNMn7m2zf0xP2hYguvZj2sVx/tX7fMZcgPo+fPDnst/QNLUmVB/QWIozbrz6UdBt'; ...
 'IWhErt1H9yizO0l/Pk5WbUzS9uR4VtUScmP269K3AF0Pu9/DsKYgtOljAHIX9f1jf/8WZ6dQb+pos5Ish4sI5aHWYaiMiDRLmE9UigA0gtDp+nFzrt+4EkYMDqn8Hl61zmRsMzzTvjMgeFJVnr3v815/SvYkKF43'; ...
 'PBQjkEgj3DcSUWsp7hLWJXqg2XuDI7uNYznEOCVgLC9uNsG/s6LsdPF6wfqlEw39d3DIHXu+5eSua6igE2wcBj2zo+o2GuutV1axUpSzJvVats2sGonyOa7rI1rRSsSdsZ4/KveaFcH14zFtvxVvVcpMfDanDIGj'; ...
 '/D5frj7BlLhAOTRZBzOtj92SyVuG0jKZK7mxbjOpAEnBFvSZhvVq4AXtyI00UmlCo2n3IZ+Z8A+ij+EI44LwBzYw7vI2kXeHwHIRHZYuYrVD0lpXND8yBWeUTlIFbj1OYx3uwMgEnXBAuQAF+A1LMltaqW2781Gk'; ...
 'OoXplyPcvBAO/++NZWOd6XsoED254LHSGpTXwiuBYbeTxaNW1AmwxihyeNcyKCpVfaWfIKBddXkYY/Y7MbLmBfx8U3TPAgO93zSS0A51REfi6SVFlpfOFxhwBOR2R/8hOe2mvbUlNncA7djSKf+l3rQFy9f4uUI6'; ...
 'bqYmxRvL18MMI7u8v/2Q2tm/88f7xPWXV+KXIukuWdq/1qni5aMcFV+xMwiM0o//XnvTeGeztcajU+vD8yLzVMY/crIaj0knyQjpSc7oGSYyL8eLvyVazY3TWJv54csYhUFzTd4ZTeaR68RaYbojU1HM2mFPKnLN'; ...
 'zj7rklgDqH+hViRTPF+mkxj5eDsEjiJuHUfR6CjkJR14c0Zp3JrtCfER4ydexshyXaeLa/16Fkbi0reXGGVrTV0GwqSU08yWLWx5/5edXA0+DOtoL3ly5Vdz39uY3w1Z98qXNNnOSl9h0uJ6jZ9frNnoIpb5JGHW'; ...
 'DuGX7VQLdS+N49fRcBfytkxsUaQcMZzI3zYwShE4Ejj214aE8wndSPhqmy/YzwQEH82GjqzvvMYOu1ag5rs/71q2GqYOTaJVuEuE37iNTt/to90eAAOzZ7sDSo6N6Wu9nYXjOyAEn2Jvsyn9BA6OkuOzkhll+Vcv'; ...
 'nFYly3spAhJkNjJXzzrFI1yP6hxqSo/mYv7jJC6cAS2+1HsRNvcuU1nOpNv8J0TKBm4e4zi/XS5+M47SaXgqS1mtjwnqgvKD25seBoUqTzwvX7pxOTbEugV0MvGAOvHk30qU2gRm8hWT4Zfd9NvjDfBdTDvK+GfG'; ...
 'vN9CmJvccuLoPpLBUcAY7E9bzPNNRPwLXULNuCM48jWPih1aZP4m+fI9YXEWQcMV3HvQFAat1Hv1bRd17dZUmGF8rX0GbFwWOU+zrf43RK5XB7u7DDifD+2dhD/snyGjWJ8onWAepU3JhYKFttgWYUU59/FrAW9k'; ...
 'lGj9P+c+5kwaY07MvoudeOWk3ohpJNhhMrv65F/P2nOf+dq+LOVelSv0ZEyCpfyc5oNoGyBnBSt9VbZWk83eDNiFGcrseYL2Hi08fOf1BFYKiv6ZFAdsjKMRloP8jlZR7K/eAtJ+v5YNk9e+Ha2Rpb2Hz/hFrx2m'; ...
 'iLqKfRqeY1ZenZxFX3TG7agPb6zFG2ZhFL4JOhN+yFx6cAcqaH7WfKT+UUYzx9T3y3rcbbnqgF17TbziVTCrsJxZOoZpLmra8ImdXWTh8Xg9RVqF+VPl77B/wpczntz0IX1DcfyVktrd7cHxmU7S3DcgrOkjlgVQ'; ...
 'dbufMv+4/bySB8hki5hrEl5h8l+gPKTZ/PlErxfvw7z7VFoNYMr6nK2p1JLc0FTd04n+kRIjVUmy+NiwL5JZ7HbOntfJ6KU3jvOFwvZvT+w+G7pbNknLUNcMzAawvVNP5ZP3Ofdwq3kXggWVDP6t9vkjkpc9NlqO'; ...
 'zoHVnmra1fB+KdbtVno/pdUN6UnEcFMUwjxfK3Xi7wohFpR90xNOSLqsA6dYrL3yP4z+HSusbLh0fJl3XUz8brv2ZhW8TGT+1E259qZjJLB8Pm9WrBFMiSk1FtlS/qvQPr59TtcnP1HkjV+by1Kp9h7CvHbOnvrE'; ...
 'N906PL/0yRGT9Kd1O66pq3l+/sDJmf3SF3FtXH6wB3vtdUN9Pij9lKBoXlDzE+V/GQuKGu4yUVf7+N0AIeJzSXykg6IpuYaATIjRJhH0t2/j7aw2Anw19Rfhm2nmnoFhOMCYLzSsvMh5D+py9zSLOQo2ogMm7JFI'; ...
 'Y6zPPxUbbRIZTeJKKc5DxBPVfMAXqPz8jPFk1JOnh3pX75/v2wHg97tPT8inA8OhFgkOWUzzxx+CdEzCGOGnQ1Wp5Qb4Xa/xTjyZQ5HnYvpqv66jUooOd6jW07iToh/fLEFJHsu3Bz0uLg+Xc103s111HozHU3NF'; ...
 '03PrtZa0q210X5tNq6s/npngSNWjwAG6nTOCGhBXtUF/HvKqc+063LFjzbk4xkgAGhRhNRQFVJxID2fe0fR8orHmNVmj0Up1X1f5B/tl0CkJZ27Ay+Qw3ZW67UIZwX4KqGSJUcu73VxXvbHoPlE/X/ZI3RY+wTYu'; ...
 'yysh2MW+m124S8jYiLf1dUqygl0ibDZ9lEXQ1faMUlZVnZ/LYtlftj53t78Amof8qjSrB7IoKOk3o3osfh8tZd0WNMdR/nTmKSRr+8fPIiToMv/aBDAQ0J1eMaLtEV3vWIDh9bVDlEuqBW9/g+cQkydgB4H86FSw'; ...
 'hgBGWQ4H524Qlok2FRvr77cuU+xxohgqKlXGJml5XGWqPlEtIt1tAXjboFjvbOYcNz+B+47j3h4PYpjXdW/uC6lLa+0kouVaRx/iuMYDDePEqaRHjpPpuvLPeg//s6VlVkuf4ccqOe6a5m7EESCYCaE98mytQtja'; ...
 'CK+7zZfpxx5jE2VdFXVrXuRHb839+It1/H58pkrZHvpGn8MnMNh0rSj2ImytrvaL6nTNcZU8YuuKR7bf6WkNQXT6hdZii9ypeTfYJL44htx1USnuK7cJHrtnpgn19z5+fkWCeuWlGpgzxcVnlunnUtNH+L2TlyIG'; ...
 'PyAIGvACSjtm2RnWY1C2MosO4l2VOMZcpcU2OLeLIZt1YsS/+D4cELDhmq+Q4Zd0tz0gcv2d5fmmhqV8Cb/zbZK2wuxxCgzRaoU5HwIvMG92kCS2Z9ObL8+de5Y4tz5P3b8Oj1WRJePFy27Fde31+O1ZvJ2w7ArE'; ...
 'klJEcKXFcFErWFuTjY47CWHbcq+xoTUk/b1OsP6uyUggpYJqnWVZODnKkQvDx6DwNy002yyaHTGrFgquCmnrT02L+37e8cNd3ZWU+Dn6rrXD1CGNXsOgJIl73YfHOf6CjtmbNrxLoluxXUe531eS6uM1YbN9/Wnw'; ...
 'zrUntN8dwDhe8Mtn2qbDvgMzXQ2hNEPaz1yCIpgOAmmvwAZ2jT7aIFcwD+f6ECZvkZCxTnXz3xhxtowlvN8NUTsqDlV4fpI0euEFf86BLqd2umzGU0tYc1GvzvrA0tDzdOm+Q7rbA6qsGzPma6vMX/TLha5RxTTV'; ...
 'qra4AcJI35fFLYYs/4TpKQF/zEuX/13ylqZVToZW/C8/0dWDh5puEXfTE5XVEJX89GPUWgUIZ36ARfZwn6ISAY4Ib36akiad1GEwBk4qb88P/S9fCg2VRpR4zIVJ31XHMhRzSX26/hoUcwN/AcIFO3f9GXAQJAmb'; ...
 'sTccBeyd/T5xu/y6Q/VwT4PxUCpUNzgjNwSa7vNnNl2PM+3cnLMqfowtSjF3dJXQQ2imzntDlau6HgfB8L5dRTiakE4FvJcLuEevhO8BG7HoGlUfip6vzaHVa0DQyzD+6vSda3NzOdOQY9/Zt4PB3ysLaI4OLBnr'; ...
 'Qmb6lIvFoaRhopTrLAhA8FRg0L5kW3xuC9btjULNMRG98hicS8v3nPgJKHI0jYfQ1axDvASNoVQx5BhxxV07xYSjux7cvhhsBfZRwg0ZVEbDCfxUWxV57EJqZUH2zDYqrXs9SoHLqm969t+A1B3I981PtSE+izEf'; ...
 'TCvlD5W/lytjhzWYhFUe/MCoVeSNGHmKhxKAdOHGWxxRIG1yLOSVsvJsi9/u9FYTVLNxatF8CdS+sZsRl5cqwKdsOx1uIR7s9PwxftTm19m5eZFdMLMiFufksfUvAfHiP2fR8zzI8a1AWDH/b02i338BitqFnlId'; ...
 'TxkCMCx29cXPDmNJF/LoKrcScZ2790X6Hunc/89/AcrWfwFKkCYNYbZwOJRigPimhfhLa/tM0p0f3m1L7lHAn5uatvCPPIs1c8Y90Q+bRuXVE0J+0zGuH3IeAg348sgdmSlx+jE+Fyr92221TyYgK4yVrcjYLpd1'; ...
 'rDRpk7LYtiWkdZJVd33XvfMdP6e951ywT3stddvyRVj5UT37MP1TRWa+5efyzc6nm76FVYMwhLZQSGEP4jXwrb5251OAHHXnGAuj6wh80oO6qxHllEu13iIpnBMrN6l2zcY1ZCOOYK7y6aXFBlKSQ/HBnDzG+MSu'; ...
 'lmiRfJ2D1+5ucBCB4H9pd5q6ECBY/BjadPAQs26tOltHl88clnj2iiMcma83onMhNKVEqqNqbX+pCvq+A591Hkn5+0Al/B3W+ejHnHuLEUKr1w1vJ6mvppGr/R4gmRNC4x6P6ntTGKvZN1UasWEJX36XGbIzBExr'; ...
 'xnrU5WQnkDze7jlr7iIlItccZL5wlu/YeqPxj3aB1U63rUnrdRU2S+fXcp1dBvDYn/84ZDiUoqYzHMxkud/aeCoWru/ukmO2xhAcgah1z1e8fBeprbsUAB4c5dUZcqyymm8lP5jCv2TBCz6xxjreUF7/zSKiTunq'; ...
 'C8WjHfOAv8KADfnVh/R70IzGvednRkvJT19Kxz9gQH3rE7+QpIF+zI8fKXShT/aptGBfHoVZT9k06AEmfC/r1a1U2j5awTsJTuDfkqWdjF4SUh32lH/kLCR1kSY4TMo/e29FvyMy0gYn3EJJ6E6GyuRA/idCXGh5'; ...
 'a+Es42PA9uVBR8PRf29ZgKuoK6uWvaoJlUCiGmc4A2JAEy0xEkIHR2uQN+Xl4f7R0RX/TlVZqe6bh5iFpOUbjIvVy4lbgKihwYCMPDJuFD6RQisu1f06zb/t6Trd6joFzuY93uB/ChclKsTUoohBjA1c7WJ04ECw'; ...
 'aK8JZZQlnDjuExWBDpNmNCBEeHS/CdqnMqF6FijlZUiF4TdRTK35kTmdjNZ2x2uX15pdwJTCkV5gLQeM4SisI841LqAmA6nudzbOtcEYPcLtr5gKqk8JGczZXRV6vtA95IHsTh55zNej9iA0LY+6TYqEouRkeq19'; ...
 '1/LsVhLUaUAyshwJ7vnViY9ZqpIlB0mrFbQF8NJMtLeMai8dSbQ1ZYN1XpKOsPw6Th9OUhOncjUABcu6UZl8umMR+owswUF+lQXKwrKSDskVFvPIMRA54HDbM6iglaMifSZhLHRNfr6ow2k8WAMDNJrZWo9UCRYl'; ...
 'pibghG7kA/5m18ELQIJ43SxpBsYP6h4gTf+KY0aQ1H4Rjhgw+MKOErt5n8IZ1P+gaFDBoRmRcLuGbOB2H4JDBDg69rAS06hH3V3MIPjJqUm53/k1IMJNMLxbLDHhi+qyicFb1rpR8GjaceujDqbf9ftbIWAyoi4P'; ...
 '/0icgClMJzpb3EPqRawYbX5T11+Olgxjw3CjmmLsgkSDnChwc+uJ5Ty0HQpE0O+okbhbPrpbjnXUc6LwoYwvLBBgdqM+CKhGQQUQIxjqf+kKKth96T9H7ncGIESUQVmmF4weA6oV68CVZf6R7tWVkMdbxmoW0LFP'; ...
 'Ov/gvgXl2RYnv7e/Dj1xA+ODqIfrlxIJzUsrojPNl66x6xuB6bZtLcyViGCNYdDr2/FSTp8hl8J2ayHM5rzvkJlZfPgYn0p4fDVO2UlzYWzb0wyAsNl/WrpEKmVl0/AHSPdLV3MF8+OZsORagO+HuVBm15S74ddr'; ...
 'a66Kznd/gpmplzxxxU+Mf23f/Mw8xnCxtH07yOFfye0PijnyF4hp7rv56fOO1eGLdITjAweq0RXRGkFCxKCGZb0nzF4AGtwrH6wfTOnFxcnBKGIDeug2cpyC0TPJHk+lszbByfHu6RMxT5sLT5spZCTQAM4yjxSd'; ...
 'tv2l4ubJBYk0rN+5AtFbWTNQbAOB4yu7tczhE03suKVpbvjXYTKkm2do5t8h+9jT9NHv+aMvEaNTqCzC4fELLGPl4IwzlWnW9hznixJY3Ri3gjuvR98ZblMbzpWur5aTj4bcuU2Nuqtd48CZyd2u8jYGDBiyDBgY'; ...
 'VLBkjXiqkvi+e17AocAAz0lJPAjgTl/8pOJV2fErYSwugVY+cigF06PtEMk4SE1LjlIpNRAwbsofjki9Z1Rak/38nnQW2HKFVsBmkGPWDUQ71Awl8FkXmU3i2ORdf8p7I2f+JZ/e6OQGiNYMoguADB6Bztd9bvsr'; ...
 '5IygSJcycZHze4thkGGyOWNG4xW1ie48D76EUrsxXKwIPJKmCNtOMwmuriKNHKjG5vkIxmgiVNumlFBcRd9aMKZwy3uYPHu9vLIKdEBvLnu1wcousc33j8+64k77np0vUncFoEn7Z1Z8M8VlNJWyxSu2opqmuoam'; ...
 'msbeC5tsSIxlR3qWDxZKJOAf4r8z22fW03gndGTCyfTO9k3rAsJOsVeYN6GSQDvK7SCx4JDhsB4pE/4eNx8dSqtILVE2gBruCeZZyejhx/aq1iICh3Q2/mtO2HuuhTWuwcxY/vV4i8qfhiP/hgnNQnEtsNcS2HOX'; ...
 'inXBuhUxSPvayqVBNRxaw+P1nq9dV27vZAcbMRlDdMj7/gMAKUrZNwO3P7cS1IOKijb8w6HfEFa8lEg9ZTDQxjxR3J0EJEO6zDa3Sw7FQn4uVfXgCKb/+fow8rfES0E6zWDZxbkuTXzay97ZyaLCRbDOy8H74oPk'; ...
 'giToD3uFqRITvE9zlqFa1EDOao5gSlxkb/1vw4M17FfSTvX25wQhDopbNd1CQkzwF4yF4fj4d38vcsMO7DGDmaecGxOkOrM6yCzOx0Nk0y+8zoU6PPoWQhor6VPJf6dfDfDl/atmwxf8x9zQf1y8JRqsJFnfVZ1t'; ...
 'i8CDzOdTLD2pXzAIhFzGSVTKPCEAqUbNihOJKj+P++KHQdx/uhEelyUnYrDe0x7NloIisrwWpYrWin9Pr7oz3IoFJfTEPiLsMQQk/M2a07LEsqmJghonesOPRxw0z2HEHEIQId3wQoaTpb3V44JnJ/hHlkAUd/7T'; ...
 'o2Mf0L9DjNn++iU9FMQleLAsxqfhoQLQtyu0BfFp8ugx5/p9L/mSa4vi609FFkdHzGtfXzDjfMLd1P31Z9hWg6a7Q/90we0x1zvk4n6yfnVxQc6q0r3+ZW9kerYujzfc86F+NnfLZR0poCV3VdBZoR0e/nRFgArv'; ...
 'bqS6nGMMRP88HlJMvSwsujQp4ILo74RAf1q5ItkK4c376f5voU7YpRZvvmf8tUVesygi0fmjG0yKGg87McvDAn07PTokR0RE1rgWwAfh6jzt7Yh6C2Ybfgeu3+2Y1U/lsq0uEFZcbZvOpt6gZF08DYyHWjac6kZT'; ...
 'a7/ZoklFj2cni5ldnntf1O1niRRcwlmI4KzHlSc2eUZxj8jry2H9bez2vRN+UmXuFvhMqG3mkEXPsVGSeftcPDtsHNSlS3wUXhOqfTcxJrP+fPAArdfM5H35ams4iEnnv2z6cy1ADAZtnAl4KV52pZqa9d4VulmM'; ...
 '/Lw+1TbFE4Svxkpn/Xu853Q3b8S11VXmGGZbcTR72okY8qhMxp4KTSvpPe3Cyv6FXcjgtXQ3Koyiu/DOZIUJeF31sPWv5tlL9d82weF+flw8PYW3Hpt3vleEV2u+yc+muKbBLkuKHQyK59aQZ33afcVRp1ER//DI'; ...
 '+y5m/5tJB9N4/LnHrE5BiKuKjsybIb/fKsI56ih4fDglS/+vTVv0fZtH0tU5BH/RJ6A+A4OsjvtNfQOguAZYz18TfNlWlQmgA14hJ+rlCszd6TZZpL8qvNBZv517siCxHNgmNk23nmko176Sn/pgqqe7YtgLyKx1'; ...
 'yVaips8oX15/AqvPgCxpz8++l8Pc7iM5xwuDcYSxBfOfCP/3c0UJVwr/Sh9ygIq0lWa1h/ENHi8gTi0NJrGlExGRMBmkzyypSs8+PlGX385+fnVNch8Km0AqkwubD03cp47NWkirIS9iwkajoV/gohWFxUHrgz3N'; ...
 'jxTxE3lhPAo4X89+cVEDzS+Z0FaUvvVU1L28Wb197l1dzFTY31DWKoujr/v2wKqaZCH2nrkQv6BO7KePL2g6WJ6+rHjEB3bVsF4L9bd+Ek8ucv54Z7zjsO2tfKNPam7JHhtbt1maMOyY4vAM0sbxftD2cmrSxsG/'; ...
 '03UflK+XTNH58I4q8PvxlfnEr4pJ+NktRmiu4kXBkMavsaeilQQKc3zxZ9UvbB01aFidr6UlsCjvLw8sneuri/BYQmsIHelvnL9tsa7SrB0yfVD1oK4RKKE3RxZFKeiJVKhkZGdUgukTMEfn6PCthdnpKVHnHGwL'; ...
 'xIW+UtqlZjmjxps2HfOlJrkxh2HczfhMB+qenxr8UJl+a4km23aptH/Ba/kqSPNZS2drPBBhyOxd+4arq+9jau4yx/X8WFdzVw/xJ8bWV36J0Akwyk+Yyv7U/fTXcnV3gSrihRFecfkM/N6Syjkw/L7yj8cwY8Xl'; ...
 '1kVzlyK0kwCoA1ofXXJgPofs9MBxNdTtAbrfxq0fR+5lXLHhf+8aS83m6ksBVxbFgrbll5Z7oh1LSm5jfj2+t6ExRCx19JE7vLuNgYKPrM/3QaUf4LFVnYYuOJvtR9UD6rd65PdF0QzT4VvpIkwtVX03LosGzA3H'; ...
 'jV5cinRbFInO77XbJLEfdO5D4x0ftPHBT3fBoKnF4nL3F0f3TvjfJiRVl6tdBI821d13C1V+Sqe+fWNt7BmPklZJe59ZqxztFW+qEpAS/PsTBvQNWuYlKWDa95kRqDrr32FufzgK851FT/rXpfW+nP5Itean3i+c'; ...
 'U4trMBQQYQ31S8pqKpojRHfiV8CCnxD/EeaDSuf6d1+nBYENX9ix0qwTYnDkF2+2lQs9Gd+avUNr7zpDU7XiYOuRP1e2MnU/Is/2hruvfxhs0hHFQhZ9U/Xgeft8LtK1Gu81lL0D0d602Gdmpq5JQ+L/K52L1h9k'; ...
 'BMdGToFMyH/0p/dF8Bc3HyHjOttGGlcaKSz1uXXBjWgUB5Le1GRt/nJkzDgmLpufIrO9W4GJBnXcKAJxr3tWIVuVLQWRJuFI4m8zWkzenvxrtkO9lAn3bEG4ND6VV8hACSmKsfQMjneHKvAHOyK/zD65oOo33ari'; ...
 'X4ePB5MsMEHFhlR8QqxMDMrCt6QoGvED8cfv7Yk8i/Z7/9507yKfxsQnPPOcelB+VQE+sXgCch5BuHz4vwShhz9Kk2KLVeIFt8Sn5zOECGLEQFtO8fQDQUhD9vDN54rt+mDhJEcwCyu+RF1LTNi46gZv5BxPk8mf'; ...
 'ET+TtRQmZgcAQ5PsYVZm24WB2BFSJQVCdKWK9wveJQQ4KlS5HQJKWSY1X33NVZj83dXe930x4Bpa6uvs65b9EKAdr/p4ucpRU7v84+94nCjoHX/K++GwrQ5vOz5Nc+SwlDdOtlDFLiX/Emi4U/kh6R9H2Y21f7Pc'; ...
 '0va3gIaSYOSoPtBYBUMAOWXRVMPzX4rUChFbBibRaHZWbDYN00CQdSoeXLpGMGt7CCGzX+1ai1aiicq3zJ8vE1630UajbaJwa1nKLWNar5Jewj9UtoczFPzl0Jv7EoqaGpPwkJzOX03VhXlTrl+ser/dvneMiO0X'; ...
 'O37CzvuRDTN/HptlbU9yrx4vpzA26IPNbTHslJgyOGD2tHyE8oTbsQyr215oGy75XHpOL8xJVIsGyC4zx6qQGZAjYJw7Nu1hurISv0DH6lQEEk6t/zs5HAxflLA1hTdmfZPuV3QOmdGGDAGWahMbTV9g/oziHPvR'; ...
 'OZc573SsJuESjH1Q9TxfsOJ6rVGXoWMPHl+Ja46+qcfsDxF//noVsxYEdvlfSRD6N5VyBKs1u20101TgCxSsANZcLOH1N1KRumPTPjalAI99H84o3RgVtkGehsQnMb9oc7bROy6D2vCb6o5nQ6k3XJ32fucvZ3Ze'; ...
 'E0L0RLaWaB6f5hdiMwCctd0NwrCMQiapdQI/39jwbvBy0WbCt82/un5Of/Si+pNBdmzf45gnMB3KYbkl8kg0zzHcbk7hk2aGe1dk3JRpm+MxV71MmJnGRBowhTMTpyQ2+GlYTP+9jN/hmznu6uGB0xQ/zndu4rkb'; ...
 '6m25hvS23DsJZPdbnABgrBDYV8oqk1XUNKnACivIKa2m2OEt2lWbyQjV8x9j1TwOl9QTAb2FEJWO+2wDJCFKG4uNVmbg+HTC07cez+OHimdKi63U4wkrb4Ptby2nBkP2uzbdDzeFmsz3Yr5Lkv3ng/wrhcVN02gk'; ...
 '0XMaIJRp9LRawFRGt9tLnrCByafelnLtTAvaGoP9IhJLY/9jlvnUn+otS89kj41DefNV0Dl/bIBmQlfrLke75Q8f5befrHaLmR88Lv/AHFabw5xdLxEjUj4W0kK+h9AazErMRi13X0xnFHgs6rWloREs1vqAcHu/'; ...
 'nUMSPiZFlvscB2/f+D+wzL1Z+5xqBWivmr2r6t52URevmcyJ/yTz7BQSdrIypYr5H/92efSVqaLErefmKZ4kFfXvtJvqQ2ZqkIcaLCS4jeux6P3Gi6HUsBmtbTZh928utSWWw0gjI6wH5wc8DC/sZCGDR7xixZaj'; ...
 'lb6h5gxOFn/3btposH6kRKm+b93+zec/gcVxEMmbZG++Bnl1Dg+T1cnvqgS615UEMVaWhc0Li8GXe/HMtdspoM3jXNwbydSBW9+KNScZ8DUXH8xeSgBoanx/gPJ9lLxZvwg8NX7dRRDd/YT6nwihhcKjZkuQjZL3'; ...
 'O1TPZ+7BjapMWezfY/NmdBzRHK4MofyIeSYrTcocvRod0abc1Ck4Ty0gqlQsywIj6+omkVclgCZJjTnL/1fk/sSSXT1oVKk9e/7u/dy7a9XWD1jpWdm59Nr1cemduZ5axa5teLG0QbStPoX3pp8l5v0X9xvzNyKi'; ...
 'VMEi7FAEtoA1XRwM1FPrpGbIXm86DfaoKt9CgZi+h4SMOm2+Zp1dTgEl2dDc3/Pr4xdW3c3dxvX9uNjqFRQSB0FqLkNPAqznDxIH5JRAX5KbEP5DzU+sdxyYnfgLBGENvkd33Qxnneiffl397QLnGUZzpy1elxs2'; ...
 'NZX7D1Uzn8q7r8uetFwqayL3Latd4YVnTiW7PsllpawdIfofVBvbMBBbFDlcHye01NT9JDf2JuQf0w5eb4bseFoMlhVRZadqXlda47TrnMnXE5YRjFVtTGGNegmcgheJSMf5LAbaeiZsHVumJ/A9IFZNAVgB2FRD'; ...
 '3O5kxmE6hp1EZyGl1wuvfwcY5QDl997b+Ae4aAyMQMVTBEM5vppXY7+wPR60QLFLhOGffLjn8Q90s8fkFQHXftW/XlzcNRY0K+6qLoUILBn54iNJxO9M7EMjbwS3jI1VmUfIzAGqNe22M8fq4fGLL6ut5cXxrshB'; ...
 's4fgp8wNnXDxePCFFY9aKKOZn6qKr775jJBKeHwlTrgS/981g6D7Aq+uqPJ3uLQlbdCPUWaYE02+wYazQsw4gG4Agljwd3Bycog8TrGHz7Oq03y1u2w9vHaHPxtnkG0JNW10/EN/LMwhkkjtwwg/WSR5TT0MK1pA'; ...
 'q7JKLhJLsypWZzn5cgagl64KSEgQLyv8Sszjx5Rm52h7vHdiezX+QsVT7xsijDM8tWjcyjK+GvaAxCOG5xT+OEiN8EqYuYvMU9Ixs+lOP9/bTIDen7t7JnqKgNCNUSIriPZ3NL+QOpMksii93zLfk7qlw8mDMNyW'; ...
 'U9rXBvkmt66TOvHwhPn37/ubN1oJfF6bY+5AMjzL3wnhE9NtYGQCOCS5QDPRE9/yPNhQV4Zco7FQ/FCfg5P2ZQ2pn+fQ8xFiRZow1esUVZHbke+J/tfeMzmoeoDomHlfFl8VfakRM93TnerYgWTMKNyeqB1XLzZj'; ...
 'ViQpEQEHN/EceyhhmnBqnI7rJ+EyjOtzAzlaUzTZ+87jrBR6xtRX6Am+u+qX2igixAC1hyngK23nm9IFhZcanMDC5x4VaMe1VfNnckBzq47tD5OXOja5noT70WUUXUHYUakv1SvuFiLX4V1vqaS8dlOD68PpUH99'; ...
 'EmRCqiOCXndUL7HfRoEB7vOaJSTf13nb2FNqSLPSun5VMaN3zTVOOFmstd3vKcx8NPgPPFZ7nMaTxS5IQVyamjVZowfu7Ein++/shJZWUNt8s4P6LXfuibBm/Tr8Qn23KDPJ1oczxuHeEAmq9LbpYffJJg+b4uqd'; ...
 '3u1I44GpIyV/uiKDV3Z37V4EQsjw1sbveJRJDVCH0YbX97wsGjI9pUA6Q/NmPIxcLJH9Uh9zhxhg6RSE3hrEnhsBUkAQ6Hj3GVFS2ggAnkIfGG7l0fkuBVfTX/MuNXaVfwAgw8YfiTw77G8RudrgBB/jPcX3vmqK'; ...
 'ccVnAZWBMHUuwHz/C5IC0+7PolcSc7WVX51u6PeCeE0/izKQFkuvk3y5H+5RkTeuTPNZpWKhGebHd7hXz+QeYkD/5h2Vks6xBtfZ3GSiznSQtMCKa5kcstDk6rE3T2qJUFajVIL8eKW+PUR1Q/opiyi0//EnFEU5'; ...
 'mV1ppJ4ABA4l+Kn4PX+tQCYDejQQlYzvzEuGlZTKWTl3a7z4MBWXhjkX9+86ci2d6axlZpUiS9P6+n6Bi8YSBb27e9jON5jOwTVl/sy9c/HWK4w7VxsdCal4oe6twl8S/04vu7k7v1XmKag1PSX8/aGNF8UpxMa0'; ...
 '695sFfuR8XicAsHexIqbkWU9xTIvgq1YGj3HqhwnGY4W3Ka2eWXipVLJCDaTO8lgIVH+Q4e9LppfiFtgXWe2Wer6TyiAy9fqJfKAeMQ9Q1PIe1E30hLI1NNmjChtJg37kt22Y3vaWFW3oxMz+3rBcMTSEp2RtQQF'; ...
 '0/hQbBKTnhwifV6vXI6tGQKgu9givTed0JzvhxC8bpwbHXNdyJd5OfR3gfbHi9qa9DtDtA4YR+b0k4Mopj90WcwtqXTXwUSbNq6i6BRJFFUPTKGvWBh7Us76SNIAbNfweuVw92KrsKMw7mUPAVy4lDPii/ppzIf8'; ...
 'NbnhhWog4fnJyKsYNP18/0nEnLHOMa1EiH2ndxNs9FPUkRxR6yw4fv7JH6o3uMWy1qf9be9tzv/H91M7V2ffUgwr7YZEEvRkUfFtOv0+Oftl1NEm8UuWR6+iImbG8Ki1jIwF3NitAVq7T9AsPJMAbVKNX31QkNV8'; ...
 'L3loyQeN4VoNDnNsYInfGbtUmQNclNO7YkNDPNAe8JXW5vMcurtA4SAidN9SCCPV1/jItO/lrYrP/qN6uRFpWFgsniw5XQIH41EwbI3+Su7k6V/aqikoDpYyYeGjUlJOBknLpjOM04I61kmw5uPfyQtq/lWm8BXb'; ...
 'u4yRV8m6eMRNeM9IP5vE8T+kkSrbDmw18y9dTVvH2OkA7oRbsMTgu1JNq780Vor0phr6/GOsul+AA82cVNXNIgbXNh3lSivMpwEttuJe+typdXE0IvicoXMyu4qtitougJq//RTyMRy630wsaduNtyS2YnBulGuw'; ...
 'C6hHqra1M+xWUwJUuWgY2tUbcSgcp4j3nbfx+CD5aVIkXQNVVO2apYEXyn0QVZcAwMcxpmHfowGaN5AhOqqbzrpt+4LbsfSr3rQYEL8buJoktkKejem92vr8+P65DDY4Nsap1+wq+cKgqZcPRyAA7Vlu6w+eK4Xz'; ...
 'r4g9dR63Fdmv20f0k2CiQGpiKrRY/IIxtKZJorgQ1IFr/NPenoww20GnCCYbE2KYY9P74b0ljEKREUryNbkK2mq6bjNbTHcud1yDjqRYXiEibzSeAvSyTmnu836FQra1XSRW9LW0ampp7CFyD+mR5lmLK+Ln1gRo'; ...
 'WHhSD61QoZ2fu8uU835+92NDGSt3pgJYTehILZZrSjscoMWbggJ3ucE8YeyUCxPuw6tR3Kp0JjddF6VKhQSO+BW/7zbNyPi5E/BrAuII9f+SmMVv2TLX9zHilb+xYlX+Rh7IY3yh8ql4p4V34WVv57+Yqm2vXyXz'; ...
 'xw8Y+ymgQKZ+JIVE5UP6LxNW4crFEvpYsVpK/deeMYcmsSAnfNI/ZRjpwVs6g5arVaJUMi4UfklmdwXOTrBCQHW7YffynYEiIhQFqWZsRULeYHfRjgdjFYvEF8zvj/PR02JdCATQwb1+VJuR5SgjsuGZWox0PLy9'; ...
 'KWORai84vztAaUlYq7cO44fitQqSK9YI4AvA8MU3t1tF1zAuU+H4iicaQi3HkpGUpTeoawNH2Cp+Z0Fi1cRaax2CCna/uaW0OrTkhy5d1vwdnrLuttsT4asOJF3JrHoDRPtQkmUmPwKtqdxR/qo2Ye7LkAhDE+w4'; ...
 'DlBQOuMy7Hl6I6JSMUiQ4AnxYcOyGq9iquULgVrnj10lec49oYnzd9v9lBKGk/nhM4Z46v6SeIXD8jEj0YV/LGPFHrkgQ5tYNGOSnf4our2+lvGTxMr2LYcM9TAqfWui7apUEQmWYk2u2Fd6iSVuVZIVf9l3L71K'; ...
 'qoDSlXRSN6zx9kDOSTESq86w3u7YX12hMy3uMj6xT/mahy1YVJ+/9hsV3V/l/uyofuyE+O7Q7b3u0eo792sm1XB0XQ01cTf1O5xZzKOo8+euvcjre36t935zk2WC2FjciZ1XkeIOgQigsp/zNRZMc3icUv4PU+8U'; ...
 'XAkXtet2rI5t23ZW7A476Ni2bdu2nXRsWysd29aKjfN/+9+76lzO61E1a8yn3veZ7S8/ro78EqmgDXYZsJYnnLgIzU2GhYJiKdIaZm3YT3YxuzlmzZKe5YxsBA48Rgf+LPCsw8YgzY6aLLz+BE0WxdqQOuog+BUY'; ...
 'wN2XmVwgPrGCHBs9paKaWY7hoRXXrw81i626ardFZbOt+KfIzJLWivFAtPoVoycIRyFW3eafhOBfZpoGT+S5f6VuABcBaz8x4lFXZ2KCZf4mIrKD/4PHEOhPuUFarwxA8M6pc79rHpjfyZwCurN1F5XnsXeazJs4'; ...
 'UK4cktSjQqWb2ww/9HTkbGdKaj9KavHOkdSdMKg5CELQtu8Lb+uQsWeygtWTjf92EmS77/aOYnOt+fiU2ZDHouLnjaZFy1mPzhzg0Zw9XXKOnNE7rVUtFXy9m1LavUoPUZD9k5acxPlCED2HNIp88tGVzjOju7/4'; ...
 'rj1V8DwpPe1e4tAPo1CZvyvSblCAiBRPAF9OGDLkr+V6YNksFs89f/9QCswcmitn3mT+vd8Pe6Ae3PVYzpj3nE/V8JyOEY32h8d4wHNSGKmIK66W4YXn2ehcuS18I7hEvba7hx1hHsulRbWIgKbF6oiyeMTyXr9L'; ...
 'cuZzV9ib85Pr7aA9quGqsEe69uvs07dnHZ3THdffRrknj7irV5Ay/XxkTfnwvnxvyF5tsUbbxW+8W5RWMZoXL1ayRfdt4zlvDvSMf8Qr+SEZNUbvyGhg25iAgBPCUJA/Da4HZf7Y7EoySW9EIGBtQCFZ5W7ewz0R'; ...
 '6bjLti4L/ot+KBsmCCenV/OKZ7n5Vs5GMuyQfWiCnszkIgrjLDBmUDVsnnsAJnDgTWgxiZjj5JPrRdbZ+3p0h3KohV5rp3uLW2pcSu5jHOGOND4m/2sUTOu5Xrz5ZupfZwHIrUBDo/uu4tOMe73znTvrdS+5MFGB'; ...
 'mephB0SxZNW7AXal5u32/OhaPEp5gP7suhmfl6mFh9gng3F57YqyyotLNl9SKpfx1f0rVo9rkZFxRteBsE4UzrUNvX6od+drL1KAIwtvkjhANI8D5B258BPiZKrusF36IxpsqGlMetc2voTvD1o+MkWn1Xa9CgH3'; ...
 '4svzPPGk1b+TlgWm/lN/7vRf5i3XcTAn8lvwRmrvYt57wEEmDJPBBQQivqZn+62b3GEpYPhy+97qrD3fcSkbi0XTX1+VWHzbj7eJQ8EXXh4nj53YXrtVKwZmWq0unJnYea46Pzbiz/pPUpOnvMtbBLEK+I0H45+Y'; ...
 'ohLxfxtDv0++DKABSP6wHH7U2GaQbeph+MwLseWI0J0lDzaxq2MT/JpOymXN8e8YBzIdzRThc0YfDupC2LTEpHdsH9P6mW0o3tFUfBigTHyFq00WkArEW81kgprbjUDKmOM/sG3ysEgXhrrmQPNonAR2RY+3xvK/'; ...
 'mPCx/5xHEoZgSYemaO/GDUvuHWSQrW7vvL04X+S6sI4Fyw82AdLbxeDEbY0yALOhGFIgrr+nXjzxpjjxQadjbtdMbobrBd60/7pK0Y52bG8u4cj31zKDlU3YxbKi3xZkpq1tiznQrShKAn/M19UKXcdkW+0P5kZQ'; ...
 'URT3WO3rj8Ln847Gznn1BzHfclo9IiERDU8CXV6d9WYHNdzNvt5W0+Z8EIfJllQ+/DSAQugfOxB+jx5J07FAZ/DgPvB44hePbZu25ijsdI7EDfxg+j405zv/t6POFxrzJWgY0tWTdWBXMy/taUPg19anQ1jZd5oT'; ...
 'bkK6+G7xqS8rY7Oq54mc05PRnzpSrCZmnuWySGU95mxni/RQVdiGvQfRNdRVxuZfExBcs4aljPBlgSUcrx7kTZbVW4M4yZZ50FRhQ2dRQxfo1SB8LeAK5p04d8IO7PTvf0wlRctMT+6CT1YrE3p7m6tnMIpapt2i'; ...
 '+82bbTra29lbwUxxOzru50CNBI78qb8rC9/NQhhbNDmPuyPGJ3sTCxcaveyhRVi5cnBVfVbugEcg+xIrsDeOyGINjxVgiKazlPU7r8OlpsvYd7pQ6sHNXeHlsGakCcddrLbXb+Ya4uZCcAGoJ6SEdC8rauzHuUa7'; ...
 'ensvNq3RsZ3ZbvdSwXGdbqxX4nU29sy7pbb4N6ez7lveSqRObwjdsUuL9M3h99V7GwAP9fXrQXA23KcIFAnD3+V8FnzT938RDNx/wZY8ChR0cZIoCdqXquWrFkWJtP35DsNkCTQUEaJaPLSIgBAKigEoerIXTRvM'; ...
 'FgtdwB+fKKEqFTARS+hoLGxxlIfSACzM0CAyOjI6A3bW5Ol0tIR/oFdfkM/OTI7zSc53jvdsD7c70x8UwlHU9OBybix/WzhucAmtO+QxsZjMZ9xBR5jproEU1z24sjHLaYBbg8JlpkDqn/aj8oXUX4HTr5ErfdFl'; ...
 '4WD1VudlWl+Ic7u8ZDNpUKxDQMbv8SUjeNXE9zWz1ZHAtXnWJHV0on6GNd+o5uYLfXl02KCvSpvfpsWV+TS4VaYPMircKaeTXGprozk9zzQR3lgGjiIOmzOTjKgk6r8NTvc80A38lD8kk7DyS4IVB1+Fz3QPSC8m'; ...
 '9Cfr/z4hxKSjEYEMXv0HWxgT065V9thh+qmfg+3LbDQ/qz6b1r0Zo1Exxox/EMgCeIxTfrV9WeeF8KyepIEVHRDZfJGUx7D5eb1WW21y3L1XN9X12uWm++TtJDo3oEQCCk6ntloRPH+0Rj6ZHgcXQxdlQXxBBy//'; ...
 'IRZSP0ncq3kcvUwuMGGm/J99Bw3tUsn36utLv7/23l2KKJokLr4WvTrYOX/9IUckpmATzlFSBnbxq2bLpRZhHPdRYmczDRNW2cfmU4Y7dlPLqwIrhChbbZH/Ez7i1WnNDgiudYYdeX+tmxTHQBkVPxOeHu+perev'; ...
 'ncgqiXlgpiUkvN7KOF2daT5AwOkL/Z696Vj1YUO432m+v896KpUft8CtOsWkMLttR4CP9N2zO70f0kce1xRvjTK2s7DhD8sjyccjmeXRLGwfbFwTHDx57ScEZqMRB480lBlZjdBBTPAhZFDxwCHPGK/eSqNMk2XV'; ...
 'GxPdixlFoawDFnbBI+3zO/dFaW0k9gp0XB6H4PXum1wTR9CCQNQfF9QkEVn35Eya83fvzT41wOcXC+vnMLR4YvOWY+cEuXga6471zoPYLuqBpwOcC/oq9xF57QURybcc4EVgbgJiJbzmWH4bVqzqArblssSmkdPI'; ...
 'Bk5ECVaf5kBucVAUVsoQTTmGZZFWHOtvUj1W72Cff7VngP6zmRVudoH49zPWIj/QtcEKCs7Av+K1mDDC92MJNXSovPKpcCl4V9nlRunblamjOXQL9jTDLZcwgVLYhvzMjNn+t/Xhmghm7t0MTOCHXyg7Jemfe6Jk'; ...
 '32jys8SNDbBEr6SCgZUh4XuDCreLt//YSdNcJT4df9frX+zXLs9GXiKh7TqCIy0zz8bcbjWP/AxkWyGjd422uzFPqhLSvDS1GbWYYY+86ANKjzz6ISquKYUN4OBek8Mbg2FMmDuq1btucXs1Z3esugOqV3TzGxEq'; ...
 'DsisuMU1O/TA1lHAjsXIMoSqiMXuN4bGBnBfllytO4T5SE79ztexGz3OfMzCE+CyaOVXhjeWTw93MKXU57Y+0LVmGWywFr7rAReHvf9OyaM3HgW7dOO3qeSTg2Cc0sgRQt9/x6zeJxWJjU4Kayqj1i2McUyt9Vim'; ...
 '7/6NY/M1v/S52oHdQiw2b2+/Fe8b3bhEbCe7pvyCZ5Ia2pWp/hDIfrJQcVL/FFSs6oE1ESpIwhm2fIVyD3+6sKE1UViG+RBAXzB2Q2z06SV+m3Uf5unTeU2A0mC/kk7IDJFt7m1+taYL/aX9F3zcLSWw6V5HVNRB'; ...
 'sY3dsAlzktrtC5lHO3UH1UchNR/rrv/13xZydMNIdUmVXddoj2P6EUIv/LnrtEUSPRXDp9vJqsKrLbwrNfl7i07+tm3a5TLUhbnTP4eDyz36iYi67eL8b+nWCNs0amgeN3WAH+kOi/w2pRniQvWzbnd8l8iKHO8w'; ...
 'Tb3PW0YcQZ/3j7oORcm367zOyysJEQVcDqXOFVWUFfbI7s8T2vG8LP+TtXTVhKzrK2ejE9XES8wh2SRslUT1bHMh6qRK2Bnzv485O5V4/tfZZOnDgvZB+FPI8WzEUGAHaUJ2Vf0/cwhYzW0VTsZ2xc5imbbl2rKN'; ...
 'X2cVp/W3nrlXZteuwGQh2M9iHwUaAH6RYrXVGDYHAz3J6WP+LD3hUOj2rZPoO6+8qx2I/MnneRsNIHOU/YShygpJNqoWYv4/rZiGmbr0ZkTr0ZDZtLvNFsgU0wNWej6m3DFvtITD8ded6/CfqWhCRMw4gOCQDKaN'; ...
 '8YJL6wRA85EvsXkqFUhKTQJeZH6h9CmNRJ8TcG7o64Wj5rqiVUbmeC7AHnjtXfQ6L1VUdhnRHQLt0eha5G9+pPDLB7SBLGnbyrRcu2c8MIuOli3DpMby7zuZP9H78BCBgrroKZo6hRnp6SNUZlGoUrqdz4E4vsHX'; ...
 '9BxEKNGGCLvhPWd2A7/yRCJ+Ze7GwJi2bQUhfsVcq/3NNxAvyvO1X6Jhlj6PUyp+5TwN8Oxhq011+JBYft5A82QMuR+rn3KJaWajJvjGmh+Bo4coS0P6j5+c/cdPFqcWFAmRv9zwCnH5GIHaqgjt3UzVNmJSg4/9'; ...
 'T6pFJ+wxXvECvaP7tN/Y5L5jXV+2DA1ILtJ4j/mWu3O5MKaG8N43hY/bqXMfL6Jvfdiu92Kjb2+kujpkrvxbCswf78j21/GR08Wzv7i5nltwSP4jKH3yFHmv5NcsRlqTsKAL0bdEoB1xr9iqHpelFIhRAmLvpe+J'; ...
 'TpOL/AHK8B0heaTRO1Oe6p+XwbvXkmlXfm03Tel4iTR+MjE6bL31WLcaVqwydMg3NURdmb0JEa/06nfuFH0rIOYIrdW9oi5f2s77VztRrqs5/JMWF1oriKbtZ+Mtr+TqVzb2mtkUUPft7vuxy13eaaJ6bOU6CF9C'; ...
 'w7bRjBvMaZGX2ssF/cbKfmNLbxGSrDDaeEGRO5DgeuToYm3GwFgmwV5OiV06U9+10Eqb3eOJnNP0Ldhs8BlcEYdKKv1yDTK9PN56qj0PHqacGuc5UcXQvquTPiZeZTdnr2xKxWKiQainTqIHSqFYdddMMQ5mQ7iP'; ...
 'SLk7RteRK988yvDPbK3wzonRag/wZG1E5l9DZDOnGwMzHvTrvfxKmPgQr7v1c7Zd2iBiSV7ndK5Ku58LFudRN0aa4CWH5nQC6jby1kJXRY6umn/HiU+2txS99Cehgcjl9ltEY22gw2E09uZtECzzuJFjEMxX7I96'; ...
 'bKJAdKy9JfDbQbpNRlKKY1kTldh8B5mY38cxeknWb3O3dCSfnm/o/69khK6B1wtHCj4p9g9LVgLDqlA7brER08chPAi5ptsR+dzO0QAaLdtEFC1PyrsmXjYeuUEtHkPc5ayuxtTWmrGhRYEuKgKmdR+8q6j2dHk+'; ...
 'CFxIHYvxcnMCMon0iFW9sxxw4uT83bHj//0O/N75+J7h+BEQYR1hk+kWYmnL/M3Sc165gdK+PiP44kga8846MfZtQV5rtyl02xHXc2P3HJpES9tl6LM6CMX1aH62+aetnON9zsH298f29v3KLuMzNpoe8o68xteB'; ...
 '0tZWJtB4xRkA+AX5id26s94ywFQToZdNog5QvYXY4qi9bYlJgl43rV3oXO8meJF4Nf2rsWer1SJkDlz6JghWE3GPeKqyW38VHbL3s6EtA8j1YO95TSPQu3n1Tf85DuJl6fSKBktg60FcGN4Uqun4G9EGsCbB3YVh'; ...
 '+TVxm+7sGwWtmH7RGOAUapgTQk0nfcxeuGRaxLpgXrgdOIS/khrXUMc45v97fQslbxUa1W+NxYMewQO77NNQ0WM0v3cHpgkCCcDT0AXrZiQotXIJAA89Zze29naRSKSmwthB1d3rbfmUc/PtY90dmaZmNR/7u99v'; ...
 'vA8+esqs2sHqFEAhW5hgfZRCl0MmbYd0QT6Q6WRbEzN/6tGNmUI34qIHWzmfmEWJJ9sRNAgnbEGDiRtNndxZg5OTUG6Z6Ql/DBY/ch6bealhJGIvhd6T287aZQY+QVO7rOIk2rDTmx9/2m0AiBaxQ9uixLEvsA66'; ...
 'nWDghBvFf9qZ3PemipnxL3M88DrOd5qzhZ7YhbTCrSTFrp5DIP9xAiVARMLuiqczFdwE4mFTrh5KxoBIrjw0Yaw8mJEviWBAt6RyEOKWECuthCXSkKpKuMh2rhS/gtfJlN79CA1zQDSnjbfWjBg7wmI7IcssNIFn'; ...
 'IVenyrdO6Fj3oaJm16ljM9yvwoDCxccTK2sSsR2NIeN0imLJxi1TKc/cSAEppu2rwE8foMWKYUkNM8bhesWtRYXvSzl/CcrknLI6Dh7UOo0/T3qc8uvxGICNtcWbwCqAD6Phlyc67JPyHCsy2Agmehw+jmoryj09'; ...
 'EIUKMu5hwQ8HOo7a/ojHV3wNAwH+rfb2xXTQJJUWBMgjsUHPKhV62ujZpxlPp9U/QNth216GTvLbc1e6/pIkHJ0IHNWrEOD/R1Bf6auboT1lKSWxQ9TJ6Fo6cwRo+yd6BSKnBfrVHgcYdJ+9v3OubwhXN/DLux5i'; ...
 '7ICb97YVO1wUXZAvY/p4GoWRo0VCvh85gHrk3hYchwBjSps497e+8t5idWwyHcJo2lA/fxoH4FY6ItYRTN/Ny8Qq5Inj4U5NU1NnIdMyIcf0p9L8+53Et2aANpTCLMuZbF3lYkgXJP44bXEOr53sy+t4MBA1KEy+'; ...
 'hr9X26/kvfKbSvvVz4moV025jc7dm2YzQ+nRzr6PWTveDIkcOBkk0Ox3eK3q8VJqwHdzPOxQ3Yt8yghn/1rhzXcW1OhK5o/PLb2biGvh86Ys/bcCBFGx7V9U09eXzISYTeDT6ErXYyLZCtONPf2mS4SzwWs5E6sc'; ...
 'b54E4ZqN0nVIoJfXY7Xt256X59/O/SJ06f8+R199FrkqffvD4y7GCyCTY4HBI+dnGuVsJJRo4PJ1Cjn9icpZS3B0EhxalwDSMCbinn9TZCPiwlzQxwZ2ggkyadjcpUQ/1iq+ztL8YIaLC+9sNqfe9CDHa5127rt7'; ...
 '3eHb0w/yrZNDeJzb2/Cu9ZuStmhJr/AuU1I82dZC8QryRDpnzvGZ24GrjpjJPMNPn3fOw0q300yQ/56/Nfjcj1ydCFxeRUo9kUBrGhWgoj2y7LvzSAj8jvfAsf76PymSYji7xkjbnz2QIeHio1HtvFq5knFMky9f'; ...
 'hkBtoKYc/lEBazpAh3Np5NRbWm+R5e3+AuvQnkiefZudmmv2yu16VRG7tvfhbgeoG1zmuakJyqV2OEjPCKM+OzyjiLg3zi/D41PD20ANow/jSfqFq4KdbYZ0oBuOf0WCYe+lyAwJEvCV7Z2iSv0yr/SG3K0uxmbM'; ...
 '2KLw+Y5IW1XkGzmOH9rVZdh9lN8gctjVdvTkHp5X+GLduELRJfK+Mbv5xG4Q+2YSOKChD51psf9aHrin8j2Lrrs6Qw1FoSNvS7WzKv0+625Q7LxiuPpRTCS7vDgHWAFxfrZ0EQjK4Z06t5Gv1E5MBSYJP95+BOV/'; ...
 '9UBfdVFZ2DgaHZIDVibWONJkdDJDeFXHctDbkbYiDqxaRBXQhCVpV0+FfYy/SFYV6SBWny/Z9DV9Y1jkFeIhFJDXGAyfh5WLAjcmYQ1kB/rBKbWM6BwYv6+xl65xqThhpNjkHEazaCm+s/5ghZvT0uT9wFQ1u6EG'; ...
 'bwHXuPUUlrBMaQ8akxct/cV2T2bsWKolglbYjgRDSzGSwpjF0JSJZW+F2NdYQL0X7Io0pTP6GpoY8jaSlIqtzeTrHC8IiPsZLCUIsBd5XZcSsZ363Oo6BfUWy2bv2JbHvi1etxfQ3jUVAj1sPdorXqFt2rvrXx87'; ...
 'cNJWOMSObdKr/Mv7TLLLDNkXeUpKZwS5CM+fv4Xm1vSrvlHqn229VGv19f1PBrYgVewfHdcIBvvCtl27y8MetqF7tt8vhoT/pj0evKA+HIFWsi2zB0aQbZ2XMuruXqhVS6FWcz+Cn0hhZgd680DPjL5/0Ziuuub7'; ...
 'fE46HBMBOT2EjONST0Js9WLzdw/pSlp39X/WzKv2asE9K+wU6adf+YRmt/2onlI3PmTXa2HUgdefo/cNiOpf/PQadP347zZvUuUC4OqGKxDUoM3cZqRZoVUfN1CzpObGc+VFNTvxgEY14EpJwYuIPlmP9y1nh15T'; ...
 'p0U3ADSbmmGdEFwm/dRq4I3zyHkO1erR3IdeGOYJ7MxzBLi6Guj+z3wslHojqHc4TkQ4tHy//m8sF05TdQwLibSxXkJcmL6d5LeSUvPvWwVYERRYfthaYPcPz4AaKkNUiZQZzJFylVSJESjxgsZ2cQ5sfczEZfjG'; ...
 'KIxU4UCYCKwaaeUshD/X2H8O1/8X5ZjMZvKeAMxnGdyvYyHtYkw8JfI1nHqvSQX+tSOWzArmEfuWEzyUQSX8kcoPFmTMs4uK6hz20HHNuyxkKUJTXEnWKPGQCNMn5whmJm+B7Cu4rW7WaDK8ElGq435wEUn7eZsV'; ...
 'XmJWkSl0e745RUDIzkwWravDoUpni5HPAyfkR+CDqWf5Kcn52gA0u3mPVI1Kw33+EWTMDhd3yMPT5CkB+j20ZXzuWnDnG0kl447TTXwp28JlAlFzQJWa/gBJz0B1LMepr2XSHXWqzmRulnKpsBiSgpP5JSN+8TxD'; ...
 '3jrxLDnGGIy9JxexJ1fgQ8KhJrD/tn/vw/G4FTz+Vn0zO3jN/rKfK3y0/Kqtp6BrkL9X9srmpqI6ey/+EuTZ2yFTxLp3MmUgYZh8lfzQ1bBM9Xn/T6GnYM1VcBFZzmB0jPLUBeQKC8FtAn9QurMJVZNy9fhVvbCX'; ...
 '/Tc3O797GxwU48HuM8PvOPmaBQswjTvOZebtC8pLOvVFFGvZbf7TapVsCM2Qb11V87tQU93G5ePpa+nOVPMW6oL0xB3RNrNni2WEr2bcwBmdIFFDYce+RKK7jvdE2uCx5t9HibS8vSCK8i3K6L90ibPqG1M5hKQe'; ...
 'zKUQ2W9thzTVTwBq+KH0U1FnbZt7NnRcDk5cDgsR6tzYLk3EHkljS3RxF0QmHzx1P6vkDIIfAcEDL0vwiUwWc/W9rEMFc5IVX3TYQ1gIW5ClCLhOE+1+Mlo0ciJjLcFmjc6L457Q1+bwPbnU5RdvZC7FJBbpn958'; ...
 'lg7hDtvh8IJ2yKg1XRRk7HCa2g6GLRhrt82Eny5AaBP+KkttKXaaxthphwhQ4He635xnwoiiEMBDqJyDSt5aD/O1Eaq+oTUMrhUF6UQM2fAfrs8AbjgZQNLCI6I+FJmeJGgWu1fi2X+RTxjkjdnLoFmgme99lmZJ'; ...
 '6sT6DdUT//NNAEgQruuDz/UT7acksLCC9oZi5Abl+/kb/dPjbErFYeEowdfEmCXmgqal21yPMsXyVTD8KD4PImdVMN3K4j30E3ythJFLWaEW2SBTEW5z8d2w0ZVFtyvD8U5ou9syYgafLLlGh0Bnq2aZX8mW4Gri'; ...
 '97ZeWY17QwPxyEImb88jDU8ftCeAwjgnoVvi8lQLUwknq7zQAzqr/C8kQrYRnVV5wQ0tja+sdHtC20/UluRgS2XRbXEKzbDV8KgHW3DI7tTI8WUr3ij9wH3lYDhjaFjyu2IomAXxKww8docU87lMF0nILbgR7QKP'; ...
 'cAdUUFBMFhD/3nHT4ieAD+HWmg6vO7WSBnZSlhgDKHxLeuoGHYVcCPkC74mdxcyncOKQN/1QCAV3RzwKkhrnFyAZTx8kOAoW/dQRJR9bHwHGVy7XM/TpOoAkLs3l5G0A7gTvCnqWc+91xRsfirt6i3xJIC5IM7rN'; ...
 'Nru3Me25nVsGUOMnyQ1px6myeS8Y+tnVFcECQmuWDjL99sWm6bHSP8QETha3fEUrNl1NxgHoaF2m9ccD8UfW+L9vnlOafbtf+U3x2jMCLsYcgNyXiXtyPyI9bBs9oticvRzT9q9Bx7q1v7Ln4/Y50Fc8zmaf1rOG'; ...
 '6BE1dQxgiiXpJxWVrc0HyLMfw6QWlrWHMF7kGmRF1mydPAgrIqSgPpzjkrajafjk9Fwl0NUyH5v3AH9cIq6uq32qwGZ+tjibE0U/yBpfSwoe9uYJF/IYjQlsOV31d/U1ZT9SryelVui8Q5I53dkAveWq30Gl+mgD'; ...
 'h47nLrVk2d+fm22Hl3utW2yi/pQ250OLf3SVTruHR4asKQbgzDbhz2w4UUrdL2mzayGE0onEaAV8XpGdAR1YL1Ns9yS6+jJgtX9SO7d6v8HdLFuqYPKkAgqqgruwbGO/bbxgomHoT9+6AB1559tU7clROxuQIGAI'; ...
 'n6i+pS/npXmtl5G9ioBAv1lacrTi4MY6oUDNx6Zh1O/5PPLanuOI/EbajwhQNcZmOCSWbXuDxw/keh+8U5/8m5CDMfVin+rmfPa4c5qzQx9C+15HIn9fgWCqeXSUXHw7h2GyuHxzOZLteE59dOVfqiJcpBVQUUrh'; ...
 'J7ZPPEwxINAT+UO5j/mPyXlwO+tMsNe7JZTlk4kbfqftQQAlQ8P6TsdWJabLhxSZ+vsiurrzudurQSs1cd1dvjV56Frva6hq/NGWCE51z3pdXU7w2daP6s+mQz3MI8LVgxX51S+IJd2Wn9W+X07lTwC6d9YxxQjC'; ...
 'XSGVi4GcvhDjnb5B6iqDuL59ft1c6QjhnHNf+L/ogPSEZ9rker53Yza7gbyN/RVakA3kEz2dXhh1pnEe8oBn1KMfVYE7tr5gkcdBgGhBMpNnHlVGl6Fa0jolhENhy4lU32jqrvOFLx3pq+Pgr49emjzi7gJbArSx'; ...
 'ETb7a/y14meZmouKK6dHDWSxUoOBHohPnVG0+LfELwjMqqMMoKvxkBZQtVZn+umw21aK2QGfdQyoLmfq6dY7arOzb3WRKNo01l2P/3rSWQZwx00v0FPHJfJn+VYCP/atxdhID6hPH/zI8eFkrq4zG4Wa/kLwuzMq'; ...
 'gTb2Vyiz16n1pTOGvfcRoPFqeqdog2ryvTezq9OVIDXzjn1rnKcJnmz5rgf1ND4eekh3EppoleFtP9jDlDgHW1exrQ/c59MTzJ40B4eO6NkXVijMEeCvlXgVo5eYaD9/uZWjZ0weIiH3XEFminzdHTHpZuTzJz1t'; ...
 's8bFJ5OcRgelszYlkWQ7z1oP1aAXjq3AmF52oxcobTL4To56WJD1IF6y9hh+HHpp3soauXakmrcJ25Jr2X779UBpef9NKuPNB1PW3wZ02MBBRCHd8KpnDwdlUEnywRNg/ca0POX8JkJgm7OtA56Zi5gxIrFFFzhM'; ...
 'nxiy8Ss9XZ21EfucfGSA4pwdPp5/INrs1DLfTaoTROXMBXFqwUog1FikGARfw4levMIUQGo0r0M3o0S+yUYgFLNqyhcS+0vyJEuICiUhbCTccu1TzaLfEUd75Dl7UDbRtqfwvUONp8pGy7LLwawHnCoCVGHGWOu7'; ...
 'MLr8kOVj4uI+3kzJCFphWvVMtRDxmotl6FpLDZ6y9RuTF7UCj9Po343a4Ryk19WymkeN9uOoQ5Pa+nDBO7gI7HTeLNt3p5ouzky3Gi4jDybmOdVubBfkNVTPwQyclQa0X88QXmKWW6FWuDADCXs1ZGMoYHbbLVzL'; ...
 'U8vM95xOWqwfzrHREjVXaOkcEm7PFO/9YUX4G7+CXq9aP9bjRaJhDWxHoDbiJ4Q4QCR88f9PZfO/uuCtI6lbZO1ISVU/Mk6tJup1JfAiT7EXVDT1o3L1ZHTHtEzdsrXcP27pO+rVNLRq5IVUv+l/RahHcyWI9wsb'; ...
 '5ZbScarwGAlaVo0GVYRbkFVjShTPe/6fwpWhYQUHdfq9Rzc/qAs06/vc2/EcqF3jCSvXPpKF/B5pE22QjbwxeiNIYe9Xg8Ipbez51eO7omjZrPtjHx16oHpzt/zv1RE3R4d3Hw0EFGqX3XfhA+Nc7NPXa+lVqnCd'; ...
 'kIiERvLFTlbk5Ih/pg6xpktLorb/NsuN7BMzpf3Y3n4C6j5ZikLOPMQs/q1o2Y3x6Q/c5gFhLems+TmeAeBEfzM0GV98c4nZvFl1SLq4qtdtN05QI9qxB7utfBErwcAMh0SJEd9gVn7QnklraK65AbG0Zs52xalv'; ...
 'z+apoExJGwBwvCxPrVn6Cytr2PT9CuQu/Cbeml8qzC3TOjXKX6HLpTf2r7zxNu4ZtHvT0zt0n//Db3Pyi41va1QGiZrFFM2MLC4IP4z8P0MJbKI5pzEWXM7GQalWNOYUy4NimSsfgmHq9OK8R690FizT0fmMC1eo'; ...
 'XLt6UFAdaLK0JY1iumKE9UwUon1TVKXOmBQuXX88FcF0FM1rOJQnU6VO7Di6jt0zEy8JjZVV1p5ExVg1goCpQjdjCpZd5oCJHZ1WtbX6V+nXIROTL8pKe8hBRjulpSMtBPDv38nAl8Icf2T0chxSBb9uzp8vdTFh'; ...
 'vcWhYpu7JU+3eAH3oil6xh+CeykQDpfxKtte8KUnj5Laiu5POYKQ3p1DjCmRYpK4bdC4lgJXDj7fGEPvfnAdNCmmBYnyaBNXALGj47+OnNFAa6z8Zt52N8nTo0ntliGMYH17EU9e4f9OK4fFWaWtxVWIX7dPL7by'; ...
 'Tku3x30f5+ySdZ9t6hK/K6K302OxQTvu/7aRtCK3DarJvzHNRcZbGY8kopk8auhL7lIYpAqVxp+mBp62ru9n/tfvCvvqgbuhR0qrPBlq4qAm/M0C5UiKbjYaM8vAHM6iPfFT1ICiXWG5E8lSCFknCNewyJKiJnOW'; ...
 'IoxRP4aKa6WkJhJDod/LjMZ1RPOf9+u9sbnEHoniU5gHJtvc9hi+C91joGL/21taKmW28UDnA3lfz0b58fm/bpHDys3x4AtmRsEYyy/UGXE9onJlwdUhG3l9wNjixsxlzVsHmc30zwBjOee9l/pnIzoM5KcfC0+d'; ...
 'Vb29dmb6+4enYoSqGS8FQQYO7Fn3XSuJe7nJ2x84T5pE//TbJv7K3dadIKgLLUD4TTCsunJ3wjz0vCm8RE/zLKoKkKB5Bm3/N0Dw2Vz9SMevS31INg7/BymdT1QuBLh7Z/NC+pN3ukPHvGX/jFslzYGceo9udMj8'; ...
 'SuYcGTpbwviKYDeye9MxMbkn497ceorgJiBk3vtLsV0DwGsWKt8JP8PjzGysGxK8YntYuyx9IyOpvsjoYvVE2vq+cMN3axe2l5TZfMvouLJy0te6yGX6m5+oO79GLpfgLNau0KwVtYIbT2Bb2sx/7IAU/dVteMjh'; ...
 '3t3DENrxQrx9gmyDx4tZHL2JQ20A+FdzhqKbJvltDHLCS5SRcTzQWMj/RacmmgV5Upsr4mu+E+pNm2UjKwlbYuaNA0MX1bXI3BYE/YND5JybO9ds2FPnhgWE6vt669NqiKvOFi48f+yo2ERAmDrj2n4QRRq7qxJW'; ...
 'w+N4zLLu2m4Qnri5MaKI4+8B6bGBMLLa9J3cKQX9Va48+5yufbIGM/DLuaku1rZcJtus+4jvpRg4/JQwvTX9UE2tVWX3AXslvLOBj6EHp6fX5HbdLMXMnrXOu/IspAKmjsV9xt3ixkoZa0pqOuxIJX7rtaxxn535'; ...
 'es79JoTMYCQ/Mr1/08B1A8SFAr4Cvlkz3LoeFev9vsE9OKrtFrJmY3+23JMc8z/CuVytIf+OTXQf+AoZyg09wpR33b0WH3RLFTk479oGuCZl4rcDfFaqGHcnjXNDzj44j3PP+jJe96ogDBj1NKrVt0zgEcDTPils'; ...
 'uLGJq/MJ9XxgfSzM6SdK620GJ6kmPdWffPprbqgI2DN/UgSSZzYHRsOPY99Br305Ugdt7ExKe7qyDjd0CFBduttHdL/vmUZ9aU9SRmQUoXKXuI5xGGCd5TLXrDlLtEArZl7v1nA+hjx48bIjTnHPoYFhaOtJU5NR'; ...
 'QUjKeMJKZMdmiAxOB1DGxm2N/562YEPxYDAbQREUaTqK4t0xLdvA1xrz19hFj23q3cuA69aHpVhhVm8mrK7b8sjm56aDGRjSy6rvF2CssQQix6peTVOCarG7HvTZgoRklgTBnn2YicouWm2FNI1h/L9z9eUPnDj5'; ...
 '6lrdR0d4J7h0k+usbWbgCl4YrjbFBSdfbPt8Tl82u6Zb4vT7XLxkk662Pqy9gR/8y09u6lefc3X802mqrgOFz4z9drQ9GUSdEfcHmEQPqb0gm9Zfit1LN4MrnKf/MmDexvJ5IrC2ZW+1v12QC3yw8+w2vAJoP1cG'; ...
 'EcDk4mKiPgYuBSdifSxAS+hMPdHhnIF9Eik+zPtfiDdNNePlet5ORF7V7UurQtmi9R/H/SLZO4RKf+zG/ZkN0LyOrzaJV1hRT1P/jM7bHkxbrAVvG8+8wOyenqdlQZ0hkpwBbKnluLiD1bYKY02JZ0WrtZ2F3vgo'; ...
 'CWqfLj4GsBHSigsRT/bntmMbr0hP6U9THeQfm19pIJpZh+9Yr07eV0LvNjAVXuEjfUItEKXJl06yL6kv83Ve8y6ZX0I5dh5T7EVfWXYwnxRv6DueAfOf2B/3/5vtGf4Do6k6gaUgbFk9LovKEBAllHKCDpVyJEKV'; ...
 'UtOA1hkRi0KBITNAAZlw0lm02hWNqWsKpsyAIyFCyh0QRdIoi66sHCVUxaFcZWc3TfmMQOKUv3P/fzFQvjMwh/ZZEjN8yDMyKqiCRsYqY1TWpH1UDl5+ssiIhm6bEfqPlN0slR7T4da5q7Z4d40Ke+32YLJFwleO'; ...
 '+OW6rMDLYqPWAm14BfzBuMztLduLxyIOS2XcbnyN0H488GUF+1MeFDgZdiharYFYcPTVmNytvxQZyWjnxSAoSLblBzy8wPMJwOwzpP4OUyrFd/lWKXfaqEDyyGRYWvXTT23na2F8KZfjG466VdfDhAexHmzspHIb'; ...
 '7gQGMGXrPZ00qZNscnrOv9LeiUIRuY52UBIm9LfWtdG1ErD31jPOqJ6pUfJgJ19FeSsj2e7VMFf4RWLnbTxXTcfp/qixps99LFekMBqRuivcspByWr4sT7h1Gsvhxnot8HMcP7M4NtkD8l0XcsfjwBt+QLz8O4JA'; ...
 'PQJmkD6kKr9Zoa0tr48miv8RLvRFzwlN6f9GHRtds4MaGRr4Z4zBQ8fGQwfxJR3YC22e8xOJgdnRWe/YRAp1iJRntMIzER8cpgc5BjO2hCaRUyJ04C5Y7NeByp4eVfRMwTyqzj3qh2rCLXKarYwCEQV3pH773r2y'; ...
 'wigzb+RJQy4Q+/JQuZWFVm50z9MKwJypBEvn8dytqkcQbuVnEZtXvgUe6qHfe6DkixTyQKX/Qn+F+zIOC3A9MER/+CaAIYQx7WAGxueEqH4yxFjpjcmZWCvvSYaQyMGGa8sZO1naRO5GiSn/yMacfGjSm0Lc/0cx'; ...
 'KOvyrXEE5rVVLWNCIWLo/Y66z+CtYDnkG0dZ7y2LF9Crw++f9q0mvVDqhC60pdQNDI0PoGYOhon/ZiHTRSy5HxjoLNV579QPBOHc3TWsPJOIz1Ye0VvWKfw4McapjlMbFpMGkHGnD7voLFhBaR6jx+N7CvrQIkta'; ...
 'tzlGtCNz2iebHCOm2UrbKVwTUcBQR/U0FRNKNKdNICksxxl1Yzz+OyJv9HeN9LOJcYQ4pDcd6YhSgs0qL/Lgyip3ShymypbdmKDxYZPNn/5JuGubOe/GD83pE6BPgmmTGcdQ2euLMpiMJW0rg6DcDRclJSgPS23R'; ...
 'X/yDLlgktTW5MseAFVjmaGFDNAM1ol3sUa5EC4IGtIRwp+16KK2BcTAJ1FU+7MmUqVCPm1krC+CPsP+7ssEAUsC8It7Y/QY059cVkmU2pclK7ROTnYVPcHNEXEsdR3jy0ffHYj516Lp949D6p1JeufsQ6TUVlESv'; ...
 'ZKP5ebzTiq2mR8v2eRof470LOKhPeP2yfxLc7XRXrNwbJEiQ1dxii/PFz9hV9d40Qu938FJT9doO/toouJcuHqLeODR8bNhnxWSUIwIdiFVnAW2ctplrjb1HpZaj13uox1WxGI/FlMvlX1+1fCwQJkS2d+sxbj2T'; ...
 'qJ6PPMav/fkTRuiKusP2U/PrTOHumOOMA2rQBkacjY0z3+kgcZ+nk7uD7qCGzpbUHbU/3/Xga96vszdKlpDmtUta7K4HzoCQV7HUQ0MaHLBICeVU+2rbiNXlnU08cdXLDBW7UjpvBVv0Dt2blWvlmvQGYYyLzys1'; ...
 'mDbv5kv/BAMJwVsYVT2JcQmDrJX8jJI/+UX4t0jmBR5ySbIXAOTVSlH1KijunqO+lBXiTCO1lws/T23QGa+VEuBKGoJnS6XQC0Gl4czPHnV4LG94A9xxD3HxduSBQ321Dn2qhxCNiKcDfqMXIsGqjs1FM5I3PQ9P'; ...
 'GKXn+A/OkrrxLiDR65TGZ6axuLH4J5DfD46HQ/adT0eI85xKieXeO/5Dwvrlfz1f8C6kA377gE4fkUYVd46vyEQPgj3Yg/G6ZIj2AYxXr7EgxTcQ1NrVurVVmRrKkykBCZoCIfXPQroyx+y0Oo5zUuGo/dcxkaEz'; ...
 '0sXqIfxvfUkKC4yxJfjxJ+PYFYcSwcIM/5pzyj0VUYsTYHYp8LZ2TKSC8jjTaB7G96aKaajl3IwW7MJzruA609KyzDB2qXfi5uxY1xdKvObJPKnI7Fgd0qh1B3/hytM7lMzsHVCkrsF0YNDWBu/FN2Y9yx6wtL0q'; ...
 '8mXI5Md2fOsYnu3blr8a6fnRSJykeHmTH+L50ZplnHDiX0Va84S3BjQLVd5geQe5nmxV2yFz70mDxBpyL3sh+5AZz3a9T/h0QiN6uuhWsl1E5K5aJQXNMwzjYBrzjXr0SRf9e2sjLqMhDoJ0yzbOzgIsp7BtVRXz'; ...
 'INCqs53AJ2f6n5fxGQduHURGVJ8+FbiInKQ3UCiio03zXOou6DUXXlCWuz0TXtmeqee1wZzqhfOHND8qd/q1kt2aYO+FhO5lh0Z1wWozrohjNywMRGUGL/vc4PVZw52xmz7XdDQ2G2kLM1ZYG+PND7Ww2L6W4B7e'; ...
 '86b7vn3KUaoBG6e/Bku4V4Ejnrq+gN78qbHu+E26SA4LV8QBmz5giWebrTP38Wv/leGjzmr/mI39nyxee7IDeLN3fEe+UrP75NreJe/z+sszLNkSAgcf8tR/up7E8qtLS+/Kz8sFz7LiQLswt4+1xnCSSpa9LLou'; ...
 'jwS9wPO/rf0Tnga3ZX5WPfq8q4Q1qUv+7V6aPT3xPVxmvVU/ymtXPr3TnAQd7LvmUjJ0IFebT+9/cUf35w4pPpVzaQTSTrN60l6pGQyg0uf3ai+R8BG5SCxFnCMK+s/PWLHk02c23x+sZDKSW3S3MqjNuVHLM4zH'; ...
 '/Mu/EKVZ4nQf67sh+a2icC96IROy9xCx2I2esA8/GM0SX12f6wt9BiVlq+JR2Blj4Mj9LswAjDcgdj5OCkW11uxB+d5a8XZ/R4/bkv2IjUKgXKz6m5W1SRPiqp5d3QapBBten6XYumyAtg9PhjSiYIrGdOo3KV3S'; ...
 'BHve1hx8oKoJWXcWfyS7IMoCct+4E2hM2o+G9nX/yAIF3Dz73vb4obWCxk8kKMHDybCbGyAZG+bA3SFkG6Se5/55BYrQDBDWthIwhhT2ru+JVtgwmRvkCLvRhFtD+DcTWQTnY88W7+1DjolzzcoUDap6rn1ayCKg'; ...
 'WCBYD/1SDEr3pMZzwxAK8fmQc12u5A2+3F6c93EDK7EZkvXGp5ByUe9zXIzSR7ga3ZK+crWHQrqvdllAVBQVbIqpuVlrilwYxVDcei9AFgjAUhR4o4I4v3C0Wv5FF46V6mHdwjwDRX2W09gWjd6/1IQQOxrSLMz4'; ...
 'itd5Px9a4Fr6tVlrykNa22QGPL6ineM74PneJYEywtubW2VUdtt3HnRI+UYguXL4YqW46pM+/8GVij0c289KAJiyrux1yYp4PnAYyReXcIVE02B43aDuLV8Cq/mGqHnNJUjT9Ie0YYl/dzjftZwTvZTVc/35/lqP'; ...
 'vXWa5eZFdXxfNcH5i7uTFWHBK2XIt+sb7Av6/4eQ/LoaPjgksAcgY8Elk39YSRjfwExkq5UYQB5S2zY/7l5eN/B38jddM8FyaQonz0fJRPxSDV0gKx/V51gyIi1qEk1+geAYLUaTocEvEuRUiyCTHJ7L/K8ppq4u'; ...
 'KeblxGu/0/v/EFLP8x4UQUlBNvKWSdBoQs47V5Sd89EPD8f7QzsH+F048A5HpC2OkoEAbYckaYoWHG6p4CrEDDqYtpIzmSa1YW1ZNL69bgkcw5FpR7P59hTxFmFrKjgGxJnhmo7KCixg49z9zwcI1OglfDAIL+/O'; ...
 'Oe9mYXtKbrOV6X6L0l9YaCt82/okY1Mz7+9OH1cbOHxQpfuq1cH6n3SlqmzbIrZJt5kMugkx7t19uSP+B4IC37hTsdmnyAcBGz8ThuDkvaZjGKkyEBfAZxHEBQKONGcqJCDNn3n+2P4twhP7NmFjXwj6I8G+VMKl'; ...
 'QfLrB7azqxlb9FxUu3qMgc5OplwVo5xysVZ0FDbesCk2mjMhQmT7puisjqQZQxmEwvAkhjMhmwYP8NCEaj8kIBKNDyINKzvKtEnkalgnLNNR5YKDPZDFlHfj96Vi3f48As8YJbteMw+tr2MVBDFt//skzAHIPS4W'; ...
 'Q+EpgefsVh2iD9lXCh5GZ3f46ZYg5B7SSZG4lD/HByXuK1lOW5HKvW9b+uJsMs8Q2UBRox0KzdEgxNFz1/DAMvvgWZGre4cZ2W56nC1BOD7Y9dOchpzZD9ZXoN/AN+hU/S95b9fxs38rb3suxo5c6kqSWue5vWM+'; ...
 'eQ7B+LPK0a/abStgxjOl05knjl/5bf4i3AbNxjatMUrl0w7xqpoKxy3EufLlDvJ/9Cdu84VCudanA0phXUvnyWoaO3jW3/3ukEOKKlnmaarwqWfh4suRXGgs43+W11vAnC2iAqwKU4FhdcCXIZ0DGbqVZCzEHz0u'; ...
 's9Z9vBjzYX5FdX5kGSZkedFY+SLL4Zq3QIowJv0YKr4Vihq4ECzj80yYSnofKFDp4SgEZmjw5lr2gHfAwJPQn+Qz1s85Wk2lrfaP2Jm/LIDir9q83rOaHuewhJM9UaImP6cJR47bnKgs96O/4vH27irZbPCDv3Zc'; ...
 'lEpTq02bfPNCtDg8CdnrLnR/M727UXN8/q1qrK8PXk/era9qgVFxJL0QM0yPeuziHriZlYHiNvPigLmo3yhZLa0wmng7crYb0Kh4xRSs0m4AtRAq01eMobjf/hC/8+jpk8u5BHOo+5CNUJ3fYbkx+KqAnP0a50CY'; ...
 'PTyBCK1L2dEQindu+3LHRQ49+m39qnrF8qDiumeiY9cEEBIswZhOIUCO/YPevbFS0p/GO5BP6NsHca0W6r+nZhZczOS+Rn7Aenrb2urokxnrdaDlYoP5ScCRW9mztQJ20YLv3HjvLzvjIdpLzcyX/NZ7IMJaSzfj'; ...
 'nwdOS0WVP4IChfZmTJ73CBEPI/jyHRG+dwyaDsUNnsLe/YBqdXzII3FUdsqKyTb+m+V4XCR/SexX9PiilZU+FNPxsedcyLStAxzX5gr52u8MvW1T6qyNqxnXCfYm7e07pzJGBCl/qWpFtfX5YsLftzcYbpPf8c2U'; ...
 '4Ff93V/DkY43ya9zdRHH2rAk1Ph5hpPNVqPLMP3fPz8nVySY+p+D2lGxoX+5Kl9Cr/hnWT0vyCu9KXaz1c+MVZLspUdBtve67y7vQM1P/vB+mI7+jdPWxxGNUagJ5qETgS/Ulh+LKrTF5p/WRwOwhxP9bPVUYpQ5'; ...
 'L/P+Kh/gWrQv2LlkLI0RUe8P+x3/OJ029jYAtEKAI3BXtqeVtuwpeyVX9+rZfC5upV6EifOLdgIZJJ47helC5sqZXemlrWaFDJYhIh10ddlHAUFOSfXnn2z/7jdDGM299nCtZjPc6xZVegRlVoLcuVX7EPmv36co'; ...
 'iUWO9nYm7ovcRDV/nrTh8lfELQQOLFjbNDhLWAyXIfSHbVkxM73MeMd5UXt5OA7e4wLa9m3w5KjrXAZzjEuBcIuTmxHFVMlgY83CinirpwYvPl8sm852BOH0UUnq2Ow4fOlSYNTlvJrrnzdsf74ZTdFQkuDbSVro'; ...
 'y8BaIkA+mVm+uQXLu9IgeAVt5fDI+vTHM4u6QAw4ktM7UQHUjJ80pMdgQRz4ysERlYayWfJeEAtKxRMBlsbK9PAuODLp9Mc65ZlM9haE37qGeRRIi9wM7Hn3MHklo1c72D4CX6/I9o2Ofd6wAgvR95hUitrvDI0i'; ...
 'ZdclWYmf9CdQusUevlaJ0brMH91XHu9h7vj4XnykeyfoyW2uBEYdHQz2KwMW2tN196SM+RwDETJgxBZcIUOMz8ffXT6+7KUMa9udF6M22Zwt7SY2rz/xbS6XsdsgsqsEmyrdy+KyOp2x5BN+GQDP0rdO6f12WDpn'; ...
 'OgluOnfujKXFn7fBRxIPpK2rSy+bILZQmG/zsvZ0FRMX6oBv54d/URMBKT1SXQnAVe8lyCZzsX3a9tchxfKM662wd/6TIv9GwXAd2X+22pZtZEep1dh2v3cCYdK3q6a2isThQc16OdqEsTqcryAmDzdCJ1dut+U8'; ...
 'TbhEetKqZ+DvAcv6vo3uYQfwLLPvFtP7QvMEgfqigijs4oTitHq5ys70hCBfGIUdeZoUG2Q9fb36hwSZyabsc8NkwT8A2qIWf11Jv2wb4V55Cn0qzeDC8KUTv6f/uburfNyfTj5Fc0CdU9y4r/K9UyBikIYKyH/4'; ...
 'HfhevvjsdgIQ7XtOBHT6YgGxQU1QRNk+9sAVlvN+zVyyU7hDPZD/VPI8WaLvqEP8Wt9L4oZvb76PXz6I6PSe37APCTAP+TJ8FCcya42Hh1H/SyxumfrEfeA26ejeMcn/5ZY14/mXZvWOO+27cemV//8hTt1//rdN'; ...
 'BsmtlKL4R7xUdsvBt6DgpTcJP40GFgzt765zJASuKAWFJZq6svVWYYumJ90LXKk65CdkMxkdF7p4bdGpauLRmpRIVI2Qyet5kJA+1TTFECy4al8eqCvTeTbne5P9Oc/7+nA22ti+U4RCjP1dwc/brgnOmwFSRGSd'; ...
 'S3RDck8jJuyADeIEt31bc+Oy+cquVj/jP+HOq5mng++K/WmLZ3aKNxoO3q1I/vD4n18Bglw3W0GImDS6305jTfHowBmj/MhnpkT9OtFc/lYr0ZXlYkfQdctLfsNKQ5IuUxlyfuHABzXrzy9ciJexy7USj7BHQ3v5'; ...
 'Ru4hU3cNbuK4fpEAHwxANKSh/3x8dv4YnkhAumI/ykeG0kfG6QErD15MPisGIKM7CNS2viJW4Cz18pd6BqEJGfAzQkB/qCCx3abQFpWNlGsxAn70WtY0ClZT9MWViKQXNeWFZS33AL9/78BR5POEPBkNGz2eYMj2'; ...
 '48dsRMjIOA7IPIpDOaGhCaNZQF5mW9sXw7a1W8VaqBYxF9d+Q9fSFY1DuwG+MZkIYi/j/Pw6Sv2h/jJcAGl0GhmIjH4y+gQrlqWhquO2xKVWk6MpioIRJK0WAY7tgRIpDv+n5PcpXhGaFGn7DfLdp8gRmOdW9h5b'; ...
 'YgHOtnOAIxUAhmsWvcX213m6PXIpR3Alogx+60qu2KsId2Mor1snHx57AIA8ClDjH/a8ObQtxxxEzzsW18F3DX6fdojREccoAfeHV4ArD9MffHzMbImYa0I88j0kp6UfS7C3A3EuUxGa48brRYnoJ2ZbabwjyHq7'; ...
 'huY+bMKOoBdU9SMuvb5/ATgmVqA7pcOsr0Gc20fRVHhErtynZ+W/eUkqCIWvqVuHRkF9zxKpkeCpKUHBtfKv4CTpw1nmSceyJM89He+BCNUhJs+dBfZahThzYFtV/oYABiKtKWKYmeq2JDyRfuQtQtxBHNJmztnQ'; ...
 'tD1Og0RWHDX0JdlDAw2Eb7n7uqp60C14Tf1DPQIFc7m+eG+PNy6MpF2BlEJPZL/UpCdoWK7DqDDvZEjUKadburbmZyDl8MvU7TsOlFQUpWidypicCVkvQ6eUYi0xxFE9a505IPfc69Wt166H8PXHdjOyQOvJhisW'; ...
 'gZ55LfSCMb8GGxDjR3TZeyMharnw63cNU65nF7HaGPUvo/Cqf1+XTASETe0TbtheexPFvKX2CEq3gYn3kOTRytyn2E9Xnxr/cloRpJeayHR9kY19eISsBJ2oIBlbCu6RL/3d9Ag1sb8xc9w0bF9prfSMHzS3Mumb'; ...
 '81RUi6//57U6lHhj84z3eBrydMupYHtOfxnFpG4Qm3WyyXKdtB/JZ3jSk1BMfv7wYkh/EO/MuWVVLqDw/wU3Hcjia8ZyC7TR7r/HjH+eiTJ/5V9d/OUidLB2c20nXA/ZOgdQrwQ+IxQe9ShuEcioteG1r/YBvOxs'; ...
 'i+Od68D2xRX5N46HDdrOtS707hsHEUq9DrRvE+8k1H17/v7MypWSItBxommbzZUC1Dum6p13cR66uf2J+lx6AVpUpSlx8dsGGCbq2LFfA13eaQbohzqvSdD7VN8W7dRh16z+rPVyy/Pfa1lJBy+hleHprD5MdeSW'; ...
 's2C3fZADPt4d6v7sCPLSxK5MsBaBr3TjZgeo9+mOV390L9ty+pTW31hK2/FT8val6J/jY/dD0JHGjPQbf7cFxdB149um5Sy69cRrSeEvFq8nutLFpyTte/WtppRNF39hXnnnRBcxbfwG65+OSuGRtPHRu/ckrbs2'; ...
 'hjb+6ss7JiW+jwBdvKZi/rzEWTa0+xde4D0sSKyn3f8pP5tD9eMn0e4/3+2PhJPyWpQu/nmFbWVW5e+04z//750jWis2aQZ6n8Zw1LqEvU9v+un6sreyH1HOxpP3b1u3oM6f/M2ka/SntMeDqKd092eC3ma3P+AG'; ...
 'Q2BMuL+tx1RrYBO4ZPeE03NA5pPWYlGlExiqHZWo/7Op7+vU+JiETk8GP3TGKXdZTPXC8qso3XnbO85/crDXHTWxz5L3QTrxLHrksW3StDLadbQi6eyKFzs6aOMbq6NLGsrSaK+DtBm56rXTC2njv/tjSjhbsI32'; ...
 'OorB6+gRkxlX224j7O0bphZ353yvoRtPbMGy/HtdlrT3pdRZpWvitp+nvY6TF4ac42z+gjbe/3K1Z6vCiDaet8dq92OTE7Tnk3f4z+E9l6jy/vPsB5eP9T/jyu6S5/43NeDHtUvFUGYpeLj0bOI3Bx+A/uxsvvsG'; ...
 'Nn14H5jv4ZblW9aCin86OC5/fR8IO1NFCKcMvDI67Rb4tIx2neUnX3xwCXixlnXMLQ781Z31upmJDrfzYRXmQ7Ku6iDWt5+JJVvnClj92TnV1YzY27CetcvcoijxtISVmiUvXD1nA2vien7AQgbMstob1Wm/F6Zd'; ...
 'D2ZGMlNHTWay6ZxzjIbw904reudk2doWC5HInyysIAsysqCKIwme5DsSsl2YmCSsIpsFkoVo0qmE9i+1QqXU9xOmiFSq3LBDOb0Oe95KqP9xws50qeOcpW1lGasLHQPbwIOZs3O7lqSCcF7u6sb0W+jafb6ueTlb'; ...
 '0Gs3G2fXhf8L/XLGtiZr5ii2fLnvQtP1DajlUb+YE8btIDHo+0me9mmoR9WOtAk/z2K/uVWypbC7GzxIeYg2JaPoZLNJC43Mq1BvWdyde09LwauM+7nVOZmg4fns82YWbegcl8t7Nl/TgGlRnyvSn0KaHaY2Qb4p'; ...
 'eejdjWEuPL8OcKrG+IuZdZ/r6qjdEM89CT2WfxG4fiV+FSngKLEqForw6ZFD4GAJouWFSpXuyEd7jSXGlU7+vtG9lzQCuuec65O50ZlNh0Cc8w8vjh1IA23sl6fXHsmiXc+m7mrhXUybTrset/IufrKrpei9c87B'; ...
 'rEcm9NeecxI45yHmizkuYwkQIpNIxEqxTMrt+RCCkS5HXGPEylVhMoWKovORSUVkO3fd2fpyhSzCRwYLIaFCJkVWwaGIKpYPC8WR2MKVaG9QVIP6/jOOFLcZLuv6FCDaoOVKmVhIO29TUzC6RTvP+Fia8J7TxvdQ'; ...
 'DW18qI7KaeN7nr9Wh385cmj5Q9TYuwz997Pe1JME8jBEgXCk2IRh56S6LKDoICRGpYCVFLhujv2ClSo4RKI3loWGKhEVxTJYJowleSPBqdqebzsUrQqRYqnfWysLVvrAEcFCmNrRe9qeWkrR9nRE0eId9dZiPj0Q'; ...
 'EdSLdD6p2r4+TBE+uWLy/glLRRJklQcfidIt6l5Kf0Qhlgl7WXpJ5ZG9x/Rjfff8PwAAAP//3FkNVBNXFn5JAEFBokutP1gRsUq3WOi6KhR8A+EnFALyowu2igMZIBKSEAICi0dQaN0tPWC77pFihVboii5H1yNI'; ...
 'kfJSUY8/pUXcuhXRw0+tqEXUgtZqZWfCDIQhEhgs7enlvLzcN/N97859977cN5gBAMzJZsEHOjGldZ5eo4RPf5tKNmeymU0AjjdO3Ao9nBkYGWdBj39QSMmn8Newd6JwwACO7R+TYTgTwDcxFxrD8YfhyD8+t/l4'; ...
 'fOPzTbSdhvy5eBT+NIRz54gDE4zbDMabT4W6fFrBG8TzjeBNyXUU0DrFJVeCeBnYpKAv6+wRj2CPAAy3ZybZ9j788djton9j/aN3ENNz5duZj27VydoYPsj0XPl2iwJCyiw6seY3/pg548gFVP/mgYBdwBrj6n9r'; ...
 'mWOuLP4Qehbr93v0d79EYveaJNHCiMtw/vt5u3M92oft/8b4+OQIj8fjHJcjrfsds6fnDXsfo/LGmtb/SbYEmUIKBiWGUGgI9YAaCoaIClfjickDaiqh1shiCGZAPPTm6KGqMjpZg8fIiSA8kSDVREITrxycOUaZ'; ...
 'qFIqyMn9FVIiDfTnL6bnJxPWczF5zzyXkNYJuVymSlbKGGpj/qbwAjDc36c/jRU4HT4Ds6sbIvPf8YZZUfXv/dTnpPN32gh8AgN81PzBO+pwyQVP5PrdFIngSRnKicp2VP3YjYoqNvKWms+BUjx4E6Uffywq4T0p'; ...
 'g6pdlRV9fd2o3H+aZ22bDfKdl2EHezx1cVcAxrZPmtI61eNp/evF1S/bP349I3J5L8xEbh//5NkL+976aNlaNAUzlg+AxcfY/UvieKPAGYorfZyQ/EaA0cWjEAyNR6olyxRxciJqICy5/L4ydZyx+X/JfNhagq6W'; ...
 '2HdAu+bqrQtkfG3bDKd5RcCFcz40pNhO6kgIgZeXv9ByrKYb7vd0bDfbrYVTr/W0OYsJKNgpbZi9W4vyu17zriSvgy/P1T7o64b10m1pqVl+6JXn+eWbX4tFv3Y+mL5cGTbN1RTLUyw4T2CmmJ1loizld54P8eC3'; ...
 'kQ9jrd+BTT8uSw83Tc83/b0JkIiCw3j0PckaNWnx8PiwYs1nxpqP0un64Yq+LcwzUXyrRrCffW6h4s2ObF9uiPcICb4H7/RR0s30SL+OW8wfWz5MonUXsuExGlkqAcKddVeT+jtFiq6TanRdOKErGZJ89CuHiT6H'; ...
 'M37git/fapG0sGONliu+jK5bn8m5hwOelCpfp9iV48AH7qo+V6erH0fAzzSA15LNI2RpqY9dB9yzPdO+akUdUq28P1dQ/BJW4PvzXI+/VcD2yrycyPpLqDhwfsiOPxehXb65+55v42t93Ga/m+N+ETl0n1Vt9ruP'; ...
 'TpzuXNSR0IiyHLbcmMU3x1S+QUus1l1HM4qC08os7sJ3Ikpmi533IO9L2/b84bMXscdnzm4+9ugRbCq8gG78A6E5wtlLBDaX0MPwN9Xbv22At1YHODpUfAJnfvFGyOHp3cjRo+btv57QQrvUNeri74B2m9XciKDC'; ...
 '/jwxh2PLE2acinONTFfGkoUrWTCnach9AtekkL8kuEollxFSEK+U67KDGmfqBy7rtPRPpLzvqouzVW7czscUhqzpcUDbUWI/Np7naH0V+aEhFMkypSII6IsnMCDRhgbleLJm+KByk96Zg5Z4Q3DSm3FEMvvOcDxd'; ...
 'rmQRKMhjBvtGoJLjCvYYUCjVibicNRhDHW1iyYUMwxNVckLqjWtwEEcoyWOLOn3InTj1exbmHUqkyijH0HA8Wk54Ulckg+cc3aCYjgtGuMaF+EpjW2/yI93+sW8EPNWz6xaqXrvyg2i/o+N15HG0xsqn5yZi7NmX'; ...
 'cLpLkne1zvpdf+Gq9Z1Q69SyV/aVEus9sPX6kpwIbURX7sK0kk5UWZvywTrHbFSb5eeaPlOkbZdkV+V+naRVSUpn/X2zWvvS2dvfvtXWDWscGpvlwgwkfVjaucP2dd1+G2HEXvbzLqbsFR8pPJ6fhZm8rP7adkUp'; ...
 'Nv2j2G9Ek75H4R+6mce2XIRr9uZp69tPYRPBP5K/rQ3wU/7OyNe4ZB68AXc8l9b6RNELbZwa0TkxD6s7GAZn8e2w5jL3vvK8x/AB36u1PEmABUd81rlRZY/ZBm6RVUxej7lvidtQfOM9+NWspIOS+hNQbXllb4fl'; ...
 'fRj4uWBO1eRFGB5X9J/W6uWYzZSNPdtP/AVzf1y9PnLt25z9wdjL2HUoYJH8QPO/4OmCgpR1fWcG5qX4W3mD/DwWP09vDkrGa8/T/MesH1d+Y/5n4oJd9xqrOyl+qu5l1o+JK67vgdjrz8Qn1+c2Fj/6cW/Of3br'; ...
 'zL6fvc6l1++KennnkUPOgkNHwnuRWO0yP37nA3j8pMolIedVo+v8NH5mnU/59HqAZfdQwLKTyDz6e3g+TOj+ys25mFdeU1VLRotRfz6Nn8mTL6x8lAujbyNhQWCiw6m76L+rs+1tbzXD1ArR51cF/+PMz+Tf2qnp'; ...
 'AUdrGmFGoOLmHdAES+4WXArez9emHo1scr4POPuHiYdPjvc0hZ68BqdcDJjndbkdHf7BLCzTqg+dSZX2uF7j6fbxgjHmPaZnz2jfX4g8vQJ9olyiiGfC82pU/Dh5vIK9I6PC/QPDx8AzmcUzecCeQaLR8FiyeCjd'; ...
 'LzR4dZB3lI6O4XHWW5exnP+oOi9RKaVcTWh01eJgbcSuUwzZZwaG2kfpIp+gcJ9Qjud1et4NI+AEelhKLOh5HPwPF7u9cAhJGqY3ea89iTJWLhXXZHaj2zZOluYltWiqtQf+TddF6Pdz1ILF5V1oIufh+v9YMMZz'; ...
 'vRWtU+W5Jl3FpBDrLX8I0JM4tTJFIfXsfwlAKf8HAAD//+xZe1gTVxYPIKgfVGRlS3UVX1RRQUGQj8qa4RUEN+ER2PqoVibJELOEDJ0kSvCxGIu7Xdf1sSLig64iFGX9KEVbpJiJUvFVRWGNlIeLii9AVlcasKDu'; ...
 'TJhJhoEsetev/rPn+27uOSfnd+69555778xchWQZh0mjiBJIFAeijCDKMEpvT8k2FG9D6UdTclhIKJ9H4SMZeAcW3o7C0viRRHmPKPppczvrP82BPH47BlNUNeHDXO5Oe2ejZzDpL20If3Ysf2T7V36sse+Ob4Ya'; ...
 'KuzGyLfpoadT7y33brqJ03K95MWWWctKoZbtH5Tn9Ohx+n9aNoavPTTmV7cgsn0fRvsjbQfGgzkeW4KzoeLAxLH7PRiOA4hbP0jcB5s3N9a8kXIoTxgdn8CLil4ZGcMPX5nAEwqiokP4Jn9LXC3+bIfohz3RohMl'; ...
 'dxM/oT4cM4ksLCeEwacyeZjBY0weViEUL/C36AUM/wKGvUChNvNhCos+PAVOM/O+FiFMwUct9pEymuf5WrC8uQzej8EzBpOqlJl7JIVTUmCLXgArk008higRbDUSy+BDGHy02sILyVFTvA/lJwHGpIiKbNffMnie'; ...
 'v6UTgnliBo8xeAVTjzF4hUAmMfNCWMLsZ5yakJViWE7HP5X6nySRWiaXCJQmXo5KheiaPj17/xgqf0dS+uqxnxQLKr8zrbdJNtbx7oPgHxMlvlmmdQo0Qt9+iQpCJEbos9iCcXP+aIQ86uJds3KM0JPDfE34ViNk'; ...
 'za5wvcDz+31GKM9m58ILe6zbgfqzn3xj/5HrBmhFwBSXDRcMUE7dx/Co8wboh2ik2YFRf984fL8jUZdO8FM/umyAfJ/9+7L3FQMUmrVE215tgBIOzB+R1GgwxYnc+P5bnNj74lV6ERNUc3XG/U+aDuocheWodvrX'; ...
 'uoxMh5MGT50u/Mm4mV5fl+is2SV0xi73Sq7UKdIPHrNJrh5gp8bCRYlTcV2ObWPVTvyqDonz/aLEttGqnbjhTMTT1hrdtCOnTsbn39Gt8OnpbXG4qFOe7U1feu6iLuBQ0LDWwEu6l8mtc9xiL+ngwhcOiRrC37b9'; ...
 's4ozGnWVl3ObE5806aSOt8/H9jTpfsqFJhXNuKkrTD7/SPDnm+Z2BRs1s7PbovAw+6AFUf8U41sf7nW7JVDhnxX1uJcv3Ii/LbsTFeq9K2a8udo8wfqaIo+yMNz52qMN6379MT5JO7H3dIsCP3q0clvDovS3Zlfu'; ...
 'cbVePvrN1eQ6SORYXwcOg+wX5O6JOTXl3XEyQukVw97b8uwoND7rS6WmQwLl70SPR8Vk42X3Gzve3eQFSQ9HROYsczKtN/0Q7bDX23bOQHLgdSZeSTDoEpbvdrvvl8bdEtGyK/PuYu4gpia6+thxPdcvg8qXENya'; ...
 'HU0v0XMG74I0Kt7zB9iDxssaDY9bevOouopbG+x699uujeZxvOl2aGrIOssNcHeEYqoCXtp9dJoLet4EuP+j9GJrezAoPqps7l+9208C40O/eVb+t8Z4YHzd7+rzZysfQ6B41w0+XmeazwLjfRYtDfx8cy0wfmJK'; ...
 'gWx+lTPw+GedKNR7KdpwUPy49MS2iDlPgfsfOBOPWJlzHBi/9sOC+dzkLmB89x9c4FNhTvqh3rdIHHtfIt+32q/rgkKwHXh4oSjPJfYD/YbqS9W1IX560P7Q+yno8xtNz488qRGIOJBTcuzk8IljoQmLAzaPKZoB'; ...
 'Fdxur5TWzYPett2bIjJOsRzr75XsONnSukGI7Rdk/jZheRm3L/Y9V4Lk06zJy0pvVF7X0c8hzPMZpD/Sioogh9xTwPu7b/Xwfb953gCMj/zu07/s0oLvb4kNQRlcryfA+FvjZauxKjHw+nah9vfgbHnWMe95wYcj'; ...
 'A2tnw/7A++2SjtLmPSV2IcD4F1O4m17mArd/at/l4cV3lgLjO36hf3TbF/y8XK0PfnD2+WFgvL9ryczir/YD44tyssumHNq/4P/vx6/+fgwSJ5fsON+1eVruFnjiqu3ntdzsgp9cj9/Tcv3XtSzh/6jlCh6+xLta'; ...
 'tVxrdnPOdjt6dmm5B3wDxAc7rduB+ns8LVTz1XQxt+XDB8Z1E8TcNvdrmyPHi7lnOkRBoYx68vZzfhFELQniJs2bLOa6LdidmEzULenFY29PEXO7X2TaL/UWA++PD3rIA7NmwPfRV/leScbe9H7g9nrfF9+h5CNE'; ...
 '0XAYFMsUFjIFlCmo0hlCJPMfOdNulYwhxDPNFjOFNYyvi5xUGFMpze2swtRKVSiqVkjMOnK8dRzrcfolZ2CcC4mSv+3SaF+0A2pb8k1v6sPT0DW73HGdydfwrS7rWpOy8qE7qSnCNQtaoa35bh3dhUb8C9GinbUn'; ...
 'qvGMHyIq/15xD7rk3rWrs/QafvrKqBLnsdODez4/XozucNI3XJi3oebII/zU+4c1zqq70KLI/LbMx3ehEnlg+VOP89BcD8mKG7+/hx81xvUGjqyFfOyT58TkNUEx9Sff5f+pHqqzSe+EFrwfHD3eYcSxqfNN55Sn'; ...
 '7evNJ60n8y+F0i+iaikGr5apNJwUfp8shkVyhOAlSpXp0y1Ra+i4guRvr+l578GQzzvW7itW7BKsKXi4G0oPPNR1YEcu9K/g7qKP9hSCvw9ltsWV5U4FPt/a48rcM9tOA61HW87Pe19B4wJfM19cKZlMADEql8uU'; ...
 'MlQhQCX092lTjoSkyZTxq1BMxdLxUYWUaReGKFQIFoGhKXwUlnAkGKpA4uEkRKURwhKZmly4cuIPlsrU72DGeAe7Z3Fm9Hs0JZvaXIkQnU5VojIJcN7uzSHpAnCeCck0iQN/DuqjZmB8kokMwPi+8ffdy3UPf738'; ...
 'offYK8RPiiVtLNSXBKmrEAzhKcgJI+87TFnA0nGQNBUGK1lw0xzHiJQqWCw3G6NJSUpExbIUoRINwxsDztZKMfIYYWlViIJM/f5aVKTkwykiCcxuaIC2by9lafsaYmmphvprSZ/hiJTTj0w+2do+n/0vmGmfAhnz'; ...
 '/IQVUjkSHy5EVpsWdT9lLILJUEk/yyhFqrp/TF/l3pr+5kjSaEoO40Un8IQD97FXueel2/25cDb/I26w9fYfAAAA//9jZWBg4ABiRiQMApxQ8VkzQWCnPR+QbQDEbFBxTiaIOlYc+pmALBB7KOhjwKKPjQFVHwuG'; ...
 'PhYGJhYOAUL6mDD0ASETefYxMhG2j97uxBaeGkSEJzZ9NmTqY6CzvlqoPgsS9KHmp5ng/GTBiNDPREA/KzAemaF8kFk5+QwZmQzleVBpsHs88LiHmQHTPRJA3Paad3mr/LkDENEP+2E0ueYZcVXq2BpccICaYw+j'; ...
 'yTWPYbMMs5bbYgeumXN8u3e+22+mr5kcKPDRntzw38jw+/HrE2v2UyP+hmV4g0Gkw6dLvkkCEbftFSf3zGm1fYRR/hMyjwkowsjISHa6xBfvH9hw5xv0cgyUb/ih/GlAnJ2Zl8KAAMmpeSWpRXBuEAMKKEgsSswt'; ...
 'hnPLUotKMpNTYQIeqIqTULn5ScUlick5qX6JualAbm5qSUY+wubk/NyC/Dyg5Z55KakVDJD864AUTixo/oLle5i/BKD81JyczILi/EyY0YTCG6SfmQEzvE/sTGPW3XTSvnHH2cj+bhf7hvjDk37913UAmVeBxzxm'; ...
 'LOaB7PefuC/R97Ljfstn3L7M/5bub4lv1Cz48X7/7LVZjCYc0vYpif7lIP6hP84LGP8ttS+YsXXt///v96/0FHTc81Bkv5t8lYL9F0dwfE9gIK2cZIXyQXRiBSS+yA2XjkVeVZHmX+1r9lst+uX41f5/20KzqP3c'; ...
 'DoTyAwOaeTB301IfIxH6sKUrZH0CQFYqA3HpUYABNT2CcHFmXnpOajw8WZJTv8LacYTsp2V+aFqw/94Cpcf2Crd2NClnMh14KKYrP5vBkOz8cLZUhv1xdqD9bXO5O7t3vbdf5aj5iG3OAXu+p18eGnik2jNPTTkr'; ...
 'NefA/v631i5bgfIM507v+f7/vf3hlOaKsgb3/friTCtrrdP2D3R+YNXZGixoyerQk6d8MdWB1UGBJzezdJjnhwyGwZEfSG2/M4hA9DUg6RNEChsIzcLg6+wfzAhVU1xSBHQxZvrgRbOPDc0+EB/afriL7BZYHgWZ'; ...
 'F4DH/ej9FpA+BSC+wVj1xd5W1eG7SeHV+L6r+xfYb7eyC3lrj9yO02AiLT+wQ/mGQJyYXJJZlsoQYgCWLYRQeaVgKqUETIWkgpsMha7ILQdK+qfktDth4UCufj8ZNo61ylYHyNVv2CuXPOloH9n2o/R7yNDvHXVx'; ...
 'tXmPCtn2M8g4qj6N/AFOLx/w6JfAov8AEKe1n1ebrPx0/y8XBxvd10/2d1wPTjv7XNOhnOPNghtzLtm38X39K3rn4f7LX+vk3AKL7QXX9FoUyrIdCGtNkN4899/+yaJOt1L4P9s/LsgNKrd9Zd+7VPzdjxXf9i9P'; ...
 '8pp0eev5/Q033Q6v2fPM/rTc9ylfNl/cf/Ac30Z+SXWH3/O3rM+fyHPg9knTuksr3+7fq7qkkr/kqb2Ct1xX5run9tu5erkWKp2w/5t633Bt7bP9q74F/rHgvGxvwJqt77/4rr3/rZ1iPl237AEnYSGRDwAAADAA'; ...
 'AAB4nONjYGBwAGI2IOaA0iDACuUzImEeIE5LzMwpLUp1zi/NKwGpYwLK8AJpAHlBBYAPAAAAlwEAAHic7VYxT8JAFP56tFBEi/4IJxdH1gpUMQIKJnRrGIghMYSgA26O/gxHR0d/hj+B0ZHR0XftlR4XrlQTB5K+'; ...
 '5N2779337r5rrslzAHxWgCJFm7yMyCyBDfLXShS5MYFhtNocO3yQ6tmG+tijvBmuGYLTrnf78T4fe8k+R4JvrKIZcjk+IPfG96PBbDidjmZBIOrnUn1yXoQdRQfHp0x/b34Rmc/EYIp5jdwnX5IviPQl+ZJ8OHnC'; ...
 'w+NsPLmD1tiGnPq9jBRnCi4o2FSwpeCigksKtvXSV/rS5kyTL2jypiZvafJFTb6kyduafBl647xviexI8R3J+6lKWuP3dyidw9/ss4Tjb2Mo8UTEa7jkTfQQ0KyDc1wRCtBHg8YGWrTSRB23hM5wQ2MPXQxC1KWX'; ...
 'GRCjA484LtW0KMvrc9257uy637boriq65xl0H/9ZtxcqdYkXhGuXYj2yXf7Oue5c92//R7W/kXsBCH4N6X0Z1vYx/7V+f4veVd8l1e/afV+Q3kf7WH9Hfrhh0kdfbDk/ax/N7QftwKMhUEsBAhQDFAAAAAgAL5OB'; ...
 'Xe5m/GzFJAAA0CQAACcAAAAAAAAAAAAAAIABAAAAAFpfUExVU19GVUxMX0FMTDE3MS9GQUlMVVJFX0NPTlRFWFRTLm1hdFBLAQIUAxQAAAAIAC+TgV2yjCfWGJ4AADKeAAApAAAAAAAAAAAAAACAAQolAABaX1BM'; ...
 'VVNfRlVMTF9DT01CSU5FRC9GQUlMVVJFX0NPTlRFWFRTLm1hdFBLBQYAAAAAAgACAKwAAABpwwAAAAA='; ...
};
raw=matlab.net.base64decode([chunks{:}]);
assert(numel(raw)==50219,'REV179:EmbeddedLength');
assert(strcmp(bytesHash179(raw),'446fe5827b2575cec8dde05d71e96b48cdd0a2c03224d1820077894312037539'),'REV179:EmbeddedHash');
paths{2}=fullfile(folder,names{2});
writeBytes179(paths{2},raw);
% Exact source MAT members only, embedded subset archive 3.
chunks={ ...
 'UEsDBBQAAAAIAC+TgV03r3R3bRIAAHQSAAAoAAAAV0FZUE9JTlRfM0RfR0VPX0dPVi9GQUlMVVJFX0NPTlRFWFRTLm1hdI2Y5zcbDsOGlRqhrdqzpPbegtjUrFnU3qtm7BGzdmPVrlaDtioofnYpiRoxSqm9V+yY'; ...
 'RYwYz/M77znveT++9zn3ub9c9z9w6aua6qmqAaVFxID6qqbCbh7erkJAI2/HIDdIgA8YaKRurmMAkhICqge4Oga5ugAhvmCg+X/3maszECgBFJMAS0uBJaSAEmISIOD/MyJUBP+Tezr6lP8dnv82rAjj7ODwD4ET'; ...
 'CLgZOwbsJN+Q7BLnjCd9u5kAG3kPIMERSN4nlvqXVn38Lz1kQWFBY04Pd4j7y+f0JaUxBZGYX08O05jNlldBILj6sSbGDMliCZHrGtR2yJKS6KBeYtQZcZMwcSUiEgZMtPL/FBQcHCpo2EuOWGko+9Xdd/XK1V2N'; ...
 'p/AJUf9M9MEl8oPc+ZDcneJ5UeDhAgsLWdxY5NN+1hiDThYKZo5HZYbNb8JStbjGXOiYEW+9RqXSmet/ulLw4dw4ZygHZklaeZekqJl0+zXUY99axb/KnnycwJf3AsBMys33xb8nQs2Abxcdn4YpzJSAJ9rZWcSO'; ...
 'm0Le/TNSpAyK6dvBJ6SThz4cw/tHXc34LU2cF6wqM5vW5POtq6Xo3r4FwKS5czk8h1PVNAQqP1HQ6BVi/tB+9mxz48oWMRslWE/ZI9bQ5tdYF3UYpBNg4igDaCB0Od/00TC97s99IZWR+eqxdpqAC0Iz71b5fYqN'; ...
 'kAbnxeorWAJZ2hLrm7xPtz0s9yp1jHqYEn9etQHfeNjKNogoNCyEMDzGXXLONByDMtxQ9BA2ZJHMI1bZjKzo2Flp2LUI6KKkHWV7dsE72nRwaWboRcAesKKGlWd3HLEOqEcGmsQFhrOEDjxXa5JfrsLe/x3Y6Do7'; ...
 'PP2SPfx+IxHFb2tRu1R91hQl8dU+5d3d4Fm+6D9b0k8gxrMPBW1ZM38Srm5BFB/s9CETRO1mVscf7soYeprM7V/b+gdqdjZJvP5BCGnlPdCI+Dt7pFAM/gVv3/GbyEsbdDMGeveOaNdGIuJab1PzDYVFCV8MfOsg'; ...
 'xTURnI94W4Tuy/1zMpTKCxUSXoFP1LR/4cUdMYhXtu8N2x2Zl8lTgy2qGEdyTsur5T6RLx49RCBgulu1rST9x0F4Mq/1qBz9rPntLbkidlaa6HY8tf/TE9WVbs6VD4WdLb0sTOYSxfcNjshkMXorsivpcIZ6kXe/'; ...
 'IxrbX2Cr92SGiFLXcioUTFNts9W9hBxGdmfmnsyBvN0xgAJhbpvq+VUIqnngY5krzHDKEld2lSEwGSWEtbA+9HydOOUbfHpL2wcQO605nNx9WPEZHSgbWR+9NRVhA7YKoLeO4dxc28MqWmCHIZKcSjdMQn6oiRJ+'; ...
 'UHzhWs7lXAu1bbTrfPAee37oo+IaBw9ruOXv/uurCG9Mx279Xht/28X9THF7sV72ZkAUBQxZjWTfZn9MTYuhi2/nMFDhi3HVW1972y++YjHmJ/TwlvG1HUnf+yT1U4bEZE3ApThYlrrvNfVIgVxy2vT5m5MUPSot'; ...
 '1iqjdBEjNET2JsJzUDnwfcwzZTFtRiZaJZdDQLqNlilq6JR1/EYLH60J2R8Aeb8fsY5Yi2lL9i9vvRw68yFFkbIF29G7iSqLcsg5D4yzXCn5C018ETRO4aKCsecPxFsxPntap5sllHnC4MHFj0DS6EfdvQgvq4FY'; ...
 'RxULyX49boxdvWm6g8I6AsXYfgFCYhvyr3uv/OHVvigdFuLM6AMONAT5FomdanvhsNp2ZVk/Q52GWvSL4BnpG1XmX6ip4FMgXNIStY8eC5o7gu+F2s8sIpXqM42VLEerJs8t9kHvU35UtOuXbqRvk95PpODkiKen'; ...
 'cI5TV78Qv5ijFaK/St4++jqfXs02cLMtfkuzAmBKgaqX2jnmmrKVHgkIKAfVcmqv+ORS8F0QwpAqcO8VIv6Cx8gHOpJHdmiDEoVnjhOU+W8j3xb8Ab0SSSzWWuXPMa7kJsnsSdFLYtwgfPYRgTFDMJuVlfzia1dO'; ...
 'ZOBhufRzmoIumWTSvEH08PlXUfwFGSj1z28nOCBTuqr42osEzI3DWlWo3Ve6s2Qrix0HwuyF1b64XOelHOvSfRDKQgOSfKNfJMraZIG53KEjHCPJp4d0i0sDCTe27YpaBq4WcoErgm+q5VoWZMWm68aau/KI2Pee'; ...
 '8IX7/noN8ZPbwMjPHPlBfclDVW+fPWofBbVAQ7FHUL3j/pODdHf2ZtHzA5LQst+T7pvB8UU5Zu4Z0JD4IXvCjEiNcLhAUHV7hrLM8jdjaOTMQ91v1kpt5hJBdkgvUEDkNt5RuDXMf+62pO572Fq4XbY9NqzWpCWs'; ...
 '9/mQLZgcflSvS1xDz0EhVmSXukn4K6LLeWnL41G1tNpvCmh81HwkOQnkCOpSUP8PPNpOoxLzyaVcdckPOo6jh+2Znx0fyJrnghTDejgPe3diDJiPOvpJ8L56BmDrERIvFrUiaH7Dzy/z1jwbWnWqduN/hgyrnx6d'; ...
 '6+NCQ27A/YE6dbXvCyT6A4PmInE56SMPMU+aKb7j1HMo36UPRoyQJsVXId9Iw+LrHFYtG9IOsXQrwTtZ53jzqGxM+NU+WJEvqPsbs3la1e5p3ybbXRjSS0WW5C6gOdIv4AGu7bT/jt/uTGcCb/XqAso78m4Cyhui'; ...
 '9RfORMtTJdfqxPt9sBZu3KhBvkvts18EpXT8ozwvGr3J29keOJTqluQfjNWVH5Q9Dc6j7NCm07Eu8E1lXG+FzEzgy9NeLm1koEU9+yCrhUaTxl73QkcyAiWioobude9kNT493xH3RjMP2TO4u6fdwj3akz4nfljP'; ...
 'uTWZ7/1FIzwAPluR7FaIxvprD2KfSyk3QHi+I9sObh/1CSp8Xc7Zbo+rLmgOvCmcE/W2pO1Y/Ezl5pkpy31B+/GtRDPqUv135s0LQTTO48yR9GoVH1sRpanjEF28/wSNu6EqDmse9nfYi5nFeOF27lw8CufmQ8A9'; ...
 'ppANCTYUQmZ6WvyODHO5VeO0NQ2wYpxfnr0KGVaHMIQ14mkdtZYLUvCm3fdfSip30F8/7bue6FCRsbB2N7sz6FDEhGXj+cdPmHRQbHsQ6h61TrB/IcVyuICf1e3PqYHkZSL8D+hur8/JT+xUhNmnu2I9lOgYxllz'; ...
 'UO/xkwKdpTn1RWv34X22s5iM1V1tsP3CPwzSkkXyiGVXntsFg6vsE5lkTTQeajs/qUEEiErbj1AiNznPDxa3K4CVIRsGyx5josr8OgJ3ZOSMrb5eWpQvT0sWTFTvWzUQwF9ch6zmS7w7bltq/nFcu2MbkobK6WPB'; ...
 'bXnjEC6slBGTrRfXMb8Y5ynAmS8PwgOZnfHvE07ucaA00Wd+fHn7uMb2jLoO0hb5YI+N0Oi72vOlO0ICgru7RYtwIxpzxphW00Zdl0ZNeTszrLTdJMx0SISDLJcv+UmtY9BTwWc69DncrNRNzSvGfcxNLyvcex6V'; ...
 'NE05p720zdg1LbOqhYGt/qwBwRuPcyXIF1tmO90AWi83MqOH+n6d7+OjDvdbliMO8XCtYs6/3ewDo9/qB6OCA5is1p/KzxzDaau7f9dsj9knLdkFBOofGzHt/sSx6KYZ+QQVlNr9PetrWcr9JC/Um/n160tgDHEw'; ...
 'XEEMSXh8K7/43UOHOKC2YODU55ycy9WrC/bxgK6/vwdRbDCRyxEvmaPpwpDHIb5F8a1vTTcrCy18qL+Ev79DQmCUQrCt0vIxtjqRy3kDKZVqkbSuGQgYXjqv+rH5UUywfLhPQNPEbcPz7rJBCy4taL4vafdNzuEl'; ...
 'biFwLrZaSvADVkZONma21bvhxbyZ6iNdX2SxUQT/r76QnFUe17DwujKB0S9DungFTEWBjlzliI5OGbdG+Oauo4RzKGxM5nSSu5ftc0DPAZ/rEvSzhJGTHZEmS15qoNKSUQeHHeBGEiB1yJ5Fc6dyI5i4mq+1YYZG'; ...
 'Odt2pu7YK+7Qr6lBpdZ6qldcVMjb6gPoh3Vi1Z/aOILNgd8JC4eoCL8bOrXeOEmxPi2a9wGZa4/6J8jqGTIzo9/86WPpr3jWbrBYEn9oTfb+nOYUsDxSKBUT4F3dtL2prB0EvaUbT3/ev/h5avhy8QRhcVdAvjfj'; ...
 'yCXT44dU+kQinmA4HLFIuR7mQkIph4PQSRz4o5DOtRMvAkl6uAqrO0YfngtOGRSvJD1qpl2usjzLhvU3wJIod96aRBmYaVNTIuxfcD5vAsAnlpbMK7LbbCqPQppbNoyYJqtXVvFMUZUIaQbBgn3ymAQFVF3Q5VUb'; ...
 'Jje0lgm2LKIzyqJ08KxzoZQvEuXoNI0st6XEGP7ajZ8BWWUySbtQj5LMr/MJSdCXx1Q9dOHI3QENHJirHn8w89ens+zqgahQhL2haY/bTBGuTGCHe2tk81raHUgdqg2Ovic6aXHlUNsaVz7zQARPA035bi0RTfa7'; ...
 '4zaqWOOhqz9mrGHqC1wMmDJSwW6CFA4nZ2mSh6UmVJ5F+909KYaf0I/Z1Ld14CLvRjUC8ZdrYOppPBbgI/a64rWV4faRnzeVAU+io6e+gs33ulMiOKxQZjDcviIn/EfgprC7q9sQsazijixRqTFFxvzp/lsRsowG'; ...
 'MUae0o24YxAUyIhKKVUmxvgc2veseIHb6JVxijiJG8N5RlC6C0Xcd0abTPzOCqkJEYg8DBzLmw0d6oyXXA5z+/K655MTC5gmlZ7JL3taMtuI1/+b/0qkTyMbG6eC8Busw7a85xttdbGv6abO16/fv/KJ4Df0Ykkp'; ...
 'dyUNmFD7MH70akUlTR855RYIdzac+qrbragsbhskxKYk/EBGInVOlSkOK50wV+peIiKy9Kf8OiygWUSeoC8Y4GqPYmq47np/4Oy79vWieS/mkJoXql50dBZSP9A6xnbiI8rqF4fBa83d5yV28uAN95L1p2G94aUH'; ...
 'wbUXrsL2FQ3db1mnSGLA3eEUPa9D0IWdH2rK95tPDNfnLl1HNEqF25xKsblo5mev2KzDANdZirfaGfrWBrPWpbjOw7PiMwUoqes+EPcS0ZFmq9jnvdsuUi7laBp8N6cmgIKU4WWokom3KPPjtjK/5RVUtBzf3Gbe'; ...
 'Nv+xacyuyVgPPOAgkqldzgJvOFYFEy/D302lPOP46T87FhoD9PdZnDk5rpYS/bMty8+Q4lQZSyL+QPax7aTzHFpoJAWro0/ra35fNiQjiBYAoix67eH4qaJ34B2aK0nEvtE/qKaCkyjYk3VK0qdCcEH2kNt9Aw3r'; ...
 '0qy+ZFnjLqlAjRtu5puW2asofC5Pe0QUbzzQ9IRmGkZgksnT7GC41sPGeldFbP8gs4pfvZ0t1FhnF2di76uUWlGDNwqvjTxPeWWZPqxXUmxClUyfyhN0RWAJEgsneLGh7kocci5nOxEPmw+57ru6knCz9b5fEwVh'; ...
 'Euymf97Dsgt6Gm3pDNCFYy3TvxgVW3lGVWZdNXbQbBnbjk5NEa3MNozgbdee+XTKpQqKGBjcdanMrxk/YsVQ1asSnZyg1cz7L3eFMr2eIwlFyYC+3KTTHzEs1oLEAsuFqzhop8qu9JFTLDu7bThm1ov0xxO+BvyG'; ...
 '4oHN3tACpFksJhpOgvEhGMZFNEGTBve2iLoUW2w63LH9g5hX6E/a6VSkDWgJw4I5ZluFcYQP96RQ0SxHwZV/6CCuRn4v+jFsa+k5+U/ScBv7AiV07snLvwr3LhrlF9XOUW/J4ah0tqKki7/0R+S8F6zv1VH229M/'; ...
 'SvKhkVw+PyvUiGFp5uzviuaIzh6AjxbRkqFUMS1PdmvN7csrBVVrzEdH+pOVqL1qKwUnGr7sjJAgv+sSuyrYtx9Nl0/MtxUjpQ+/VACXcv6yBnvab2JtBEKD++Lb4oeXDe9I3xHq1f0rEkT/Vzv4/V/twOHIBjR4'; ...
 'PjTEL6wb/Ft0WPBehTPhYOw6QTgVcdC/N6V7/94mTeUNiMQfR4F4CAH0sqQM2ix/X+dp01N/8XYvSzHioq2mZ27LZY2X4OZ2zfgpLkso6fXhTASbkBSXBe+DXKOL6zbIOpMJrdYpyZLFmiGtwG95x95jASlh/QpO'; ...
 'HwtEWf4+0bOhc+7yTFp0Wduc3cs7KbLsuMBVjkoo8zygpzzxUPpVH17TNGwffrkBTWrxxDvc8HZtLU2cjqFz91sA/E852wP0Fdqp3H65KyhtpG4oxvGwOJ1BE/XuX+m3hWZqwbei2k6KZ77HQMqXFmxO6CrPjqZD'; ...
 'bheuWILIotJKK2S6uGveeOiNfm5Ofqd5tb2WMUPsW/GE82ejA8DsZY5Twj0PcC6NSe7JMHKabLmhZyTC1xmPv195eCJ6khmyN927unHXcoJ0wMdkf7rKGHPq+qvcOld3C7mjaRbNQ4hU/wdQSwECFAMUAAAACAAv'; ...
 'k4FdN690d20SAAB0EgAAKAAAAAAAAAAAAAAAgAEAAAAAV0FZUE9JTlRfM0RfR0VPX0dPVi9GQUlMVVJFX0NPTlRFWFRTLm1hdFBLBQYAAAAAAQABAFYAAACzEgAAAAA='; ...
};
raw=matlab.net.base64decode([chunks{:}]);
assert(numel(raw)==4895,'REV179:EmbeddedLength');
assert(strcmp(bytesHash179(raw),'c22ebb832e3cbbf1479d4c77109d563bce4119d9ceb43815cf54acbb50f15417'),'REV179:EmbeddedHash');
paths{3}=fullfile(folder,names{3});
writeBytes179(paths{3},raw);
writeText152(fullfile(data,'EMBEDDED_INPUTS.txt'),sprintf([ ...
 'CBF_ID3_SPLIT_REV174_TRAJ_RESULTS.zip / WAYPOINT_3D_GEO_RAMP/FAILURE_CONTEXTS.mat / 36854 bytes / SHA256 df6e609f7a2e71852b6208f7f062f83a200d6b46b02c2135433f2e7fd5f47cce\n' ...
 'CBF_ID3_COMBINED_REV172_RESULTS.zip / Z_PLUS_FULL_ALL171/FAILURE_CONTEXTS.mat / 9424 bytes / SHA256 8ecf2e70f59b7e0195d190b9766f2ab0498cafa5d9a6fadc73315c7286dd8637\n' ...
 'CBF_ID3_COMBINED_REV172_RESULTS.zip / Z_PLUS_FULL_COMBINED/FAILURE_CONTEXTS.mat / 40498 bytes / SHA256 2e061eb15ddcd684bd74615232078731a0964447c1b9a6ebf96e116dda811dac\n' ...
 'CBF_ID3_SPLIT_REV177_TRAJ_RESULTS.zip / WAYPOINT_3D_GEO_GOV/FAILURE_CONTEXTS.mat / 4724 bytes / SHA256 89b6872d6988b1e538f5e7ebefbfa85f6c52fd1c5bfce43c5c8df7621c62d02c\n' ...
]));
end

function writeBytes179(p,b)
f=fopen(p,'wb');assert(f>=0,'REV179:EmbeddedWrite');c=onCleanup(@()fclose(f));n=fwrite(f,b,'uint8');assert(n==numel(b),'REV179:EmbeddedWriteCount');
end
function h=bytesHash179(b)
d=java.security.MessageDigest.getInstance('SHA-256');d.update(typecast(uint8(b(:).'),'int8'));h=lower(reshape(dec2hex(typecast(d.digest(),'uint8'),2).',1,[]));
end

function w=brake180(a)
% Trial state-only braking centre, not a certified backup controller.
P=a.P;M=P.m+P.mL;g=P.gravity;J=P.J(:);R=rot169(a.y(1:4));om=a.y(5:7);
q=a.y(14:16);dq=cross(a.y(17:19),q);vc=a.y(11:13)-(P.m/M)*P.cableL*dq;
% Pendulum time scale, same for every route. Force along gravity plus COM braking.
tv=sqrt(P.cableL/g);F=M*([0;0;g]-vc/tv);F(3)=max(0,F(3));
% Tilt-limited direction; this only restricts the centre, not the QP domain.
cap=F(3)*tand(a.o.bodyDeg);n=norm(F(1:2));if n>cap&&n>0,F(1:2)=F(1:2)*(cap/n);end
Tstar=norm(F);bd=[0;0;1];if Tstar>1e-10,bd=F/Tstar;end
c=CBF_REAL_D2T_ANGLE_ROWS('config');t=sqrt(2*c.cQ);K=min(J(1:2))/t^2;
tau=cross(om,J.*om)+K*cross([0;0;1],R.'*bd)-2/t*(J.*om);
nu=(Tstar-a.y(20))/t^2-2*a.y(21)/t;w=min(a.hi(:),max(a.lo(:),[nu;tau(1:2)]));
end

function backupAudit180(a,r,f,data)
% Finite-horizon offline diagnostic. Recompute independent feedback each hold.
% Fixed geometry plan and yaw, RK4 numerical samples, no invariant terminal set.
[~,h0,labels,sc,t0]=dtValues175(a,r,a.y);scaleT=max(1,(a.P.m+a.P.mL)*a.P.gravity);
rows={};N=ceil(0.30/a.H);names={'LEVEL','COM_BRAKE'};
for m=1:2
 an=a;minAll=min([h0./sc;t0/scaleT]);endM=minAll;firstBad=NaN;completed=0;why="WINDOW_COMPLETE";clock=tic;badRow="";
 if minAll<=0,why="INITIAL_NONPOSITIVE";else
  for k=1:N
   K=CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),an.H,an.thrustBounds);if ~K.ok,why="INPUT_SET_EMPTY";break;end
   an.lo(1)=K.nu(1);an.hi(1)=K.nu(2);if m==1,w=level174(an);else,w=brake180(an);end
   if ~CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),an.H,an.thrustBounds,w(1)),why="INPUT_KERNEL_REJECT";break;end
   for j=1:4
    aj=an;aj.H=an.H*j/4;y=flow171(aj,w,4*j);[~,hh,~,~,ten]=dtValues175(an,r,y);[v,ix]=min([hh./sc;ten/scaleT]);minAll=min(minAll,v);endM=v;
    if v<=0&&isnan(firstBad),firstBad=(k-1)*a.H+aj.H;if ix<=numel(labels),badRow=string(labels{ix});else,badRow="POSITIVE_TENSION";end;end
   end
   an.y=y;completed=k;if isfinite(firstBad),why="SAMPLED_NONPOSITIVE";break;end
  end
 end
 rows(end+1,:)={string(f.name),f.idx,f.time,string(names{m}),completed,N,completed*a.H,minAll,endM,firstBad,badRow,why,norm(an.y(11:13)),an.y(20),an.y(21),1000*toc(clock)};
end
T=cell2table(rows,'VariableNames',{'file','savedIndex','time','policy','completedHolds','requestedHolds','elapsedModelSeconds','minNormalizedMargin','endNormalizedMargin','firstNonpositiveTime','firstNonpositiveRow','status','endLoadSpeed','endThrust','endThrustRate','wallMs'});
p=fullfile(data,'BACKUP_ROLLOUT_180.csv');if isfile(p),writetable(T,p,'WriteMode','append','WriteVariableNames',false);else,writetable(T,p);end
end

function selftestGap180(data)
% Explicit active -> quiet waiting interval -> return gate, low speed throughout.
% No fake closed-loop episode. Existing 0.8 s threshold unchanged.
o=stallOptions162(directionOptions158(),.025);o.smoothReturn=true;o.adaptiveCurve=true;o.trackingCap=false;o.geoDamping=true;o.stallAssist178=true;
part=struct('kind','sphere','center',[0;0;2],'params',struct('radius',1),'R',eye(3),'obstacleName','test','componentIndex',1);
p=[-1.5;0;1];pd=p+[0;0;2];j=zeros(28,1);j(1:3)=[1.5;0;1];j(5:7)=[0;.1;0];blend=-expm1(-.025/.15);N=o.stallSamples;starts=zeros(2,1);weight=zeros(2,1);early=false;
for m=1:2
 o.stallContinuous180=m==2;st=phaseInit151();st.mode=1;
 for k=1:N
  evt=struct('active',k<=floor(N/2),'returnGate',false);
  [st,~,d]=candidateStep164(st,evt,p,zeros(3,1),pd,j,part,blend,o,'GUARDED_XYZ');
  if d.stallStart,starts(m)=k;early=early||(k<N);end
 end
 weight(m)=d.detourWeight;
end
assert(starts(1)==0&&starts(2)==N&&~early&&weight(2)>0,'REV181:GapDwell');
writetable(table(starts(1),starts(2),N,weight(2),~early,'VariableNames',{'oldStartCycle','continuousStartCycle','requiredCycles','newWeight','noEarlyTrigger'}),fullfile(data,'STALL_GAP_SELFTEST_180.csv'));
end

function successorAudit180(a,r,w,f,data)
% Compare finite centre failure with a bounded local NLP across entire next actuator domain.
% Geometry plan frozen for this diagnostic, yaw unchanged; no global infeasibility claim.
clock=tic;an=a;an.y=flow171(a,w,16);K=CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),an.H,an.thrustBounds);
status="NEXT_INPUT_SET_EMPTY";flag=NaN;calls=0;sampleOK=false;minMargin=NaN;z=nan(3,1);
if K.ok
 an.lo(1)=K.nu(1);an.hi(1)=K.nu(2);an.wn=brake180(an);
 [~,h0,~,sc,t0]=dtValues175(an,r,an.y);status="NEXT_INITIAL_SET_NEGATIVE";
 if all(h0>=0)&&t0>0
  [z,flag,calls,status]=solveDT175(an,r,an.wn,h0,sc,0,true,2,1e-6);
  if numel(z)==3&&all(isfinite(z))&&CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),an.H,an.thrustBounds,z(1))
   minMargin=min([h0./sc;t0/max(1,(an.P.m+an.P.mL)*an.P.gravity)]);
   for j=1:8
    aj=an;aj.H=an.H*j/8;[~,h,~,~,ten]=dtValues175(an,r,flow171(aj,z,2*j));minMargin=min([minMargin;h./sc;ten/max(1,(an.P.m+an.P.mL)*an.P.gravity)]);
   end
   sampleOK=minMargin>0;
  end
 end
end
if numel(z)~=3,z=nan(3,1);end
T=table(string(f.name),f.idx,f.time,string(status),flag,calls,sampleOK,minMargin,z(1),z(2),z(3),1000*toc(clock),'VariableNames',{'file','savedIndex','time','status','solverFlag','calls','denseWitness','minNormalizedMargin','nu','tauX','tauY','wallMs'});
p=fullfile(data,'SUCCESSOR_NLP_180.csv');if isfile(p),writetable(T,p,'WriteMode','append','WriteVariableNames',false);else,writetable(T,p);end
end

function w=energy181(a)
% Energy-dissipation candidate in ideal force actuation; not certified under ZOH/limits.
P=a.P;M=P.m+P.mL;g=P.gravity;J=P.J(:);R=rot169(a.y(1:4));om=a.y(5:7);
q=a.y(14:16);dq=cross(a.y(17:19),q);vd=a.y(11:13)-P.cableL*dq;
% Pendulum time scale, same for every route. Force along gravity plus drone velocity damping.
tv=sqrt(P.cableL/g);F=M*([0;0;g]-vd/tv);F(3)=max(0,F(3));
% Tilt-limited direction; this only restricts the centre, not the QP domain.
cap=F(3)*tand(a.o.bodyDeg);n=norm(F(1:2));if n>cap&&n>0,F(1:2)=F(1:2)*(cap/n);end
Tstar=norm(F);bd=[0;0;1];if Tstar>1e-10,bd=F/Tstar;end
c=CBF_REAL_D2T_ANGLE_ROWS('config');t=sqrt(2*c.cQ);K=min(J(1:2))/t^2;
tau=cross(om,J.*om)+K*cross([0;0;1],R.'*bd)-2/t*(J.*om);
nu=(Tstar-a.y(20))/t^2-2*a.y(21)/t;w=min(a.hi(:),max(a.lo(:),[nu;tau(1:2)]));
end


function energySelftest181(data)
% Exact continuous ideal force energy identity, not an actual-input safety proof.
% E= .5*M*|vc|^2 + .5*mu*L^2*|dq|^2 + mL*g*L*(1+qz).
rng(181,'twister');err=0;M=.902;m=.762;mL=M-m;L=2;g=9.81;mu=m*mL/M;e=[0;0;1];tv=sqrt(L/g);
for k=1:100
 q=randn(3,1);q=q/norm(q);dq=randn(3,1);dq=dq-q*dot(q,dq);vc=randn(3,1);vd=vc-mL/M*L*dq;F=M*(g*e-vd/tv);
 ac=(F-M*g*e)/M;ddq=-(F-q*dot(q,F))/(m*L)-q*dot(dq,dq);
 dE=M*dot(vc,ac)+mu*L^2*dot(dq,ddq)+mL*g*L*dq(3);
 err=max(err,abs(dE+M/tv*dot(vd,vd)));
end
assert(err<1e-10,'REV181:EnergyIdentity');writetable(table(err,100,'VariableNames',{'idealForceEnergyIdentityError','randomStates'}),fullfile(data,'ENERGY_SELFTEST_181.csv'));
end

function stopping181(a,r,f,data)
% Offline only: compare same 3 state-feedback laws for 2 s; re-evaluate on every hold.
% Fixed observed parts, plan and yaw; sampled safety, not a certificate or terminal invariant set.
% Stop threshold applies to both endpoint velocities and cable rate. It is a diagnostic, not a new flight constraint.
[~,h0,labels,sc,t0]=dtValues175(a,r,a.y);scaleT=max(1,(a.P.m+a.P.mL)*a.P.gravity);
rows={};seconds=2;if endsWith(string(f.name),'_060')||any(strcmp(f.name,{'BODY_OUTWARD','CABLE_OUTWARD','INTERIOR_HOVER'})),seconds=4;end
N=ceil(seconds/a.H);names={'LEVEL','COM_BRAKE','ENERGY_DAMP','SWING_LQR'};
for m=1:4
 an=a;minAll=min([h0./sc;t0/scaleT]);endM=minAll;firstBad=NaN;completed=0;why="WINDOW_COMPLETE";clock=tic;badRow="";stopTime=NaN;quiet=0;peakSpeed=norm(a.y(11:13));
 if minAll<=0,why="INITIAL_NONPOSITIVE";else
  for k=1:N
   K=CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),an.H,an.thrustBounds);if ~K.ok,why="INPUT_SET_EMPTY";break;end
   an.lo(1)=K.nu(1);an.hi(1)=K.nu(2);
   if m==1,w=level174(an);elseif m==2,w=brake180(an);elseif m==3,w=energy181(an);else,w=swing182(an);end
   if ~CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),an.H,an.thrustBounds,w(1)),why="INPUT_KERNEL_REJECT";break;end
   for j=1:4
    aj=an;aj.H=an.H*j/4;y=flow171(aj,w,4*j);[~,hh,~,~,ten]=dtValues175(an,r,y);[v,ix]=min([hh./sc;ten/scaleT]);minAll=min(minAll,v);endM=v;peakSpeed=max(peakSpeed,norm(y(11:13)));
    if v<=0&&isnan(firstBad),firstBad=(k-1)*a.H+aj.H;if ix<=numel(labels),badRow=string(labels{ix});else,badRow="POSITIVE_TENSION";end;end
   end
   an.y=y;completed=k;if isfinite(firstBad),why="SAMPLED_NONPOSITIVE";break;end
   dq=cross(y(17:19),y(14:16));vD=y(11:13)-a.P.cableL*dq;
   if max([norm(vD),norm(y(11:13)),a.P.cableL*norm(dq)])<=.05,quiet=quiet+1;else,quiet=0;end
   if quiet*a.H>=.25&&isnan(stopTime),stopTime=(k-quiet+1)*a.H;end
  end
 end
 y=an.y;dq=cross(y(17:19),y(14:16));vD=y(11:13)-a.P.cableL*dq;
 rows(end+1,:)={string(f.name),f.idx,f.time,string(names{m}),completed,N,completed*a.H,minAll,endM,firstBad,badRow,why,stopTime,quiet*a.H,norm(y(11:13)),norm(vD),norm(dq),peakSpeed,y(20),y(21),norm(y(8:10)-a.y(8:10)),1000*toc(clock)};
end
T=cell2table(rows,'VariableNames',{'file','savedIndex','time','policy','completedHolds','requestedHolds','elapsedModelSeconds','minNormalizedMargin','endNormalizedMargin','firstNonpositiveTime','firstNonpositiveRow','status','firstQuietStart','finalQuietDuration','endLoadSpeed','endDroneSpeed','endCableRate','peakLoadSpeed','endThrust','endThrustRate','loadDisplacement','wallMs'});
p=fullfile(data,'STOPPING_181.csv');if isfile(p),writetable(T,p,'WriteMode','append','WriteVariableNames',false);else,writetable(T,p);end
end

function boundaryReplay181(data,work)
% Exact REV180 HEADON_MOVING GEO boundary MAT; current plan retained.
% Next actual log value may use a different geometry plan, so do not call it an integration error.
chunks={ ...
 'TUFUTEFCIDUuMCBNQVQtZmlsZSwgUGxhdGZvcm06IFBDV0lONjQsIENyZWF0ZWQgb246IFdlZCBEZWMgIDIgMDM6NTc6MTkgMjAyNiAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICAgICBXMQAA'; ...
 'AAAAAAABSU0PAAAAJgAAAHic42NgYLAAYjYg5oDSIMAK5TPCMSODB5DmhIrPmgkG9gAzBAU0DwAAAKEwAAB4nMRYC1gTxxZeEFERELVe0c8HtEWgAoK89FJ2wyMCQgKEoGDlsSFbiORlEp71AbaCl6tIqYAvwCpQ'; ...
 '+7Ja/KgEzWKxVFrlgnJVrK+qvT6gIipVCsrdDVmyXQLISj/P903mzMz5z5w5Z2b2TEwBAMg4AgCGWD0RK3pAP43XtMdp+vAyGSs8SZKYD8vSnJY4quVMsWLmocXrU/B6pNLfbwAYadohWFEIREj/SJxErEBSFRgn'; ...
 'V8CKJDneB0ulQgHCx7gEiZDfL4eP9kMkPIyPEyL+eF88MmDPEkBrj+EI9kzS9Ls442TLwPHHXEe3HsJHOEaGGU3YYW45Oj0zCL9gPwpELBdIxGyATF6ADuLp6hTCcsXgTkkKIqN2JuiCq/0pp0py4TShhKJADIsG'; ...
 'CQJSISwepFMskYlgIaUzDpEpBO9jIQ6DRVIhwveFFTAQj0hEiEKW9hdJWBwvRMJ8OUiyAHeMBg7zhIgXPsJCFAkSvrbTf2C/9BPdfQEHfLPdvbcLwvF5w+ANAO1ZIfCxWGGfd1y6pvEoSvVG38eb7pRXd0LHUpaU'; ...
 'fLt9DcPu4Zprb5+rh4jxXTHKadCsCYyygGjowckiiNXH0b9efgckxrvt3tkT+dViFLcrZAS7qOuywMqhwONflJuZMlqKze2DDB9A3R033GqvTGGUGBe2F3hvZ/ydercMo3eyDr0RWDnc9c69S25K6DBctbbOtQAC'; ...
 'zDqbqxVREPCMG2X1kIeaVcxzsrlwFlL9vHf+57euQyq9ihVnsXk5omjrlNUd0M5g521RUX2Q3bYPF4e+N5/B+/p0ZQk3mPY6CXvMd7s35t88C7157lSy45PrEDEfrjdDb+h7VY+kGydTzTqHsmO8DjtsXsIvRDxw'; ...
 '/Yxh9Ovr0G+GF41fiXjievyH0TNOhx5zrFDjQuwLuuseKa7k/XZwDOOgR7JJVxzSbZ+kW+T9iFpsioh4O/Z7SHzG7Iv131egmXbOPze8exKiq5/YZ0lPe3qfT02F/GLb25tS8tHw5fdzH2Tro+75DsAeiTFt/cT+'; ...
 'ba35sje/RYpm+5T+ADQq0EWVjfd2duRATfKYH4XhpbT1E/GSKv33Ks/YQRmpe5uFvWHoeE60d1d7OnrqiEPo4tbD6vvMf5TxYpDsMdAhP4kkb6Zp+3h5BzFjnGLgV9TjHewbGcMNCOKOQo8RRY/RgD1aRS+jx5ii'; ...
 'B2/7cYLD2b4xanWEHnOSP18mD5mgaeP5iEjCxxMrRKF2lPYbTv2e6rLPkGIf3vZhsrlMTj/eERh+H5Ht0tdwdO8fQdLU7rVWT1X21WGufX0d6L8Wxi4tTw5C/w595HVN0n/5deHBGU2cTDRtPC1UpEk1eTSAZ1VY'; ...
 'Kk0kaqEAieJleP7uFacQJCOaxiry+EvFlXy+zTRtYsPR9SdXst6nflcDFLI+8fjGGgvGPqt1qNfzPvV9kzqCPmrehc+/x/a836/pZZCTye/Fu3//SOUxucIacG8GibanSFH3i3s51LoM7uWKD6DEONF+Vr+1LL/0'; ...
 'IUQnnnrAq+3v0eLW6/C7rrjNpMQNb3szOewwLjOAHeMfHOQbg51NVgDbK6j/O/jG6PYjcR89w368HYEBIr9QyE8YKZmHSbyMzBOvPQBguWj7WST9LJI8S5w0wPuQHiG+Ijh1gHfSNnzEQRKtvL+A4JlOWixzMYl3'; ...
 'JvGkxUjlggGL4mGRCNb2s2B5opqXIXJEloyEkHgvEs9O0vIcfNUa3lGjhwvL4hH8Vcd00S6e6aI1guUaR+JlJF5M7peReDFLwB/gOTCfbGdoEtaWx8FCwv9SWPuk4iUJhHxW/8tPKInnSFL6++m+s4j8EMdb6A2N'; ...
 'n6cD/xArRD65yHNDfhVWexrdZntitcmhfVf+e3kKI/F//H/+cVGbd1LlAr87cRaXY97qae8aRo6uvtP20DWmfTv0pAtuewOr3QLLekywesYHoot4bSPh7SPXbVEp6vrd+tJTeP2nNOoojovOdEzgYrX6ezFueD9R'; ...
 '78Um4hBjZPU085O6mdagLIIhOmjKB91zLQp/cNkCdjsvm7C1bT84lJx0uQgOP5YKFtnczvS3XTdIriZxqsdlnxCV691NsXdreapnZXnGafeXDylnciDnecuWDFX5pUNWsq5iVWXRhar67GKw+cmGtTdWFYNl8uNu'; ...
 'Zh7F4I5vPwv8xKUYHC9TMjuVRaDXmlDLcE6BKmhW3YoerE7Ys+DrpMgCVcGce3eYaQWqHRU3jhytLFAR8969ElgjPP0W2qoo3CwPB9GIeR6PfF6w0esfKLvzYlehr0tO6SgtttowdjUxr98icO5/coNUxp2P5z25'; ...
 'jaj2g913zkQnqz6a35JwfdKHqtcl98eKeKum3LGr8XMQCwx9DogclHwO8NuTeIcCaEF4VbwFus2Af6ktYSq0cXmDkU0vjJZk73T4rmoOClkfaspp9gPxeWpHmId63vKAwfRAwUs9enU1uHm9/uVZYbFg4GchB9fu'; ...
 'MAd1iKrJsmXe/WxlBHpDvV9mD/ofiUpbry6TebVmqjar/e2joo7T9ddQ9OjgieSoko/BUNOGnALHoIF1jPU8BE1Zl2Qo23QT7Gs+/5PrkSKQ7vemLrp0RU/0SQZdfK7V476ElTm08dXmyRNmzF1IG59+ruPun43V'; ...
 'EF28zcXU3DsZWbTxUsvdk/vsP6WN7/FckLbw37208QXfWDy9+qIKpYuP+U11eWbpcdrzV7+w/uUtSSLt+Sc6C24o2YW05w8IOZN1YceBEf+Pw3HUewl/b0W2Gb9w2fYPqHrGXQdl6PRaW2Wud/ItD9rrIe5Tuvkb'; ...
 'Qc8/7zzH4gGQcWKIpe/8WdDclW5Z07+0hSputtfFX3KFXrfcWBH1f2fqu5LqJ32iTwdR9dKJX/mj2zUmmrySzn56HLtywZosCUjkIeTvMx17/JY2n9iXVUj7fs+7KJjWtrqGNt445P37c5zaaZ/PGpHxnKymibTv'; ...
 '9/MX3WY7/9Qx4v9TQ8XDXnO/L7kWauK136D2U8O4XRccVtI+372FfGf+9Fba65l24aroN9YG2vhHJ+4r17Y408ZHmTDKZnc20I7n6cuRL/Le83gFPPxK+ErRxl+f1bM8x/p9/H8AAAD//9xZfVAURxbvXTCiSFgr'; ...
 'qFSlTjFnUlwsCfkQUbI7wykXjIAImFMjyCw7LEt2d5bdQcB4OSjFGPVOUMoAZQyCpxATREpy+JFdpPQMuQMFPzA5EzVeVD7OxQ+EA5XrnpmF2WEFdjj549pq3r7X/Xvd8+b19HtPj/KiKxd/8MQ/uKla8LDZE/+P'; ...
 '9VpAzRVP/DX5Rzu+hlQ+8V8RckiX/PWbejQv5EZve+cQ8zxE6vt2DvZTyJx27EEn0eYFacCSfb0ekE75UNeMqC+lLOLTttg0hr79t89PIdpjiD2CcHFZ/kkxkD4PAPCRAPAcpG6ApaiN4/jpsEu4jtoE2DtgP7X8'; ...
 '41vxxwoVeTt/ObcC0q0niqfdP1qouPTGjNzT1YWK1o9601d/Xah42rwdMcUb0bw7Z9wDh5onVl/vvaKcO8Vpis7YnszTkEa3xh+yQKp60peD6Jzc80o+pXx+YWjDw/lZiBqSz0chXL1HU20PpMhOgeDpdpI4sBOS'; ...
 '3/9zND3r07OMnf2dwEvhL/Qb4SK9BnDSYXDjgCvw4Pgy2DMAr0XymXf4DMVn6HU8JpQ/ouXPS9LwmGj+tN/zmTQ9jzEQRtrUv06SMdVE/5ZK1av6Zeh5L4On22kKGGznUtir9ZbJ4/qs2LkrcS8oyrdj1tl1j7Nz'; ...
 'TinM33nsv/19ieJE7bLaHyK/tXSmbDnc0tBh9gy6aig7e0zRJS9tKimow45nZn1hbfDBp939bu9c0IF9b7w0sbT9mqK8PL6+Pq0Ra6tKS2rNexOr3FqenxzYaH6Q7DL1DlWCTdYog7x7rBZt8659kVXHsW2Shgvn'; ...
 'OloVIXj+SzWRaoXmQt20yoMzccUeovLilCLGD3ylzr1Pmxz5n46Tv8tRtZFYq6EzgC6M5RMIpZaEv1UmOh3xkGbY7CrGfx+V3W0KV95m9h06BN7FAd4b9ti88LT9LbuwdYHFXZ/l7sGsePfB9/NLMbH7mZHdtqx6'; ...
 'z69xsfj2ZdXTs9tOijqPUs6OzuLAKHGBTvqLF8cjB0igtFqNSUPpwykVyc1hfCQ4XWOKTqKMtEAWRunV/HkLST1NGn9npHRhFKECKiOlJ6OJRJLOiCJUmlR0cLVwQCBi9o3zntfVwb49efuWcTyz5hoSbtpgojQq'; ...
 '0X5bWIBanWg/i0JusqxDNJ5t10TjE5l2STSeff7rDL57vHP+Y/vGNsA/ugG3GWisExiSSCMZokcvTAU4LxDIAJlOGwmTAM6846VKE00kaPsnU4mJJpIWzFRSqgyeNh5cKFUb0TUikNKkHrm+vZRSmsIInVJFCBca'; ...
 'JGW/pQIpu5BAyi1kL0U6F5FqYNcYnUIpq3OV/UxOZ7iGf38SerWWjF4URa5lDrWdMJI0aiiV3czFekOqvU2F/uToXD4H7M8l4heGRMSERA3+jk2QDsaP5Pv3LHGSUeLEn7ejg+6VsdjvWOGAA5zQPq6DcK5A6uom'; ...
 'Gw4nHYSD/6Ti1pNIh19vrPfpyJ6+I7CnI9zbInFgjHF/AKM9TwXs/Sdx7v6yxaJIF8xYYJ4ykIOIjWPzzlZsm/fZ32tYaYfFRsXqm51/YL4qpRHn9GA2Klaf96EY84/TZfiRxjMFK8+ctHxzkCJ3mx+Zxdq/LOJi'; ...
 'wtzKCtF4/vv7f7Q321bi92B2JFvxT2zmzm27s+U/D5tXCPVJoUQikYj2y6He+zUX586NLR7fBfsHGj0v5AIJTBbQz0YBuwazekI3EOWtJY20JoG0CULtJyvtWYqLAyMIHQo0dSSdNBDEwPRFZ4Cxpp5erFeRKJ8Z'; ...
 'SV4xgfdcMo4fyCjYNpy9Ed4FDLZ34dGTtx8U1mHz1HK/KDALd2naHfCJBDD5aPoQ+lwc6EPrb1yT9RtDtxWbf9M93OXJXywbdpqJ8PPBltpHC4skkFcRS9PguCW2PFnyltuL2Icz1/lgD4ItZYsnB5+47mUx5Fd9'; ...
 '1ddnZc5FDnDufY/jeESJdLI/bxNjl83F765bOa8TW29ZUNwT3In1bdobsMrijg93HoBAn23fzxInGQHOkV/xcTL4iwAj80cZsPdH1E0aFJ8PJLqjqQ86G6+gAgHCZfJwk3m2YakrCF+4NNqWD5hoowYVBoT+4SFY'; ...
 'z5Y72PQgnvte/sjfi60z9c0h9i+M05C/+cBuq6tNT3vF9/nNuZa3sltfPKk/a+bfW87W2cZz/OuwEwm0Zi0JYvyZ0RSW6FMZomJTqhiS+USmhPC/lGOdd9jsIBbPr0uKwcfdn5v/UmnXKOsUBaLxLdKSguVfin/+'; ...
 'dP8Xpq7JOsys3zEE3tsBvgb29rywI7cL6rBfRU5o8iz1weWTvlC8/Hg8frNy/Y2c8s+xLYFNW+TrLyistzYdmTSjSvHKRjf3TYclWNzpDe4HH3+Jyf175KuDMi3/q/r0gj7ZSk1go9m8D/+qnSrBZkl+bpkyRH1a'; ...
 'rN0qOl9tuRxwTHx9rDsm9uUOJXNvyYKcO6cTOR59N2iNjqtPJVAwRElHRxMGFDRbhSQMBq2GqfwkUVrulKJRFmILPUKRTM3KxD5P/T9gmzSH8cPqueLyFYSBMRZh24f3THF1u0hJf/UoAvBbMHDQlI6EWsIkrMWh'; ...
 'XCqNFwNyLckRnLGnsOyXFENkaCmBAj0M+4QTgUFL6IUyoKeMOkIrECagUDMRvuJoQmfQkqpFBE0ANUnBMNJo919fjitnbNUbjYQPxJ2MMLTfX9gm1i/2r3LL6u3pxITxmaN7ThhXxcPudyWrrXRnGSa0xo3mrgMf'; ...
 'H7+L+T30izv0Wgrutd434r03My22cdcTsws3SGbVvC6JrLqn3YtNjS+1RPypxmwb9zM1n049vNwi9v7Fdcrwiqvd2JogWe4K67+xn65fvHyr0xPfYp5ofEO3HX+WejcPodfdgd4VsGfS5V2rX83D7iS2VLiDbVhR'; ...
 '1JJJf9yRgmVW1Se/96kaW3pg0XmfjnrsHfOj1ANdVzH3c1uVT+C6strtC3zet2L/BQAA///sWXtYE8cWT1AQEC3WB8FWAcUKKhQ1QMuV3RASQSEJAVrxgSEJMUQJoXmAvCxYgfq6ChU1uShIUbRWpda3dpeqFV9I'; ...
 'QbT000JFFKFYXuLrCnQ3Zsk2DQir9/Ofe75vcs6ZPec3Z2bOzM5Oru6+echlaQ+oOcDVHObb0baEObplRHFoI0kkUhBSzJBiruMomer0oUgh6wpKFkixR0qq8uCTJdO2gNZXp46d2loGRsSTF9V314LWZzd52S9u'; ...
 'AVHcVLIel2yAS8Zho4Tah/UTh6mROJxwcfy5rLF4OGkDmB8cYPV59mdg6tGy5Z9uE4M0qYBVXPtUGw+tH3wTI/jWSOEUMa7bI/3j/cs6K6zloRbHvx+cIUZwKEjxg16oip7UgsN/Xi/o7nyHVnPnRnUDwon2Gxvn'; ...
 'q33M6zrIUj5LukmLv/cNzgMZF5OxeVjr/mDckVANPHTisDbzWhoIHWCGvTiUCyaxL/TkHcsDieJjeaZuS9k419wW3jsk2dMzzwQ2ca1f81X0aKBC9GLfkvvN3kTxsfwt2LvxxOKAAJA02nb37pBw2MaloKpOFQfn'; ...
 'JNZ9sdAnnHj8uvkquTPB85sV/uCi7qUJXXUcUFQezj0XvhK0csoxnb8/Ctbm1yDni4aLZ6gRewucvbVO9/WhBzJ5M3n818ShcxgLeaHzAkMHgWNpgGPZG48eaCA4VgY4qO4XzPmEzeBp4TAcCm48TYzg4NeXKdLS'; ...
 'MJ0+FilSWaQIYSKldqBiZHIpPxrD/egV8ZkZxIfqvkx2KDP4pb8bqf88wsdlopOI7j/Pd53admZJF2DevSi3p6cFDhFVVKe0+cL/Czx8vyxMBt4vdHIGM08jdLoPUpQJsSISRkJRjFIk1ylcEo7EcpkqJtJHqJTE'; ...
 'iXTKIvzzAc0rfn1b63Qs4YiO5+3tiuKI3Eugc96xwmUN9rSrv/041qOnR7vfrHwF3hADPLR99qSDfncSC8ExTht6znDsAM7TAjeheTqA6ST6UO6ODYVgxyna8tDrmSD2HNP/HeuwvbmwFSQyn2TS6+X3YP1SjIy7'; ...
 'sXmzMZg3VKczg9khocx5bJ4/J5DBQ9Ymax7bJ/Dle3DM4PIR24+eIj90N1IvCfSiNlcxisXLfJwsx8t8JZbYLKq+noXDZ+HsWTGqXtk3Rl/PkPJX9soz9YpvTKBMb+8vwWTmTL0vcxZOno2TcZ2JVUh6IxLzpVK+'; ...
 'vp7FV6zQynKRQiSPEwXhZB+czFbp5WC01zrZTYcTypeLRUq0Xaq+80yqPgiWuxAny3FyDL5ejpNjWJLIXjmYH4mPk6tCdIWQH42Nf6zuOUoClSQ6kqXQytEycbAs/mW94f7xqvy10NVj50PU357ct/9EI/6tSMHO'; ...
 'k1+XUa0rEK7I9SpkI7xyh4uiqeMdGlVsvnNym/7caWj36EJuImp3+Gbx+f7siOL94dd5+ha9GVxXnE8pQPiI9tNtaoTP2OldivJfuhz/xh+sL6xDeavKc4QG4VLq+1TUD05WjXqIcO37Ykj/42S4L/6MLWKEstWu'; ...
 'FxtaP4KGnl+seS52A+r/u8G2cm4CwGkt+jXzsBroyy72MiSuCJsLxFAkJl5gNGRoV73n04gTY0RQ+Pl78753jINChArze3vkfdolKrz/4x6UAdk+Nncd054PfexgMW77L1nAmoY450MFWUBqiEURIyULqLeiMPeo'; ...
 'soD8G4zLdcosoPbL2h92KbdAxy2KoDlFaii5LKmi5qAaSuU3hsyrUkNR5dNWm9hqett9lwZ5XaSOh4Wq6ZxlNlT4hJe/3COTAfNvrEpOX8mF35Zdac5S98ZlwW+MY+1u57XTG2P9ocqKk7ZPzgigjlvePuAUBWSd'; ...
 's2vG3IBU6G3ZeXyTX9KpSHtjHF0HEaS+1wF2BsWvA3T3xL5DHeMpkskzZsCWs4OskvddhyQTU12/K42A/UxLw9vLx8MP0yM+nnDZE0DbKXlFO4brbTPpn/QY9Drl4CKD5qRkO6V1OENp3b9LrXil3kZMtTT8wTHH'; ...
 'roggWKDNl1FwX3YYrXpy8KvJG1fpxpsGGT4nOl59kWvRuvwpTRuAMLuC7487+PXuG2+6HYxMv6gqLtp8B9g6Kaf5eNJWgOj7Bua6rr/rD9OI+tek321syf6SsH9zwLDCe6ecCft/tnHsplUuR0Gi/qTfKOTdInfC'; ...
 '/lnjyYzA6XsI+38+9RoPNntG2H9L9JgmCuUoTNSfvXMctZ5OfPzyS++O9MyaT7h9taYzqimAT9g/f7qs0+bp0lfex6F+hvsS+r31JC1lIX2xE7z5cvja9dssShZ+F3HFt8aTcDzYfkr0/IZR1762SpaABFqtCHJg'; ...
 '2NmCExZ4ZIze7wzuqWs+J652B9+23Zsiw3tnw+9Kw3EyweqMkCEukfm7SLpbpdadKwnlU0d9KFUYC2HnEPz7mVA8w90Pw4+yCe/vjbKfdrg/O0nYf+UR8hCxXzPh/eGh4Moux3pzwvt78u8N7Q7cbMLzIdDt787T'; ...
 'W1tnXqKWJHVcOKmokRBe33aFjlnbHG8Q7g81ryaj41wyYf8HXrfXtB1yI+zvOZrzXABcJDyft9VTMj4snfsa/s6v5f+8/orVexlc7/9/Hw/8+5jIONXdeu92YrkGOM8Mg8UI3/pD4oLn1zTAqFlN68vLNEDq5Qs+'; ...
 'SVc0QF92xw5+kI3aVadTBf3ZEcVrYoT2WByNB779cN/uX4/EA4keVuWVCBeXL9uP8vYPgv/Gby0WntXyYePvo3wk+fgZ1K+Qc2EtBcEhmo83G5ZPf7yt7B/3owO5r0Rl7ftvkPeL2H33PqQkkHAUhFf88IoMrygT'; ...
 'cYo//kk03i5KglNC8GYL8Eo87naRFMuXKxW97UTJVQolHb1c761D+1tN6nuc0P9aDMd5L1Lq8h4trOlpAdOz7HJaZseDNuyqSU2bfgRKeAcyk1wWAZSZyx+Z+qaBZl1nc9MySwH7a9Nig+99DdiYWkbwci+B9MpA'; ...
 'rvyOPa2xZ3X3s+4WMMpyglBeaQY+sBSvujHiFFjfciSUf88PfF8WOEdtlg7F584uYlVkwsWnSS7ynhaYO/rbd5s+OQx2KhJGeFy/D1DtopJeRK6GLuUfuvVHsQONWl/l/PThZu17xWmQ/19g9Wj+SXX183VcLOfH'; ...
 'SZQJJGngS13IF0SLEDlSodRe3SI8ARvXgeTvXwAAAP//3Fh9VBNXFp8kECTWGqy1nOMX7NYetOdssaKiLnmDEFc9icjHWqV6cJIMSSCZicmgoKWKK4q11rpVFA+6CrZLt91i69qCthmQ3eOyXdkVW8qp21Y8/cCl'; ...
 'LB8LC7Ys7HySyRBJGJQ/9nEek3fn/X7vvnfvm3fvk0FsCaXqJKoOvNnVqDe0gkep36upquTkSq5fMNdWUFXGVR4fTtUtx/Q73rhbDHbGlvWdPnoGdMD9bz1/soLhix2FT+aDj5bPLWxLrjrzU1gq/vvkqjmFbbXM'; ...
 '+NFjwMupX3LqKQUHjRMXK/fg5H5wwVAQNJ1r51LViNtsVpcVx/S4CeX6GBGDDY3PtbpSLbiTEMl0OGYW9ktAMQJ1rnLidh2OmCCTE8fQVCQTJfJSEJM1x0X1s1EvRCJGb1gw3yAfek8V6K3m2syYGSiltMOFW02Q'; ...
 'VDufKqFLvWQ/S6HdJLlTMp4ttyXjM5nSJBnPzr+FwfeHjM1/HufaDdQ/u8dtPIV1AocFdaJajDaYCeK8QCSD0FzCibhEcMbGSQYXgRhtw53xzEwXSoh6GnBTnoBNABdLzU48BzOJpASK0a7vLcUNLh1iN5gQ8UAj'; ...
 'pMxAYik7kEjKDeQtpTkTUTPkVRhOsZTlTPfuyXHqrZhAiGBmG5qamIJuZza1l3A96rTiJq+eazBHjveaiv3J175UQt77km4naNelaVNGfsdC5SPxgXz/HiZONk6c9P1WPeJcmQh9JwoH+cCJ1ydoBC4IkgdNUvvD'; ...
 'yUfgqD+5tPFkcv/jTbSevtYzKoD19IX7uUQcNMG4fGi8+6mEPf9kYzu/+FiU5rLhkMUK7Rj+hkqNY10L81/pKv+4hpV2kvxTKt8Kc21sCHYD5ngA/5TKV7lAtXdahLrmUvut8oboWnJWyobd0Z8MuqWuf1ZJibb5'; ...
 'qV2aB2G//8f1ZssmuJvKjtQbb4HI114uLYy74zevEPPJKYlMJpPsl6PZ/bZibPuGj8eLqZptxQQhF2RksoDhZgrkVRyIE7F7orztqJOwGlFesNq7s8G7iXNx4DrETgeadpSweIIYKn2xO6hYEyPWYCaUzmcCyStC'; ...
 'BfNSc21PRsEWf+tN4xXQyPU+VV3b2nOqHiw1x/0sBXoSVjSWLjkog5h8NHcUPoUPPnr8fRkF8x39HWDZt5P1isHXyV+95kb0N+PJqwMJZ2VU24Qk7aDek1veyZLFTJoJdkXujAA98eSba8LiP2yZTjpOXvr90FAH'; ...
 'sy9ehcZm72CuTT+RXHQ4b5OyLkVla3duWtoLXiCXl/0Q3wuG9p9bkk5Ohv3tB0jEx+v9MHGyAHC+/EqIU1O/ECgwf1RD3v5IV5eVjs89ia6U89VXHBdIvEJfENC4PQJcmGBt2GcQpE9ISuXzARfhtNIXA2L/mCIa'; ...
 'j88deB66zX0vvxDqwv+m+daPor84TqP9LYKq9Wcrb7VdiIQPpRMD6tk55M2s6q2OW5Vu4bkVNcZ7kxCuvZCqiJGwbkehtGjm7Tb2geUwDxObUqWhzCdym1b4pZzovINfB6n4mK8/md/f/iopFX+4Oy/6u77gmgcS'; ...
 '50nAN/+2JEY7jvm/iDhMpxsuMfPvHAUf7gNfQ9UjB69BhtJ60H704lB6ewRcd6/+SXwoBL7zfsQHfYsOANfi4+5DR25oOpe2Ha0gXJriGf9qjpwTBlr2/QY5ufx1MiNVnfpuiRGEL8zqCU4oAMr/Xi0tOHBNE9Gw'; ...
 'wJHyTbnmiWDV1gyKf2WjLtnZEgHfHdo7eG+wA1hUs43ORiVoVZlf/HTKZfB1xx/SkG9+Aa6kn9j+a2WhO6hs7Y/aGwfIoKJjX5qp8yH5sben/fOX74FeV96UJTe/1cTMtewaMO2VHB/uId7p27zg2Pjux2qmxdF4'; ...
 '9Yqx7VMV16a/G4TVzt1PGXEqRMmltyYVUBDsLSTicNiszM2PBbdxu5R+y0L40GM1LTOzsvH58VLGD6sWS8tXaAwVYyG8HuGR0u7t1suGb4/WQcISD/koBl9CG+IS38XRudQOQQzIFYsvOLOe4ms/SxqSZ8NFBBgV'; ...
 '9ok7Qg4bgollEIY77YhNJDTSoWYmZeJUxO6woaZEhEAgM4pTYaQzz6unz5sz9tabfqP3xJ2McPWwv7BFql/U2c/GxP3YC8Txma9zThxXbaVqW34v2bKtguT1SH/hh7VtRIn7rX+3bphxpQt8Efa0rikEgyvyigs2'; ...
 'vHSBnHV8+Uv/Oa8H9ddCd2aT8+ArcfsHVDM/Ax+HfxD+qe4xMvJ0wpys7EpNYvff15a3FgGp5+8jh+uWn28qJ5c903ekqKcddJVFHSpe9T1oVl7+s+n5I/DD5C0ahXeyD96N7M/Yg6/Y3B3zLnT+7Se97rKP5v1V'; ...
 'EwODffMVd10n8kFQ9RbVrI7r4Prjf+rZf+8rEPXHtG5L/1TYsuqpmVXpHSD7bXvflfQhUFt3pvnDzXPhS4rLbzyxJUnyPHl9wmPr8j/qvA7OY/CksMGvAD8eE5/JPLwyEa9MwE2XR7l53k8PPtYX6hEVwLrw9hDH'; ...
 'uf7iTJqfjnP5deXtKTXPFduF9wup8/ZnV6G/VTxAO/D51v3tkGuOV/a6ycSLtweiYsCzi2eG3u5SksuON5z7S8ZuUio/72cn932OznhPCz5/rnCazWoksdq+0t0vn3M3Vs9uijJXaqTy8/5bZM2++LvDOmDIBt9t'; ...
 'XgSTN3DsH1MLcslnur9cpCjF/Nrrfvy8vaDPpkevuNOgcT+nbYruSAKl9syqU86N5J6BwyeCr+5h74fGaC9YoE+g9wkJ8St12oyFGcg4eVYmJW7KSFujSxsDj0rEoxrWx0MUCM8jIh66/T8AAAD//+xZeVwTVx4f'; ...
 'UBAUxQOXFhVRbLVWVykisl1nwhEFTAIELagITsgEIkmGzcHh0VpWQFGr4sFhwfNTsXhfRW0TtKurn1XsigfbpULRFRRWwIPDA3ZmkkmeKRF5uus/+/t8Xn7H/L6/d/3em8l7M4UhcwQBMf6+fjwuQtEAqrxnhSC2'; ...
 'FLejijWiJxuDbgUUvb030segD6WKnBQTFCPUOP1UQSrluIyNOw0xxe3dRVxbIO5Ag+7PFczmCvX4yQDetpt2WRskGhf4ClwvM5w93X+qDAkUHRs9LBr7dOvg9medjbpBp+//4i6coftvxAP7ZW/9+v2iJ6cn89Tf'; ...
 'oPtSRZ2aSCAsxRIKNaE0KGEIQHFKUqMQ+8aqpUmEQZkHPn+tebVBXp5XWmcTDnY8539XmNWn9SK255N9xZJmN86Bgiyvso5OjI6X0k28Xmbx6PqrHgyf/+vi3djK0VXOFelFWn7R0qL4JjujLlQvjy3P243ZPDm/'; ...
 'ZXPKOh37nNW3vPfwbtruJgxmPq2QN8vvnuKWdTHuXc2bs9m80bofVygIn80NEsQEhvACYqi1yQ8S+PKYeJFOPctHB4PeRv34TUaMJDKJTK6ylAjKOCArQRlXs4nNn2Ky84H4fMCfr9AYZX+FyR4gx1OMsodJ8Vfw'; ...
 'SJN/oJSVuR4mLPcTQPYEZKAziSqpsUVxuFyOm+x8XJXAyEpCRSiTiFBA9gVkgcYkC+leG+TJhjizcWUcoabrnWLqPHeKqRF8r1hAVgKyArQrAVnBl4qNshAXg+0M01C6KhaXseOfaHhOk0gjlYn5KkaWkXFCMllv'; ...
 'N98/ustfe4P98tBzjzPaq5j15mZlGe/aBb6JKt7/ShoubnPkDPee4LCQ4vOqc1wetDpylibK1m1qceRsrqrfXvbIkWPJ73xz+QHar5jnE3DlFX6w8Ro2/LUmbUYDFlXW9ws/ih+O2C/2oXhJjKsXyKNlep5Z3bGH'; ...
 '5ksCl9yk+VhdRTONa945bvUWijPvi16vHifzffEndhFTFLWnBl22zEsbufRkndTdG125/NKD6c2p6P2dz9aMtctHLfkt9akpdK2cgf5p16xDDeWk1txvwYWQM7udYrVOovDHH7qotIeHRGUiSRKLficu78hsck7X'; ...
 '1vLa8o7Eb9d6pifPGpufjZ4r5wfax2SjDpkXVmJe2egld1thyYRsNGGR/7ofDmzUugwmbpdS/GpLx+nKJ7la0ZFthQs7crXDOsdEjx+Xp5239GlwvTrPWO+x5jPRzWedsMjft3y66fokbNDJO1Ni/DnY1hzrj3IO'; ...
 'zMLeld/wzX/IatnNf2ucrffP8ec0hzyS0FPScdNaem1AB5177lwk2oHOXR31cHPOfvRd+Y0q8HddlHDwrXF6HSxELK8D9hsUXAf07jnuL7MfxlPr9dpEz8g5E+10s3fNXNt56wH6glv75eBgXCexHfp+5IphOv/Y'; ...
 '9u35I+cy9ZR2U4/5eluP/JY8w7Z+VVm5SCtz8xM+3War/dL984GVRM30LlwZGqVQntj/KAj7msmXfpglP5Z2nZ26cbi22DDectT8Oex4WaKa48jnnyWvRutaJR2D2rnG+t52PSxd2tePaLerQSN8mlxODc1BYd83'; ...
 'oY7lE746pePA4t3sHmf1FayCxru69A7/IGE8NH5qetA/akccw2DxpUvy5lpVhELjG33uF+IORdB4+3z/Y47X26HxM51vl2f+fFQHi//g9sFbM3H48dvJd7EZW+0LXf+2QqejbbvE0PVnhxbnJeVuxbr7v0XjzPcl'; ...
 '+v8WGSENWfN8jM5esupEzIzenAEXrMMz9hHQ7WH3U9jvN5Ze7G2+yhchmENC6KiAke9jIyKmZgwp/gj7pqbhx7gKL+xd+70toscpFLH8v9J8nKxZWxdkHhdm/kbkpSt8DN+VMPk0d39UxIoxCVr2OwR8P8O0R3Hd'; ...
 'dRn/39nQeJf0xZnBMafg3w/pH4dmBTVAr4drNUHRtnftoPf3zBtX5AsSz3Z7PmVpPs4a9ncySTPtxl0vztwCt6N8YhP8ftc4YdfxjOvQ/Snk3Fpl5bUMGq+s9Fm/cO9kaPzIkosv7l66CN1/acPPyw9cDn4D/K03'; ...
 'wvf9XZ3EdWP49P//P379/8cw45R57VLu+r/no+oa98lrKS4mGvInUpw3v+OHfj/lox4ec7xKLuejlvz+iX9WQfs5uwm1r/KDjZd8vEDjUpKMHh44QHnnu2T0XpvnlUqKC24J9oD8fp2ec9P29fmF4rl90ybRfOHo'; ...
 'qKs0rqbW6dF4Kg5sPg742nPnMe8LvzkffZ3zSnrsmfdfD88X2fPuvVRJRQAKBZWZoEKCinoxoASCT2SgX7wUUMJBtwhQSQZOF5FEXKlWGeuJV2pUaj/6cN1oo/tbgVgeJ/quxXyci+jANzJKazsbMYfFz4JFR1S6'; ...
 'Oo/z6dWd19CE63aLNP2ztQX9n004ue0wdhA7mZpLDsNCS8U7YqK+R9cMqdqe8uQids/teyyg3Y1j3/vJ3Y0djVivj08/mv63EOzM7aI7svpvdWl+eyc9k9Rr8x7/8enWB3a6K7YnsdCkdZjQ222FXWejrvxQ65Kc'; ...
 'vvt1tYGCBsFRJ92em3E3HJ+XoHjk2tE3j4ziFPxoU3Zceph5T43r4f0Fa6fzT26wBxt4nBJPkqpTETlPr8fiIhlByWKVmjm6pXgqO64w+fuc+d6r6/Z7x9J9xYJN/ORv7m3BFk/b2VqwoRBr5LQVz8+F/z80Mr0+'; ...
 'rKTQHfr91hBW4ppefwZqPVoj/9v7ChY3rYf54mTQ6QSIJWUyqUpKKvj6C0qamBzxTZGqwuNJpdrMxiMVcaCfP3NHNkNJynkkLkbESlJBhOMSQp0qxMVSDb1wZdQDMxPTbg7Q367uWRyBdg806EydMQTV6EQVKRVD'; ...
 '521+Hk3w3zFCOk3CmqDxeqqGxksYugGN1/f/Vwbf1qdn+cPusWVWxnvtl0mfBInxhJLgKugJo+87mCwwsyFEilqJq8zgzByHiFRqPFZmdCYlEhWhNvMUkeJUIBoAN7fq72jNrGpCQaf+y1ZSpOLh8v8AAAD//0tK'; ...
 'SWRAAkn5KZU+iblJKKLJiUk5qeii6UX5pXkpaKIlqXnFmfl5qKIgM11S0xlQANhMdFGImVGoKqFm+mbmIQkm5qXnpAa7BKWWZYIkUQQDUosy81NQVHrmFZSWoJjKB8QWQMwGxBxAzAIVZ4XyGaFyjFBxASjf2dUv'; ...
 'xDUIot8AST8nE6Z+RiT9TFAWPfUxUqgPOXzYsIQPsj5OqPismSCw034g3EsvfQxY9KGHDwuGPhYGJhYOAUL6mDD0ASETefYxMhG2j97uxBaeGkSEJzZ9NmTqY6CzvloGSvPTTHB+smBE6GcioJ8VGI/MUD7IrJx8'; ...
 'hoxMhnJ4GQoyzwOPe5gZMN0jAcSJW9cdSl16+gBE9MN+GE2ueS5LV8j55l50gJpjD6PJNc/9Rlx5b9o9+1+a6R/vGwbtLzp9pC++ePs+csP/0smgaUKPSuyoEX/DMbwhINLh0yXfJIGI2/aKk3vmtNo+wij/CZnH'; ...
 'BBRhZGQkO13ii/cHzKTlG34ofxoQZ2fmwZsSQJCcmleSWgTnBjGggILEosTcYji3LLWoJDM5FSbggao4CZWbn1Rckpick+qXmJsK5OamlmQgGjEMyfm5Bfl5QMs981JSKxgg+dcBKZywtV84kfwlAOWn5uRkFhTn'; ...
 'Z8KMJhTeIP3MDJjhPWvnwRdfZp20N0+31QtiUHFgvjTHrJORwQFkXgUe85ixmAeyvyW+UbPgx3t7y2fcvsz/lu5vnrwv0fey4/5Df5wXMAL5KYn+5UD5/bHrshhNOKTtqxWrFOy/OO5f6SnouOehyP6CGVvX/v//'; ...
 'HpwvJjCQFt+sUD6ITqyAxBe54dKxyKsq0vyrfc1+q0W/HL/a/29baBa1n9uBUH5gQDMP5m5a6mMkQh+2dIWsTwDISmQgLj0KMKCmRxAuzgS1z+PhyZKc+hVbO46Y9gqDCERfA5I+QaSwgdAsDL7O/sGw/kBxSRHQ'; ...
 'xZjpgxfNPljfAWYOiA8tL+8iuwUWdyDzAvC4H72dBkpvCkCcGNGrdH2TosMGl7I63gkG9vlXTsZevnPIDrne0mAiLT+wQ/mGIPOTSzLLUhlCDMCyhRAqrxRMpUC6VCGp4CKy0BW5pKR3vwMWDuTqn3uY9dzWzI37'; ...
 'ydUfGfBIIaX4rj1V2nlk6K+vEZLkpsD/hwRWn+h6vwbs/w949Etg0X8AiBvE4gun/ThpL8+4qKTzpYLD57CZKfz/2R2S/291Sd/UvD9I3Jwj998Tu+253gnsqxfvmxrIf+LHPC/7xYG2N66rr7dfGPBUytw3xn4u'; ...
 '72+dnfM32q+331k5I1/aPuBAysL4mD12PcL3F1R8PWn/UmGPvctPBQdOlq/PJv97b8+svfuz7Wl/+4OPVzzJeb1qf5PTSv3faa/3PbVe5t/+jmO/UUaRtllZv330otZ/b/+93395w/fq6Vxr9z/38Hvjt1lk//Lr'; ...
 '6df4/+wgu30H0tbZl0N2+/K96oYP55W+7gMAtbjcAg8AAAB2AQAAeJzlVTFOwzAUfQ5pKBIUEOIeTKgLEtCmtKKhQAMtU9ShQpVQVRUWbsDIyBFyFEZGjsDIyMiz4xCnNEkHGBCWXv7/z/7P/nZkV8C2DDg0ZWIF'; ...
 'USvpWBAvTmRls3QM0fJkXCF2nCTfmpMfI+Jt1Sf0GK/W6cY6b6VEZ1OPF1/WVmNlvEY0RjfD3nQwmQynQaDzQyM/mS+KzbXE8+2L7Lo3RHq8pTlb+1WiTzwS78SHAZk0GN/j9m46Gl8js1lzuNn9EjmYl2/qFPlW'; ...
 'Br9UoFs2BlcM+4pkP9c1b/4H28Y88gxDpPfXXEds97Q9xQHh4hwBDtFBHVf06miRcVGDr/gzfpvsbbMnoD1WX59clNlm1NP+Ce0RVX1qXNIPcEGupnol1yBc6iT1PRfUtzVT39MC9e3+aH1dqnjUaauV51X0H84r'; ...
 'RPZ9YOH7fVBF/j2GlI79q/mrBeuNeRj5f63eB+S/O32k/7e+EkzenWbB/Iu+O7J9AnChWbo='; ...
 };
raw=matlab.net.base64decode([chunks{:}]);
assert(numel(raw)==13013&&strcmp(bytesHash179(raw),'65680272e01ee3e38280e0a60cfe5649f66788030841222654a45c3017432e5d'),'REV181:BoundaryBytes');
p=fullfile(work,'REV180_BOUNDARY.mat');writeBytes179(p,raw);q=load(p,'boundary180');rows={};detail={};
actualNext=[0.097888611694721697;0.019051203093595599;-2.30342269480488e-07];stageRows182={};
for i=1:numel(q.boundary180)
 f=q.boundary180{i};assert(~isempty(f)&&~isempty(f.context),'REV181:BoundaryMissing');a=f.context.a;r=f.context.r;old=[f.hold.nu;f.applied(2:3)];old=old(:);
 [hp,ha,labels,sc,ten]=dtValues175(a,r,a.y);np=numel(hp);[hpCT,haCT]=dtValuesCT178(a,r,a.y);assert(max(abs([hp-hpCT;ha-haCT]))<1e-8,'REV181:BoundaryEvaluator');
 isObs=startsWith(string(labels),'CABLE_')|startsWith(string(labels),'DRONE_SPHERE_')|startsWith(string(labels),'LOAD_SPHERE_')|startsWith(string(labels),'LOAD_PROTECT_SPHERE_');isObs=isObs(:)&~strcmp(labels(:),'CABLE_TILT');isObs(np+1:end)=false;assert(any(isObs),'REV181:BoundaryObstacleRows');
 ctHoldTrial183(a,r,old,f.time,data);
 ctHoldNearest184(a,r,old,f.time,data);ctHoldJoint185(a,r,old,f.time,data);
 % Re-evaluate each obstacle/ground stage and top residual along actual hold.
 for js=0:8
  aa=a;aa.H=a.H*js/8;yy=a.y;if js>0,yy=flow171(aa,old,2*js);end
  oo=a.o;oo.angleSDRevision=0;
  gg=CBF_REAL_D2T_ALL_EVAL(yy,old,a.tz,a.P,a.G,a.parts,oo,r.plan);
  for jj=1:numel(gg.names)
   nn=string(gg.names{jj});if ~(startsWith(nn,"CABLE_")&&nn~="CABLE_TILT"||startsWith(nn,"DRONE_SPHERE_")||startsWith(nn,"LOAD_PROTECT_SPHERE_")||startsWith(nn,"LOAD_SPHERE_")||startsWith(nn,"GROUND_")),continue;end
   vv=gg.stages{jj}(:);
   for ss=1:numel(vv),stageRows182(end+1,:)={i,f.time,aa.H,nn,ss,vv(ss),gg.h(jj),min(vv(1:end-1)),gg.last(jj)};end %#ok<AGROW>
  end
 end
 methods={'ACTUAL_APPLIED','CT_DIRECT','DT_AUG_ENDPOINT','DT_AUG_ENERGY'};
 for m=1:numel(methods)
  clock=tic;w=[];status="NO_WITNESS";
  if m==1,w=old;status="ACTUAL_APPLIED";elseif m==2,[w,ok,~,~,~,dd]=direct169(r,a);status=string(dd.status);if ~ok,w=[];end
  elseif all(ha>=0)&&ten>0
   an=a;if m==4,an.wn=energy181(a);end;[w,~,~,status]=solveDT175(an,r,old,ha,sc,0,true,0,1e-6);
  else,status="INITIAL_SET_NEGATIVE_SKIP";end
  hh=nan(size(ha));mn=hh;ep=NaN;dm=NaN;obsEnd=NaN;obsMin=NaN;kernel=false;sampleOK=false;
  if numel(w)==3&&all(isfinite(w))
   kernel=all(w>=a.lo(:)&w<=a.hi(:))&&CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,w(1));mn=ha;minT=ten;
   for j=1:8
    aj=a;aj.H=a.H*j/8;[~,hh,~,~,tt]=dtValues175(a,r,flow171(aj,w,2*j));mn=min(mn,hh);minT=min(minT,tt);
   end
   ep=min(hh./sc);dm=min(mn./sc);obsEnd=min(hh(isObs));obsMin=min(mn(isObs));sampleOK=kernel&&dm>=0&&minT>0;
  end
  if numel(w)~=3,w=nan(3,1);end
  rows(end+1,:)={i,f.time,string(methods{m}),string(status),min(ha(isObs)),f.obstacleH,f.stage,actualNext(i),obsEnd,obsMin,ep,dm,kernel,sampleOK,w(1),w(2),w(3),1000*toc(clock)};
  for j=1:numel(ha),detail(end+1,:)={i,f.time,string(methods{m}),string(labels{j}),ha(j),hh(j),mn(j),sc(j)};end
 end
end
T=cell2table(rows,'VariableNames',{'snapshot','time','method','status','recomputedObstacleH','savedObstacleH','savedLowerStage','actualNextLoggedMinH','predictedEndObstacleH','predictedSampleMinObstacleH','endAugMargin','sampleAugMargin','inputKernelOK','sampleSafe','nu','tauX','tauY','wallMs'});writetable(T,fullfile(data,'ACTUAL_BOUNDARY_REPLAY_181.csv'));
writetable(cell2table(detail,'VariableNames',{'snapshot','time','method','constraint','h0','hEnd','hMin','scale'}),fullfile(data,'ACTUAL_BOUNDARY_ROWS_181.csv'));
writetable(cell2table(stageRows182,'VariableNames',{'snapshot','time','holdTime','constraint','stageIndex','stageValue','h','lower','topResidual'}),fullfile(data,'ACTUAL_STAGE_HOLD_182.csv'));
end

function w=swing182(a)
% REV182 OFFLINE ONLY. Linearized hover feedback for the centre, evaluated
% on the full nonlinear 21-state plant with sampled physical constraints.
% x=[vC_horizontal,q_horizontal,dq_horizontal,b_horizontal,db_horizontal].
% The same gain is applied in both world horizontal axes.
P=a.P;M=P.m+P.mL;g=P.gravity;L=P.cableL;J=P.J(:);
R=rot169(a.y(1:4));om=a.y(5:7);q=a.y(14:16);dq=cross(a.y(17:19),q);
vc=a.y(11:13)-(P.m/M)*L*dq;b=R(:,3);db=R*cross(om,[0;0;1]);
c=CBF_REAL_D2T_ANGLE_ROWS('config');tr=sqrt(2*c.cQ);tv=sqrt(L/g);
persistent key K
now=[P.m,P.mL,L,g,a.H,tr];if isempty(key)||~isequal(now,key)
 A=zeros(5);A(1,4)=g;A(2,3)=1;A(3,[2,4])=-M*g/(P.m*L);A(4,5)=1;
 B=[0;0;0;0;1];E=expm([A,B;zeros(1,6)]*a.H);Ad=E(1:5,1:5);Bd=E(1:5,6);
 % Trial normalized costs, not flight bounds or a certified invariant set.
 Q=diag(1./[.5,.15,.15/tv,.3,.3/tr].^2);Ru=1/(.3/tr^2)^2;
 S=Q;
 for j=1:2000
  G=(Ru+Bd.'*S*Bd)\(Bd.'*S*Ad);Sn=Q+Ad.'*S*Ad-Ad.'*S*Bd*G;Sn=(Sn+Sn.')/2;
  if norm(Sn-S,'fro')<=1e-11*max(1,norm(Sn,'fro')),S=Sn;break;end
  S=Sn;
 end
 K=(Ru+Bd.'*S*Bd)\(Bd.'*S*Ad);assert(max(abs(eig(Ad-Bd*K)))<1,'REV182:HoverFeedback');key=now;
 end
 ux=-K*[vc(1),vc(2);q(1),q(2);dq(1),dq(2);b(1),b(2);db(1),db(2)];
 % Desired inertial tilt acceleration -> body roll/pitch torque. The
 % nonlinear coupling and actual yaw are retained in the plant rollout.
 ab=cross([0;0;1],R.'*[ux(:);0]);tau=cross(om,J.*om)+J.*ab;
 Tstar=M*max(0,g-vc(3)/tv)/max(b(3),cosd(a.o.bodyDeg));
 nu=(Tstar-a.y(20))/tr^2-2*a.y(21)/tr;
 w=min(a.hi(:),max(a.lo(:),[nu;tau(1:2)]));
end

function selftestDrift182(data)
% Test the no-nearby-obstacle branch and the two guide properties.
o=directionOptions158();o=stallOptions162(o,.025);
o.freeDamping182=true;o.levelDetour182=true;
o.referenceDirection182=[0;1;0];o.referenceWeight182=1;
p=[.2;8;1];pd=p+[0;0;2];n=[0;1;0];ev=[-.966;0;0];
v=geoTerm171(struct([]),p,pd,ev,n,1,o);
assert(norm(v-o.crossDamping*ev)<1e-12,'REV182:FreeDamping');
part=struct('kind','sphere','center',[.2;9;2.1],'params',struct('radius',.5),'obstacleName','test','componentIndex',1);
s=struct('detourAxis',zeros(3,1),'detourName','','detourComponent',NaN);
[guide,~,tangent]=detourGuide(s,part,p,pd,[0;-1;.01],zeros(3,1),o);
rad=(p+pd)/2-part.center(:);rad=rad/norm(rad);
assert(abs(guide(3))<1e-12&&abs(dot(rad,tangent))<1e-12&&dot(rad,guide)>=-1e-12,'REV182:LevelGuide');
writetable(table(norm(v),guide(3),dot(rad,tangent),dot(rad,guide), ...
 'VariableNames',{'freeDampingNorm','levelGuideZ','radialTangentDot','radialGuideDot'}),fullfile(data,'DRIFT_GUIDE_SELFTEST_182.csv'));
end


function ctHoldTrial183(a,r,old,time,data)
% Offline only. Maximize sampled normalized obstacle/ground top residual
% over the FULL physical box, retaining all current direct CT rows.
% This does not repair an already-negative lower stage or certify a hold.
clock=tic;[A,b,meta]=rows169(r,a);S=a.S(:);lo=a.lo(:);hi=a.hi(:);span=hi-lo;free=span>0;
sel=find(startsWith(string(r.names),'GROUND_')|startsWith(string(r.names),'DRONE_SPHERE_')|startsWith(string(r.names),'LOAD_SPHERE_')|startsWith(string(r.names),'LOAD_PROTECT_SPHERE_')|(startsWith(string(r.names),'CABLE_')&string(r.names)~="CABLE_TILT"));
assert(~isempty(sel),'REV183:HoldRows');
scale=meta.scale(sel);scnames=string(r.names(sel));scnames=scnames(:);scale=scale(:);
old=old(:);z0=(min(hi(free),max(lo(free),old(free)))-lo(free))./span(free);
map=@(z)mapDT175(z(1:sum(free)),lo,span,free);
[base,~,~,~]=holdTop183(a,r,old,scnames,scale,2);t0=min(base);zz=[z0;max(-1e6,min(1e6,t0))];
w=old;flag=NaN;calls=0;status="NO_NLP_CANDIDATE";
try
 opt=optimoptions('fmincon','Algorithm','sqp','Display','off','MaxIterations',20,'MaxFunctionEvaluations',100,'ConstraintTolerance',1e-9,'OptimalityTolerance',1e-8,'FiniteDifferenceStepSize',1e-4);
 [z,~,flag]=fmincon(@(z)-z(end),zz,[],[],[],[],[zeros(sum(free),1);-1e6],[ones(sum(free),1);1e6],@con,opt);
 if numel(z)==numel(zz)&&all(isfinite(z)),w=map(z);status="LOCAL_NLP_CANDIDATE";end
catch ME,status="NLP_ERROR_"+string(ME.identifier);end
rows={};
for k=1:2
 if k==1,v=old;label="APPLIED";st="LOG_INPUT";else,v=w;label="HOLD_MAXMIN";st=status;end
 [top,low,h,initialLow]=holdTop183(a,r,v,scnames,scale,16);
 cur=min(A*(v./S)+b);kernel=all(v>=lo&v<=hi)&&CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,v(1));
 rows(end+1,:)={time,label,st,flag,calls,min(top),initialLow,low,h,cur,kernel,kernel&&cur>=-1e-9&&min(top)>=0,initialLow>=0,v(1),v(2),v(3),1000*toc(clock)};
end
T=cell2table(rows,'VariableNames',{'time','method','status','solverFlag','nlpCalls','minNormalizedTop16','initialLowerRawMin','holdLowerRawMin','holdPhysicalHMin','currentRowMin','inputKernelOK','sampledTopAndCurrentOK','initialLowerOK','nu','tauX','tauY','wallMsCumulative'});
append183(T,fullfile(data,'CT_HOLD_MAXMIN_183.csv'));
 function [c,ceq]=con(z)
  calls=calls+1;ceq=[];v=map(z);[top,~,~,~]=holdTop183(a,r,v,scnames,scale,2);c=[-A*(v./S)-b;z(end)-top];
 end
end

function [top,low,h,initialLow]=holdTop183(a,r,w,names,scale,N)
% N+1 samples. Old row scales are fixed for comparison, not bounds.
top=[];low=inf;h=inf;initialLow=inf;oo=a.o;oo.angleSDRevision=0;
for k=0:N
 aa=a;aa.H=a.H*k/N;y=a.y;if k>0,y=flow171(aa,w,max(2,ceil(16*k/N)));end
 g=CBF_REAL_D2T_ALL_EVAL(y,w,a.tz,a.P,a.G,a.parts,oo,r.plan);
 [ok,ix]=ismember(names,string(g.names));assert(all(ok),'REV183:HoldRowIdentity');
 ggtop=g.last(:);top=[top;ggtop(ix(:))./scale]; %#ok<AGROW>
 for j=ix(:).'
  v=g.stages{j}(:);ll=min(v(1:end-1));low=min(low,ll);h=min(h,g.h(j));if k==0,initialLow=min(initialLow,ll);end
 end
end
end

function filteredSwing183(a,r,f,data)
% Offline only: same SWING_LQR controller, augmented endpoint projection
% only if its sampled hold is unsafe. No HLC preview, no online changes.
% Numerical feasibility only; cap the number of local NLP calls to bound test work.
clock=tic;an=a;N=ceil(4/a.H);budget=20;solves=0;completed=0;quiet=0;minAll=inf;lastRejected=NaN;why="WINDOW_COMPLETE";firstQuiet=NaN;
for k=1:N
 [~,h0,~,sc,t0]=dtValues175(an,r,an.y);scaleT=max(1,(an.P.m+an.P.mL)*an.P.gravity);initial=min([h0./sc;t0/scaleT]);minAll=min(minAll,initial);
 if initial<=0,why="INITIAL_NONPOSITIVE";break;end
 K=CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),an.H,an.thrustBounds);if ~K.ok,why="INPUT_SET_EMPTY";break;end
 an.lo(1)=K.nu(1);an.hi(1)=K.nu(2);an.wn=swing182(an);old=an.wn;
 [ok,y,margin]=swingHold183(an,r,old,sc,scaleT);
 if ~ok
  lastRejected=margin;if solves>=budget,why="OFFLINE_NLP_BUDGET";break;end
  solves=solves+1;[w,~,~,st]=solveDT175(an,r,old,h0,sc,0,true,0,1e-6);
  if numel(w)~=3||any(~isfinite(w))||contains(st,"BEST_TRIED_NOT_FEASIBLE"),why="NO_ENDPOINT_WITNESS";break;end
  [ok,y,margin]=swingHold183(an,r,w,sc,scaleT);
  if ~ok,lastRejected=margin;why="NO_DENSE_SAMPLE_WITNESS";break;end
 end
 an.y=y;completed=k;minAll=min(minAll,margin);dq=cross(y(17:19),y(14:16));vD=y(11:13)-an.P.cableL*dq;
 if max([norm(vD),norm(y(11:13)),an.P.cableL*norm(dq)])<=.05,quiet=quiet+1;else,quiet=0;end
 if quiet*a.H>=.25&&isnan(firstQuiet),firstQuiet=(k-quiet+1)*a.H;end
end
y=an.y;dq=cross(y(17:19),y(14:16));vD=y(11:13)-an.P.cableL*dq;
T=table(string(f.name),f.idx,f.time,completed,N,completed*a.H,why,solves,budget,minAll,lastRejected,firstQuiet,quiet*a.H,norm(y(11:13)),norm(vD),norm(dq),norm(y(8:10)-a.y(8:10)),1000*toc(clock), ...
 'VariableNames',{'file','savedIndex','time','completedHolds','requestedHolds','elapsedModelSeconds','status','nlpCalls','nlpBudget','minAcceptedMargin','lastRejectedMargin','firstQuietStart','finalQuietDuration','endLoadSpeed','endDroneSpeed','endCableRate','loadDisplacement','wallMs'});
append183(T,fullfile(data,'FILTERED_SWING_183.csv'));
end

function [ok,y,mn]=swingHold183(a,r,w,sc,scaleT)
ok=false;y=a.y;mn=-inf;
if any(w<a.lo(:)|w>a.hi(:))||~CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,w(1)),return;end
[~,hh,~,~,ten]=dtValues175(a,r,a.y);mn=min([hh./sc;ten/scaleT]);
for j=1:8
 aa=a;aa.H=a.H*j/8;y=flow171(aa,w,2*j);[~,hh,~,~,ten]=dtValues175(a,r,y);mn=min(mn,min([hh./sc;ten/scaleT]));
end
ok=isfinite(mn)&&mn>0;
end

function append183(T,p)
if isfile(p),writetable(T,p,'WriteMode','append','WriteVariableNames',false);else,writetable(T,p);end
end


function ctHoldNearest184(a,r,old,time,data)
% Diagnostic: nearest old applied input, not max-margin saturation.
% Current CT rows + sampled top residual; no claims for lower-negative initial set.
clock=tic;[A,b,meta]=rows169(r,a);S=a.S(:);lo=a.lo(:);hi=a.hi(:);span=hi-lo;free=span>0;
sel=find(startsWith(string(r.names),'GROUND_')|startsWith(string(r.names),'DRONE_SPHERE_')|startsWith(string(r.names),'LOAD_SPHERE_')|startsWith(string(r.names),'LOAD_PROTECT_SPHERE_')|(startsWith(string(r.names),'CABLE_')&string(r.names)~="CABLE_TILT"));
names=string(r.names(sel));names=names(:);scale=meta.scale(sel);scale=scale(:);old=old(:);map=@(z)mapDT175(z,lo,span,free);
z0=(min(hi(free),max(lo(free),old(free)))-lo(free))./span(free);W=a.W(:);obj=@(z)sum(W.*((map(z)-old)./S).^2);calls=0;flag=NaN;w=map(z0);status="BASE_CANDIDATE";pad=1e-6;
if any(free)
 try
  opt=optimoptions('fmincon','Algorithm','sqp','Display','off','MaxIterations',20,'MaxFunctionEvaluations',100,'ConstraintTolerance',1e-9,'FiniteDifferenceStepSize',1e-4);
  [z,~,flag]=fmincon(obj,z0,[],[],[],[],zeros(sum(free),1),ones(sum(free),1),@con,opt);
  if all(isfinite(z)),w=map(z);status="LOCAL_NLP_CANDIDATE";end
 catch ME,status="NLP_ERROR_"+string(ME.identifier);end
end
[top,low,h,initialLow]=holdTop183(a,r,w,names,scale,16);cur=min(A*(w./S)+b);kernel=all(w>=lo&w<=hi)&&CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,w(1));
T=table(time,status,flag,calls,min(top),initialLow,low,h,cur,kernel,kernel&&cur>=-1e-9&&min(top)>=0,initialLow>=0,w(1),w(2),w(3),sum(W.*((w-old)./S).^2),1000*toc(clock),'VariableNames',{'time','status','solverFlag','nlpCalls','minNormalizedTop16','initialLowerRawMin','holdLowerRawMin','holdPhysicalHMin','currentRowMin','inputKernelOK','sampledTopAndCurrentOK','initialLowerOK','nu','tauX','tauY','weightedChangeFromApplied','wallMs'});
append183(T,fullfile(data,'CT_HOLD_NEAREST_184.csv'));
 function [c,ceq]=con(z)
 calls=calls+1;ceq=[];v=map(z);[top,~,~,~]=holdTop183(a,r,v,names,scale,2);c=[-A*(v./S)-b;pad-top];
 end
end
function [w,status]=denseProjection184(a,r,old,sc,scaleT)
% Full actuator box. Three positive-time nodes constrain numerical trajectory.
% Independent 8-node check by caller; no interval certificate.
lo=a.lo(:);hi=a.hi(:);span=hi-lo;free=span>0;old=old(:);map=@(z)mapDT175(z,lo,span,free);W=a.W(:);S=a.S(:);
z0=(min(hi(free),max(lo(free),old(free)))-lo(free))./span(free);obj=@(z)sum(W.*((map(z)-old)./S).^2);w=map(z0);status="DENSE_TRIAL";
if any(free)
 try
 opt=optimoptions('fmincon','Algorithm','sqp','Display','off','MaxIterations',15,'MaxFunctionEvaluations',60,'ConstraintTolerance',1e-9,'FiniteDifferenceStepSize',1e-4);
 [z,~,~]=fmincon(obj,z0,[],[],[],[],zeros(sum(free),1),ones(sum(free),1),@con,opt);if all(isfinite(z)),w=map(z);end
 catch ME,status="DENSE_ERROR_"+string(ME.identifier);end
end
[c,~]=con((w(free)-lo(free))./span(free));
if any(c>1e-9)||~CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,w(1)),status=status+"|BEST_TRIED_NOT_FEASIBLE";else,status="DENSE_NUMERICAL_WITNESS";end
 function [c,ceq]=con(z)
 ceq=[];v=map(z);c=[];
 for j=1:3
 aa=a;aa.H=a.H*j/3;y=flow171(aa,v,2*j);[~,hh,~,~,ten]=dtValues175(a,r,y);c=[c;1e-6-hh./sc;1e-6-ten/scaleT]; %#ok<AGROW>
 end
 end
end

function filteredSwing184(a,r,f,data)
% Offline only: same SWING_LQR controller, augmented endpoint projection
% only if its sampled hold is unsafe. No HLC preview, no online changes.
% Numerical feasibility only; cap the number of local NLP calls to bound test work.
clock=tic;an=a;N=ceil(4/a.H);budget=20;solves=0;completed=0;quiet=0;minAll=inf;lastRejected=NaN;why="WINDOW_COMPLETE";firstQuiet=NaN;
for k=1:N
 [~,h0,~,sc,t0]=dtValues175(an,r,an.y);scaleT=max(1,(an.P.m+an.P.mL)*an.P.gravity);initial=min([h0./sc;t0/scaleT]);minAll=min(minAll,initial);
 if initial<=0,why="INITIAL_NONPOSITIVE";break;end
 K=CBF_REAL_D2T_INPUT_KERNEL(an.y(20),an.y(21),an.H,an.thrustBounds);if ~K.ok,why="INPUT_SET_EMPTY";break;end
 an.lo(1)=K.nu(1);an.hi(1)=K.nu(2);an.wn=swing182(an);old=an.wn;
 [ok,y,margin]=swingHold183(an,r,old,sc,scaleT);
 if ~ok
  lastRejected=margin;if solves>=budget,why="OFFLINE_NLP_BUDGET";break;end
  solves=solves+1;[w,st]=denseProjection184(an,r,old,sc,scaleT);
  if numel(w)~=3||any(~isfinite(w))||contains(st,"BEST_TRIED_NOT_FEASIBLE"),why="NO_ENDPOINT_WITNESS";break;end
  [ok,y,margin]=swingHold183(an,r,w,sc,scaleT);
  if ~ok,lastRejected=margin;why="NO_DENSE_SAMPLE_WITNESS";break;end
 end
 an.y=y;completed=k;minAll=min(minAll,margin);dq=cross(y(17:19),y(14:16));vD=y(11:13)-an.P.cableL*dq;
 if max([norm(vD),norm(y(11:13)),an.P.cableL*norm(dq)])<=.05,quiet=quiet+1;else,quiet=0;end
 if quiet*a.H>=.25&&isnan(firstQuiet),firstQuiet=(k-quiet+1)*a.H;end
end
y=an.y;dq=cross(y(17:19),y(14:16));vD=y(11:13)-an.P.cableL*dq;
T=table(string(f.name),f.idx,f.time,completed,N,completed*a.H,why,solves,budget,minAll,lastRejected,firstQuiet,quiet*a.H,norm(y(11:13)),norm(vD),norm(dq),norm(y(8:10)-a.y(8:10)),1000*toc(clock), ...
 'VariableNames',{'file','savedIndex','time','completedHolds','requestedHolds','elapsedModelSeconds','status','nlpCalls','nlpBudget','minAcceptedMargin','lastRejectedMargin','firstQuietStart','finalQuietDuration','endLoadSpeed','endDroneSpeed','endCableRate','loadDisplacement','wallMs'});
append183(T,fullfile(data,'FILTERED_SWING_DENSE_184.csv'));
end

function ctHoldJoint185(a,r,old,time,data)
% Offline diagnostic. Unlike top-only trial, require initial and sampled
% lower stages, physical h, augmented angle/tension rows and current CT rows.
% Finite collocation + independent dense check, NOT an interval certificate.
clock=tic;[A,b,meta]=rows169(r,a);S=a.S(:);lo=a.lo(:);hi=a.hi(:);span=hi-lo;free=span>0;W=a.W(:);old=old(:);
sel=find(startsWith(string(r.names),'GROUND_')|startsWith(string(r.names),'DRONE_SPHERE_')|startsWith(string(r.names),'LOAD_SPHERE_')|startsWith(string(r.names),'LOAD_PROTECT_SPHERE_')|(startsWith(string(r.names),'CABLE_')&string(r.names)~="CABLE_TILT"));
if isempty(sel),return;end
names=string(r.names(sel));names=names(:);scale=meta.scale(sel);scale=scale(:);[~,hh,~,sc,ten]=dtValues175(a,r,a.y);scaleT=max(1,(a.P.m+a.P.mL)*a.P.gravity);
[~,~,~,initialLow]=holdTop183(a,r,old,names,scale,2);initial=min([hh./sc;ten/scaleT]);calls=0;flag=NaN;w=old;status="BASE_CANDIDATE";
base=metrics(w,16);baseKernel=kernel(w);initialOK=initialLow>=-1e-9&&initial>0;
if ~initialOK,status="INITIAL_SET_OUTSIDE";
elseif baseKernel&&all(base>=0),status="BASE_DENSE_WITNESS";
elseif any(free)
 map=@(z)mapDT175(z,lo,span,free);z0=(min(hi(free),max(lo(free),old(free)))-lo(free))./span(free);obj=@(z)sum(W.*((map(z)-old)./S).^2);
 try
  opt=optimoptions('fmincon','Algorithm','sqp','Display','off','MaxIterations',18,'MaxFunctionEvaluations',90,'ConstraintTolerance',1e-9,'FiniteDifferenceStepSize',1e-4);
  [z,~,flag]=fmincon(obj,z0,[],[],[],[],zeros(sum(free),1),ones(sum(free),1),@con,opt);
  if all(isfinite(z)),w=map(z);status="LOCAL_NLP_CANDIDATE";end
 catch ME,status="NLP_ERROR_"+string(ME.identifier);end
end
v=metrics(w,16);ok=initialOK&&kernel(w)&&all(v>=0);if ok,status=status+"|DENSE_NUMERICAL_WITNESS";else,status=status+"|NO_WITNESS";end
T=table(time,status,initialOK,initialLow,initial,base(1),base(2),base(3),base(4),base(5),v(1),v(2),v(3),v(4),v(5),kernel(w),ok,flag,calls,w(1),w(2),w(3),sum(W.*((w-old)./S).^2),1000*toc(clock), ...
 'VariableNames',{'time','status','initialSetOK','initialLowerRaw','initialAugMargin','baseTop','baseLower','baseH','baseAug','baseCurrent','trialTop','trialLower','trialH','trialAug','trialCurrent','kernelOK','denseNumericalWitness','solverFlag','constraintCalls','nu','tauX','tauY','weightedChange','wallMs'});
append183(T,fullfile(data,'CT_JOINT_HOLD_185.csv'));
 function ok=kernel(u)
 ok=all(u>=lo&u<=hi)&&CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,u(1));
 end
 function v=metrics(u,N)
 [top,low,h]=holdTop183(a,r,u,names,scale,N);aug=initial;
 for jj=1:N
  aa=a;aa.H=a.H*jj/N;y=flow171(aa,u,max(2,ceil(16*jj/N)));[~,hx,~,~,tx]=dtValues175(a,r,y);aug=min(aug,min([hx./sc;tx/scaleT]));
 end
 v=[min(top);low;h;aug;min(A*(u./S)+b)];
 end
 function [c,ceq]=con(z)
 calls=calls+1;ceq=[];try,v=metrics(map(z),2);c=-v;c(1)=c(1)+1e-6;catch,c=1e3*ones(5,1);end
 end
end

function filteredPair185(a,r,f,data)
% OFFLINE two-period numerical lookahead. Two independent inputs; full
% state-dependent physical box at each stage. No recursive feasibility claim.
clock=tic;an=a;N=ceil(4/a.H);budget=12;solves=0;completed=0;quiet=0;minAll=inf;firstQuiet=NaN;why="WINDOW_COMPLETE";carry=[];checks=0;lastMargin=NaN;lastFlag=NaN;
for k=1:N
 [~,h0,~,sc,t0]=dtValues175(an,r,an.y);scaleT=max(1,(an.P.m+an.P.mL)*an.P.gravity);initial=min([h0./sc;t0/scaleT]);minAll=min(minAll,initial);
 if initial<=0,why="INITIAL_NONPOSITIVE";break;end
 [an,valid]=pairBounds185(an);if ~valid,why="INPUT_SET_EMPTY";break;end
 old=swing182(an);C=[old,carry,level174(an),brake180(an),arrest171(an)];C=unique(C.','rows','stable').';found=false;
 for i=1:size(C,2)
  u=C(:,i);checks=checks+1;[ok,y,m]=swingHold183(an,r,u,sc,scaleT);if ~ok,lastMargin=m;continue;end
  next=an;next.y=y;[next,valid]=pairBounds185(next);if ~valid,continue;end
  D=[swing182(next),level174(next),brake180(next),arrest171(next)];D=unique(D.','rows','stable').';
  for j=1:size(D,2)
   checks=checks+1;[ok,~,m2]=swingHold183(next,r,D(:,j),sc,scaleT);
   if ok,found=true;v=D(:,j);margin=min(m,m2);break;else,lastMargin=m2;end
  end
  if found,break;end
 end
 if ~found
  if solves>=budget,why="OFFLINE_PAIR_NLP_BUDGET";break;end
  solves=solves+1;[u,v,found,y,margin,lastFlag]=pairNLP185(an,r,old,sc,scaleT);
  if ~found,lastMargin=margin;why="NO_TWO_HOLD_NUMERICAL_WITNESS";break;end
 end
 % Apply only first input. Next input is a witness/candidate, not committed.
 an.y=y;carry=v;completed=k;minAll=min(minAll,margin);dq=cross(y(17:19),y(14:16));vD=y(11:13)-an.P.cableL*dq;
 if max([norm(vD),norm(y(11:13)),an.P.cableL*norm(dq)])<=.05,quiet=quiet+1;else,quiet=0;end
 if quiet*a.H>=.25&&isnan(firstQuiet),firstQuiet=(k-quiet+1)*a.H;end
end
y=an.y;dq=cross(y(17:19),y(14:16));vD=y(11:13)-an.P.cableL*dq;
T=table(string(f.name),f.idx,f.time,completed,N,completed*a.H,why,solves,budget,checks,lastFlag,minAll,lastMargin,firstQuiet,quiet*a.H,norm(y(11:13)),norm(vD),norm(dq),norm(y(8:10)-a.y(8:10)),1000*toc(clock), ...
 'VariableNames',{'file','savedIndex','time','completedHolds','requestedHolds','elapsedModelSeconds','status','pairNLPCalls','pairNLPBudget','finiteHoldChecks','lastSolverFlag','minAcceptedTwoHoldMargin','lastRejectedMargin','firstQuietStart','finalQuietDuration','endLoadSpeed','endDroneSpeed','endCableRate','loadDisplacement','wallMs'});
append183(T,fullfile(data,'FILTERED_PAIR_185.csv'));
end

function [a,ok]=pairBounds185(a)
K=CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds);ok=K.ok;if ok,a.lo(1)=K.nu(1);a.hi(1)=K.nu(2);end
end

function [u,v,ok,y,margin,flag]=pairNLP185(a,r,old,sc,scaleT)
% Six normalized decision variables, second thrust box recomputed from
% first endpoint. Solver failure is not proof of physical infeasibility.
lo=a.lo(:);span=a.hi(:)-lo;S=a.S(:);W=a.W(:);z0=[min(1,max(0,(old-lo)./max(span,realmin)));.5*ones(3,1)];
u=old;v=old;ok=false;y=a.y;margin=-inf;flag=NaN;
try
 [~,~,next,good]=unpack(z0);if good,z0(4:6)=min(1,max(0,(swing182(next)-next.lo(:))./max(next.hi(:)-next.lo(:),realmin)));end
 opt=optimoptions('fmincon','Algorithm','sqp','Display','off','MaxIterations',15,'MaxFunctionEvaluations',90,'ConstraintTolerance',1e-9,'FiniteDifferenceStepSize',1e-4);
 [z,~,flag]=fmincon(@objective,z0,[],[],[],[],zeros(6,1),ones(6,1),@con,opt);
 [u,v,next,good]=unpack(z);if ~good,return;end
 [ok1,y,m1]=swingHold183(a,r,u,sc,scaleT);if ~ok1,margin=m1;return;end
 next.y=y;[next,good]=pairBounds185(next);if ~good,return;end
 [ok2,~,m2]=swingHold183(next,r,v,sc,scaleT);margin=min(m1,m2);ok=ok1&&ok2;
catch
 ok=false;
end
 function [u,v,next,good]=unpack(z)
 u=lo+span.*z(1:3);next=a;v=zeros(3,1);good=false;
 if ~CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),a.H,a.thrustBounds,u(1)),return;end
 next.y=flow171(a,u,16);[next,good]=pairBounds185(next);if ~good,return;end
 v=next.lo(:)+(next.hi(:)-next.lo(:)).*z(4:6);good=CBF_REAL_D2T_INPUT_KERNEL(next.y(20),next.y(21),next.H,next.thrustBounds,v(1));
 end
 function J=objective(z)
 try,[uu,vv,next,good]=unpack(z);if ~good,J=1e6;return;end;J=sum(W.*((uu-old)./S).^2)+sum(W.*((vv-swing182(next))./S).^2);catch,J=1e6;end
 end
 function [c,ceq]=con(z)
 ceq=[];c=1e3*ones(2,1);
 try
  [uu,vv,next,good]=unpack(z);if ~good,return;end
  c=1e-6-[sample(a,uu);sample(next,vv)];
 catch
 end
 end
 function mn=sample(a0,w)
 mn=inf;for j=1:3,aa=a0;aa.H=a0.H*j/3;yy=flow171(aa,w,2*j);[~,hh,~,~,ten]=dtValues175(a0,r,yy);mn=min(mn,min([hh./sc;ten/scaleT]));end
 end
end

function commonContract185(data)
% Same physical profile, different input representations; synthetic contract
% test only (not ID1/2/virtual closed-loop validation).
rows={};for H=[.020,.025,.040]
 q=ceil(.4/H-1e-10);o=struct('alongReturnCap',.5,'crossReturnCap',.35,'returnGain',.6,'crossDamping',.25,'forwardLook',.75,'backLook',.25,'margin',.15,'quietSamples',q,'zeroDirectionSpeed',.005,'fullDirectionSpeed',.05,'stallSpeed',.035,'stallSamples',2*q);
 z=struct('inputProfileKind','ZOH','cbfEnabled',true);d=z;d.inputProfileKind='QUADRATIC_THRUST';d.paperTorqueBounds=repmat([-1,1],3,1);
 cr=struct('tmp',[8;0;0;0],'input',[8;0;0;0],'physicalApplicationCommitted',true);
 c=struct('success',true,'appliedWithoutCertificate',false,'nominalFeasible',true,'maxViolation',0,'stageValues',0,'paperAdmissibleNuAfterViability',[-100;100],'paperNominalNuRaw',0);
 c.paperHold=struct('active',true,'T0',8,'q0',0,'nu',0,'Tend',8,'qEnd',0,'dt',H);cr.cbf=c;
 p=[1;0;1];pd=p+[0;0;2];v=zeros(3,1);jet=zeros(28,1);jet(1:3)=[0;0;1];jet(5:7)=[.5;0;0];st1=phaseInit151();st2=st1;blend=-expm1(-H/.15);maxJet=0;matches=0;
 for k=1:ceil(2/H)
  cr.input(2)=.1*double(k<=2);a=CBF_TRAJ_PHYSICAL_PACKET(cr,H,z);b=CBF_TRAJ_PHYSICAL_PACKET(cr,H,d);e1=CBF_TRAJ_PHYSICAL_EVENT(a);e2=CBF_TRAJ_PHYSICAL_EVENT(b);
  assert(a.valid&&b.valid&&isequal(a.nominal,b.nominal)&&isequal(a.applied,b.applied)&&e1.active==e2.active&&e1.returnGate==e2.returnGate,'REV185:CommonProfileContract');
  [st1,j1,g1]=CBF_TRAJ_CORRECTION_STEP(st1,e1,p,v,pd,jet,[],blend,o);[st2,j2,g2]=CBF_TRAJ_CORRECTION_STEP(st2,e2,p,v,pd,jet,[],blend,o);
  assert(isequaln(st1,st2)&&isequaln(j1,j2)&&strcmp(g1.reason,g2.reason)&&isequal(j1(9:28),jet(9:28)),'REV185:CommonLawContract');maxJet=max(maxJet,norm(j1-j2,inf));matches=matches+1;
 end
 rows(end+1,:)={H,matches,maxJet,true}; %#ok<AGROW>
end
writetable(cell2table(rows,'VariableNames',{'dt','matchedCycles','maxJetDifference','contractPassed'}),fullfile(data,'COMMON_PROFILE_CONTRACT_185.csv'));
end

% ---- REV186: focused trajectory geometry experiments (no physical input calls) ----
function o=geometryOptions186(o,cfg,L,world)
% Match the ID3 geometry descriptor exactly, using enabled CBF shapes only.
P=struct('cableL',L);G=CBF_COMMON_GEOMETRY(P,struct());
G.cableCenterFromLoad=.5;G.cableAxisShort=cfg.paperCableRadiusM;
G.cableAxisLong=max(L/2+cfg.paperCableAxialMarginM,G.cableAxisShort);
f=struct('cableObstacleEnabled',cfg.paperCableObstacleEnabled,'droneSphereEnabled',cfg.paperDroneSphereEnabled,'loadSphereEnabled',cfg.paperLoadSphereEnabled,'offset',cfg.paperLoadSphereOffsetM);
o.shapes186=dtShapes178(P,G,f);assert(~isempty(o.shapes186),'REV186:NoShapes');
o.floor186=logical(cfg.paperGroundEnabled);o.floorZ186=cfg.paperGroundZ;
if o.floor186
 assert(isfield(world,'ground')&&isstruct(world.ground)&&strcmp(world.ground.kind,'halfspace')&&norm(world.ground.normal(:)-[0;0;1])<1e-10,'REV186:GroundInterface');
 assert(abs(world.ground.point(3)-o.floorZ186)<1e-10,'REV186:GroundZMismatch','Scene and CBF floor heights differ.');
end
% Guide-only reserve, reusing existing obstacle screening margin; not a new CBF clearance.
o.floorReserve186=o.margin;
% Configuration-specific provider only. No new inflation of the existing shapes.
if isfield(o,'common205')&&o.common205
 ng=[];pg=zeros(3,1);if o.floor186,ng=[0;0;1];pg(3)=o.floorZ186;end
 o.geometrySpec205=struct('systemDefinitions',o.shapes186,'groundDefinitions',o.shapes186,'groundNormal',ng,'groundPoint',pg);
end
end

function v=geoTerm186(parts,p,pD,ev,n,w,o,active)
% Additional damping in the 3D tangent space, after the existing along term.
% No absolute velocity cap and no extra damping of an underspeed along the reference.
along=dot(n,ev);da=-.5*w*along;if ~active,da=min(0,da);end
e=ev+n*da; e=e-w*n*min(0,dot(n,e));
v=o.crossDamping*e;
if isempty(parts),return;end
mid=(p+pD)/2;half=(pD-p)/2;N=zeros(3,0);
for k=1:numel(parts)
 q=parts(k);d=mid-q.center(:);r=norm(d);if r<1e-10,v=zeros(3,1);return;end;z=d/r;
 if strcmp(q.kind,'ellipsoid'),sup=norm(q.params.axes(:).*(q.R.'*z));elseif strcmp(q.kind,'sphere'),sup=q.params.radius;else,error('REV186:PartKind');end
 if r-sup-abs(dot(z,half))<=o.margin+o.forwardLook,N(:,end+1)=z;end %#ok<AGROW>
end
if isempty(N),return;end
[U,S,~]=svd(N,'econ');r=sum(diag(S)>1e-9);P=eye(3)-U(:,1:r)*U(:,1:r).';
v=relativeExcess169(P*e,o.crossReturnCap);
end

function [centers,Q,hg]=guideShapes186(p,pD,o)
% A frozen translation of the configured shapes; not a prediction of rotation.
L=norm(pD-p);assert(L>1e-10,'REV186:CableLength');a=(pD-p)/L;
sh=o.shapes186;centers=zeros(3,numel(sh));Q=zeros(3,3,numel(sh));hg=inf;
for j=1:numel(sh)
 centers(:,j)=p+sh(j).f*(pD-p);Q(:,:,j)=sh(j).s^2*eye(3)+(sh(j).l^2-sh(j).s^2)*(a*a.');
 if o.floor186,hg=min(hg,centers(3,j)-o.floorZ186-sqrt(Q(3,3,j)));end
end
end

function B=guidePairs186(parts,centers,Q)
% Fixed candidate separating axes with exact ellipsoid support on each axis.
B=struct('d',{},'Qo',{},'Qs',{},'A',{},'offset',{},'h0',{},'n',{},'partIndex',{});
for k=1:numel(parts)
 [c,Qo]=dtPart178(parts(k),k);
 for j=1:size(centers,2)
  Qs=Q(:,:,j);d=centers(:,j)-c;A=axes186(d,Qo,Qs,zeros(3,1));
  off=sqrt(sum(A.*(Qo*A),1))+sqrt(sum(A.*(Qs*A),1));h=A.'*d-off.';[h0,ii]=max(h);
  B(end+1)=struct('d',d,'Qo',Qo,'Qs',Qs,'A',A,'offset',off(:),'h0',h0,'n',A(:,ii),'partIndex',k); %#ok<AGROW>
 end
end
end

function A=axes186(d,Qo,Qs,shift)
% For each metric, use the closest center on the translation segment.
% These axes need not maximize the separating support globally.
A=zeros(3,0);
for k=1:4
 switch k,case 1,M=eye(3);case 2,M=Qo;case 3,M=Qs;otherwise,M=Qo+Qs;end
 b=M\shift;den=dot(shift,b);t=0;if den>1e-18,t=max(0,min(1,-dot(d,b)/den));end
 a=M\(d+t*shift);r=norm(a);if r>1e-12,A(:,end+1)=a/r;end %#ok<AGROW>
end
if isempty(A),[V,~]=eig(Qo+Qs);A=[V,-V];end
end

function h=chordGap186(B,shift,delta,extraAxes)
% min along the entire straight translation, for each fixed axis, is exact.
% max of separating-axis lower bounds remains a lower bound on clearance.
d=B.d+shift;A=B.A;off=B.offset;
if extraAxes
 C=axes186(d,B.Qo,B.Qs,delta);A=[A,C];
 off=[off;supportMatrix194(B.Qo,C).'+supportMatrix194(B.Qs,C).'];
end
h=max(A.'*d-off+min(0,A.'*delta));
end

function [ok,diag]=guideScore186(B,hg,g,goal,o)
% Reuse the original forward look distance; not a time prediction.
% Preserve at least min(initial support gap, existing geometric margin).
% If already below the reserve, require non-worsening in this screen.
if norm(g)<=1e-12,delta=zeros(3,1);else,delta=o.forwardLook*g/norm(g);end
he=hg+delta(3);hr=min(hg,o.floorReserve186);if ~o.floor186,he=inf;hr=-inf;end
slack=inf;ret=inf;
for j=1:numel(B)
 h=chordGap186(B(j),zeros(3,1),delta,false);slack=min(slack,h-min(B(j).h0,o.margin));
 % Rejoin likelihood: geometric lower bound along the chord from the
 % preview point to the original target. It is a score, not a constraint.
 ret=min(ret,chordGap186(B(j),delta,goal-delta,true));
end
if o.floor186,ret=min(ret,min(he,hg+goal(3)));end
ret=min(ret,o.margin);dist=norm(goal-delta);
ok=slack>=-1e-10&&(~o.floor186||min(hg,he)>=hr-1e-10)&&norm(g)>1e-12;
diag=[hg,he,hr,slack,ret,dist];
end

function [guide,weight,tangent,s,log]=detourGuide186(s,parts,ib,p,pD,ep,v,o)
% No horizontal-task switch. Pick among 16 tangent directions + outward.
% Preserve the selected orbit orientation while its geometric preview is
% admissible, and rescore only on a new obstacle or lost preview admissibility.
[centers,Q,hg]=guideShapes186(p,pD,o);B=guidePairs186(parts,centers,Q);
k=find([B.partIndex]==ib);[~,i]=min([B(k).h0]);bb=B(k(i));normal=bb.n;goal=-ep;
vt=smoothSat(o.returnGain*norm(ep),o.crossReturnCap);vr=smoothSat(o.returnGain*max(0,o.margin-bb.h0),o.crossReturnCap);
weight=1;guide=zeros(3,1);tangent=zeros(3,1);count=0;reuse=0;selected=false;
best=[hg,hg,min(hg,o.floorReserve186),NaN,NaN,norm(goal)];
key=parts(ib).obstacleName;component=parts(ib).componentIndex;
previous=cross(s.detourAxis,normal);
if strcmp(s.detourName,key)&&isequal(s.detourComponent,component)&&norm(previous)>1e-10
 t=previous/norm(previous);g=vt*t+vr*normal;[ok,d]=guideScore186(B,hg,g,goal,o);count=1;
 if ok,guide=g;tangent=t;best=d;reuse=1;selected=true;end
end
if ~selected
 t=goal-normal*dot(normal,goal);
 if norm(t)<1e-10,t=v-normal*dot(normal,v);end
 if norm(t)<1e-10,t=[0;0;1]-normal*normal(3);end
 if norm(t)<1e-10,[~,j]=min(abs(normal));e=zeros(3,1);e(j)=1;t=e-normal*dot(e,normal);end
 t=t/norm(t);b=cross(normal,t);b=b/norm(b);bestRet=-inf;bestDist=inf;
 for j=0:16
  if j<16,tt=cos(j*pi/8)*t+sin(j*pi/8)*b;g=vt*tt+vr*normal;
  else,tt=zeros(3,1);g=vt*normal;end
  count=count+1;[ok,d]=guideScore186(B,hg,g,goal,o);if ~ok,continue;end
  if ~selected||d(5)>bestRet+1e-10||(abs(d(5)-bestRet)<=1e-10&&d(6)<bestDist-1e-10)
   selected=true;bestRet=d(5);bestDist=d(6);guide=g;tangent=tt;best=d;
  end
 end
end
% No admissible guide => zero requested velocity, not a certified safe stop.
s.detourName=key;s.detourComponent=component;
if selected&&norm(tangent)>1e-10,ax=cross(normal,tangent);s.detourAxis=ax/norm(ax);else,s.detourAxis=zeros(3,1);end
log=[double(selected),count,reuse,best,guide(3)];
assert(numel(log)==10&&all(isfinite(guide)),'REV186:GuideDiagnostic');
end

function geometrySelftest186(data)
% Independent synthetic fixtures: full 3D pose, different heights and goal
% directions; compare old guide vs new and floor reserve 0 / existing margin.
o=stallOptions162(directionOptions158(),.025);o.smoothReturn=true;o.adaptiveCurve=true;o.trackingCap=false;
o.levelDetour182=true;o.floor186=true;o.floorZ186=0;o.floorReserve186=o.margin;
% Synthetic all-shape fixture (not installed flight geometry): explicit sizes.
o.shapes186=[dtShape178('CABLE',.5,.10,1.02,'GROUND_CABLE'),dtShape178('BODY',1,.35,.35,'GROUND_BODY'),dtShape178('LOAD',0,.55,.55,'GROUND_LOAD')];
R={};names={'LEVEL_LOW','LEVEL_HIGH','UP','DOWN','OBLIQUE','TILTED_CABLE','TWO_OBSTACLES'};
for k=1:numel(names)
 p=[-2;0;1];pd=p+[0;0;2];goal=[4;0;0];c=[0;0;2];ang=[0 0 0];ax=[.7;.8;1.8];
 switch k
  case 2,p(3)=4;pd=p+[0;0;2];c(3)=5;ax=[.8;2;.4];ang=[25 37 18];
  case 3,p=[0;0;2];pd=p+[0;0;2];c=[0;0;5.7];goal=[0;0;5];ax=[1.4;.65;.55];ang=[17 23 54];
  case 4,p=[0;0;6];pd=p+[0;0;2];c=[0;0;4.4];goal=[0;0;-5];ax=[1.1;.65;.55];ang=[-35 18 17];
  case 5,goal=[4;1;2];ang=[38 -27 53];ax=[.8;1.5;.6];
  case 6,p=[-2;0;.62];pd=p+2*[.3;.4;sqrt(.75)];c=[0;0;1.9];ang=[27 49 -21];
  case 7,ang=[35 -20 60];ax=[.8;1.6;1.2];
 end
 part=struct('kind','ellipsoid','center',c,'R',obs_rpy_matrix(ang),'params',struct('axes',ax),'obstacleName','fixture','componentIndex',1);
 parts=part;if k==7,part2=part;part2.center=[-1.7;-1.5;2];part2.params.axes=[.55;.65;1.4];part2.obstacleName='side';parts=[part,part2];end
 ep=-goal;v=zeros(3,1);[n,w,~]=localDirection(.12*goal/norm(goal),o);o.referenceDirection182=n;o.referenceWeight182=w;
 [centers,Q,hg]=guideShapes186(p,pd,o);B=guidePairs186(parts,centers,Q);s=phaseInit151();s.mode=1;
 for m=1:3
  oo=o;if m==1,[g,~,~,~]=detourGuide(s,parts(1),p,pd,ep,v,oo);label='FREE_LEVEL';[ok,d]=guideScore186(B,hg,g,goal,oo);lg=[double(ok),0,0,d,g(3)];
  else,if m==2,oo.floorReserve186=0;label='GEOM_PHYSICAL_FLOOR';else,label='GEOM_GUIDE_RESERVE';end
   [g,~,~,~,lg]=detourGuide186(s,parts,1,p,pd,ep,v,oo);assert(lg(1)==0||lg(7)>=-1e-10,'REV186:ObstacleScreen');
   assert(lg(1)==0||min(lg(4),lg(5))>=lg(6)-1e-10,'REV186:GroundScreen');
  end
  R(end+1,:)={names{k},label,g(1),g(2),g(3),lg(1),lg(2),lg(4),lg(5),lg(6),lg(7),lg(8),lg(9)}; %#ok<AGROW>
 end
end
writetable(cell2table(R,'VariableNames',{'fixture','method','vx','vy','vz','previewAdmissible','candidateChecks','groundHStart','groundHPreviewEnd','groundRequired','obstaclePreviewSlack','returnChordScore','goalDistance'}),fullfile(data,'GEOMETRY_DIRECTION_SELFTEST_186.csv'));
% Exact halfspace support: tilted ellipsoid, deterministic surface witness.
R={};for k=0:6
 theta=k*pi/12;a=[sin(theta);0;cos(theta)];p=[0;0;1.2];pd=p+2*a;
 [c,Q,h]=guideShapes186(p,pd,o);h2=inf;for j=1:size(c,2),q=Q(:,:,j);x=c(:,j)-q*[0;0;1]/sqrt(q(3,3));h2=min(h2,x(3));end
 assert(abs(h-h2)<1e-12,'REV186:GroundSupport');R(end+1,:)={theta,h,h2}; %#ok<AGROW>
end
writetable(cell2table(R,'VariableNames',{'cableTiltRad','supportGroundH','surfaceWitnessGroundH'}),fullfile(data,'GROUND_SUPPORT_SELFTEST_186.csv'));
% Direction-free damping comparison, including vertical and oblique targets.
R={};o.freeDamping182=true;
for n=[[1;0;0],[0;0;1],[0;0;-1],[1;1;1]/sqrt(3),zeros(3,1)]
 w=double(norm(n)>0);for ev=[[0;0;1.2],[0;0;-1.2],1.5*n,-.5*n,[.7;-.3;.8]]
  v0=geoTerm171([],zeros(3,1),[0;0;2],ev,n,w,o);v1=geoTerm186([],zeros(3,1),[0;0;2],ev,n,w,o,false);
  da=min(0,-.5*w*dot(n,ev));a0=n*da-v0;a1=n*da-v1;assert(all(isfinite([a0;a1])));
  R(end+1,:)={n(1),n(2),n(3),ev(1),ev(2),ev(3),a0(1),a0(2),a0(3),a1(1),a1(2),a1(3),norm(ev+a0),norm(ev+a1)}; %#ok<AGROW>
 end
end
writetable(cell2table(R,'VariableNames',{'nx','ny','nz','evx','evy','evz','oldDx','oldDy','oldDz','newDx','newDy','newDz','oldTargetErrorNorm','newTargetErrorNorm'}),fullfile(data,'DAMPING_SELFTEST_186.csv'));
end

% REV187 generic geometry kernel: no dependency on trajectory, CBF ID or shape names.
function [B,hg]=commonGeometry187(Cs,Qs,Co,Qo,ng,pg)
% Each column is a center, each page a positive definite shape matrix.
% ng=[] disables ground. Individual ellipsoids, including spheres, are kept.
assert(size(Cs,1)==3&&size(Co,1)==3&&size(Qs,3)==size(Cs,2)&&size(Qo,3)==size(Co,2),'REV187:ShapeSize');
assert(all(isfinite([Cs(:);Qs(:);Co(:);Qo(:)])),'REV187:ShapeFinite');
for k=1:size(Cs,2),q=Qs(:,:,k);[~,f]=chol(q);assert(f==0&&norm(q-q.','fro')<=1e-10*max(1,norm(q,'fro')),'REV187:SystemSPD');end
for k=1:size(Co,2),q=Qo(:,:,k);[~,f]=chol(q);assert(f==0&&norm(q-q.','fro')<=1e-10*max(1,norm(q,'fro')),'REV187:ObstacleSPD');end
hg=inf(size(Cs,2),1);
if ~isempty(ng)
 ng=ng(:);pg=pg(:);assert(numel(ng)==3&&numel(pg)==3&&all(isfinite([ng;pg]))&&abs(norm(ng)-1)<1e-9,'REV187:GroundNormal');
 for i=1:size(Cs,2),hg(i)=dot(ng,Cs(:,i)-pg)-supportMatrix194(Qs(:,:,i),ng);end
end
B=struct('d',{},'Qo',{},'Qs',{},'A',{},'offset',{},'h0',{},'n',{},'partIndex',{},'shapeIndex',{});
for j=1:size(Co,2)
 for i=1:size(Cs,2)
  d=Cs(:,i)-Co(:,j);A=axes186(d,Qo(:,:,j),Qs(:,:,i),zeros(3,1));
  off=supportMatrix194(Qo(:,:,j),A)+supportMatrix194(Qs(:,:,i),A);[h,k]=max(A.'*d-off.');
  B(end+1)=struct('d',d,'Qo',Qo(:,:,j),'Qs',Qs(:,:,i),'A',A,'offset',off(:),'h0',h,'n',A(:,k),'partIndex',j,'shapeIndex',i); %#ok<AGROW>
 end
end
end

function [B,hg,ng]=guideGeometry187(p,pD,parts,o)
% Common consumer receives explicit world-frame geometry; legacy path retained for parity.
if isfield(o,'geometryPacket205')
 [B,hg,ng]=geometryKernel205(o.geometryPacket205);return;
elseif isfield(o,'geometrySpec205')
 [B,hg,ng]=geometryKernel205(geometryFromSpec205(o.geometrySpec205,p,pD,parts));return;
end
[Cs,Qs,~]=guideShapes186(p,pD,o);Co=zeros(3,numel(parts));Qo=zeros(3,3,numel(parts));
for j=1:numel(parts),[Co(:,j),Qo(:,:,j)]=dtPart178(parts(j),j);end
ng=[];pg=zeros(3,1);if o.floor186,ng=[0;0;1];pg(3)=o.floorZ186;end
[B,hg]=commonGeometry187(Cs,Qs,Co,Qo,ng,pg);
end

function [guide,weight,tangent,s,log,audit,previewAudit]=detourGuide187(s,parts,ib,p,pD,ep,v,o)
if isfield(o,'guideScale195'),o.crossReturnCap=o.crossReturnCap*o.guideScale195;end
% Retain original radial orbit and original tangent speed law. Select its
% initial plane using shape-dependent lateral clearance length, not return
% chord clearance maximization. Keep plane unless preview becomes inadmissible.
[B,hgv,ng]=guideGeometry187(p,pD,parts,o);hg=min(hgv);goal=-ep;keep=isfield(o,'keepPlane191')&&o.keepPlane191;audit=[0,NaN,NaN,NaN];previewAudit=nan(1,9);
ids=find([B.partIndex]==ib);assert(~isempty(ids),'REV187:Blocker');
rad=(p+pD)/2-parts(ib).center(:);if norm(rad)<1e-12,rad=B(ids(1)).n;else,rad=rad/norm(rad);end
vt=smoothSat(o.returnGain*norm(ep),o.crossReturnCap);
% Conservative radial gap of the configured system union against blocker.
gap=inf;for j=ids(:).',b=B(j);gap=min(gap,dot(rad,b.d)-sqrt(rad.'*b.Qs*rad)-sqrt(rad.'*b.Qo*rad));end
vr=smoothSat(o.returnGain*max(0,o.margin-gap),o.crossReturnCap);
% Bound combined orbit demand by existing cross-return speed scale.
% This is a test choice; not a physical speed constraint.
weight=0;guide=zeros(3,1);tangent=zeros(3,1);checked=0;reuse=0;bestCost=inf;best=[hg,hg,min(hg,o.floorReserve186),NaN,NaN,norm(goal)];
key=parts(ib).obstacleName;component=parts(ib).componentIndex;
oldAxis=s.detourAxis;prev=cross(oldAxis,rad);adjusted198=false;
samePlane=strcmp(s.detourName,key)&&isequal(s.detourComponent,component)&&norm(oldAxis)>1e-10;audit(1)=double(samePlane);
if samePlane&&norm(prev)>1e-10
 t=prev/norm(prev);g=smoothGuide187(vt*t+vr*rad,o.crossReturnCap);[ok,d]=screen187(B,hg,ng,g,goal,o);checked=1;audit(2)=double(ok);audit(3)=o.forwardLook;
 if ~ok&&keep
  % Use the largest supported local chord up to the original look distance.
  % This is an advisory geometric screen, not a speed constraint or prediction.
  look=previewLength191(B,hg,ng,g,o);audit(3)=look;
  if look>1e-9,oo=o;oo.forwardLook=look;[ok,d]=screen187(B,hg,ng,g,goal,oo);end
 end
 if ~ok&&keep&&isfield(o,'reserve199')&&o.reserve199
  % This fallback relaxes ONLY the trajectory advisory obstacle reserve.
  % The same fixed-direction screen preserves min(h0,0) for each pair.
  % No change to ground reserve, plant, CBF, or retained orbit axis.
  [ok2,d2,L2,n2]=reserveGuide199(B,hg,ng,g,goal,o);checked=checked+n2;
  if ok2,ok=true;d=d2;audit(3)=L2;end
 end
 if ~ok&&keep&&isfield(o,'steer198')&&o.steer198
  % Preserve the oriented side, but allow local steering when the fixed
  % orbit cannot supply even a short screened chord. Reuse angular grid.
  [g2,t2,L2,n2]=sameSide198(B,hg,ng,rad,t,vt,vr,o);checked=checked+n2;
  if L2>1e-9
   oo=o;oo.forwardLook=L2;[ok2,d2]=screen187(B,hg,ng,g2,goal,oo);
   if ok2,g=g2;t=t2;d=d2;ok=true;adjusted198=true;audit(3)=L2;end
  end
 end
 if ok,guide=g;tangent=t;best=d;weight=1;reuse=double(~adjusted198);end
elseif samePlane&&keep
 audit(2:3)=[0,0];
end
if weight==0&&~(keep&&samePlane)
 t=goal-rad*dot(rad,goal);if norm(t)<1e-10,t=v-rad*dot(rad,v);end
 if norm(t)<1e-10
  [U,~]=eig(B(ids(1)).Qo+B(ids(1)).Qs);[~,j]=max(vecnorm(U-rad*(rad.'*U)));t=U(:,j)-rad*dot(rad,U(:,j));
 end
 t=t/norm(t);z=cross(rad,t);z=z/norm(z);
 widths209=nan(1,16);tangents209=nan(3,16);guides209=nan(3,16);details209=nan(6,16);oldChoice209=0;
 for j=0:15
  tt=cos(j*pi/8)*t+sin(j*pi/8)*z;g=smoothGuide187(vt*tt+vr*rad,o.crossReturnCap);[ok,d]=screen187(B,hg,ng,g,goal,o);checked=checked+1;
  if ~ok,continue;end
  % Translation needed to establish a separating plane perpendicular to tt
  % for ALL system shapes against the blocking ellipsoid. Proxy for detour
  % length, not a feasible path or globally shortest route.
  width=0;for k=ids(:).',b=B(k);width=max(width,sqrt(tt.'*b.Qs*tt)+sqrt(tt.'*b.Qo*tt)+o.margin-dot(tt,b.d));end
  shift=width*tt;
  if ~isempty(ng)&&hg+dot(ng,shift)<min(hg,o.floorReserve186)-1e-10,continue;end
  widths209(j+1)=width;tangents209(:,j+1)=tt;guides209(:,j+1)=g;details209(:,j+1)=d(:);
  cost=width+norm(goal-shift);
  if weight==0||cost<bestCost-1e-10
   weight=1;bestCost=cost;guide=g;tangent=tt;best=d;oldChoice209=j+1;
  end
 end
 if weight>0&&isfield(o,'preview209')&&o.preview209
  [choice209,previewAudit]=choosePreview209(widths209,tangents209,oldChoice209,goal,p,vt,o);
  guide=guides209(:,choice209);tangent=tangents209(:,choice209);best=details209(:,choice209).';
 end
end
if weight>0
 ax=cross(rad,tangent);ax=ax/norm(ax);
 if ~(keep&&samePlane)||adjusted198,s.detourAxis=ax;end
 s.detourName=key;s.detourComponent=component;
 if samePlane,audit(4)=dot(oldAxis,s.detourAxis);end
 if ~samePlane,audit(2:3)=[1,o.forwardLook];end
elseif samePlane&&keep
 audit(4)=dot(oldAxis,s.detourAxis);
end
% With no screened guide, do NOT command a zero absolute velocity. Leave
% normal CARRY/partial-return law in charge; log failure to find a guide.
log=[weight,checked,reuse,best,guide(3)];
end

function g=smoothGuide187(g,cap)
r=norm(g);if r>cap,g=g*(cap/r);end
end

function [ok,d]=screen187(B,hg,ng,g,goal,o)
delta=zeros(3,1);if norm(g)>1e-12,delta=o.forwardLook*g/norm(g);end
he=hg;hr=min(hg,o.floorReserve186);if ~isempty(ng),he=hg+dot(ng,delta);end
slack=inf;ret=inf;
for j=1:numel(B)
 b=B(j);slack=min(slack,chordGap186(b,zeros(3,1),delta,false)-min(b.h0,o.margin));
 ret=min(ret,chordGap186(b,delta,goal-delta,true));
end
ok=norm(g)>1e-12&&slack>=-1e-10&&(isempty(ng)||min(hg,he)>=hr-1e-10);
d=[hg,he,hr,slack,min(ret,o.margin),norm(goal-delta)];
end

function geometrySelftest187(data)
% Test the pure kernel under shape changes and rigid transformations.
old=rng;cl=onCleanup(@()rng(old));rng(187,'twister'); %#ok<NASGU>
R=cell(120,9);
for k=1:120
 ns=1+mod(k,3);no=1+mod(k,2);Cs=randn(3,ns);Cs(3,:)=Cs(3,:)+3;Co=randn(3,no);Qs=zeros(3,3,ns);Qo=zeros(3,3,no);
 for i=1:ns,A=randn(3);[U,~]=qr(A);r=.02+rand(3,1);if mod(k,4)==0,r(:)=r(1);end;Qs(:,:,i)=U*diag(r.^2)*U.';end
 for j=1:no,[U,~]=qr(randn(3));r=.05+rand(3,1)*2;if mod(k,5)==0,r(:)=r(1);end;Qo(:,:,j)=U*diag(r.^2)*U.';end
 ng=[0;0;1];pg=[0;0;-.1];[B,h]=commonGeometry187(Cs,Qs,Co,Qo,ng,pg);assert(numel(B)==ns*no,'REV187:PairCount');
 err=0;for i=1:ns,q=Qs(:,:,i);w=Cs(:,i)-q*ng/sqrt(ng.'*q*ng);err=max(err,abs(h(i)-dot(ng,w-pg)));end
 [U,~]=qr(randn(3));if det(U)<0,U(:,1)=-U(:,1);end;t=randn(3,1);
 Qr=Qs;Or=Qo;for i=1:ns,Qr(:,:,i)=U*Qs(:,:,i)*U.';end;for j=1:no,Or(:,:,j)=U*Qo(:,:,j)*U.';end
 [Br,hr]=commonGeometry187(U*Cs+t,Qr,U*Co+t,Or,U*ng,U*pg+t);
 e2=max(abs([B.h0]-[Br.h0]));e3=max(abs(h-hr));assert(max([err,e2,e3])<1e-9,'REV187:GeometryEquivariance');
 % Exact sphere support check, independent from candidate axes.
 rs=.02+rand;ro=.1+rand;dc=[2;-.7;.3];[bs,~]=commonGeometry187(dc,rs^2*eye(3),zeros(3,1),ro^2*eye(3),[],[]);es=abs(bs.h0-(norm(dc)-rs-ro));assert(es<1e-12,'REV187:Sphere');
 R(k,:)={k,ns,no,err,e2,e3,es,min(h),min([B.h0])};
end
writetable(cell2table(R,'VariableNames',{'fixture','systemCount','obstacleCount','groundWitnessError','rotationPairError','rotationGroundError','sphereError','minGround','minPair'}),fullfile(data,'COMMON_GEOMETRY_SELFTEST_187.csv'));
end

function guideSelftest187(data)
% Exercise the candidate selector itself, including changed size, cable
% tilt, obstacle orientation and floor reserve. No flight claim.
o=stallOptions162(directionOptions158(),.025);o.floor186=true;o.floorZ186=0;o.floorReserve186=o.margin;
R={};
for k=1:8
 p=[-2;0;1];pd=p+[0;0;2];a=[.7;.8;1.8];ang=[0 0 0];goal=[4;0;0];r=.1;len=1.02;
 if mod(k,2)==0,a=[.8;1.8;.5];ang=[25 30 18];end
 if k>=3,p(3)=.62;pd=p+2*[.3;.4;sqrt(.75)];end
 if k>=5,r=.15;len=1.1;goal=[4;1;1];end
 if k>=7,p(3)=.56;pd=p+[0;0;2];goal=[4;0;-1];end
 o.shapes186=[dtShape178('CABLE',.5,r,len,'GROUND_CABLE'),dtShape178('BODY',1,.35,.35,'GROUND_BODY'),dtShape178('LOAD',0,.55,.55,'GROUND_LOAD')];
 part=struct('kind','ellipsoid','center',[0;0;2],'R',obs_rpy_matrix(ang),'params',struct('axes',a),'obstacleName','fixture','componentIndex',1);
 st=phaseInit151();st.mode=1;[g,w,t,st,lg]=detourGuide187(st,part,1,p,pd,-goal,zeros(3,1),o);
 assert(all(isfinite(g))&&norm(g)<=o.crossReturnCap+1e-12,'REV187:GuideCap');
 if w>0,assert(lg(7)>=-1e-10&&min(lg(4:5))>=lg(6)-1e-10&&abs(norm(t)-1)<1e-10,'REV187:GuideScreen');end
 [g2,w2,~,~,lg2]=detourGuide187(st,part,1,p,pd,-goal,zeros(3,1),o);
 if w>0,assert(w2==1&&lg2(3)==1&&norm(g-g2)<1e-10,'REV187:GuideLatch');end
 R(end+1,:)={k,w,lg(2),lg(4),lg(5),lg(6),lg(7),g(1),g(2),g(3),lg2(3)}; %#ok<AGROW>
end
writetable(cell2table(R,'VariableNames',{'fixture','guideSelected','candidateChecks','groundStart','groundPreview','groundRequired','obstacleSlack','vx','vy','vz','reuseAtSameState'}),fullfile(data,'GUIDE_SELFTEST_187.csv'));
end


function [clear,ib,minGap,groundOK]=commonShift188(B,hg,ng,shift,n,w,margin,o)
% Fixed orientation swept shape: translations alpha*shift + beta*n,
% alpha in [0,1], beta in [-w*backLook,w*forwardLook].
% Each fixed unit axis provides a rigorous support separation lower bound
% for this geometric sweep ONLY. No dynamics or intersample guarantee.
clear=true;ib=0;minGap=inf;groundOK=true;
if ~isempty(ng)
 req=min(hg,0);groundOK=all(hg+min(0,dot(ng,shift))>=req-1e-10);
end
for j=1:numel(B)
 b=B(j);A=b.A;
 % Additional axes are candidate witnesses, not exact closest normals.
 A=[A,axes186(b.d,b.Qo,b.Qs,shift)];
 if w>0
  A=[A,axes186(b.d-w*o.backLook*n,b.Qo,b.Qs,shift), ...
       axes186(b.d+w*o.forwardLook*n,b.Qo,b.Qs,shift),n,-n];
 end
 off=supportMatrix194(b.Qo,A)+supportMatrix194(b.Qs,A);
 proj=A.'*n;
 gap=max(A.'*b.d-off.'+min(0,A.'*shift)+ ...
     w*min(-o.backLook*proj,o.forwardLook*proj));
 minGap=min(minGap,gap);
 if gap<=margin
  clear=false;if ib==0,ib=b.partIndex;end
 end
end
if ~groundOK,clear=false;end
end

function screenSelftest188(data)
% Direct geometry fixtures independent of actual HLC/CBF.
o=directionOptions158();n=[0;1;0];ng=[0;0;1];pg=zeros(3,1);
Cs=[2;0;1];Co=[0;0;1];Q=.25^2*eye(3);Qo=.5^2*eye(3);
[B,hg]=commonGeometry187(Cs,Q,Co,Qo,ng,pg);
[a,ia,ga,fa]=commonShift188(B,hg,ng,[0;1;0],n,0,.15,o);
[b,ib,gb,fb]=commonShift188(B,hg,ng,[-2;0;0],n,0,.15,o);
[c,ic,gc,fc]=commonShift188(B,hg,ng,[0;0;-1],n,0,.15,o);
assert(a&&ia==0&&fa&&~b&&ib==1&&fb&&~c&&ic==0&&~fc,'REV188:ScreenFixtures');
[B2,h2]=commonGeometry187(Cs,diag([1.5,.25,.25].^2),Co,Qo,ng,pg);
[d,id,gd,fd]=commonShift188(B2,h2,ng,[0;1;0],n,0,.15,o);
assert(~d&&id==1&&fd,'REV188:ShapeChange');
[B0,h0]=commonGeometry187(Cs,Q,zeros(3,0),zeros(3,3,0),ng,pg);
[e,ie,ge,fe]=commonShift188(B0,h0,ng,[0;0;-1],n,0,.15,o);
assert(~e&&ie==0&&~fe,'REV188:GroundOnly');
R=[cos(.67),-sin(.67),0;sin(.67),cos(.67),0;0,0,1];
[BR,hR]=commonGeometry187(R*Cs,R*Q*R.',R*Co,R*Qo*R.',R*ng,R*pg);
[f,ifi,gf,ff]=commonShift188(BR,hR,R*ng,R*[0;1;0],R*n,0,.15,o);
assert(f==a&&ifi==ia&&ff==fa&&abs(gf-ga)<1e-10,'REV188:ScreenRotation');
names=["CLEAR";"BLOCKED";"GROUND";"LARGER_SHAPE";"GROUND_ONLY";"ROTATED"];
writetable(table(names,[a;b;c;d;e;f],[ia;ib;ic;id;ie;ifi],[ga;gb;gc;gd;ge;gf],[fa;fb;fc;fd;fe;ff], ...
 'VariableNames',{'fixture','clear','blockerIndex','gapLowerBound','groundOK'}),fullfile(data,'COMMON_RETURN_SELFTEST_188.csv'));
end


function checkVectorSource189(folder)
% Formula is tied to the supplied HLC implementation; do not silently apply to another HLC.
f=which('HLC_SUSPENDED_LOAD_CBF_REAL');d=fileparts(f);
files={'HLC_SUSPENDED_LOAD_CBF_REAL.m','Vfd_SuspendedLoadxyDst.m','Uf_SuspendedLoadxyDst.m'};
expected={'db06d033ecf1bc1639bfb7f8aa84dccdf79e0c362908cd92cf8fb52b812ec4f3','1e449c6165412692895aee2abf769bf4bd08f9eba61df0a4045e31dace203e5c','2e8d53881045046ce6ef8451834517ac43ed721d02b06e0ed98ea07475751c63'};actual=cell(3,1);paths=actual;
for j=1:3,paths{j}=fullfile(d,files{j});actual{j}=hash169(readUtf8169(paths{j}));end
passed=strcmp(expected(:),actual);writetable(table(files(:),paths,expected(:),actual,passed,'VariableNames',{'file','path','expected','actual','passed'}),fullfile(folder,'VECTOR_HLC_SOURCE_CHECK_189.csv'));
assert(all(passed),'REV189:HLCSourceMismatch','HLC or generated thrust function changed; scalar relation must be reviewed.');
end

function [s,after,d]=vectorStep189(s,after,before,x,par,P,o)
% Single shared 3D error ray. Same measured state and final target as HLC.
% No HLC calls, no extra state transition, no numerical optimization.
eta=after(5:7)-x.vL(:);eta0=eta;cap=1;
if o.norm189,cap=min(1,o.alongReturnCap/max(norm(eta),realmin));end
M=P.mass+P.loadmass;g=P.gravity;L=P.cableL;
q=x.getq('compact');R=rot169(q);b=R(:,3);
if isprop(x,'pT'),dL=x.pT(:);else,z=x.pL(:)-x.p(:);if norm(z)>1e-9,dL=z/norm(z);else,dL=[0;0;-1];end,end
ol=x.wL(:);D=dL(3)*dot(dL,b);gam=P.mass*L/M*dL(3)*dot(cross(ol,dL),cross(ol,dL));
% Use exact current gains and original acceleration; position is anchored.
A=par.F1(1)*(after(3)-x.pL(3))+after(11)+g+gam;
B=par.F1(2)*eta(3);Tlo=.1*M*g;Thi=20; % test-only positive floor, same physical upper bound
valid=isfinite(D)&&D>1e-8&&all(isfinite([A,B,M,Tlo]))&&M>0&&Tlo<=Thi;
alpha=cap;ok=false;T0=NaN;T1=NaN;Ta=NaN;
if valid
 T0=M*A/D;T1=M*(A+B)/D;[alpha,ok]=rayInterval189(T0,M*B/D,Tlo,Thi,cap);Ta=T0+alpha*M*B/D;
end
eta=alpha*eta0;after(5:7)=x.vL(:)+eta;
% Persist the ACTUAL chosen correction; no hidden unscaled state windup.
s.trackingError(:,2)=eta;s.corr(:,2)=after(5:7)-before(5:7);
d=[eta0.',eta.',alpha,cap,T0,T1,Ta,double(ok),double(valid),Tlo];
end

function [a,ok]=rayInterval189(t0,t1,lo,hi,cap)
% Largest feasible alpha in [0,cap], closest to original along its ray.
% Empty intersection: retain norm-only candidate and report failure, not a certificate.
a=cap;ok=false;
if abs(t1)<=1e-12,ok=t0>=lo-1e-10&&t0<=hi+1e-10;return;end
v=sort([(lo-t0)/t1,(hi-t0)/t1]);l=max(0,v(1));u=min(cap,v(2));
if l<=u&&u>=0&&l<=cap,a=u;ok=true;end
end

function vectorSelftest189(folder)
% Analytical cases incl both slope signs, zero slope, empty intersection, 3D norm cap.
C=[9,-20,1,20,1;9,20,1,20,1;9,0,1,20,.7;-.5,3,1,20,.4;25,-10,1,20,.7;9,-20,1,20,.3;9,0,10,20,1;0,10,1,20,1];
E=[.4;.55;.7;.4;.7;.3;1;1];O=[true;true;true;false;true;true;false;true];
A=zeros(size(E));F=false(size(O));for k=1:numel(E),[A(k),F(k)]=rayInterval189(C(k,1),C(k,2),C(k,3),C(k,4),C(k,5));end
assert(max(abs(A-E))<1e-12&&isequal(F,O),'REV189:RaySelftest');
z=[.3;-.7;.2];c=.5/norm(z);assert(norm(c*z)<=.5+1e-12&&norm(cross(c*z,z))<1e-12,'REV189:VectorNormSelftest');
writetable(array2table([C,E,A,double(O),double(F)],'VariableNames',{'T0','slope','Tmin','Tmax','cap','expectedAlpha','alpha','expectedFeasible','feasible'}),fullfile(folder,'VECTOR_SELFTEST_189.csv'));
end

function vectorReport189(folder,V,X,B,J,Raw,U,Phase,G,H,P,o)
% Diagnostics OUTSIDE the measured flight loop. No extra controller/plant evaluation.
n=size(B,1);time=(0:n-1)'*H;K=X(1:n,:);mask=isfinite(V(:,7));
A=array2table(V,'VariableNames',{'etaBeforeX','etaBeforeY','etaBeforeZ','etaAfterX','etaAfterY','etaAfterZ','alpha','normCapAlpha','TzeroCorrection','TbeforeCorrection','Tpredicted','rayFeasible','formulaValid','trialThrustFloor'});
A.time=time;A.rawThrust=Raw(:,1);A.thrustPredictionError=Raw(:,1)-V(:,11);A.phase=Phase;
A.positionErrorX=K(:,13)-B(:,1);A.positionErrorY=K(:,14)-B(:,2);A.positionErrorZ=K(:,15)-B(:,3);
A.velocityErrorX=K(:,16)-B(:,5);A.velocityErrorY=K(:,17)-B(:,6);A.velocityErrorZ=K(:,18)-B(:,7);
A.rawTauX=Raw(:,2);A.rawTauY=Raw(:,3);A.rawTauZ=Raw(:,4);
A.cableRate=vecnorm(K(:,22:24),2,2);A.bodyRate=vecnorm(K(:,10:12),2,2);
q=K(:,19:21);ol=K(:,22:24);qd=cross(ol,q,2);mu=P.mass*P.loadmass/(P.mass+P.loadmass);
% Descriptive proxy near hover, NOT a Lyapunov certificate for forced plant.
A.swingEnergyProxy=.5*mu*P.cableL^2*sum(qd.^2,2)+P.loadmass*P.gravity*P.cableL*(1+q(:,3));
A.actualSpeed=vecnorm(K(:,16:18),2,2);A.referenceSpeed=vecnorm(B(:,5:7),2,2);A.referenceVirtualTime=G(:,1);
A.appliedThrustJump=[0;abs(diff(U(:,1)))];A.rawThrustJump=[0;abs(diff(Raw(:,1)))];
A.appliedTorqueJump=[0;vecnorm(diff(U(:,2:4)),2,2)];A.rawTorqueJump=[0;vecnorm(diff(Raw(:,2:4)),2,2)];
writetable(A,fullfile(folder,'VECTOR_DETAIL_189.csv'));
E=K(:,13:15)-B(:,1:3);W=K(:,16:18)-B(:,5:7);Et=J(:,5:7)-K(:,16:18);
R=table(["X";"Y";"Z"],max(abs(E),[],1).',sqrt(mean(E.^2,1)).',max(abs(W),[],1).',sqrt(mean(W.^2,1)).',max(abs(Et),[],1).','VariableNames',{'axis','maxPositionError','rmsPositionError','maxVelocityError','rmsVelocityError','maxTrackingCorrection'});writetable(R,fullfile(folder,'XYZ_METRICS_189.csv'));
valid=mask&V(:,13)==1;feasible=valid&V(:,12)==1;err=abs(A.thrustPredictionError(valid));slow=mask&A.referenceSpeed>=o.fullDirectionSpeed&A.actualSpeed<=o.stallSpeed;
% Consecutive moving-reference low-speed duration, no stationary-route conflation.
edge=diff([false;slow;false]);starts=find(edge==1);ends=find(edge==-1);longest=max([0;ends-starts])*H;
T=table(sum(mask),sum(mask&V(:,7)<1-1e-10),sum(mask&V(:,8)<1-1e-10),sum(valid),sum(feasible),sum(valid&~feasible),sum(mask&~valid),max([0;err]),sum(err>1e-7),sum(feasible&(Raw(:,1)<V(:,14)-1e-7|Raw(:,1)>20+1e-7)),min(Raw(:,1)),max(Raw(:,1)),sum(Raw(:,1)<0),sum(Raw(:,1)>20),sum(abs(Raw(:,2))>1),sum(abs(Raw(:,3))>1),sum(abs(Raw(:,4))>1),max(A.swingEnergyProxy),mean(A.swingEnergyProxy),sqrt(mean(A.cableRate.^2)),sqrt(mean(A.bodyRate.^2)),sum(slow)*H,longest,'VariableNames',{'correctionCycles','scaledCycles','normLimitedCycles','validFormulaCycles','feasibleRayCycles','emptyRayCycles','invalidFormulaCycles','maxThrustPredictionError','thrustPredictionMismatchCycles','feasibleRawThrustViolation','rawTmin','rawTmax','rawTnegative','rawTabove20','rawTauXOut','rawTauYOut','rawTauZOut','maxSwingEnergyProxy','meanSwingEnergyProxy','cableRateRms','bodyRateRms','movingLowSpeedSeconds','longestMovingLowSpeedSeconds'});
writetable(T,fullfile(folder,'VECTOR_SUMMARY_189.csv'));
end


function verifyBaseline190(data)
N={'CBF_TRAJ_CORRECTION_STEP','CBF_TRAJ_REFERENCE'};
want={'13f21106c818c2173178534c968f3eae9ebce778bdd5a8247f313dc83d90547d','31a391913807ac32b694df0eda1c1777fede5c0a340c2a6e14ebf295de2227b3'};f=cell(2,1);h=f;
for j=1:2,f{j}=which(N{j});h{j}=hash169(readUtf8169(f{j}));end
ok=strcmp(h,want(:));writetable(table(N(:),f,h,want(:),ok,'VariableNames',{'name','path','actualHash','expectedHash','match'}),fullfile(data,'BASELINE_SOURCE_190.csv'));
assert(all(ok),'REV190:BaselineChanged','REV162 source differs from the supplied 20261202_052339 GUI. Do not overwrite production for this test; send the result ZIP.');
end

function kinematicSelftest190(folder)
% Check the algebra of the existing return field; no dynamic tracking claim.
rng0=rng;cl=onCleanup(@()rng(rng0));rng(190,'twister');o=directionOptions158();R=zeros(600,5);
for j=1:600
 ep=randn(3,1);vb=randn(3,1)*.03;if mod(j,3)==0,vb(:)=0;elseif mod(j,3)==1,vb=vb*100;end
 [n,w,~]=localDirection(vb,o);f=returnField(ep,n,w,o);r=randn(3,1);p=r+ep;v=randn(3,1);eta=randn(3,1);dr=randn(3,1);dp=randn(3,1);a=p-r;an=(p+dp)-(r+dr);
 R(j,:)=[dot(ep,f),norm(r+a-p),norm(v-(v+eta)+eta),norm((an-a)-(dp-dr)),norm(an-a)/(norm(dp)+norm(dr))];
end
assert(all(R(:,1)<0)&&max(R(:,2:4),[],'all')<1e-12&&max(R(:,5))<=1+1e-12,'REV190:KinematicIdentity');
writetable(array2table(R,'VariableNames',{'idealReturnVdot','positionIdentityError','velocityIdentityError','incrementIdentityError','incrementTriangleRatio'}),fullfile(folder,'KINEMATIC_SELFTEST_190.csv'));
end

function bypassAudit190(folder,X,B,J,Raw,U,Phase,Det,Diag,H,P,o,world,C)
% Post-flight only. The actual flight uses no extra geometry/plant/HLC call from this audit.
n=size(B,1);K=X(1:n,:);t=(0:n-1)'*H;p=K(:,13:15);v=K(:,16:18);r=B(:,1:3);vr=B(:,5:7);rc=J(:,1:3);vc=J(:,5:7);ep=p-r;ev=v-vr;eta=vc-v;ap=rc-r;av=vc-vr;corrected=Phase~="NOMINAL";
dp=[nan(1,3);diff(p)];dr=[nan(1,3);diff(r)];da=[nan(1,3);diff(ap)];same=corrected&[false;corrected(1:end-1)];identity=vecnorm(da-dp+dr,2,2);identity(~same)=NaN;
denMove=vecnorm(dp,2,2)+vecnorm(dr,2,2);ratio=vecnorm(da,2,2)./denMove;ratio(~same|~isfinite(ratio)|denMove<1e-7)=NaN;
% Actual and desired rate of original-reference squared error / 2.
actualVdot=sum(ep.*ev,2);idealVdot=sum(ep.*(vc-vr),2);etaWork=sum(eta.*ev,2);
refSpeed=vecnorm(vr,2,2);speed=vecnorm(v,2,2);moving=refSpeed>=o.fullDirectionSpeed;
slow=corrected&moving&speed<=o.stallSpeed;edge=diff([false;slow;false]);longest=max([0;find(edge==-1)-find(edge==1)])*H;
% Keep virtual-reference pauses distinct from physical stall before the goal.
goal=C.points(end,:)-[0 0 P.cableL];remaining=vecnorm(p-goal,2,2);pending=corrected&remaining>.1;slowPending=pending&speed<=o.stallSpeed;edge=diff([false;slowPending;false]);longestPending=max([0;find(edge==-1)-find(edge==1)])*H;
% The original single observed ellipsoid's world geometry (full scene part used only offline).
assert(numel(world.parts)==1,'REV190:OnePart');[co,Qo,~]=dtPart178(world.parts(1),1);span=sqrt(diag(Qo));
A=nan(n+1,6);mid=.5*(X(:,1:3)+X(:,13:15));
for k=1:n+1
 [cs,qs,hg]=guideShapes186(X(k,13:15).',X(k,1:3).',o);smax=zeros(size(cs));for j=1:size(cs,2),smax(:,j)=sqrt(diag(qs(:,:,j)));end
 lower=min(cs-smax,[],2);upper=max(cs+smax,[],2);
 A(k,:)=[lower(3)-co(3)-span(3),co(3)-span(3)-upper(3),lower(1)-co(1)-span(1),co(1)-span(1)-upper(1),hg,mid(k,2)-co(2)];
end
crossing=find(A(1:end-1,6)<0&A(2:end,6)>=0);band=abs(A(:,6))<=span(2);labels=strings(n+1,1);labels(:)="NO_AXIS_SEPARATION";
for k=1:n+1
 a=A(k,1:4);lab=["OVER","UNDER","SIDE_POS_X","SIDE_NEG_X"];if any(a>=0),labels(k)=strjoin(lab(a>=0),"+");end
end
% Geometric opportunities at the reference crossing, vertical cable only.
cp=[C.points(1,1);co(2);C.points(1,3)-P.cableL];[cs,qs,~]=guideShapes186(cp,cp+[0;0;P.cableL],o);zrad=zeros(1,size(cs,2));for j=1:size(cs,2),zrad(j)=sqrt(qs(3,3,j));end
up=max(0,co(3)+span(3)-min(cs(3,:)-zrad));down=max(0,max(cs(3,:)+zrad)-(co(3)-span(3)));
opp=table(co(1),co(2),co(3),span(1),span(2),span(3),up,down,'VariableNames',{'obstacleCx','obstacleCy','obstacleCz','supportX','supportY','supportZ','verticalShiftOver','verticalShiftUnder'});writetable(opp,fullfile(folder,'BYPASS_OPPORTUNITY_190.csv'));
T=array2table(A,'VariableNames',{'overGap','underGap','sidePosXGap','sideNegXGap','groundGap','midpointYRelative'});T.time=(0:n)'*H;T.axisSeparation=labels;T.inObstacleYBand=band;writetable(T,fullfile(folder,'BYPASS_GEOMETRY_190.csv'));
ix=crossing+1;TC=T(ix,:);TC.previousSampleTime=(crossing-1)*H;writetable(TC,fullfile(folder,'BYPASS_CROSSINGS_190.csv'));
Q=array2table([ep,ev,ap,av,eta,dp,dr,da],'VariableNames',{'epX','epY','epZ','evX','evY','evZ','aX','aY','aZ','bX','bY','bZ','etaX','etaY','etaZ','dpX','dpY','dpZ','drX','drY','drZ','daX','daY','daZ'});Q.time=t;Q.phase=Phase;Q.incrementIdentityError=identity;Q.incrementTriangleRatio=ratio;Q.actualVdot=actualVdot;Q.idealVdot=idealVdot;Q.correctionVelocityErrorProduct=etaWork;Q.detourWeight=Det(:,1);Q.movingLowSpeed=slow;Q.pendingLowSpeed=slowPending;Q.prevActive=Diag(:,4);Q.referenceSpeed=refSpeed;Q.actualSpeed=speed;Q.goalDistance=remaining;
Q.detourAlignment=nan(n,1);d=Det(:,3:5);den=vecnorm(d,2,2).*vecnorm(vc,2,2);use=Det(:,1)>0&den>1e-12;Q.detourAlignment(use)=sum(d(use,:).*vc(use,:),2)./den(use);
Q.referenceProgress=vr(:,2);Q.actualProgress=v(:,2);Q.targetProgress=vc(:,2);writetable(Q,fullfile(folder,'CORRECTION_DETAIL_190.csv'));
% Episode-wise path distances: position correction is a vector offset, not travelled length.
edges=diff([false;corrected;false]);starts=find(edges==1);ends=find(edges==-1)-1;E=zeros(numel(starts),9);
for j=1:numel(starts)
 i=starts(j);k=ends(j);dl=sum(vecnorm(diff(p(i:k,:),1,1),2,2));rl=sum(vecnorm(diff(r(i:k,:),1,1),2,2));delt=ap(k,:)-ap(i,:);E(j,:)=[t(i),t(k),dl,rl,norm(delt),max(vecnorm(ap(i:k,:),2,2)),norm(delt-(p(k,:)-p(i,:))+(r(k,:)-r(i,:))),max(speed(i:k)),double(k<n)];
end
writetable(array2table(E,'VariableNames',{'startTime','lastCorrectedTime','actualTravel','referenceTravel','offsetChange','maxOffsetNorm','offsetIdentityError','maxActualSpeed','returnedToNominalInWindow'}),fullfile(folder,'CORRECTION_EPISODES_190.csv'));
% The transition from/to NOMINAL is not tested against CARRY increment identity.
assert(max([0;vecnorm(rc(corrected,:)-p(corrected,:),2,2)])<1e-9,'REV190:PositionAnchor');assert(max([0;identity(isfinite(identity))])<1e-9,'REV190:IncrementIdentity');assert(max([0;ratio(isfinite(ratio))])<=1+1e-8,'REV190:IncrementRatio');
q=K(:,19:21);qd=cross(K(:,22:24),q,2);mu=P.mass*P.loadmass/(P.mass+P.loadmass);swing=.5*mu*P.cableL^2*sum(qd.^2,2)+P.loadmass*P.gravity*P.cableL*(1+q(:,3));
R=table(["X";"Y";"Z"],max(abs(ep),[],1).',sqrt(mean(ep.^2,1)).',max(abs(ev),[],1).',max(abs(ap),[],1).',max(abs(av),[],1).',max(abs(eta),[],1).','VariableNames',{'axis','maxPositionError','rmsPositionError','maxVelocityError','maxPositionCorrection','maxVelocityCorrection','maxTrackingCorrection'});writetable(R,fullfile(folder,'XYZ_METRICS_190.csv'));
S=table(sum(corrected),sum(slow)*H,longest,sum(slowPending)*H,longestPending,sum(Phase=="RETURN"&idealVdot>1e-10),sum(Phase=="RETURN"&actualVdot>1e-10),sum(Det(:,1)>0),sum(use&Q.detourAlignment<0),max([0;identity(isfinite(identity))]),max([0;ratio(isfinite(ratio))]),numel(ix),sum(A(ix,1)>=0),sum(A(ix,2)>=0),sum(any(A(ix,3:4)>=0,2)),sum(all(A(ix,1:4)<0,2)),min(A(:,5)),min(Raw(:,1)),sum(Raw(:,1)<0),sum(Raw(:,1)>20),sum(any(abs(Raw(:,2:4))>1,2)),sqrt(mean(sum(K(:,22:24).^2,2))),sqrt(mean(sum(K(:,10:12).^2,2))),mean(swing),max(swing),sum(vecnorm(diff(X(:,13:15),1,1),2,2)),sum(H*refSpeed),'VariableNames',{'correctedCycles','movingLowSpeedSeconds','longestMovingLowSpeedSeconds','pendingLowSpeedSeconds','longestPendingLowSpeedSeconds','returnDesiredErrorGrowthCycles','returnActualErrorGrowthCycles','detourCycles','detourOpposedTargetCycles','maxIncrementIdentityError','maxIncrementTriangleRatio','forwardMidpointCrossings','overCrossings','underCrossings','sideCrossings','unclassifiedCrossings','minGroundGeometry','rawTmin','rawTnegative','rawTabove20','rawTorqueOutCycles','cableRateRms','bodyRateRms','meanSwingProxy','maxSwingProxy','actualPathLength','referenceArcLength'});writetable(S,fullfile(folder,'BYPASS_SUMMARY_190.csv'));
end


function L=previewLength191(B,hg,ng,g,o)
% Union of admissible lengths on each fixed support axis; intersect shape pairs.
% A positive result only certifies a frozen geometric chord, not plant safety.
L=0;if norm(g)<=1e-12,return;end;v=g/norm(g);L=o.forwardLook;
for j=1:numel(B)
 b=B(j);start=b.A.'*b.d-b.offset;req=min(b.h0,o.margin);rate=b.A.'*v;
 feasible=start>=req-1e-12;lim=zeros(size(start));
 q=feasible&rate>=0;lim(q)=inf;q=feasible&rate<0;lim(q)=max(0,(start(q)-req)./(-rate(q)));
 L=min(L,max(lim));
end
if ~isempty(ng)&&dot(ng,v)<0,L=min(L,max(0,(hg-min(hg,o.floorReserve186))/(-dot(ng,v))));end
% Tiny inward roundoff offset only, to avoid hitting an exactly active face.
L=max(0,L*(1-1e-10));
end

function planeSelftest191(folder)
% Deterministic algebra fixtures: full look, short look, zero look, ground,
% intersection across pairs, and rigid rotation of geometry/command.
o=directionOptions158();o.floorReserve186=o.margin;A=[1;0;0];b=struct('A',A,'d',[1.3;0;0],'offset',1,'h0',.3);g=[-1;0;0];
R=zeros(6,3);
for k=1:6
 B=b;ng=[];hg=inf;v=g;want=.15;
 switch k
 case 1,v=-g;want=o.forwardLook*(1-1e-10);
 case 2,want=.15;
 case 3,B.d=[1.1;0;0];B.h0=.1;want=0;
 case 4,ng=[1;0;0];hg=.2;want=.05;
 case 5,b2=b;b2.d=[1.2;0;0];b2.h0=.2;B=[b,b2];want=.05;
 case 6,M=[0,-1,0;1,0,0;0,0,1];B.A=M*B.A;B.d=M*B.d;v=M*g;want=.15;
 end
 L=previewLength191(B,hg,ng,v,o);R(k,:)=[want,L,abs(L-want)];assert(abs(L-want)<1e-8,'REV191:PreviewFixture');
end
writetable(array2table(R,'VariableNames',{'expectedLook','computedLook','absError'}),fullfile(folder,'PLANE_SELFTEST_191.csv'));
end

function partialReversalSelftest192(folder)
% Pure trajectory-law fixtures, not plant or HLC calls. Both signs, all axes.
% Construct diagonal blocked return where each individual shift is clear.
o=stallOptions162(directionOptions158(),.025);o.smoothReturn=true;o.adaptiveCurve=true;
b=-expm1(-.025/.15);z=zeros(3,1);s=phaseInit151();s.mode=1;
p0=[3;3;0];pd0=p0+[0;0;2];ep0=[3;3;0];part0=struct('kind','sphere','center',[0;0;1],'params',struct('radius',1),'R',eye(3),'obstacleName','fixture','componentIndex',1);
R=zeros(6,10);k=0;
for j=1:3
 ix=[j,mod(j,3)+1,mod(j+1,3)+1];M=eye(3);M=M(:,ix);
 for sg=[-1,1]
  k=k+1;A=sg*M;p=A*p0;pd=A*pd0;ep=A*ep0;part=part0;part.center=A*part0.center;
  mid=.5*(p+pd);half=.5*(pd-p);blocked=~clearShift164(part,mid,half,-ep,z,0,o.margin,o);
  % Candidate uses the actual guarded code at stationary reference, not a
  % separate per-axis controller. Also exercise both signs of each axis.
  q=chooseGuarded169(part,p,pd,ep,z,z,z,0,0,o,s,b);
  [c,~,~,~]=generalCore(s,false,true,false,ep,z,z,0,b,o,z,0,q);
  R(k,:)=[j,sg,blocked,q.applied,q.mask(:).',dot(ep,c(:,2)),q.checks,norm(c(:,2))];
 end
end
writetable(array2table(R,'VariableNames',{'axisFixture','sign','fullShiftBlocked','partialApplied','maskX','maskY','maskZ','idealVdot','checks','correctionNorm'}),fullfile(folder,'PARTIAL_SELFTEST_192.csv'));
% Separate isolated axis tests guarantee that each component is reachable in
% this algebraic fixture; there is deliberately no blocker in this fixture.
A=zeros(6,6);k=0;
for j=1:3
 for sg=[-1,1]
  k=k+1;ep=z;ep(j)=sg*3;q=chooseGuarded169(part0([]),p0,pd0,ep,z,z,z,0,0,o,s,b);
  A(k,:)=[j,sg,q.applied,q.mask(:).'];
 end
end
writetable(array2table(A,'VariableNames',{'axis','sign','partialApplied','maskX','maskY','maskZ'}),fullfile(folder,'PARTIAL_ISOLATED_AXIS_192.csv'));
% Return field should not depend on the sign convention for the same tangent;
% pass through zero reference speed, using the existing smooth direction weight.
Q=zeros(3*161,8);k=0;ep=[1;-2;3];
for j=1:3
 ax=z;ax(j)=1;
 for v=linspace(-.08,.08,161)
  k=k+1;[n,w]=localDirection(v*ax,o);[nm,wm]=localDirection(-v*ax,o);
  f=returnField(ep,n,w,o);fm=returnField(ep,nm,wm,o);
  Q(k,:)=[j,v,w,f(:).',dot(ep,f),norm(f-fm)];
 end
end
writetable(array2table(Q,'VariableNames',{'axis','referenceSpeedSigned','weight','returnX','returnY','returnZ','idealVdot','signSymmetryError'}),fullfile(folder,'REVERSAL_FIELD_192.csv'));
assert(all(R(:,3)==1)&&all(R(:,4)==1)&&all(R(:,8)<0),'REV192:PartialFixture');
assert(all(A(:,3)==1)&&all(sum(A(:,4:6),2)==1)&&all(Q(:,7)<0)&&max(Q(:,8))<1e-12,'REV192:AxisReversal');
end

function regressionAudit192(folder,D,X,B,J,H,o,P)
% Pure post-flight diagnostics, no call to HLC, plant or trajectory step.
n=height(D);K=X(1:n,:);p=K(:,13:15);v=K(:,16:18);r=B(:,1:3);vr=B(:,5:7);rc=J(:,1:3);vc=J(:,5:7);
e=p-r;ev=v-vr;eta=vc-v;ap=rc-r;av=vc-vr;phase=D.phase;corrected=phase~="NOMINAL";
inc=[nan(1,3);diff(ap)-diff(p)+diff(r)];same=corrected&[false;corrected(1:end-1)];identity=vecnorm(inc,2,2);identity(~same)=NaN;
anchor=vecnorm(rc-p,2,2);hi=max(abs(J(:,9:28)-B(:,9:28)),[],2);
assert(max([0;identity(isfinite(identity))])<1e-9&&max([0;anchor(corrected)])<1e-9&&max(hi)<1e-9,'REV192:JetIdentity');
ideal=sum(e.*av,2);actual=sum(e.*ev,2);speed=vecnorm(v,2,2);rs=vecnorm(vr,2,2);moving=rs>=o.fullDirectionSpeed;active=D.prevActive==1;
ratio=nan(n,1);ratio(moving)=speed(moving)./rs(moving);progress=nan(n,1);progress(moving)=sum(v(moving,:).*vr(moving,:),2)./rs(moving);
% Reference stop/slow is not a physical stall. Diagnostic thresholds only.
partial=D.partialApplied>0;mask=[D.partialMask1,D.partialMask2,D.partialMask3];
T=array2table([e,ev,ap,av,eta],'VariableNames',{'epX','epY','epZ','evX','evY','evZ','aX','aY','aZ','bX','bY','bZ','etaX','etaY','etaZ'});T.time=D.time;T.phase=phase;T.prevActive=active;T.referenceSpeed=rs;T.actualSpeed=speed;T.speedRatio=ratio;T.signedProgress=progress;T.idealVdot=ideal;T.actualVdot=actual;T.incrementIdentityError=identity;T.partialApplied=partial;T.partialMaskX=mask(:,1);T.partialMaskY=mask(:,2);T.partialMaskZ=mask(:,3);T.governorRate=D.governorRate;T.detourWeight=D.detourWeight;T.stallLatched=D.stallLatched;writetable(T,fullfile(folder,'CORRECTION_DETAIL_192.csv'));
axisAudit164(D,folder,H,'KEEP191_HALF');
R=zeros(7,8);for k=1:7
 m=[bitget(k,1),bitget(k,2),bitget(k,3)];i=partial&all(mask==m,2);
 R(k,:)=[m,sum(i),H*sum(i),sum(i&ideal>1e-10),sum(i&actual>1e-10),sum(i&~moving)];
end
writetable(array2table(R,'VariableNames',{'maskX','maskY','maskZ','cycles','seconds','idealErrorGrowthCycles','actualErrorGrowthCycles','slowReferenceCycles'}),fullfile(folder,'PARTIAL_MASKS_192.csv'));
% Reversal events: compare the last established moving tangent across any
% dwell to the new tangent. Curved gradual turns are not counted as reversals.
R=zeros(0,8);last=zeros(1,3);lastTime=NaN;for k=1:n
 if ~moving(k),continue;end
 a=vr(k,:)/rs(k);if norm(last)>0&&dot(a,last)<-.5
  j=k:min(n,k+round(2/H));R(end+1,:)=[D.time(k),lastTime,dot(a,last),sum(~moving(j))*H,sum(active(j))*H,max(speed(j)),max(vecnorm(eta(j,:),2,2)),max(vecnorm(e(j,:),2,2))]; %#ok<AGROW>
 end
 last=a;lastTime=D.time(k);
end
writetable(array2table(R,'VariableNames',{'reversalTime','previousMovingTime','directionDot','next2sSlowRefSeconds','next2sPrevActiveSeconds','next2sMaxActualSpeed','next2sMaxTrackingCorrection','next2sMaxPositionError'}),fullfile(folder,'REVERSAL_EVENTS_192.csv'));
% Mutually exclusive speed bands relative to a moving reference; distinguish
% previous CBF intervention from no intervention. No causal claim from bins.
labels=["ABS_STALL";"SLOW_NONSTALL";"NORMAL_OR_FAST";"REF_SLOW_OFFGOAL";"REF_SLOW_NEAR"];
base={moving&speed<=o.stallSpeed,moving&speed>o.stallSpeed&ratio<.5,moving&speed>o.stallSpeed&ratio>=.5,~moving&vecnorm(e,2,2)>.005,~moving&vecnorm(e,2,2)<=.005};
R=cell(10,9);k=0;
for j=1:5
 for a=0:1
  k=k+1;i=corrected&base{j}&(active==logical(a));edge=diff([false;i;false]);longest=max([0;find(edge==-1)-find(edge==1)])*H;
  R(k,:)={char(labels(j)),a,sum(i),H*sum(i),longest,sum(i&D.stallStart==1),sum(i&D.detourWeight>0),sum(i&partial),sum(i&progress<0)};
 end
end
writetable(cell2table(R,'VariableNames',{'speedBand','prevActive','cycles','seconds','longestSeconds','stallStarts','detourCycles','partialCycles','negativeProgressCycles'}),fullfile(folder,'SLOWDOWN_BANDS_192.csv'));
q=K(:,19:21);qd=cross(K(:,22:24),q,2);mu=P.mass*P.loadmass/(P.mass+P.loadmass);swing=.5*mu*P.cableL^2*sum(qd.^2,2)+P.loadmass*P.gravity*P.cableL*(1+q(:,3));
S=table(sum(corrected),sum(partial),sum(D.stallStart==1),sum(D.stallLatched==1&D.detourWeight==0),sum(phase=="RETURN"&ideal>1e-10),sum(phase=="RETURN"&actual>1e-10),max([0;identity(isfinite(identity))]),max([0;anchor(corrected)]),max(hi),sum(D.Traw<0),sum(D.Traw>20),sum(any(abs([D.tauXraw,D.tauYraw,D.tauZraw])>1,2)),sqrt(mean(sum(K(:,22:24).^2,2))),sqrt(mean(sum(K(:,10:12).^2,2))),mean(swing),max(swing),'VariableNames',{'correctedCycles','partialCycles','stallStarts','latchedWithoutGuideCycles','returnIdealGrowthCycles','returnActualGrowthCycles','incrementIdentityMax','positionAnchorMax','higherJetDifferenceMax','negativeRawThrustCycles','highRawThrustCycles','rawTorqueOutCycles','cableRateRms','bodyRateRms','meanSwingProxy','maxSwingProxy'});writetable(S,fullfile(folder,'REGRESSION_SUMMARY_192.csv'));
end


function w=world193(w,name,folder)
% Build physical test objects with the existing primitive and approximation
% pipeline ONCE per scene, not new approximations inside trajectory control.
if strcmp(name,'GEN_TILT193')
 obj=obs_cylinder('a',[.2,9,2.5],.85,3.8,[23,31,-17]);
else
 obj(1)=obs_cylinder('a',[.2,10,2.5],.8,3.8,[18,-29,37]);
 obj(2)=obs_cylinder('b',[0,14,3.1],.95,3.5,[-32,21,-41]);
end
w=subsetWorld156(w,{obj.name},name);parts=w.parts([]);meta=w.meta([]);
for k=1:numel(obj)
 [q,m]=obs_approximate(obj(k),'single_ellipsoid',w.options);assert(numel(q)==1&&strcmp(q.kind,'ellipsoid'),'REV193:Approximation');
 parts=[parts(:);q(:)];meta(end+1)=m; %#ok<AGROW>
end
w.objects=obj;w.sourceObjects=obj;w.baseObjects=obj;w.parts=parts;w.baseParts=parts;w.meta=meta;w.staticIndices=1:numel(obj);w.dynamicIndices=[];w.time=0;
% Use explicit scalar columns rather than variable-size numeric table cells.
A=zeros(numel(obj),11);for k=1:numel(obj),A(k,:)=[obj(k).position(:).',obj(k).rpyDeg(:).',obj(k).params.radius,obj(k).params.height,parts(k).params.axes(:).'];end
T=array2table(A,'VariableNames',{'cx','cy','cz','roll','pitch','yaw','radius','height','axis1','axis2','axis3'});T.name=string({obj.name}).';writetable(T,fullfile(folder,'SCENE_193.csv'));
end

function slowFixture193(folder)
% Exact current early-assist speed eligibility, assuming blocked CARRY,
% stable blocker, active previous packet, gate closed, off-goal and no latch.
% This is a diagnostic of a gate, not a model or flight simulation.
o=stallOptions162(directionOptions158(),.025);R=zeros(0,6);
for r=[.01,.03,.049,.05,.12,.35,.8]
 for ratio=[0,.1,.25,.49,.75,1]
  v=r*ratio;eligible=r>=o.fullDirectionSpeed&&v<=o.stallSpeed;
  R(end+1,:)=[r,v,ratio,eligible,r>=o.fullDirectionSpeed,v<=o.stallSpeed]; %#ok<AGROW>
 end
end
writetable(array2table(R,'VariableNames',{'refSpeed','actualSpeed','ratio','earlyAssistEligible','movingRefGate','absoluteStallGate'}),fullfile(folder,'SLOW_GATE_FIXTURES_193.csv'));
end

function generalizationAudit193(folder,D,X,B,J,H,o,cfg,world,L)
% Post-flight only. No controller call and no propagation. Distinguish a
% slow reference/governor from slow forward progress while actually moving.
n=height(D);p=X(1:n,13:15);pd=X(1:n,1:3);v=X(1:n,16:18);r=B(:,1:3);vr=B(:,5:7);eta=J(:,5:7)-v;
e=p-r;rs=vecnorm(vr,2,2);vs=vecnorm(v,2,2);active=D.prevActive==1;corr=D.phase~="NOMINAL";moving=rs>=o.fullDirectionSpeed;
ratio=nan(n,1);proj=ratio;ratio(moving)=vs(moving)./rs(moving);proj(moving)=sum(v(moving,:).*vr(moving,:),2)./rs(moving).^2;
% Half-speed thresholds are diagnostic only, not modifications to the law.
slow=moving&ratio<.5;poor=moving&proj<.5;nominalStop=~moving;gate=active&moving&vs<=o.stallSpeed;
T=table(D.time,D.phase,active,rs,vs,ratio,proj,D.governorRate,D.returnGeometryBlocked,D.detourWeight,D.stallLatched,gate,vecnorm(e,2,2),vecnorm(eta,2,2),'VariableNames',{'time','phase','prevActive','refSpeed','actualSpeed','speedRatio','forwardRatio','governorRate','returnBlocked','guideWeight','stallLatched','earlySpeedGate','positionError','trackingCorrection'});writetable(T,fullfile(folder,'PROGRESS_DETAIL_193.csv'));
labels=["ABS_STALL";"SLOW_MOVING";"POOR_FORWARD";"REF_SLOW_OFFGOAL";"GOVERNOR_PAUSED_OFFGOAL"];
sets={moving&vs<=o.stallSpeed,slow&vs>o.stallSpeed,poor&~slow,nominalStop&vecnorm(e,2,2)>.005,D.governorRate<=1e-8&vecnorm(e,2,2)>.005};R=cell(10,8);k=0;
for j=1:numel(sets)
 for a=0:1
  k=k+1;ix=corr&sets{j}&(active==logical(a));edges=diff([false;ix;false]);longest=max([0;find(edges==-1)-find(edges==1)])*H;
  R(k,:)={char(labels(j)),a,sum(ix),H*sum(ix),longest,sum(ix&D.detourWeight>0),sum(ix&D.stallStart==1),sum(ix&D.returnGeometryBlocked==1)};
 end
end
writetable(cell2table(R,'VariableNames',{'band','prevActive','cycles','seconds','longestSeconds','guided','stallStarts','blocked'}),fullfile(folder,'PROGRESS_BANDS_193.csv'));
% Oscillation proxies: total variation of actual and corrected velocities;
% per-axis direction changes outside numerical deadband (diagnostic only).
A=zeros(3,7);for j=1:3
 z=v(:,j);z=z(abs(z)>.005);changes=sum(z(1:end-1).*z(2:end)<0);
 A(j,:)=[j,max(abs(e(:,j))),sqrt(mean(e(:,j).^2)),sum(abs(diff(v(:,j)))),sum(abs(diff(J(:,4+j)))),sum(abs(diff(eta(:,j)))),changes];
end
writetable(array2table(A,'VariableNames',{'axis','maxError','rmsError','actualVelocityTV','targetVelocityTV','trackingCorrectionTV','actualSignChanges'}),fullfile(folder,'OSCILLATION_AXES_193.csv'));
% Same all-scene geometry for BOTH screen calculations. Not a replay of the
% per-cycle sensed subset. Do not change the flight's legacy screen decision.
ix=find(corr);if ~isempty(ix),ix=ix(unique(round(linspace(1,numel(ix),min(48,numel(ix))))));end
M=zeros(numel(ix),12);
for j=1:numel(ix)
 k=ix(j);[nh,w,sp]=localDirection(vr(k,:).',o);ep=e(k,:).';ab=B(k,9:11).';
 [old,ex,~]=returnBlocked(world.parts,p(k,:).',pd(k,:).',ep,nh,w,sp,ab,o);
 tt=tic;[pairs,hg,ng]=guideGeometry187(p(k,:).',pd(k,:).',world.parts,o);[ok,~,gap,gok]=commonShift188(pairs,hg,ng,-ep+w*nh*dot(nh,ep),nh,w,o.margin+ex,o);ms=1000*toc(tt);
 proxy=legacyProxy193(world.parts,p(k,:).',pd(k,:).',ep,nh,w,o.margin+ex,o);
 floorSweep=min(hg)+min(0,dot(ng,-ep+w*nh*dot(nh,ep)))+w*min(-o.backLook*dot(ng,nh),o.forwardLook*dot(ng,nh));
 M(j,:)=[D.time(k),old,~ok,gap,min(hg),gok,numel(pairs),ms,D.returnGeometryBlocked(k),proxy,proxy~=old,floorSweep];
end
writetable(array2table(M,'VariableNames',{'time','legacyAllSceneBlocked','shapeAllSceneBlocked','shapeGap','floorGap','floorOK','pairs','offlineMs','actualLoggedBlocked','commonProxyBlocked','proxyMismatch','fullSweptFloorGap'}),fullfile(folder,'GEOMETRY_SCREEN_COMPARE_193.csv'));
% Mutate copied shape options only, not generated CBF or physical plant.
% 7 nonempty shape subsets x 3 cable lengths. Use actual descriptor adapter.
R=zeros(21,7);k=0;ng=[0;0;1];pg=[0;0;cfg.paperGroundZ];
for l=[.8*L,L,1.3*L]
 for mask=1:7
  c=cfg;c.paperCableObstacleEnabled=logical(bitget(mask,1));c.paperDroneSphereEnabled=logical(bitget(mask,2));c.paperLoadSphereEnabled=logical(bitget(mask,3));c.paperLoadSphereOffsetM=min(c.paperLoadSphereOffsetM,.5*l);
  oo=geometryOptions186(o,c,l,world);a=[.3;-.4;sqrt(.75)];pl=[1;2;3];pb=pl+l*a;
  [Cs,Qs,hmin]=guideShapes186(pl,pb,oo);[pairs,hg,~]=guideGeometry187(pl,pb,world.parts,oo);
  low=zeros(size(Cs,2),1);for m=1:numel(low),Q=Qs(:,:,m);low(m)=dot(ng,Cs(:,m)-pg-Q*ng/sqrt(ng.'*Q*ng));end
  k=k+1;err=max(abs(hg-low));R(k,:)=[l,mask,size(Cs,2),numel(pairs),min(hg),err,abs(min(hg)-hmin)];
 end
end
assert(max(R(:,6:7),[],'all')<1e-10,'REV193:GroundSupportMismatch');
writetable(array2table(R,'VariableNames',{'cableLength','shapeMask','systemShapes','pairs','floorGap','supportPointError','minFloorError'}),fullfile(folder,'SHAPE_ADAPTER_193.csv'));
end


function r=support193(Q,n)
% Common support scalar for centered ellipsoids and the PSD segment proxy.
% A segment proxy is NOT a physical protected ellipsoid or CBF constraint.
r=supportMatrix194(Q,n);
end

function blocked=legacyProxy193(parts,p,pd,ep,n,w,margin,o)
% Same historical axis choices and margins, represented by common matrices.
% Offline parity check only: no change to legacy online return/partial law.
blocked=false;mid=(p+pd)/2;half=(pd-p)/2;Q=half*half.';shift=-ep+w*n*dot(n,ep);ss=dot(shift,shift);
for k=1:numel(parts)
 [c,Qo]=dtPart178(parts(k),k);d=mid-c;
 if w==1
  along=dot(n,d);long=support193(Q,n);rn=support193(Qo,n);
  if along-long-o.backLook>rn+margin||along+long+o.forwardLook<-(rn+margin),continue;end
  d=d-n*along;
 end
 if ss>1e-16,d=d+min(1,max(0,-dot(d,shift)/ss))*shift;end
 r=norm(d);if r<=1e-12,blocked=true;return;end
 z=d/r;look=0;if w~=1,a=dot(z,n);look=w*max(o.backLook*a,-o.forwardLook*a);end
 if r<=support193(Qo,z)+support193(Q,z)+look+margin,blocked=true;return;end
end
end

function [blocked,extra,ib]=returnBlockedRef194(parts,pL,pD,ep,n,w,speed,ab,o)
% Only a guide screen. No claim of safety, reachability or recursive feasibility.
% At normal speed retain REV157 geometry, with a bounded curvature allowance.
% At slow speed use full 3D midpoint-to-reference translation with gradually
% reduced forward/back extents, independent of tangent at a stop.
blocked=false;extra=0;ib=0;
if isfield(o,'pairs188')
 if w>0,[extra,~]=curveAllowance(n,w,speed,ab,o);end
 shift=-ep+w*n*dot(n,ep);
 [clear,ib]=commonShift188(o.pairs188,o.ground188,o.normal188,shift,n,w,o.margin+extra,o);
 blocked=~clear;return;
end
if isempty(parts),return;end
if w>0,[extra,~]=curveAllowance(n,w,speed,ab,o);end
o.margin=o.margin+extra;
if w==1,[blocked,ib]=returnBlockedFullDirectionRef194(parts,pL,pD,ep,n,o);return;end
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


function [blocked,ib]=returnBlockedFullDirectionRef194(parts,pL,pD,ep,n,o)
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


function clear=clearShift164Ref194(parts,mid,half,shift,n,w,margin,o)
% Sufficient separation of fixed-orientation cable segment, translation
% segment, and lookahead segment from each observed approximation part.
% The direction chosen here may fail even if disjoint (conservative screen).
% Does not include orientation evolution, tracking dynamics, or unseen parts.
if isfield(o,'pairs188')
 [clear,~]=commonShift188(o.pairs188,o.ground188,o.normal188,shift,n,w,margin,o);return;
end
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

function v=geoTerm171Ref194(parts,p,pD,ev,n,w,o)
% Damp only excess relative motion tangent to nearby support normals.
% Local guidance only: not true signed distance, not a braking guarantee.
% All observed nearby normals simultaneously; no prescribed avoidance axis.
v=zeros(3,1);free=isfield(o,'freeDamping182')&&o.freeDamping182;
if free,v=o.crossDamping*(ev-w*n*dot(n,ev));end
if isempty(parts),return;end
mid=(p+pD)/2;half=(pD-p)/2;N=zeros(3,0);
for k=1:numel(parts)
 q=parts(k);d=mid-q.center(:);r=norm(d);if r<1e-10,v=zeros(3,1);return;end;z=d/r;
 if strcmp(q.kind,'ellipsoid'),sup=norm(q.params.axes(:).*(q.R.'*z));elseif strcmp(q.kind,'sphere'),sup=q.params.radius;else,v=zeros(3,1);return;end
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



function h=partSupport194(part,n)
% Existing approximated part only. Unit directions from guide screens.
% Preserve original factored arithmetic; no refitting, no CBF plane input.
switch char(part.kind)
 case 'ellipsoid',h=norm(part.params.axes(:).*(part.R.'*n));
 case 'sphere',h=part.params.radius; % unit n, legacy exact scalar
 otherwise,error('REV194:UnsupportedPart','Unknown observed part kind %s',part.kind);
end
end
function h=segmentSupport194(half,n)
% PSD segment support: exact factored evaluation avoids cancellation in Q.
h=abs(dot(n,half));
end
function h=supportMatrix194(Q,A)
% Generic symmetric PSD shape support for one or many columns.
% Clamping only roundoff at zero; positive-definite physical shapes validated upstream.
h=sqrt(max(0,sum(A.*(Q*A),1)));
end
function supportSelftest194(folder)
oldrng=rng;cl=onCleanup(@()rng(oldrng));rng(194,'twister');o=stallOptions162(directionOptions158(),.025);o.freeDamping182=true;
R=zeros(360,9);
for j=1:size(R,1)
 p=randn(3,1);pd=p+2*randn(3,1);ep=3*randn(3,1);vb=randn(3,1);if mod(j,3)==0,vb(:)=0;elseif mod(j,3)==1,vb=.02*vb;end
 [n,w,sp]=localDirection(vb,o);ab=randn(3,1);ev=randn(3,1);shift=randn(3,1);[U,~]=qr(randn(3));if det(U)<0,U(:,1)=-U(:,1);end
 parts=struct('kind','ellipsoid','center',3*randn(3,1),'params',struct('axes',.2+2*rand(3,1),'radius',.7),'R',U,'obstacleName','a','componentIndex',1);
 if mod(j,2)==0,parts(2)=parts(1);parts(2).kind='sphere';parts(2).center=3*randn(3,1);parts(2).obstacleName='b';end
 if mod(j,12)==0,parts=parts([]);end
 [b0,e0,i0]=returnBlockedRef194(parts,p,pd,ep,n,w,sp,ab,o);[b1,e1,i1]=returnBlocked(parts,p,pd,ep,n,w,sp,ab,o);
 mid=.5*(p+pd);half=.5*(pd-p);c0=clearShift164Ref194(parts,mid,half,shift,n,w,o.margin,o);c1=clearShift164(parts,mid,half,shift,n,w,o.margin,o);
 d0=geoTerm171Ref194(parts,p,pd,ev,n,w,o);d1=geoTerm171(parts,p,pd,ev,n,w,o);
 z=randn(3,1);z=z/norm(z);segErr=abs(segmentSupport194(half,z)-supportMatrix194(half*half.',z));
 supportErr=0;for k=1:numel(parts),[~,Q]=dtPart178(parts(k),k);supportErr=max(supportErr,abs(partSupport194(parts(k),z)-supportMatrix194(Q,z)));end
 R(j,:)=[j,numel(parts),w,b0~=b1,i0~=i1,abs(e0-e1),c0~=c1,norm(d0-d1),max(segErr,supportErr)];
end
writetable(array2table(R,'VariableNames',{'caseID','partCount','directionWeight','returnMismatch','blockerMismatch','curveDifference','partialScreenMismatch','dampingDifference','supportDifference'}),fullfile(folder,'SUPPORT_PARITY_194.csv'));
assert(all(R(:,4:7)==0,'all')&&max(R(:,8))<1e-12&&max(R(:,9))<1e-8,'REV194:SupportParity');
end
function planeAudit194(folder,boundary,flownMode)
% Offline only. Identical state, shapes, physical input, different plane plan.
% Numerical HOCBF residuals are not comparable certificates across modes.
M={'CENTER','SHAPE','PW','FIXED_SHAPE','SELECTIVE'};rows={};detail={};count=0;
for i=1:numel(boundary)
 f=boundary{i};if isempty(f)||isempty(f.context),continue;end;a=f.context.a;
 if isempty(a.parts),continue;end
 u=[f.hold.nu;f.applied(2:3)];u=u(:);count=count+1;center=[];
 for k=1:numel(M)
  o=a.o;o.mode=M{k};tt=tic;z=CBF_REAL_D2T_ALL_EVAL(a.y,u,a.tz,a.P,a.G,a.parts,o);ms=1000*toc(tt);
  if k==1,center=z;end
  geoDiff=0;for j=1:numel(z.geometry),geoDiff=max([geoDiff,norm(z.geometry(j).center-center.geometry(j).center),norm(z.geometry(j).Q-center.geometry(j).Q,'fro')]);end
  nr=size(z.normal,2);gapErr=0;normalAngle=0;idx=0;
  for j=1:numel(z.geometry)
   g=z.geometry(j);for l=1:numel(a.parts)
    idx=idx+1;[c,Q]=dtPart178(a.parts(l),l);n=z.normal(:,idx);gap=dot(n,g.center-c)-supportMatrix194(g.Q,n)-supportMatrix194(Q,n);err=abs(gap-z.h(idx));gapErr=max(gapErr,err);ang=acosd(max(-1,min(1,dot(n,center.normal(:,idx)))));normalAngle=max(normalAngle,ang);
    detail(end+1,:)={i,f.time,string(flownMode),string(M{k}),idx,n(1),n(2),n(3),gap,z.h(idx),err,ang}; %#ok<AGROW>
   end
  end
  assert(idx==nr&&geoDiff<1e-10&&gapErr<1e-8,'REV194:PlaneGeometryContract');
  rows(end+1,:)={i,f.time,string(flownMode),string(M{k}),nr,min(z.h(1:nr)),min(z.lower(:)),geoDiff,gapErr,normalAngle,ms}; %#ok<AGROW>
 end
end
if count==0,writeText152(fullfile(folder,'PLANE_AUDIT_NO_CONTEXT_194.txt'),'No saved obstacle boundary state; no five-mode evaluation claim.');return;end
writetable(cell2table(rows,'VariableNames',{'snapshot','time','flownMode','auditMode','obstacleRows','minObstacleH','minLower','shapeDifference','supportGapError','maxNormalAngleFromCenterDeg','evalMs'}),fullfile(folder,'PLANE_MODE_REPLAY_194.csv'));
writetable(cell2table(detail,'VariableNames',{'snapshot','time','flownMode','auditMode','row','nx','ny','nz','supportGap','generatedH','difference','normalAngleFromCenterDeg'}),fullfile(folder,'PLANE_ROWS_194.csv'));
end


function scaleSelftest195(folder)
% Algebraic return-field check, independent from flight model.
o=stallOptions162(directionOptions158(),.025);o.returnScale195=1;oldrng=rng;cl=onCleanup(@()rng(oldrng));rng(195,'twister');R=zeros(300,6);
for k=1:300
 ep=3*randn(3,1);vb=randn(3,1);if mod(k,3)==0,vb(:)=0;elseif mod(k,3)==1,vb=.02*vb;end
 [n,w]=localDirection(vb,o);f=returnField(ep,n,w,o);oo=o;oo.returnScale195=1.5;g=returnField(ep,n,w,oo);[nr,wr]=localDirection(-vb,oo);gr=returnField(ep,nr,wr,oo);
 R(k,:)=[k,w,dot(ep,f),dot(ep,g),norm(g),norm(g-gr)];
end
assert(all(R(:,3)<0)&&all(R(:,4)<=R(:,3)+1e-12)&&max(R(:,6))<1e-12,'REV195:ReturnField');
writetable(array2table(R,'VariableNames',{'caseID','directionWeight','baseIdealVdot','fastIdealVdot','fastReturnNorm','reversalDifference'}),fullfile(folder,'SCALE_SELFTEST_195.csv'));
end

function progressAudit195(folder,D,X,B,J,H,o,world,goal)
% Offline, no re-execution of trajectory or plant. Measure actual displacement
% against the issued velocity and current guide, not just speed magnitude.
% Gap differences use same fixed radial direction across one real interval;
% recompute shape pose from saved state. This is not a signed distance or CBF.
n=height(D);p=X(1:n,13:15);pn=X(2:n+1,13:15);dp=pn-p;v=X(1:n,16:18);r=B(:,1:3);vr=B(:,5:7);vc=J(:,5:7);g=[D.detourVx,D.detourVy,D.detourVz];goal=goal(:).';
rs=vecnorm(vr,2,2);ts=vecnorm(vc,2,2);gs=vecnorm(g,2,2);as=vecnorm(v,2,2);ds=vecnorm(dp,2,2);
refProg=nan(n,1);cmdProg=refProg;guideProg=refProg;ii=rs>1e-9;refProg(ii)=sum(dp(ii,:).*vr(ii,:),2)./rs(ii);ii=ts>1e-9;cmdProg(ii)=sum(dp(ii,:).*vc(ii,:),2)./ts(ii);ii=D.detourWeight>0&gs>1e-9;guideProg(ii)=sum(dp(ii,:).*g(ii,:),2)./gs(ii);
% Difference to next sampled original reference, undefined on final interval.
e0=vecnorm(p-r,2,2);eNext=nan(n,1);eNext(1:n-1)=vecnorm(pn(1:n-1,:)-r(2:n,:),2,2);goalDrop=vecnorm(p-goal,2,2)-vecnorm(pn-goal,2,2);
% Exact observed blocker identity from online log, not an assumed sensed set.
% No blocker logged is unknown, not clear. Match existing scene part by key.
gap0=nan(n,1);gap1=gap0;
for k=1:n
 if strlength(D.blockingObstacle(k))==0||~isfinite(D.blockingComponent(k)),continue;end
 j=find(strcmp({world.parts.obstacleName},char(D.blockingObstacle(k))) & [world.parts.componentIndex]==D.blockingComponent(k),1);if isempty(j),continue;end
 [co,Qo]=dtPart178(world.parts(j),j);[cs,Qs]=guideShapes186(p(k,:).',X(k,1:3).',o);[cn,Qn]=guideShapes186(pn(k,:).',X(k+1,1:3).',o);
 hh0=inf;hh1=inf;valid=true;
 for l=1:size(cs,2)
  d=cs(:,l)-co;if norm(d)<1e-12,valid=false;break;end;z=d/norm(d);
  hh0=min(hh0,dot(z,d)-supportMatrix194(Qs(:,:,l),z)-supportMatrix194(Qo,z));
  hh1=min(hh1,dot(z,cn(:,l)-co)-supportMatrix194(Qn(:,:,l),z)-supportMatrix194(Qo,z));
 end
 if valid,gap0(k)=hh0;gap1(k)=hh1;end
end
% Trailing dwell-length windows; ratios are diagnostics only. Do not divide
% by a nearly zero requested displacement or interpret a changing target as stall.
W=o.stallSamples;cmdRatio=nan(n,1);guideRatio=cmdRatio;gapChange=gap1-gap0;gapWindow=cmdRatio;
for k=W:n
 ix=k-W+1:k;
 if all(isfinite(cmdProg(ix)))&&sum(ts(ix))*H>1e-9,cmdRatio(k)=sum(cmdProg(ix))/(H*sum(ts(ix)));end
 if all(isfinite(guideProg(ix)))&&sum(gs(ix))*H>1e-9,guideRatio(k)=sum(guideProg(ix))/(H*sum(gs(ix)));end
 if all(isfinite(gapChange(ix)))&&all(D.blockingObstacle(ix)==D.blockingObstacle(k))&&all(D.blockingComponent(ix)==D.blockingComponent(k)),gapWindow(k)=sum(gapChange(ix));end
end
T=table(D.time,D.phase,D.prevActive,D.prevGate,D.currentActive,D.returnGeometryBlocked,D.blockingObstacle,D.blockingComponent,D.detourWeight,rs,as,ts,gs,ds,refProg,cmdProg,guideProg,e0,eNext,goalDrop,gap0,gap1,gapChange,cmdRatio,guideRatio,gapWindow,'VariableNames',{'time','phase','prevActive','prevGate','currentActive','returnBlocked','blocker','component','guideWeight','referenceSpeed','actualSpeed','issuedSpeed','guideSpeed','actualStep','referenceProgress','issuedProgress','guideProgress','baseError','nextBaseError','finalGoalDistanceDrop','fixedRadialGapStart','fixedRadialGapEnd','fixedRadialGapChange','issuedProgressRatioWindow','guideProgressRatioWindow','sumLocalGapChangesWindow'});
writetable(T,fullfile(folder,'PROGRESS_DETAIL_195.csv'));
R=table(o.returnScale195,o.guideScale195,o.alongReturnCap*o.returnScale195,o.crossReturnCap*o.returnScale195,o.crossReturnCap*o.guideScale195,o.crossReturnCap,o.stallSpeed,o.stallTime,o.dampScale187,W*H,'VariableNames',{'returnScale','guideScale','returnAlongScaleMps','returnCrossScaleMps','guideScaleMps','geoExcessScaleMps','stallSpeed','stallTime','geoDampingMultiplier','diagnosticWindowSeconds'});writetable(R,fullfile(folder,'SPEED_SETTINGS_195.csv'));
end


function [s,low,a]=progressWindow196(s,p,r,vr,parts,o)
% Causal positions at sample instants. No plant forecast or HLC evaluation.
% Window covers W full past intervals, all sample entries were made in CARRY.
% Net displacement is rotation invariant; lateral detour counts as progress.
low=false;a=[0,NaN,NaN,0,NaN,0,0,0,0];W=o.stallSamples;cap=W+1;
if s.mode~=1
 if isfield(s,'progress196'),s=rmfield(s,'progress196');end
 return;
end
if ~isfield(s,'progress196')
 s.progress196=struct('p',zeros(cap,3),'r',zeros(cap,3),'parts',{cell(cap,1)},'index',0,'count',0,'activated',false);
end
b=s.progress196;b.index=mod(b.index,cap)+1;b.count=min(cap,b.count+1);i=b.index;
b.p(i,:)=p(:).';b.r(i,:)=r(:).';
if isempty(parts),b.parts{i}=struct('names',{{}},'components',[]);
else,b.parts{i}=struct('names',{{parts.obstacleName}},'components',[parts.componentIndex]);end
s.progress196=b;
if b.count<cap,return;end
ix=[i+1:cap,1:i];pp=b.p(ix,:);rr=b.r(ix,:);dr=rr(end,:)-rr(1,:);dp=pp(end,:)-pp(1,:);
R=norm(dr);P=norm(dp);a(1:3)=[1,P,R];
if R<=.005||norm(vr)<=o.zeroDirectionSpeed,return;end
% Reject a reversal inside the window, rather than treating cancellation of
% the nominal chord as a stall. Numerical tolerance is not a speed setting.
monotone=all(diff(rr,1,1)*dr.'>=-1e-12)&&dot(vr(:),dr(:))>=-1e-12;a(4)=double(monotone);
ratio=P/R;a(5)=ratio;
low=monotone&&ratio<=o.stallSpeed/o.crossReturnCap;a(6)=double(low);
end

function same=progressSamePart196(s,part)
same=false;if ~isfield(s,'progress196'),return;end
b=s.progress196;if b.count<size(b.p,1),return;end
for j=1:numel(b.parts)
 q=b.parts{j};if isempty(q)||~any(strcmp(q.names,part.obstacleName)&q.components==part.componentIndex),return;end
end
same=true;
end

function progressSelftest196(folder)
H=.025;o=stallOptions162(directionOptions158(),H);W=o.stallSamples;
part=struct('obstacleName','a','componentIndex',1);labels={'stationary','lateral_motion','oscillation','slow_reference','reference_reversal','static_reference','changed_obstacle','carry_reset','short_history'};
expected=[1 0 1 1 0 0 0 0 0];actual=zeros(size(expected));ratio=nan(size(expected));ready=zeros(size(expected));
for j=1:numel(labels)
 s=phaseInit151();s.mode=1;
 for k=0:W
  t=k*H;r=[.35*t;0;0];vr=[.35;0;0];p=zeros(3,1);q=part;
  switch j
   case 2,p=[0;.35*t;0];
   case 3,p=[.02*sin(2*pi*k/W);0;0];
   case 4,r=[.01*t;0;0];vr=[.01;0;0];
   case 5,r=[.35*min(t,.65)-.35*max(0,t-.65);0;0];if t>.65,vr=-vr;end
   case 6,r=zeros(3,1);vr=r;
   case 7,if k==W/2,q.componentIndex=2;end
   case 8,if k==W/2,s.mode=2;elseif k==W/2+1,s.mode=1;end
   case 9,if k==W,break;end
  end
  [s,low,a]=progressWindow196(s,p,r,vr,q,o);
 end
 ready(j)=a(1);ratio(j)=a(5);actual(j)=low&&progressSamePart196(s,part);
end
writetable(table(string(labels(:)),expected(:),actual(:),ready(:),ratio(:),'VariableNames',{'fixture','expected','actual','windowReady','ratio'}),fullfile(folder,'PROGRESS_SELFTEST_196.csv'));
assert(isequal(expected,actual),'REV196:ProgressSelftest');
end

function generalityFixtures197(folder)
% Exact REV196 detector, not a flight. Sweep reference speeds/time steps and
% actual motion patterns. Report known threshold misses and curvature ambiguity.
% Existing .4s quiet interval is converted to each H explicitly for fixtures.
% These are diagnostic H values only; closed-loop H remains .025s.
part=struct('obstacleName','fixture','componentIndex',1);
labels={'stationary','slow_forward','normal_forward','normal_lateral','oscillation','closed_circle','reference_reverse'};
M=[0,-1,0;0,0,-1;1,0,0];rows=cell(0,13);
for H=[.01,.025,.04]
 o=directionOptions158();o.quietSamples=ceil(.4/H-1e-10);o=stallOptions162(o,H);W=o.stallSamples;T=W*H;
 for sp=[.002,.005,.006,.007,.01,.03,.04,.12,.35,.7,1.2]
  for j=1:numel(labels)
   ref=zeros(2,4);
   for rot=1:2
    A=eye(3);if rot==2,A=M;end
    s=phaseInit151();s.mode=1;
    for k=0:W
     t=k*H;r=[sp*t;0;0];vr=[sp;0;0];p=zeros(3,1);
     switch j
      case 2,p=.05*r;
      case 3,p=r;
      case 4,p=[0;0;sp*t];
      case 5,p=[.04*sin(2*pi*k/W);0;0];
      case 6,rad=sp*T/(2*pi);p=rad*[cos(2*pi*k/W)-1;sin(2*pi*k/W);0];
      case 7,r=[sp*(min(t,.75*T)-max(0,t-.75*T));0;0];if t>.75*T,vr=-vr;end
     end
     [s,low,d]=progressWindow196(s,A*p,A*r,A*vr,part,o);
    end
    eligible=low&&progressSamePart196(s,part);ref(rot,:)=[eligible,d(2),d(3),d(5)];
   end
   assert(ref(1,1)==ref(2,1)&&abs(ref(1,2)-ref(2,2))<1e-12&&abs(ref(1,3)-ref(2,3))<1e-12,'REV197:RotationParity');
   % Expected label is physical intent, not a new threshold or assertion.
   idealStall=ismember(j,[1,2,5]);
   rows(end+1,:)={H,T,sp,string(labels{j}),idealStall,ref(1,1),ref(1,2),ref(1,3),ref(1,4),sp<=o.zeroDirectionSpeed,ref(1,3)<=.005,ref(1,1)~=idealStall,ref(2,1)}; %#ok<AGROW>
  end
 end
end
writetable(cell2table(rows,'VariableNames',{'H','windowSeconds','referenceSpeed','motion','idealStallLabel','detectorLow','actualChord','referenceChord','ratio','zeroDirectionGate','minChordGate','disagreesWithLabel','rotatedDetectorLow'}),fullfile(folder,'GENERALITY_FIXTURES_197.csv'));
end

function [gBest,tBest,LBest,checks]=sameSide198(B,hg,ng,rad,t,vt,vr,o)
% Only called after old guide fails. Candidate angular spacing is the
% original 16-direction grid; explore only positive dot with old tangent.
% Prefer first full-look candidate (smallest turn); otherwise longest chord.
gBest=zeros(3,1);tBest=zeros(3,1);LBest=0;checks=0;
z=cross(rad,t);if norm(z)<=1e-10,return;end;z=z/norm(z);
for j=1:3
 for sign198=[-1,1]
  ang=sign198*j*pi/8;tt=cos(ang)*t+sin(ang)*z;
  gg=smoothGuide187(vt*tt+vr*rad,o.crossReturnCap);
  L=previewLength191(B,hg,ng,gg,o);checks=checks+1;
  if L>LBest+1e-12,LBest=L;gBest=gg;tBest=tt;end
  if L>=o.forwardLook*(1-2e-10)&&L>1e-9,return;end
 end
end
end

function steerSelftest198(folder)
o=directionOptions158();o.floorReserve186=o.margin;rad=[1;0;0];t=[0;1;0];
% Old direction approaches active plane; same-side direction can improve.
n=[0;-1;1]/sqrt(2);b=struct('A',n,'d',1.1*n,'offset',1,'h0',.1);
R=zeros(3,5);B=b;
for k=1:3
 if k==2,n=[0;-1;0];B=struct('A',n,'d',1.1*n,'offset',1,'h0',.1);elseif k==3,B=b;end
 ng=[];hg=inf;if k==3,ng=[0;0;-1];hg=.1;end
 L0=previewLength191(B,hg,ng,t,o);
 [g,tt,L,checks]=sameSide198(B,hg,ng,rad,t,.3,0,o); %#ok<ASGLU>
 R(k,:)=[L0,L,dot(tt,t),checks,norm(g)];
 if k==1,assert(L0<1e-9&&L>1e-9&&dot(tt,t)>0,'REV198:SameSide');else,assert(L<1e-9,'REV198:NoSameSide');end
end
writetable(array2table(R,'VariableNames',{'oldLook','newLook','tangentDot','candidateChecks','guideNorm'}),fullfile(folder,'SAME_SIDE_SELFTEST_198.csv'));
end

function [ok,d,L,checks]=reserveGuide199(B,hg,ng,g,goal,o)
% No extra physical prediction: only already computed frozen support axes.
oo=o;oo.margin=0;L=previewLength191(B,hg,ng,g,oo);checks=1;ok=false;d=nan(1,6);
if L>1e-9,oo.forwardLook=L;[ok,d]=screen187(B,hg,ng,g,goal,oo);end
end

function reserveSelftest199(folder)
o=directionOptions158();o.floorReserve186=o.margin;g=[1;0;0];goal=[1;1;0];ng=[];hg=inf;
% One fixed support axis with positive, zero or negative starting gap.
% Last case has a ground constraint that blocks this translation.
n=[-1;0;0];starts=[.12,.15,0,-.01,.12];R=zeros(numel(starts),6);
for k=1:numel(starts)
 h=starts(k);b=struct('A',n,'d',(1+h)*n,'offset',1,'h0',h,'Qo',.25*eye(3),'Qs',.25*eye(3));
 if k==5,ng=n;hg=.1;else,ng=[];hg=inf;end
 L0=previewLength191(b,hg,ng,g,o);[ok,d,L,~]=reserveGuide199(b,hg,ng,g,goal,o);
 R(k,:)=[h,L0,L,double(ok),d(4),d(2)];
 if k<=2,assert(ok&&abs(L-h)<1e-8&&d(4)>=-1e-10,'REV199:PositiveGap');
 else,assert(~ok&&L<1e-9,'REV199:NoWorsening');end
end
writetable(array2table(R,'VariableNames',{'initialGap','ordinaryLook','relaxedLook','selected','relaxedSlack','groundPreviewEnd'}),fullfile(folder,'RESERVE_SELFTEST_199.csv'));
end


function [ve,alpha]=returnDemand200(oldAlpha,ep,ev,n,w,blend,o)
% No separate axis law, new speed limit, or new time constant.
alpha=oldAlpha+blend*(1-oldAlpha);
along=dot(n,ev);carry=-.5*w*n*along-o.crossDamping*(ev-w*n*along);
ret=-ev+returnField(ep,n,w,o);
ve=(1-alpha)*carry+alpha*ret;
end

function [vc,alpha]=returnCandidate200(s,ep,ev,v,n,w,blend,o)
% Hypothetical full return demand for LOCAL; exact proposed demand for BOTH
% conditional on the open gate. This is vector arithmetic, not HLC replay.
if isfield(o,'phase200')&&o.phase200
 [ve,alpha]=returnDemand200(s.returnAuthority174,ep,ev,n,w,blend,o);
else,ve=-ev+returnField(ep,n,w,o);alpha=1;end
anchor=s.trackingError(:,2);if s.mode==0,anchor=-ev;end
vc=v+anchor+blend*(ve-anchor);
end

function [clear,ib,slack,floorSlack,delta]=returnScreen200(B,hg,ng,vc,o)
% Frozen protected geometry: only a local directional screen, NOT a CBF,
% not a time horizon, and not a guarantee of a feasible complete return.
% Reuse existing forward look distance, zero added obstacle reserve.
% If the support witness is already negative, only non-worsening is tested.
delta=zeros(3,1);if norm(vc)>1e-12,delta=o.forwardLook*vc/norm(vc);end
slack=inf;floorSlack=inf;ib=0;
for j=1:numel(B)
 b=B(j);h=chordGap186(b,zeros(3,1),delta,true)-min(b.h0,0);
 slack=min(slack,h);if h< -1e-10&&ib==0,ib=b.partIndex;end
end
if ~isempty(ng),floorSlack=min(hg+min(0,dot(ng,delta))-min(hg,0));end
clear=slack>=-1e-10&&floorSlack>=-1e-10;
end

function returnSelftest200(folder)
o=directionOptions158();o.returnScale195=1;o.phase200=true;
s=phaseInit151();s.mode=1;s.trackingError(:,2)=[.1;-.02;.03];
b=-expm1(-.025/.15);ep=[1;-.5;.8];ev=[.2;.3;-.1];v=[.4;.1;.2];n=[1;0;0];w=1;
[vc,a]=returnCandidate200(s,ep,ev,v,n,w,b,o);[ve,aa]=returnDemand200(0,ep,ev,n,w,b,o);
assert(abs(a-b)<1e-12&&abs(a-aa)<1e-12&&norm(vc-(v+s.trackingError(:,2)+b*(ve-s.trackingError(:,2))))<1e-12,'REV200:Candidate');
[c,s2,~,~]=generalCore(s,false,true,true,ep,ev,n,w,b,o,zeros(3,1),0,emptyPartial164());
assert(s2.mode==1&&abs(s2.returnAuthority174-b)<1e-12&&norm(c(:,2)-(vc-v+ev))<1e-12,'REV200:QuietRamp');
[~,s3]=generalCore(s2,true,false,false,ep,ev,n,w,b,o,zeros(3,1),0,emptyPartial164());assert(s3.mode==1&&s3.returnAuthority174==0,'REV200:GateLoss');
R=zeros(4,4);Q=.25*eye(3);C=[0;0;2];ng=[0;0;1];
for j=1:4
 co=C+[1.4;0;0];g=[1;0;0];expected=false;
 if j==2,g=[0;1;0];expected=true;elseif j==3,co=C+[2;0;0];expected=true;elseif j==4,C=[0;0;.6];co=C+[2;0;0];g=[0;0;-1];end
 [B,h]=commonGeometry187(C,Q,co,Q,ng,zeros(3,1));[ok,~,sl,fl]=returnScreen200(B,h,ng,g,o);assert(ok==expected,'REV200:GeometryFixture');R(j,:)=[j,ok,sl,fl];
end
writetable(array2table(R,'VariableNames',{'fixture','allowed','obstacleSlack','floorSlack'}),fullfile(folder,'RETURN_SELFTEST_200.csv'));
end

function returnAudit200(folder,D,X,B,J,A,H,o)
% Post-flight diagnostics: no extra controller or dynamics evaluation.
N=height(D);K=X(1:N,:);ep=K(:,13:15)-B(:,1:3);v=K(:,16:18);vr=B(:,5:7);vc=J(:,5:7);
E=.5*sum(ep.^2,2);actual=sum(ep.*(v-vr),2);command=sum(ep.*(vc-vr),2);
phase=string(D.phase);prev=["NOMINAL";phase(1:end-1)];entry=phase=="RETURN"&prev~="RETURN";abort=phase=="CARRY"&prev=="RETURN";
T=array2table(A,'VariableNames',{'legacyBlocked','candidateBlocked','obstacleSlack','floorSlack','candidateVx','candidateVy','candidateVz','previewDx','previewDy','previewDz','candidateAuthority','candidateSpeed'});
T.time=D.time;T.phase=phase;T.previousPhase=prev;T.reason=D.reason;T.prevActive=D.prevActive;T.prevGate=D.prevGate;T.currentActive=D.currentActive;T.returnAllowed=D.returnAllowed;T.authority=D.returnAuthority174;T.entry=entry;T.abort=abort;T.errorEnergy=E;T.actualEnergyRate=actual;T.commandEnergyRate=command;T.candidateActualTargetDifference=vecnorm(A(:,5:7)-vc,2,2);T.targetVelocityJump=[NaN;vecnorm(diff(vc),2,2)];T.rawOutOfBox=D.rawOutOfBox;
T.actualDx=diff(X(:,13));T.actualDy=diff(X(:,14));T.actualDz=diff(X(:,15));
writetable(T,fullfile(folder,'RETURN_DETAIL_200.csv'));
ix=find(entry|abort);writetable(T(ix,:),fullfile(folder,'RETURN_EVENTS_200.csv'));
last=NaN;dur=[];for k=1:N,if entry(k),last=k;elseif abort(k)&&isfinite(last),dur(end+1)=(k-last)*H;last=NaN;elseif phase(k)=="NOMINAL",last=NaN;end,end %#ok<AGROW>
valid=isfinite(A(:,1));R=table(o.local200,o.phase200,sum(entry),sum(abort),sum(dur<=H+1e-12),sum(valid),sum(valid&A(:,1)~=A(:,2)),sum(phase=="CARRY"&D.returnAuthority174>0),sum(phase=="RETURN"&actual>0),sum(phase=="RETURN"&command>0),maxfinite152(T.targetVelocityJump),sum(D.currentActive==1),sum(D.rawOutOfBox),sum(D.controlCycleMs>25),'VariableNames',{'localScreen','progressivePhase','returnEntries','returnAborts','oneCycleAborts','screenEvaluations','screenDisagreements','carryWithReturnAuthority','returnActualGrowthCycles','returnCommandGrowthCycles','maxTargetVelocityJump','cbfActiveCycles','rawOutCycles','controlOver25ms'});writetable(R,fullfile(folder,'RETURN_SUMMARY_200.csv'));
end


function phaseEpisodes201(folder,D,X,B,J,H,o)
% Audit actual executed references only. No model or controller replay.
N=height(D); assert(size(X,1)>=N+1&&size(B,1)==N&&size(J,1)==N,'REV201:AuditSize');
phase=string(D.phase); alpha=D.returnAuthority174; on=isfinite(alpha)&alpha>0;
starts=find(on&~[false;on(1:end-1)]); stops=find(on&~[on(2:end);false]);
assert(numel(starts)==numel(stops),'REV201:EpisodeCount');
E=.5*sum((X(1:N,13:15)-B(:,1:3)).^2,2);
commandRate=sum((X(1:N,13:15)-B(:,1:3)).*(J(:,5:7)-B(:,5:7)),2);
actualRate=sum((X(1:N,13:15)-B(:,1:3)).*(X(1:N,16:18)-B(:,5:7)),2);
M=numel(starts); A=nan(M,15); outcome=strings(M,1); reason=strings(M,1);
for j=1:M
 a=starts(j);b=stops(j);ix=a:b;c=b+1; entered=any(phase(ix)=="RETURN");
 A(j,1:12)=[D.time(a),D.time(b),(b-a+1)*H,max(alpha(ix)),sum(phase(ix)=="CARRY"),sum(phase(ix)=="RETURN"),entered,E(a),sum(commandRate(ix))*H,sum(actualRate(ix))*H,sum(D.currentActive(ix)==1),sum(D.rawOutOfBox(ix)~=0)];
 if c>N
  outcome(j)="WINDOW_END";reason(j)="WINDOW_END";
 else
  reason(j)=string(D.reason(c));A(j,13:15)=[E(c)-E(a),D.prevGate(c),D.prevActive(c)];
  if phase(c)=="NOMINAL",outcome(j)="COMPLETE";
  elseif D.prevActive(c)==1,outcome(j)="CBF_REINTERVENTION";
  elseif D.prevGate(c)==0,outcome(j)="GATE_LOST_OTHER";
  elseif D.returnAllowed(c)==0,outcome(j)="GEOMETRY_BLOCKED";
  else,outcome(j)="OTHER_RESET";end
 end
end
T=array2table(A,'VariableNames',{'startTime','lastPositiveTime','positiveDuration','peakAuthority','carryCycles','returnCycles','enteredReturn','startErrorEnergy','integratedCommandEnergyRate','integratedActualEnergyRate','cbfActiveCycles','rawOutCycles','actualEnergyChangeToReset','resetPrevGate','resetPrevActive'});
T.outcome=outcome;T.resetReason=reason;writetable(T,fullfile(folder,'PHASE_EPISODES_201.csv'));
reset=outcome~="WINDOW_END"&outcome~="COMPLETE";carryOnly=A(:,7)==0;
S=table(M,sum(A(:,7)==1),sum(carryOnly&reset),sum(reset),sum(reset&outcome=="CBF_REINTERVENTION"),sum(reset&outcome=="GEOMETRY_BLOCKED"),sum(outcome=="COMPLETE"),sum(on&phase=="CARRY"),sum(on&phase=="RETURN"),sum(D.currentActive==1),sum(D.rawOutOfBox~=0),sum(D.controlCycleMs>25),'VariableNames',{'authorityEpisodes','enteredReturnEpisodes','carryOnlyResetEpisodes','allInterruptedEpisodes','cbfInterruptedEpisodes','geometryInterruptedEpisodes','completedEpisodes','positiveCarryCycles','positiveReturnCycles','cbfActiveCycles','rawOutCycles','controlOver25ms'});
writetable(S,fullfile(folder,'PHASE_SUMMARY_201.csv'));
end


function E=captureEvidence202(c,raw,ctx)
% Keep only existing diagnostic quantities. No barrier, solver, HLC or plant call.
E=struct('names',strings(0,1),'nominal',zeros(0,1),'applied',zeros(0,1),'lower',zeros(0,1),'parts',[],'mapOK',false,'rowOK',false,'extendedBoxOut',NaN);
if all(isfield(c,{'paperNominalNuRaw','paperInputLower','paperInputUpper'}))
 w=[c.paperNominalNuRaw;raw(2:3)];lo=c.paperInputLower(:);hi=c.paperInputUpper(:);
 if numel(w)==3&&numel(lo)==3&&numel(hi)==3&&all(isfinite([w;lo;hi])),E.extendedBoxOut=double(any(w<lo|w>hi));end
end
if ~isfield(c,'constraintNames')||~isfield(c,'nominalBarrierResiduals'),return;end
E.names=string(c.constraintNames(:));m=numel(E.names);E.nominal=c.nominalBarrierResiduals(:);E.rowOK=m>0&&numel(E.nominal)==m&&all(isfinite(E.nominal));
E.applied=nan(m,1);E.lower=nan(m,1);
if isfield(c,'paperHOCBFResidual')&&numel(c.paperHOCBFResidual)==m,E.applied=c.paperHOCBFResidual(:);end
if isfield(c,'paperAllStages')&&iscell(c.paperAllStages)&&numel(c.paperAllStages)==m
 for j=1:m,v=c.paperAllStages{j};if numel(v)>1&&all(isfinite(v(1:end-1))),E.lower(j)=min(v(1:end-1));end,end
end
if isstruct(ctx)&&isfield(ctx,'r')&&isfield(ctx,'a')&&isfield(ctx.r,'names')&&isfield(ctx.a,'parts')&&isequal(string(ctx.r.names(:)),E.names)
 E.parts=ctx.a.parts;E.mapOK=true;
end
end

function [kind,object,component]=rowIdentity202(name,parts,mapOK)
% Row ordinal is only used to dereference the exact evaluator snapshot.
% Stable comparison is object identity, not row index, component or normal.
kind="OTHER_OR_UNKNOWN";object="";component=NaN;
q=regexp(char(name),'^(CABLE|DRONE_SPHERE|LOAD_SPHERE|LOAD_PROTECT_SPHERE)_(\d+)_(.*)$','tokens','once');
if ~isempty(q)
 kind="OBSTACLE_UNMAPPED";j=str2double(q{2});
 if mapOK&&j>=1&&j<=numel(parts)&&isfield(parts,'obstacleName')&&strcmp(q{3},char(parts(j).obstacleName))
  kind="OBSTACLE";object=string(parts(j).obstacleName);if isfield(parts,'componentIndex'),component=double(parts(j).componentIndex);end
 end
elseif startsWith(name,"GROUND_"),kind="GROUND";
elseif name=="BODY_TILT",kind="BODY_ANGLE";
elseif name=="CABLE_TILT",kind="CABLE_ANGLE";
elseif name=="TENSION_MIN",kind="TENSION";
end
end

function tag=relation202(old,new)
if isempty(new),tag="NO_MAPPED_OBSTACLE";
elseif isempty(old),tag="FIRST_MAPPED_OBSTACLE";
elseif isempty(intersect(old,new)),tag="DIFFERENT_ONLY";
elseif isequal(sort(old(:)),sort(new(:))),tag="SAME_SET";
else,tag="OVERLAP_MIXED";end
end

function identityAudit202(folder,D,X,E,H)
N=height(D);if N==0,return;end;phase=string(D.phase);active=D.currentValid==1&D.currentActive==1;
objectSet=repmat({strings(0,1)},N,1);setText=strings(N,1);otherText=setText;lowerText=setText;unknown=false(N,1);covered=false(N,1);extended=nan(N,1);candidateCount=zeros(N,1);
rowData=cell(N,1);
for k=1:N
 e=E{k};if isempty(e),unknown(k)=active(k);continue;end
 extended(k)=e.extendedBoxOut;covered(k)=e.rowOK;
 if ~e.rowOK,unknown(k)=active(k);continue;end
 R205=rowPacketID3205(e);S205=evidenceSummary205(R205,active(k));
 kind=R205.kind;obj=R205.objectId;comp=R205.component;
 bad=S205.bad;low=S205.low;candidateCount(k)=sum(bad);
 objectSet{k}=S205.objectSet;setText(k)=strjoin(objectSet{k},"|");
 otherText(k)=strjoin(S205.otherKinds,"|");lowerText(k)=strjoin(unique(e.names(low)),"|");
 unknown(k)=S205.unresolved;
 if any(bad|low)
  ix=find(bad|low);rowData{k}=table(repmat(D.time(k),numel(ix),1),e.names(ix),kind(ix),obj(ix),comp(ix),e.nominal(ix),e.applied(ix),e.lower(ix),bad(ix),low(ix),'VariableNames',{'time','constraint','kind','obstacleName','componentIndex','nominalResidual','appliedResidual','minLowerStage','nominalViolation','lowerViolation'});
 end
end
empty=table(zeros(0,1),strings(0,1),strings(0,1),strings(0,1),zeros(0,1),zeros(0,1),zeros(0,1),zeros(0,1),false(0,1),false(0,1),'VariableNames',{'time','constraint','kind','obstacleName','componentIndex','nominalResidual','appliedResidual','minLowerStage','nominalViolation','lowerViolation'});
valid=~cellfun(@isempty,rowData);if any(valid),rows=vertcat(rowData{valid});else,rows=empty;end
writetable(rows,fullfile(folder,'INTERVENTION_ROWS_202.csv'));
% Split at active onset or a change of evidence, even inside one active burst.
% NOMINAL re-entry ends the old correction session. Same object after this
% is not automatically classified as an avoidable repeated intervention.
session=zeros(N,1);burst=zeros(N,1);event=false(N,1);rel=strings(N,1);prior=strings(N,1);gap=false(N,1);lastKnown=strings(0,1);seen=strings(0,1);uncertainSince=false;sid=0;bid=0;inSession=false;lastKnownK=NaN;gapSeconds=nan(N,1);distanceSince=gapSeconds;virtualSince=gapSeconds;previouslySeen=false(N,1);
for k=1:N
 if k>1&&phase(k)=="NOMINAL"&&phase(k-1)~="NOMINAL",inSession=false;end
 if ~inSession&&(active(k)||phase(k)~="NOMINAL")
  sid=sid+1;inSession=true;lastKnown=strings(0,1);seen=strings(0,1);uncertainSince=false;lastKnownK=NaN;
 end
 if inSession,session(k)=sid;end
 if ~active(k),continue;end
 onset=k==1||~active(k-1);if onset,bid=bid+1;end;burst(k)=bid;
 changed=onset;if k>1,changed=changed||setText(k)~=setText(k-1)||otherText(k)~=otherText(k-1)||unknown(k)~=unknown(k-1);end
 if ~changed,continue;end
 event(k)=true;new=objectSet{k};prior(k)=strjoin(lastKnown,"|");gap(k)=uncertainSince;previouslySeen(k)=~isempty(intersect(seen,new));
 rel(k)=relation202(lastKnown,new);if unknown(k),rel(k)="UNRESOLVED_OR_PARTIAL";elseif uncertainSince&&~isempty(new)&&~isempty(lastKnown),rel(k)="IDENTITY_GAP_"+rel(k);end
 if isfinite(lastKnownK),gapSeconds(k)=(k-lastKnownK)*H;distanceSince(k)=norm(X(k,13:15)-X(lastKnownK,13:15));virtualSince(k)=D.virtualTime(k)-D.virtualTime(lastKnownK);end
 if unknown(k),uncertainSince=true;
 elseif ~isempty(new),lastKnown=new;seen=union(seen,new);lastKnownK=k;uncertainSince=false;end
end
T=table(D.time,phase,session,burst,active,event,setText,otherText,lowerText,covered,unknown,extended,candidateCount,rel,prior,gap,previouslySeen,gapSeconds,distanceSince,virtualSince,D.blockingObstacle,D.blockingComponent,D.cbfSuccess,D.rawOutOfBox,'VariableNames',{'time','phase','session','burst','active','evidenceEvent','nominalObstacleSet','otherNominalViolations','negativeLowerRows','nominalRowsAvailable','unresolved','extendedBoxOut','nominalViolationRows','relation','priorKnownObstacleSet','identityGap','previouslySeenInSession','secondsSincePriorEvidence','netDisplacementSincePriorEvidence','virtualTimeSincePriorEvidence','trajectoryBlocker','trajectoryBlockerComponent','cbfSuccess','rawOutOfBox'});
writetable(T,fullfile(folder,'INTERVENTION_DETAIL_202.csv'));writetable(T(event,:),fullfile(folder,'INTERVENTION_EVENTS_202.csv'));
% Current k transition depends on previous k-1 applied packet, not current CBF.
ix=find([false;phase(1:end-1)=="RETURN"&phase(2:end)=="CARRY"]|[false;D.returnAuthority174(1:end-1)>0&D.returnAuthority174(2:end)==0&phase(2:end)~="NOMINAL"]);
prev=ix-1;F=T(prev,:);F.resetTime=D.time(ix);F.resetPhase=phase(ix);F.resetReason=D.reason(ix);F.resetPrevActive=D.prevActive(ix);F.resetPrevGate=D.prevGate(ix);F.resetReturnAllowed=D.returnAllowed(ix);F.priorEvidenceRelation=rel(prev);
% Find the most recent evidence event in the same continuous active burst.
for j=1:numel(prev),k=prev(j);if active(k),ii=find(event(1:k)&burst(1:k)==burst(k),1,'last');if ~isempty(ii),F.priorEvidenceRelation(j)=rel(ii);end,end,end
F.interruptionClass=F.priorEvidenceRelation;
F.interruptionClass(~active(prev))="NO_PHYSICAL_INTERVENTION";
F.interruptionClass(active(prev)&F.unresolved)="UNRESOLVED_OR_PARTIAL";
F.resetPositionError=D.originalPError(ix);F.resetErrorChange=D.originalPError(ix)-D.originalPError(prev);
writetable(F,fullfile(folder,'RETURN_INTERRUPTION_IDENTITY_202.csv'));
[cls,~,grp]=unique(F.interruptionClass);cnt=zeros(numel(cls),1);for j=1:numel(cls),cnt(j)=sum(grp==j);end
writetable(table(cls,cnt,'VariableNames',{'interruptionClass','count'}),fullfile(folder,'RETURN_INTERRUPTION_SUMMARY_202.csv'));
labels=["FIRST_MAPPED_OBSTACLE";"SAME_SET";"DIFFERENT_ONLY";"OVERLAP_MIXED";"NO_MAPPED_OBSTACLE";"UNRESOLVED_OR_PARTIAL";"IDENTITY_GAP_FIRST_MAPPED_OBSTACLE";"IDENTITY_GAP_SAME_SET";"IDENTITY_GAP_DIFFERENT_ONLY";"IDENTITY_GAP_OVERLAP_MIXED"];
counts=zeros(numel(labels),1);for j=1:numel(labels),counts(j)=sum(event&rel==labels(j));end
writetable(table(labels,counts,'VariableNames',{'evidenceRelation','eventCount'}),fullfile(folder,'INTERVENTION_SUMMARY_202.csv'));
assert(sum(counts)==sum(event),'REV202:EventAccounting');
end

function identitySelftest202(folder)
p=struct('obstacleName',{'a','b','a'},'componentIndex',{1,1,2});
[k,a,c]=rowIdentity202("CABLE_3_a",p,true);assert(k=="OBSTACLE"&&a=="a"&&c==2,'REV202:Map');
[k,a,~]=rowIdentity202("CABLE_1_b",p,true);assert(k=="OBSTACLE_UNMAPPED"&&a=="",'REV202:Mismatch');
[k,~,~]=rowIdentity202("BODY_TILT",p,true);assert(k=="BODY_ANGLE",'REV202:Body');
[k,~,~]=rowIdentity202("CABLE_1_a",p,false);assert(k=="OBSTACLE_UNMAPPED",'REV202:NoContext');
assert(relation202("a","a")=="SAME_SET"&&relation202("a","b")=="DIFFERENT_ONLY"&&relation202("a",["a";"b"])=="OVERLAP_MIXED",'REV202:Relation');
assert(relation202(strings(0,1),"b")=="FIRST_MAPPED_OBSTACLE"&&relation202("a",strings(0,1))=="NO_MAPPED_OBSTACLE",'REV202:Empty');
writeText152(fullfile(folder,'IDENTITY_SELFTEST_202.txt'),'PASS: mapping, component identity, mismatch, missing context, non-obstacle, first/same/different/mixed/no-object.');
end

function corridorSelftest203(folder)
% Full segment checks, not short local direction checks. No plant/HLC.
o=directionOptions158();o.forwardLook=.75;o.backLook=.25;
Cs=[2;0;1];Co=[0;0;1];Qs=.25^2*eye(3);Qo=.5^2*eye(3);ng=[0;0;1];
[B,hg]=commonGeometry187(Cs,Qs,Co,Qo,ng,zeros(3,1));n=[0;1;0];
% Ends at x=.85: gap .10, zero reserve passes, .15 reserve fails.
[a,~,ga]=commonShift188(B,hg,ng,[-1.15;0;0],n,0,0,o);
[b,~,gb]=commonShift188(B,hg,ng,[-1.15;0;0],n,0,.15,o);
% Whole segment crosses obstacle although short local motion would not.
[c,~,gc]=commonShift188(B,hg,ng,[-4;0;0],n,0,0,o);
[d,~,gd,fd]=commonShift188(B,hg,ng,[0;0;-1],n,0,0,o);
[e,~,ge]=commonShift188(B,hg,ng,[0;1;0],n,1,0,o);
assert(a&&~b&&~c&&~d&&~fd&&e&&abs(ga-.10)<1e-10&&abs(gb-ga)<1e-10,'REV203:CorridorFixture');
T=table(["ZERO_RESERVE";"OLD_RESERVE";"FULL_CROSSING";"GROUND";"LOOKAHEAD"],[a;b;c;d;e],[ga;gb;gc;gd;ge],'VariableNames',{'fixture','clear','supportGap'});writetable(T,fullfile(folder,'CORRIDOR_SELFTEST_203.csv'));
end

function corridorAudit203(folder,D,o)
% Existing recorded data only. Blocker at reset is the CURRENT trajectory
% screen blocker, not a CBF input-correction cause. Do not conflate them.
p=string(D.phase);prev=["NOMINAL";p(1:end-1)];ix=find(prev=="RETURN"&p=="CARRY");
T=table(D.time(ix),string(D.reason(ix)),string(D.blockingObstacle(ix)),D.blockingComponent(ix),D.prevActive(ix),D.prevGate(ix),D.originalPError(ix),D.originalPError(ix)-D.originalPError(ix-1),D.currentActive(ix),D.rawOutOfBox(ix),'VariableNames',{'time','reason','currentScreenBlocker','component','prevActive','prevGate','positionError','errorChange','currentActive','rawOutOfBox'});
writetable(T,fullfile(folder,'CORRIDOR_ABORTS_203.csv'));
R=table(o.screen203,sum(D.prevGate==1&D.prevActive==0&D.returnGeometryBlocked==1),sum(D.partialApplied==1),numel(ix),sum(T.reason=="DIRECTIONAL_RETURN_BLOCKED"),sum(T.prevActive==0&T.errorChange<0),sum(D.currentActive==1),'VariableNames',{'screenMode','gatedBlockedCycles','partialCycles','returnAborts','geometryAborts','abortsWhileErrorDecreasingNoPriorActive','physicalInterventionCycles'});
writetable(R,fullfile(folder,'CORRIDOR_SUMMARY_203.csv'));
end

function [known,same,why]=continuationEvidence204(known,E,valid,success,raw)
% Uses the same previous-cycle nominal residual evidence as identityAudit202.
% Not unique causality. Never infer from observed-object order or a normal.
same=false;why="UNKNOWN_OR_MIXED";old=known;known=strings(0,1);
if ~valid||isempty(E)||~E.rowOK||~E.mapOK,return;end
ix=find(E.nominal< -1e-9);if isempty(ix),return;end
obj=strings(numel(ix),1);
for k=1:numel(ix)
 [kind,name,~]=rowIdentity202(E.names(ix(k)),E.parts,E.mapOK);
 if kind~="OBSTACLE",return;end
 obj(k)=name;
end
known=unique(obj);if numel(known)~=1,why="MULTIPLE_OBSTACLES";return;end
if isempty(old),why="FIRST_SET";return;end
if ~isequal(sort(old(:)),sort(known(:))),why="DIFFERENT_OR_OVERLAP";return;end
why="SAME_SET_NOT_ELIGIBLE";
if ~success||E.extendedBoxOut~=0||any(~isfinite(raw(:)))||any(raw(:)<[0;-1;-1;-1]-1e-9|raw(:)>[20;1;1;1]+1e-9),return;end
same=true;why="SAME_SET_ELIGIBLE";
end

function continuationSelftest204(folder)
p=struct('obstacleName',{'a','b'},'componentIndex',{1,1});
E=struct('names',["CABLE_1_a";"CABLE_2_b";"BODY_TILT"],'nominal',[-1;1;1],'parts',p,'rowOK',true,'mapOK',true,'extendedBoxOut',0);
raw=[8,0,0,0];[known,same,~]=continuationEvidence204(strings(0,1),E,true,true,raw);assert(~same&&known=="a");
[~,same,~]=continuationEvidence204(known,E,true,true,raw);assert(same);
F=E;F.nominal=[1;-1;1];[~,same,~]=continuationEvidence204(known,F,true,true,raw);assert(~same);
F.nominal=[-1;-1;1];[~,same,~]=continuationEvidence204(known,F,true,true,raw);assert(~same);
[~,same,~]=continuationEvidence204(["a";"b"],F,true,true,raw);assert(~same);
F.nominal=[-1;1;-1];[~,same,~]=continuationEvidence204(known,F,true,true,raw);assert(~same);
[~,same,~]=continuationEvidence204(known,E,true,false,raw);assert(~same);
[~,same,~]=continuationEvidence204(known,E,true,true,[21,0,0,0]);assert(~same);
F=E;F.mapOK=false;[~,same,~]=continuationEvidence204(known,F,true,true,raw);assert(~same);
o=directionOptions158();o.phase200=true;o.continue204=true;st=phaseInit151();st.mode=2;st.returnAuthority174=.8;
b=-expm1(-.025/.15);ep=[1;0;0];ev=zeros(3,1);n=[1;0;0];q=emptyPartial164();
[~,a,~,ve]=generalCore(st,true,false,false,ep,ev,n,1,b,o,zeros(3,1),0,q);
assert(a.mode==1&&abs(a.returnAuthority174-(1-b)*.8)<1e-12&&dot(ep,ve)<0);
o.continue204=false;[~,a,~,~]=generalCore(st,true,false,false,ep,ev,n,1,b,o,zeros(3,1),0,q);assert(a.returnAuthority174==0);
o.continue204=true;[~,a,~,~]=generalCore(st,true,false,false,ep,ev,n,1,b,o,zeros(3,1),1,q);assert(a.returnAuthority174==0);
writeText152(fullfile(folder,'CONTINUATION_SELFTEST_204.txt'),'PASS: first/same/new/mixed/nonobstacle/unmapped/failed/out-of-box; decay, disabled, detour precedence.');
end

function continuationAudit204(folder,D,o)
T=D(:,{'time','phase','identity204','sameEligible204','screenChecked204','screenClear204','oldAuthority204','used204','screenMs204','prevActive','prevGate','returnAuthority174','returnGeometryBlocked','detourWeight','partialApplied','currentActive','cbfSuccess','rawOutOfBox','originalPError'});
T.errorChange=[NaN;diff(D.originalPError)];writetable(T,fullfile(folder,'CONTINUATION_DETAIL_204.csv'));
u=D.used204==1;assert(~any(u&(~(D.sameEligible204==1&D.screenChecked204==1&D.screenClear204==1&D.prevActive==1&D.prevGate==0&D.phase=="CARRY"&D.detourWeight==0&D.partialApplied==0))),'REV204:ContinuationGuard');
assert(~any(u&D.returnAuthority174>=D.oldAuthority204),'REV204:AuthorityDecay');
R=table(o.cont204,sum(D.sameEligible204==1),sum(D.screenChecked204==1),sum(D.screenClear204==1),sum(u),sum(u&T.errorChange<0),sum(u&D.currentActive==1),sum(u&D.rawOutOfBox==1),sum(u&D.cbfSuccess==0),maxfinite152(D.screenMs204),'VariableNames',{'enabled','sameEligibleCycles','checkedCycles','clearCycles','usedCycles','usedWhileErrorDecreasing','usedCurrentActive','usedCurrentRawOut','usedCurrentFailure','maxExtraScreenMs'});
writetable(R,fullfile(folder,'CONTINUATION_SUMMARY_204.csv'));
end


function G=geometryFromSpec205(spec,p,pD,parts)
% Adapter: existing axisymmetric definitions -> world-frame shape matrices.
% This is the sole shape construction boundary for the new guide/corridor path.
[Cs,Qs]=worldShapes205(spec.systemDefinitions,p,pD);
if isequaln(spec.systemDefinitions,spec.groundDefinitions),Cg=Cs;Qg=Qs;
else,[Cg,Qg]=worldShapes205(spec.groundDefinitions,p,pD);end
Co=zeros(3,numel(parts));Qo=zeros(3,3,numel(parts));ids=strings(numel(parts),1);component=nan(numel(parts),1);
for j=1:numel(parts)
 [Co(:,j),Qo(:,:,j)]=dtPart178(parts(j),j);
 ids(j)=string(parts(j).obstacleName);component(j)=parts(j).componentIndex;
end
G=struct('Cs',Cs,'Qs',Qs,'Co',Co,'Qo',Qo,'Cg',Cg,'Qg',Qg, ...
 'objectId',ids,'component',component,'ng',spec.groundNormal,'pg',spec.groundPoint);
end

function [C,Q]=worldShapes205(sh,p,pD)
L=norm(pD-p);assert(L>1e-10,'REV205:CableLength');a=(pD-p)/L;
C=zeros(3,numel(sh));Q=zeros(3,3,numel(sh));
for j=1:numel(sh)
 C(:,j)=p+sh(j).f*(pD-p);Q(:,:,j)=sh(j).s^2*eye(3)+(sh(j).l^2-sh(j).s^2)*(a*a.');
end
end

function [B,hg,ng]=geometryKernel205(G)
% No CBF ID, plane method, gain, shape fitting or added safety margin.
% Ground and obstacle protection lists may be different; adapter currently
% sends the same system list to preserve the existing tested ID3 behavior.
assert(numel(G.objectId)==size(G.Co,2)&&numel(G.component)==size(G.Co,2),'REV205:IdentityCount');
ng=G.ng;
% Fast path: same protected shapes, as in existing ID3; validate and evaluate once.
if isempty(ng)|| (isequaln(G.Cs,G.Cg)&&isequaln(G.Qs,G.Qg))
 [B,hg]=commonGeometry187(G.Cs,G.Qs,G.Co,G.Qo,ng,G.pg);return;
end
[B,hg]=commonGeometry187(G.Cs,G.Qs,G.Co,G.Qo,[],zeros(3,1));
ng=ng(:);pg=G.pg(:);assert(numel(ng)==3&&numel(pg)==3&&all(isfinite([ng;pg]))&&abs(norm(ng)-1)<1e-9,'REV205:GroundNormal');
assert(~isempty(G.Cg)&&size(G.Cg,1)==3&&size(G.Qg,3)==size(G.Cg,2)&&all(isfinite([G.Cg(:);G.Qg(:)])),'REV205:GroundShape');
hg=inf(max(1,size(G.Cg,2)),1);
for i=1:size(G.Cg,2)
 q=G.Qg(:,:,i);[~,f]=chol(q);assert(f==0&&norm(q-q.','fro')<=1e-10*max(1,norm(q,'fro')),'REV205:GroundSPD');
 hg(i)=dot(ng,G.Cg(:,i)-pg)-supportMatrix194(q,ng);
end
end

function R=rowPacketID3205(e)
% ID3-specific row-name decoding stays here, not in the common classifier.
m=numel(e.names);kind=strings(m,1);obj=kind;comp=nan(m,1);
for j=1:m,[kind(j),obj(j),comp(j)]=rowIdentity202(e.names(j),e.parts,e.mapOK);end
R=struct('kind',kind,'objectId',obj,'component',comp,'nominalResidual',e.nominal(:),'lowerResidual',e.lower(:));
end

function S=evidenceSummary205(R,active)
% Typed rows from any provider. Labels, order, plane normals are irrelevant.
% Nominal residual evidence only, not a unique attribution of input change.
m=numel(R.kind);assert(numel(R.objectId)==m&&numel(R.component)==m&&numel(R.nominalResidual)==m&&numel(R.lowerResidual)==m,'REV205:RowCount');
kind=string(R.kind(:));id=string(R.objectId(:));bad=R.nominalResidual(:)<-1e-9;low=R.lowerResidual(:)<-1e-8;
unknown=~ismember(kind,["OBSTACLE","GROUND","BODY_ANGLE","CABLE_ANGLE","TENSION"])|(kind=="OBSTACLE"&strlength(id)==0);
S=struct('bad',bad,'low',low,'objectSet',unique(id(bad&kind=="OBSTACLE"&~unknown)), ...
 'otherKinds',unique(kind(bad&kind~="OBSTACLE")), ...
 'unresolved',logical(active)&&(~all(isfinite(R.nominalResidual(:)))||any(bad&unknown)||~any(bad)));
end

function commonSelftest205(folder)
% Independent typed provider fixtures. No installed CBF config required.
oldrng=rng;cl=onCleanup(@()rng(oldrng));rng(205,'twister');o=directionOptions158();R=zeros(120,5);
for k=1:120
 ns=1+mod(k,3);no=mod(k,3);Cs=randn(3,ns);Co=randn(3,no);Qs=zeros(3,3,ns);Qo=zeros(3,3,no);
 for j=1:ns,A=randn(3);Qs(:,:,j)=A*A.'+.1*eye(3);end
 for j=1:no,A=randn(3);Qo(:,:,j)=A*A.'+.1*eye(3);end
 ng=randn(3,1);ng=ng/norm(ng);pg=randn(3,1);
 G=struct('Cs',Cs,'Qs',Qs,'Co',Co,'Qo',Qo,'Cg',Cs,'Qg',Qs,'objectId',"object"+string((1:no).'),'component',ones(no,1),'ng',ng,'pg',pg);
 [B,h]=commonGeometry187(Cs,Qs,Co,Qo,ng,pg);[B2,h2,n2]=geometryKernel205(G);
 assert(isequaln(B,B2)&&isequaln(h,h2)&&isequaln(ng,n2),'REV205:KernelParity');
 % Ground shape list can change independently of obstacle protection.
 G.Cg=Cs(:,1)+[.2;-.3;.4];G.Qg=Qs(:,:,1);[B3,h3]=geometryKernel205(G);
 assert(isequaln(B,B3),'REV205:GroundIsolation');
 q=G.Qg;witness=G.Cg-q*ng/sqrt(ng.'*q*ng);err=abs(h3-dot(ng,witness-pg));assert(err<1e-10,'REV205:GroundWitness');
 G.ng=[];[B4,h4]=geometryKernel205(G);assert(isequaln(B,B4)&&all(isinf(h4)),'REV205:GroundOff');
 R(k,:)=[ns,no,numel(B),max(abs(h-h2)),err];
end
writetable(array2table(R,'VariableNames',{'systemCount','objectCount','pairCount','parityError','groundWitnessError'}),fullfile(folder,'COMMON_GEOMETRY_FIXTURES_205.csv'));
% Typed rows independent of names/indices/CBF mode; permutation, multi, unknown.
P=struct('kind',["OBSTACLE";"OBSTACLE";"BODY_ANGLE"],'objectId',["object-A";"object-B";""],'component',[1;2;NaN],'nominalResidual',[-1;2;3],'lowerResidual',[0;0;0]);
a=evidenceSummary205(P,true);assert(isequal(a.objectSet,"object-A")&&~a.unresolved);
F=P;ix=[3,1,2];fn=fieldnames(F);for j=1:numel(fn),z=F.(fn{j});F.(fn{j})=z(ix);end
b=evidenceSummary205(F,true);assert(isequal(a.objectSet,b.objectSet)&&~b.unresolved);
F=P;F.nominalResidual=[2;-1;3];b=evidenceSummary205(F,true);assert(relation202(a.objectSet,b.objectSet)=="DIFFERENT_ONLY");
F=P;F.nominalResidual=[-1;-2;3];b=evidenceSummary205(F,true);assert(relation202(a.objectSet,b.objectSet)=="OVERLAP_MIXED");
F=P;F.nominalResidual=[-1;2;-3];b=evidenceSummary205(F,true);assert(isequal(b.otherKinds,"BODY_ANGLE"));
F=P;F.objectId(1)="";b=evidenceSummary205(F,true);assert(isempty(b.objectSet)&&b.unresolved);
F=P;F.kind(1)="NEW_UNMAPPED";b=evidenceSummary205(F,true);assert(b.unresolved);
F=P;F.nominalResidual(:)=1;b=evidenceSummary205(F,true);assert(b.unresolved);b=evidenceSummary205(F,false);assert(~b.unresolved);
writeText152(fullfile(folder,'COMMON_EVIDENCE_SELFTEST_205.txt'),'PASS: typed rows, permutation, different object, mixed, body, missing identity, unmapped, no residual evidence.');
end

function commonAudit205(folder,D,X,o,world)
% Offline parity only, same all-scene parts for both paths; not actual sensed subset replay.
assert(isfield(o,'geometrySpec205')&&~o.cont204&&o.screen203==2&&o.phase200,'REV205:Mode');
old=rmfield(o,'geometrySpec205');ix=find(string(D.phase)~="NOMINAL");if ~isempty(ix),ix=ix(unique(round(linspace(1,numel(ix),min(64,numel(ix))))));end
R=zeros(numel(ix),6);
for j=1:numel(ix)
 k=ix(j);p=X(k,13:15).';pd=X(k,1:3).';
 [B,h,ng]=guideGeometry187(p,pd,world.parts,old);[C,g,nn]=guideGeometry187(p,pd,world.parts,o);
 equal=isequaln(B,C)&&isequaln(h,g)&&isequaln(ng,nn);assert(equal,'REV205:SavedGeometryParity');
 ep=p-[D.baseX(k);D.baseY(k);D.baseZ(k)];[n,w,~]=localDirection([D.baseVx(k);D.baseVy(k);D.baseVz(k)],o);shift=-ep+w*n*dot(n,ep);
 [a,i,ga,fa]=commonShift188(B,h,ng,shift,n,w,0,o);[b,l,gb,fb]=commonShift188(C,g,nn,shift,n,w,0,o);
 screenEqual=isequaln([a,i,ga,fa],[b,l,gb,fb]);assert(screenEqual,'REV205:SavedScreenParity');
 R(j,:)=[D.time(k),numel(B),numel(h),equal,max(abs(h-g)),screenEqual];
end
writetable(array2table(R,'VariableNames',{'time','pairCount','groundCount','exactParity','groundError','screenParity'}),fullfile(folder,'COMMON_GEOMETRY_PARITY_205.csv'));
end


function routeCoverage206(folder,D,X,B,J,H)
% Offline metrics only. Do not infer safety or stall from heading reversals.
n=height(D);v=B(:,5:7);spd=vecnorm(v,2,2);moving=spd>1e-8;dir=zeros(n,3);dir(moving,:)=v(moving,:)./spd(moving);
turn=nan(n,1);ix=find(moving(1:end-1)&moving(2:end));turn(ix+1)=acos(max(-1,min(1,sum(dir(ix,:).*dir(ix+1,:),2))));
sgnChanges=zeros(1,3);
for k=1:3
 q=sign(v(abs(v(:,k))>1e-8,k));sgnChanges(k)=sum(q(1:end-1).*q(2:end)<0);
end
p=X(1:n,13:15);active=string(D.phase)~="NOMINAL";e=J(:,1:3)-p;
anchorResidual=NaN;if any(active),anchorResidual=max(vecnorm(e(active,:),2,2));end
idx=find(D.currentActive==1);firstIntervention=NaN;lastIntervention=NaN;if ~isempty(idx),firstIntervention=D.time(idx(1));lastIntervention=D.time(idx(end));end
T=table(H,sum(moving),sum(~moving),max(spd),sum(H*spd),sum(turn(isfinite(turn)))*180/pi,sgnChanges(1),sgnChanges(2),sgnChanges(3),sum(active),anchorResidual,max(vecnorm(J(:,5:7)-X(1:n,16:18),2,2)),firstIntervention,lastIntervention,sum(D.currentActive==1),sum(D.partialApplied>0),sum(D.stallStart==1),'VariableNames',{'sampleSeconds','referenceMovingSamples','referenceStoppedSamples','maxReferenceSpeed','referenceArcLength','adjacentMovingHeadingChangeDeg','refSignChangesX','refSignChangesY','refSignChangesZ','correctionSamples','maxActivePositionAnchorResidual','maxTargetActualVelocityDifference','firstIntervention','lastIntervention','interventionSamples','partialSamples','stallStarts'});
writetable(T,fullfile(folder,'ROUTE_COVERAGE_206.csv'));
end


function [ok,a]=fullTarget207(B,hg,ng,ep,n,w,extra,vc,o)
% Full translation to the CURRENT reference, not an extrapolated path.
% Same forward/back extent and curvature allowance as the original corridor.
% Local velocity witness is additional, never sufficient by itself.
shift=-ep;[clear,~,gap,ground]=commonShift188(B,hg,ng,shift,n,w,o.margin+extra,o);
if ~isempty(ng)
 proj=dot(ng,n);ground=ground&&all(hg+min(0,dot(ng,shift))+w*min(-o.backLook*proj,o.forwardLook*proj)>=min(hg,0)-1e-10);
end
local=NaN;slack=NaN;ok=false;
if clear&&ground
 [local,~,slack,~,~]=returnScreen200(B,hg,ng,vc,o);ok=local;
end
a=[1,double(clear),gap,double(ground),double(local),slack,double(ok)];
end

function chordSelftest207(folder)
% Sphere fixtures with independent expected outcomes, rotation and ground.
o=directionOptions158();o.margin=0;ng=[0;0;1];pg=zeros(3,1);Q=.25^2*eye(3);n=[1;0;0];C=[0;0;2];ep=[-3;-3;0];vc=[1;1;0];
Co=[0;1.5;2];[B,h]=commonGeometry187(C,Q,Co,Q,ng,pg);
[base,~]=commonShift188(B,h,ng,-ep+n*dot(n,ep),n,1,0,o);
[a,da]=fullTarget207(B,h,ng,ep,n,1,0,vc,o);assert(~base&&a,'REV207:AlternateClear');
Co2=[1.5;1.5;2];[B2,h2]=commonGeometry187(C,Q,Co2,Q,ng,pg);
[b,db]=fullTarget207(B2,h2,ng,ep,n,1,0,vc,o);assert(~b,'REV207:CrossingRejected');
[b2,db2]=fullTarget207(B,h,ng,ep,n,1,0,[0;1;0],o); % current obstacle too far for local rejection
assert(b2,'REV207:ShortClear');
% A local chord alone is insufficient: its .75 m is short of obstacle 2.
[loc,~,~,~,~]=returnScreen200(B2,h2,ng,vc,o);assert(loc&&~b,'REV207:LocalAloneRejected');
% Local check rejects an initial command aimed at a nearby obstacle on the
% opposite side of the full target corridor, despite full corridor clearance.
[B3,h3]=commonGeometry187(C,Q,[0;-.8;2],Q,ng,pg);
[c,dc]=fullTarget207(B3,h3,ng,ep,n,1,0,[0;-1;0],o);assert(~c&&dc(2)==1&&dc(5)==0,'REV207:LocalGuard');
[d,dd]=fullTarget207(B,h,ng,[-3;-3;3],n,1,0,vc,o);assert(~d&&dd(4)==0,'REV207:Ground');
R=[cos(.71),-sin(.71),0;sin(.71),cos(.71),0;0,0,1];[Br,hr]=commonGeometry187(R*C,R*Q*R.',R*Co,R*Q*R.',R*ng,R*pg);
[e,de]=fullTarget207(Br,hr,R*ng,R*ep,R*n,1,0,R*vc,o);assert(e==a&&abs(de(3)-da(3))<1e-10,'REV207:Rotation');
T=array2table([da;db;db2;dc;dd;de],'VariableNames',{'tested','fullClear','gap','groundClear','localClear','localSlack','allowed'});T.fixture=["ALTERNATE_CLEAR";"FULL_CROSSING";"OTHER_CLEAR_VELOCITY";"LOCAL_BLOCKED";"GROUND";"ROTATED"];
writetable(T,fullfile(folder,'CHORD_SELFTEST_207.csv'));
end

function chordAudit207(folder,D,H,o)
% Offline: no additional HLC, plant or CBF evaluation.
ix=D.chordTest207==1;u=D.chordUsed207==1;
assert(~any(u&(~(D.prevGate==1&D.prevActive==0&D.returnAllowed==1&D.returnGeometryBlocked==0&D.chordClear207==1&D.chordGround207==1&D.chordLocal207==1))),'REV207:AdmissionGuard');
T=D(:,{'time','phase','prevActive','prevGate','returnAllowed','returnGeometryBlocked','chordTest207','chordClear207','chordGap207','chordGround207','chordLocal207','chordLocalSlack207','chordUsed207','originalPError','referenceSpeed','detourWeight','stallLatched','currentActive','rawOutOfBox','cbfSuccess'});
T.commandEnergyRate=sum(([D.pLx,D.pLy,D.pLz]-[D.baseX,D.baseY,D.baseZ]).*([D.targetVx,D.targetVy,D.targetVz]-[D.baseVx,D.baseVy,D.baseVz]),2);
writetable(T,fullfile(folder,'CHORD_DETAIL_207.csv'));
S=table(o.chord207,sum(ix),sum(ix&D.chordClear207==1),sum(ix&D.chordGround207==1),sum(u),sum(u&D.currentActive==1),sum(u&T.commandEnergyRate>0),H*sum(D.detourWeight>0),H*sum(D.stallLatched==1),max(D.originalPError),'VariableNames',{'enabled','tested','fullClear','groundClear','used','usedCurrentIntervention','usedCommandErrorGrowth','guideSeconds','latchedSeconds','maxError'});
writetable(S,fullfile(folder,'CHORD_SUMMARY_207.csv'));
end


function [q,a]=guidePartial208(ep,ev,vb,n,w,extra,o,anchor,blend,guide)
% This is an advisory component selection; not a CBF or input optimization.
% generalCore's gated blocked CARRY uses guide-v, then adds P*(-ev+F-ve).
% Evaluate the EXACT same blended velocity, with no extra HLC or plant call.
q=emptyPartial164();q.localEvaluated=true;v=vb+ev;ve0=guide-v;
V0=v+anchor+blend*(ve0-anchor);rate0=dot(ep,V0-vb);best=0;
a=[1,0,rate0,NaN,NaN];margin=o.margin+extra;
for k=1:7
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end;P=diag(mask);E=P*ep;
 if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);ve=ve0+P*(-ev+F-ve0);V=v+anchor+blend*(ve-anchor);
 score=dot(ep,V0-V);componentRate=dot(E,V-vb);
 if score<=best||componentRate>=0||norm(V)<=1e-12,continue;end
 % Retain existing longitudinal error guard, as in chooseGuarded169.
 if w>0&&dot(n,ep)*dot(n,V-V0)>1e-12,continue;end
 q.checks=q.checks+1;
 % Full selected error translation (including at a stop), NOT a local-only permission.
 [clear,~]=commonShift188(o.pairs188,o.ground188,o.normal188,-E,n,w,margin,o);
 if ~clear,continue;end
 [clear,~]=commonShift188(o.pairs188,o.ground188,o.normal188,o.forwardLook*V/norm(V),zeros(3,1),0,margin,o);
 if ~clear,continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
 a=[1,1,rate0,dot(ep,V-vb),componentRate];
end
end

function mixSelftest208(folder)
% Isolated stationary fixture: x is blocked, y is free; only y is accepted.
% Verify generalCore composition matches the candidate and respects other axes.
o=stallOptions162(directionOptions158(),.025);o.margin=0;o.phase200=true;o.returnScale195=1;
Q=.25^2*eye(3);ng=[0;0;1];pg=zeros(3,1);C=[0;0;2];Co=[.8;.2;2];
[o.pairs188,o.ground188]=commonGeometry187(C,Q,Co,Q,ng,pg);o.normal188=ng;
R=zeros(3,8);ep=[-2;-2;0];ev=zeros(3,1);vb=ev;n=ev;guide=[-.2;.05;0];blend=-expm1(-.025/.15);
for k=1:3
 E=ep;if k==2,E=[-2;0;0];elseif k==3,E=[2;-2;0];end
 st=phaseInit151();st.mode=1;[q,a]=guidePartial208(E,ev,vb,n,0,0,o,st.trackingError(:,2),blend,guide);
 [corr,~,~,~]=generalCore(st,false,true,false,E,ev,n,0,blend,o,guide,1,q);
 if k==1,assert(q.applied&&isequal(q.mask,[0;1;0]),'REV208:FreeAxis');elseif k==2,assert(~q.applied,'REV208:BlockedAxis');else,assert(q.applied,'REV208:OtherDirection');end
 err=0;if q.applied,err=abs(dot(E,corr(:,2))-a(4));assert(err<1e-12&&a(4)<a(3)&&a(5)<0,'REV208:Composition');end
 R(k,:)=[k,q.applied,q.mask(:).',a(3),a(4),err];
end
writetable(array2table(R,'VariableNames',{'fixture','applied','maskX','maskY','maskZ','guideRate','selectedRate','compositionError'}),fullfile(folder,'MIX_SELFTEST_208.csv'));
end

function mixAudit208(folder,D,H,o)
% Offline diagnostics. No control calls. Distinguish improved command from actual motion.
i=D.mixTest208==1;u=D.mixUsed208==1;
assert(~any(u&(~(D.prevGate==1&D.prevActive==0&D.returnGeometryBlocked==1&D.phase=="CARRY"&D.detourWeight==1&D.partialApplied==1))),'REV208:MixGate');
assert(~any(D.detourWeight>0&D.partialApplied>0&~u),'REV208:UntrackedMix');
e=[D.pLx-D.baseX,D.pLy-D.baseY,D.pLz-D.baseZ];vc=[D.targetVx-D.baseVx,D.targetVy-D.baseVy,D.targetVz-D.baseVz];va=[D.vLx-D.baseVx,D.vLy-D.baseVy,D.vLz-D.baseVz];
cmd=sum(e.*vc,2);actual=sum(e.*va,2);err=abs(cmd-D.mixSelectedRate208);
assert(all(err(u)<1e-9)&&all(D.mixSelectedRate208(u)<D.mixGuideRate208(u))&&all(D.mixComponentRate208(u)<0),'REV208:MixCommand');
T=D(:,{'time','phase','blockingObstacle','blockingComponent','prevActive','prevGate','detourWeight','partialApplied','partialMask1','partialMask2','partialMask3','mixTest208','mixUsed208','mixGuideRate208','mixSelectedRate208','mixComponentRate208','originalPError','currentActive','cbfSuccess','rawOutOfBox'});T.actualCommandRate=cmd;T.actualMotionRate=actual;T.compositionError=err;
writetable(T,fullfile(folder,'MIX_DETAIL_208.csv'));
S=table(o.mix208,sum(i),sum(u),sum(u&cmd>0),sum(u&actual>0),sum(u&D.currentActive==1),max([0;err(u)]),H*sum(D.detourWeight>0),H*sum(u),'VariableNames',{'enabled','tested','used','usedCommandGrowth','usedActualGrowth','usedCurrentIntervention','maxCompositionError','guideSeconds','mixSeconds'});
writetable(S,fullfile(folder,'MIX_SUMMARY_208.csv'));
end

function [choice,a]=choosePreview209(widths,tangents,oldChoice,goal,p,vt,o)
% Advisory, route-only preview. All candidates were screened at the current
% frozen geometry. Width/speed is a common time scale, NOT a traversal-time
% certificate. The planned generator is sampled, never a future plant state.
valid=find(isfinite(widths));assert(~isempty(valid)&&ismember(oldChoice,valid),'REV209:Candidates');
choice=oldChoice;futureGoal=goal;
look=max(0,min(widths(valid)))/max(vt,eps);
t0=min(max(0,o.previewTime209),o.previewEnd209);
t1=min(o.previewEnd209,t0+look);
if t1>t0
 J=o.previewReference209(t1);J=J(:);assert(numel(J)>=3&&all(isfinite(J(1:3))),'REV209:ReferencePreview');
 futureGoal=J(1:3)-o.previewOffset209(:)-p;
end
cost=inf(1,numel(widths));
for j=valid
 cost(j)=widths(j)+norm(futureGoal-widths(j)*tangents(:,j));
end
% Preserve the original orientation when preview cannot improve its score.
best=cost(oldChoice);
for j=valid
 if cost(j)<best-1e-10,choice=j;best=cost(j);end
end
a=[1,numel(valid),t1-t0,norm(futureGoal-goal),oldChoice,choice, ...
 dot(tangents(:,oldChoice),tangents(:,choice)),cost(oldChoice),cost(choice)];
end

function previewAudit209(folder,D,A,o)
names={'tested','candidateCount','previewSeconds','referenceDisplacement','oldChoice','selectedChoice','tangentDot','oldPreviewCost','selectedPreviewCost'};
T=array2table(A,'VariableNames',names);T.time=D.time;T.obstacle=D.blockingObstacle;T.component=D.blockingComponent;
I=T.tested==1;writetable(T(I,:),fullfile(folder,'PREVIEW_EVENTS_209.csv'));
S=table(o.preview209,sum(I),sum(I&T.oldChoice~=T.selectedChoice),max([0;T.previewSeconds(I)]), ...
 max([0;T.oldPreviewCost(I)-T.selectedPreviewCost(I)]), ...
 'VariableNames',{'enabled','selectionEvents','changedSelections','maxPreviewSeconds','maxCostReduction'});
writetable(S,fullfile(folder,'PREVIEW_SUMMARY_209.csv'));
end

function previewSelftest209(folder)
% Two equally wide screened directions: a future nominal point can reverse
% the preference; a static point must preserve the old choice. Check clamping.
w=[1 1 NaN];T=[0 0 NaN;1 -1 NaN;0 0 NaN];p=zeros(3,1);g=[-2;.1;0];
o=struct('previewTime209',0,'previewEnd209',10,'previewOffset209',zeros(3,1));
R=zeros(3,10);
for k=1:3
 if k==1,o.previewReference209=@(t)[-2;.1-t;0];want=2;
 elseif k==2,o.previewReference209=@(t)g;want=1;
 else,o.previewReference209=@(t)[-2;.1-t;0];o.previewEnd209=0;want=1;end
 [j,a]=choosePreview209(w,T,1,g,p,.5,o);assert(j==want&&a(9)<=a(8)+1e-10,'REV209:PreviewFixture');R(k,:)=[k,a];
end
writetable(array2table(R,'VariableNames',{'fixture','tested','candidateCount','previewSeconds','referenceDisplacement','oldChoice','selectedChoice','tangentDot','oldPreviewCost','selectedPreviewCost'}),fullfile(folder,'PREVIEW_SELFTEST_209.csv'));
end


function guardSelftest210(folder)
% Independent sphere fixtures: full transverse corridor and local demand
% need not agree. Ground and rigid yaw rotation checked; no plant claim.
o=directionOptions158();o.margin=0;Q=.25^2*eye(3);C=[0;0;2];ng=[0;0;1];pg=zeros(3,1);n=[1;0;0];shift=[0;2;0];
R=zeros(4,6);
for k=1:4
 co=[0;-.8;2];vc=[0;-1;0];cc=C;nn=n;ss=shift;gg=ng;gpg=pg;
 if k==2,vc=[0;1;0];elseif k==3,cc=[0;0;.5];co=[0;-.8;.5];vc=[0;0;-1];elseif k==4
  U=[cos(.62),-sin(.62),0;sin(.62),cos(.62),0;0,0,1];cc=U*cc;co=U*co;vc=U*vc;nn=U*nn;ss=U*ss;
 end
 [B,h]=commonGeometry187(cc,Q,co,Q,gg,gpg);
 [full,~]=commonShift188(B,h,gg,ss,nn,1,0,o);
 [loc,~,sl,fl]=returnScreen200(B,h,gg,vc,o);
 assert(full&&loc==(k==2),'REV210:GuardFixture');
 R(k,:)=[k,full,loc,full&&loc,sl,fl];
end
writetable(array2table(R,'VariableNames',{'fixture','corridorClear','localClear','combinedClear','obstacleSlack','floorSlack'}),fullfile(folder,'GUARD_SELFTEST_210.csv'));
end

function guardAudit210(folder,D,J,A,o)
% Online screen results retained; no offline recomputation of sensing or HLC.
if ~o.guard210,return;end
ix=isfinite(A(:,1));veto=ix&A(:,2)==1;accepted=ix&~veto;
assert(~any(veto&(D.returnAllowed~=0|D.detourWeight~=0|D.partialApplied~=0)),'REV210:VetoSemantics');
assert(~any(accepted&D.returnAllowed~=1),'REV210:AdmissionSemantics');
err=vecnorm(A(:,5:7)-J(:,5:7),2,2);
% Completion returns the original jet instead of the smoothed active jet.
keep=accepted&string(D.phase)~="NOMINAL";
assert(~any(err(keep)>1e-9),'REV210:CandidateParity');
T=table(D.time,D.phase,D.prevGate,D.prevActive,D.returnAllowed,D.blockingObstacle,D.blockingComponent,ix,veto,A(:,3),A(:,4),A(:,5),A(:,6),A(:,7),err,D.currentActive,D.cbfSuccess,D.rawOutOfBox,'VariableNames',{'time','phase','previousGate','previousActive','returnAllowed','blocker','component','checked','veto','obstacleSlack','floorSlack','candidateVx','candidateVy','candidateVz','issuedVelocityDifference','currentActive','cbfSuccess','rawOut'});
writetable(T,fullfile(folder,'GUARD_DETAIL_210.csv'));
S=table(sum(ix),sum(veto),sum(veto&A(:,3)<-1e-10),sum(veto&A(:,4)<-1e-10),sum(accepted),max([0;err(keep)]),sum(D.chordUsed207==1),'VariableNames',{'checked','vetoed','obstacleVeto','groundVeto','accepted','maxAcceptedVelocityDifference','existingChordLocalChecksUsed'});
writetable(S,fullfile(folder,'GUARD_SUMMARY_210.csv'));
end


function trackSelftest211(folder)
% Tests the real common law, not a parallel implementation. Old option
% remains off by default. Closed gate, active onset, guide, open gate,
% return and gate loss; arbitrary 3D and zero reference speed.
o=stallOptions162(directionOptions158(),.025);o.phase200=true;o.stallAssist178=true;o.stallContinuous180=true;o.geoTerm=[.1;-.2;.3];o.track211=true;ob=o;ob.track211=false;
R=zeros(12,7);k=0;blend=-expm1(-.025/.15);
for vb={[.3;-.2;.6],zeros(3,1)}
 [n,w]=localDirection(vb{1},o);ep=[1;-.4;.8];ev=[-.5;.3;.1];g=[.25;.1;-.2];
 for j=1:6
  st=phaseInit151();st.mode=1;st.trackingError(:,2)=[.3;-.1;.2];active=false;gate=false;allowed=false;dw=0;
  switch j
   case 1,active=true;
   case 2,st.mode=0;active=true;
   case 3,active=true;dw=1;
   case 4,gate=true;allowed=false;
   case 5,st.mode=2;gate=true;allowed=true;
   case 6,st.mode=2;active=true;
  end
  [c,s1,~,ve]=generalCore(st,active,gate,allowed,ep,ev,n,w,blend,o,g,dw,emptyPartial164());
  [c0,s0,~,v0]=generalCore(st,active,gate,allowed,ep,ev,n,w,blend,ob,g,dw,emptyPartial164());
  use=~gate&&dw==0;err=0;
  if use
   a=st.trackingError(:,2);if st.mode==0,a=-ev;end
   err=norm(c(:,2)-ev-(1-blend)*a);assert(norm(ve)==0&&err<1e-12&&s1.mode==s0.mode,'REV211:TrackingFixture');
  else
   assert(isequaln(c,c0)&&isequaln(s1,s0)&&isequaln(ve,v0),'REV211:UnaffectedFixture');
  end
  k=k+1;R(k,:)=[k,j,w,use,norm(ve),norm(v0),err];
 end
end
writetable(array2table(R,'VariableNames',{'caseId','branch','directionWeight','trackingOnly','newDemandNorm','baselineDemandNorm','filterIdentityError'}),fullfile(folder,'TRACK_SELFTEST_211.csv'));
end

function trackAudit211(folder,D,X,B,J,H,o)
if ~o.track211,return;end
% Offline identity of the actual issued jet, not an extra HLC evaluation.
N=height(D);use=string(D.phase)=="CARRY" & (D.prevGate~=1|D.prevActive==1) & D.detourWeight==0;
p=X(1:N,13:15);v=X(1:N,16:18);ref=B(:,1:3);vr=B(:,5:7);vc=J(:,5:7);ep=p-ref;eta=vc-v;
req=[D.desiredTrackingX,D.desiredTrackingY,D.desiredTrackingZ];demandNorm=vecnorm(req,2,2);
a=zeros(N,3);a(2:end,:)=eta(1:end-1,:);prev=["NOMINAL";string(D.phase(1:end-1))];onset=prev=="NOMINAL";a(onset,:)=vr(onset,:)-v(onset,:);
expected=exp(-H/.15)*a;if isfield(o,'reset224')&&o.reset224,expected(use&D.prevActive==1&~onset,:)=0;end
err=vecnorm(eta-expected,2,2);assert(~any(use&(demandNorm>1e-12|err>1e-9|~isfinite(err)|~isfinite(demandNorm))),'REV211:FilterIdentity');
cmdRate=sum(ep.*(vc-vr),2);actualRate=sum(ep.*(v-vr),2);rateJump=[NaN;vecnorm(diff(vc),2,2)];
T=table(D.time,D.phase,D.prevGate,D.prevActive,D.detourWeight,use,demandNorm,vecnorm(eta,2,2),err,cmdRate,actualRate,rateJump,D.currentActive,D.rawOutOfBox,D.cbfSuccess,D.bodyTiltDeg,D.cableTiltDeg,D.actualSpeed,'VariableNames',{'time','phase','previousGate','previousActive','guideWeight','trackingOnly','desiredTrackingNorm','issuedTrackingNorm','filterIdentityError','commandErrorRate','actualErrorRate','targetVelocityJump','currentActive','rawOut','cbfSuccess','bodyTiltDeg','cableTiltDeg','actualSpeed'});
writetable(T,fullfile(folder,'TRACK_DETAIL_211.csv'));
S=table(sum(use),sum(use&D.prevActive==1),sum(use&D.prevActive~=1),max([0;err(use)]),sum(use&D.rawOutOfBox==1),sum(use&D.cbfSuccess==0),sum(use&D.currentActive==1),max([0;vecnorm(eta(use,:),2,2)]),'VariableNames',{'trackingOnlyCycles','previousInterventionCycles','otherClosedGateCycles','maxFilterIdentityError','rawOutDuringTracking','failuresDuringTracking','interventionsDuringTracking','maxIssuedTrackingNorm'});
writetable(S,fullfile(folder,'TRACK_SUMMARY_211.csv'));
end


function [dv,cmd,res,rho,mu]=energy212(e,dp,dr,vc,H)
% All rows are 3-vectors. Exact identity with actual sampled displacement.
% dr is observed nominal displacement, not H times a predicted input.
delta=dp-dr;q=H*vc-dr;rho=dp-H*vc;
dv=sum(e.*delta,2)+.5*sum(delta.^2,2);
cmd=sum(e.*q,2)+.5*sum(q.^2,2);
res=sum((e+q).*rho,2)+.5*sum(rho.^2,2);
mu=vecnorm(e,2,2)-vecnorm(e+q,2,2)-vecnorm(rho,2,2);
end

function theorySelftest212(folder)
old=rng;cl=onCleanup(@()rng(old));rng(212,'twister');N=1000;
e=randn(N,3);dp=randn(N,3)*.1;dr=randn(N,3)*.1;vc=randn(N,3);H=.025;
[dv,c,r,rho,mu]=energy212(e,dp,dr,vc,H);direct=.5*(sum((e+dp-dr).^2,2)-sum(e.^2,2));
assert(max(abs(dv-direct))<1e-12&&max(abs(dv-c-r))<1e-12&&~any(mu>1e-12&dv>=0),'REV212:EnergyIdentity');
% Rotation covariance of the kinematic decomposition, arbitrary 3D proper rotations.
[Q,~]=qr(randn(3));Q(:,1)=Q(:,1)*sign(det(Q));[dv2,c2,r2,~,mu2]=energy212(e*Q,dp*Q,dr*Q,vc*Q,H);
assert(max(abs([dv-dv2,c-c2,r-r2,mu-mu2]),[],'all')<1e-12,'REV212:RotationIdentity');
o=directionOptions158();descent=nan(N,1);rotErr=descent;
for k=1:N
 v=vc(k,:).';if mod(k,3)==0,v=zeros(3,1);elseif mod(k,3)==1,v=.01*v;end
 [n,w]=localDirection(v,o);f=returnField(e(k,:).',n,w,o);[n2,w2]=localDirection(Q.'*v,o);f2=returnField(Q.'*e(k,:).',n2,w2,o);descent(k)=e(k,:)*f;rotErr(k)=norm(Q.'*f-f2);
end
assert(all(descent<0)&&max(rotErr)<1e-12,'REV212:ReturnField');
writetable(table(N,max(abs(dv-direct)),max(abs(dv-c-r)),max(abs([dv-dv2,c-c2,r-r2,mu-mu2]),[],'all'),max(rotErr),sum(descent>=0),sum(mu>0),'VariableNames',{'fixtures','energyIdentityMax','decompositionMax','rotationEnergyMax','rotationFieldMax','idealDescentViolations','strictBoundFixtures'}),fullfile(folder,'THEORY_SELFTEST_212.csv'));
end

function [u,rc,vf]=rawMap212(hlc,par,P,x,j)
% Exactly the algebraic nominal input calculation of archived HLC.do.
% No call to do, CBF, lifecycle or plant. j already has HLC yaw adjustment.
vf=hlc.Vfd_SuspendedLoadxyDst(par.dt,x,j.',par.F1);
vs=hlc.Vs_SuspendedLoadxyDst(x,j.',vf,P,par.F2,par.F3,par.F4);
uf=hlc.Uf_SuspendedLoadxyDst(x,j.',vf,P);
M=hlc.Beta2_SuspendedLoadxyDst(x,j.',vf,P);
b=hlc.V2_alpha2_SuspendedLoadxyDst(x,j.',vf,vs.',P);
rc=rcond(M);u=[uf(1);M\b];
end

function out=outBox212(u)
if any(~isfinite(u)),out=NaN;return;end
out=double(any(u<[0;-1;-1;-1]-1e-9|u>[20;1;1;1]+1e-9));
end

function theoryAudit212(folder,D,X,B,J,Raw,H,o,hlc,par,P,S,A)
N=size(B,1);p=X(1:N,13:15);v=X(1:N,16:18);r=B(:,1:3);vr=B(:,5:7);vc=J(:,5:7);e=p-r;
% Exact differences require next ORIGINAL reference sample; omit final interval.
ix=(1:N-1).';e=e(ix,:);dp=diff(p);dr=diff(r);
[dv,cmd,res,rho,mu]=energy212(e,dp,dr,vc(ix,:),H);
V=.5*sum(e.^2,2);Vnext=.5*sum((p(2:end,:)-r(2:end,:)).^2,2);id=Vnext-V-dv;
tolId=1e-9+64*eps.*max(abs(Vnext)+abs(V)+abs(dv),1);tolParts=1e-9+64*eps.*max(abs(dv)+abs(cmd)+abs(res),1);
assert(all(abs(id)<=tolId)&&all(abs(dv-cmd-res)<=tolParts)&&~any(mu>1e-9&dv>=0),'REV212:FlightEnergy','Sampled energy decomposition or strict descent consistency failed.');
% Ideal return field; no assumption that issued command or actual velocity equals this.
f=zeros(N-1,3);for k=1:N-1,[nn,w]=localDirection(vr(k,:).',o);f(k,:)=returnField(e(k,:).',nn,w,o).';end
idealRate=sum(e.*f,2);cmdRate=sum(e.*(vc(ix,:)-vr(ix,:)),2);actualRate=sum(e.*(v(ix,:)-vr(ix,:)),2);
T=table(D.time(ix),D.phase(ix),D.prevActive(ix),D.currentActive(ix),D.returnAuthority174(ix),D.detourWeight(ix),D.blockingObstacle(ix),V,Vnext,dv,cmd,res,vecnorm(rho,2,2),mu,idealRate,cmdRate,actualRate,id,'VariableNames',{'time','phase','previousActive','currentActive','returnAuthority','guideWeight','blocker','V','nextV','actualDeltaV','commandDeltaV','trackingResidualDeltaV','displacementResidualNorm','strictDescentMargin','idealReturnRate','commandRate','actualRate','identityError'});
writetable(T,fullfile(folder,'RETURN_ENERGY_212.csv'));
R=cell(3,10);modes=["NOMINAL","CARRY","RETURN"];
for j=1:3,m=T.phase==modes(j);R(j,:)={modes(j),sum(m),sum(m&dv>1e-10),sum(m&cmd>1e-10),sum(m&cmd< -1e-10&dv>1e-10),sum(m&mu>1e-9),sum(dv(m)),sum(cmd(m)),sum(res(m)),max([0;abs(id(m))])};end
writetable(cell2table(R,'VariableNames',{'phase','intervals','actualGrowth','commandGrowth','commandDescentActualGrowth','strictSufficientDescent','sumActualDeltaV','sumCommandDeltaV','sumResidualDeltaV','identityMax'}),fullfile(folder,'RETURN_ENERGY_SUMMARY_212.csv'));
% Replay all raw-input exceedances/failures, phase boundaries, and a 1 s grid.
% No online selection of reference, no additional model integration.
sel=unique([1;N;(1:max(1,round(1/H)):N).';find(D.rawOutOfBox==1|D.cbfSuccess==0);find(D.phase(2:end)~=D.phase(1:end-1))+1]);
% Actual controller x and yaw-adjusted jet were copied directly from its result.
% Four-factorial probes: issued PV / anchored PV crossed with retained / zero translational higher jets.
% The 5th probe restores the original translational PV. All retain the actual yaw jet.
R=nan(numel(sel),5*7+6);status=strings(numel(sel),1);
for l=1:numel(sel)
 k=sel(l);x=S(k,:).';j0=A(k,:).';jj=repmat(j0,1,5);jj([1:3,5:7],2)=[x(8:10);x(11:13)];jj(:,3)=j0;jj(:,4)=jj(:,2);for d=2:6,idx=4*d+(1:3);jj(idx,3:4)=0;end;jj([1:3,5:7],5)=B(k,[1:3,5:7]).';
 U=nan(4,5);cc=nan(1,5);ff=nan(1,5);oo=nan(1,5);status(l)="OK";
 for z=1:5
  try,[uz,cc(z),vf]=rawMap212(hlc,par,P,x,jj(:,z));U(:,z)=uz;ff(z)=norm(vf);oo(z)=outBox212(uz);catch ME,status(l)="MAP_ERROR_"+string(ME.identifier);end
 end
 parity=max(abs(U(:,1)-Raw(k,:).'));if ~all(isfinite(U(:,1)))||~isfinite(parity),status(l)="ISSUED_NONFINITE";elseif parity>1e-8*(1+norm(Raw(k,:),inf)),status(l)="ISSUED_MISMATCH";end
 % Counterfactual failure is reported separately, never interpreted as feasible.
 if status(l)=="OK"&&any(~isfinite(U(:))),status(l)="COUNTERFACTUAL_NONFINITE";end
 R(l,:)=[k,D.time(k),double(D.rawOutOfBox(k)),double(D.cbfSuccess(k)),parity,norm(j0(5:7)-x(11:13)),reshape([U;cc;ff;oo],1,[])];
end
names={'cycle','time','actualRawOut','cbfSuccess','issuedParityError','trackingErrorNorm'};suffix={'issued','anchorPV','zeroHigher','anchorPVZeroHigher','originalPV'};
for z=1:5,names=[names,strcat(suffix{z}, {'T','TauX','TauY','TauZ','RcondBeta','VfNorm','Out'})];end
M=array2table(R,'VariableNames',names);M.status=status;writetable(M,fullfile(folder,'HLC_MAP_REPLAY_212.csv'));
% Preserve exact replay inputs for independent checking; no use of future plant state.
save(fullfile(folder,'HLC_MAP_INPUTS_212.mat'),'S','A','P','par','sel','-v7');
valid=isfinite(M.issuedParityError)&M.issuedParityError<=1e-8*(1+max(abs(Raw(sel,:)),[],2))&isfinite(M.issuedOut);
bad=valid&M.actualRawOut==1;failing=valid&M.cbfSuccess==0;anch=isfinite(M.anchorPVOut);zer=isfinite(M.anchorPVZeroHigherOut);
Q=table(numel(sel),sum(valid),sum(~valid),max([0;M.issuedParityError(valid)]),sum(bad),sum(bad&anch&M.anchorPVOut==1),sum(bad&zer&M.anchorPVZeroHigherOut==1),sum(failing),sum(failing&anch&M.anchorPVOut==1),sum(failing&zer&M.anchorPVZeroHigherOut==1),sum(~isfinite(M.anchorPVOut)|~isfinite(M.anchorPVZeroHigherOut)),'VariableNames',{'replayed','issuedParityPass','issuedParityFail','maxParityError','rawOutParityPass','rawOutAfterAnchorPV','rawOutAfterAnchorPVZeroHigher','failureParityPass','failureRawOutAfterAnchorPV','failureRawOutAfterAnchorPVZeroHigher','unavailableCounterfactuals'});writetable(Q,fullfile(folder,'HLC_MAP_SUMMARY_212.csv'));
assert(all(valid),'REV212:IssuedReplayMismatch','Original HLC replay did not match every selected issued raw input; counterfactual inference invalid.');
end


function [s,after,d,q]=motionStep217(s,evt,p,v,pD,before,parts,beta,o,d,q)
% A/B/C only. Position anchor is a sampled local jet (not integrated xi).
% No detour or artificial velocity from obstacle normal. Only restoring
% demands toward the CURRENT original reference, and actual velocity matching.
after=before;gate=evt.returnGate&&~evt.active;d.allowed=false;
if o.motion217==1||(~evt.active&&s.mode==0),return;end
old=s.mode;ep=p-before(1:3);vb=before(5:7);ev=v-vb;
[n,w,sp]=localDirection(vb,o);d.directionWeight=w;d.reason='NONE';
anchor=s.trackingError(:,2);if old==0,anchor=-ev;s.mode=1;s.quiet=0;d.reason='PHYSICAL_INTERVENTION';end
ve=zeros(3,1);alpha=0;allowed=false;
if o.motion217>=3&&gate
 t217=tic;
 % Provider obtains already configured shapes. The consumer receives B,hg,ng.
 % Same transverse corridor as REV212 and same optional full-current-target
 % corridor, no added obstacle clearance. Existing curvature heuristic kept.
 og=o;og.margin=0;[og.pairs188,og.ground188,og.normal188]=guideGeometry187(p,pD,parts,o);
 [d.blocked,d.curveAllowance,ib]=returnBlocked(parts,p,pD,ep,n,w,sp,before(9:11),og);
 aTry=s.returnAuthority174+beta*(1-s.returnAuthority174);
 f=returnField(ep,n,w,o);ret=-ev+f;vcTry=v+(1-beta)*anchor+beta*aTry*ret;
 if d.blocked&&w>0
  [ok,d.chord207]=fullTarget207(og.pairs188,og.ground188,og.normal188,ep,n,w,d.curveAllowance,vcTry,og);
  if ok,d.blocked=false;ib=0;end
 end
 allowed=~d.blocked;d.allowed=allowed;
 if ib>0,d.blockerName=parts(ib).obstacleName;d.blockerComponent=parts(ib).componentIndex;end
 d.geometryMs=1000*toc(t217);
 if allowed
  alpha=aTry;ve=alpha*ret;
 else
  t217=tic;q=partial217(ep,ev,v,n,w,d.curveAllowance,og,anchor,beta);q.ms=1000*toc(t217);
  if q.applied,ve=q.P*(-ev+q.f);end
  % REV218: original reference velocity, not a new detour direction.
  % Only if the prior physical gate is open and both return choices failed.
  [ve,used218]=resumeDemand218(ve,ev,o.motion217==4,gate,d.blocked,q.applied);
  if used218,d.reason='NOMINAL_VELOCITY_RESUME';end
 end
end
% Full-return phase is a dwell/diagnostic, never selects an avoidance direction.
if o.motion217>=3
 if allowed
  if old~=2,s.quiet=s.quiet+1;if s.quiet>=o.quietSamples,s.mode=2;s.quiet=0;d.reason='DIRECTIONAL_QUIET_ELIGIBLE';end;else,s.mode=2;end
 else
  s.mode=1;s.quiet=0;
  if old==2,if gate,d.reason='DIRECTIONAL_RETURN_BLOCKED';else,d.reason='RETURN_GATE_LOST';end;end
 end
else
 % B is a negative control: no restoring field, only passive release if the
 % existing residual tolerances happen to hold. It is not a final controller.
 s.mode=1;if gate,s.quiet=s.quiet+1;else,s.quiet=0;end
end
eta=(1-beta)*anchor+beta*ve;cv=ev+eta;
s.returnAuthority174=alpha;d.desiredTracking=ve;
complete=(o.motion217>=3&&s.mode==2&&allowed)||(o.motion217==2&&gate&&s.quiet>=o.quietSamples);
if complete&&norm(ep)<=.005&&norm(ev)<=.04&&norm(cv)<=.01
 s=phaseInit151();d.reason='RESIDUAL_COMPLETE';return;
end
s.corr=[ep,cv,zeros(3,5)];s.trackingError(:,1)=0;s.trackingError(:,2)=eta;
s.stallCount=0;s.stallLatched=false;
after(1:3)=p;after(5:7)=vb+cv;
end

function q=partial217(ep,ev,v,n,w,extra,o,anchor,beta)
% 6 nonempty proper XYZ masks; no additional velocity from a geometric tangent.
% Candidate velocity is the actual filtered demand, not an unfiltered proxy.
% Full selected displacement and local composed velocity BOTH evaluated.
q=emptyPartial164();q.localEvaluated=true;best=0;
base=v+(1-beta)*anchor;vr=v-ev;
for k=1:6
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end
 P=diag(mask);E=P*ep;if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);ve=P*(-ev+F);vc=base+beta*ve;
 score=-dot(ep,vc-base);
 if score<=best||dot(ep,vc-vr)>=0||dot(E,vc-vr)>=0,continue;end
 q.checks=q.checks+1;
 [ok,~,~,ground]=commonShift188(o.pairs188,o.ground188,o.normal188,-E,n,w,extra,o);
 if ~isempty(o.normal188)
  z=dot(o.normal188,n);ground=ground&&all(o.ground188+min(0,dot(o.normal188,-E))+w*min(-o.backLook*z,o.forwardLook*z)>=min(o.ground188,0)-1e-10);
 end
 if ~ok||~ground,continue;end
 [ok,~,~,~,~]=returnScreen200(o.pairs188,o.ground188,o.normal188,vc,o);if ~ok,continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
end
end

function motionSelftest217(folder)
% Test actual new branch and common consumer. Explicit synthetic fixture
% geometry is not claimed to be a physical-flight state or a CBF proof.
o=stallOptions162(directionOptions158(),.025);o.motion217=3;o.returnScale195=1;
o.phase200=true;o.floor186=false;o.geometrySpec205=struct('systemDefinitions',dtShape178('CABLE',.5,.1,1.02,'GROUND_CABLE'),'groundDefinitions',dtShape178('CABLE',.5,.1,1.02,'GROUND_CABLE'),'groundNormal',[],'groundPoint',zeros(3,1));
beta=-expm1(-.025/.15);p=[1;2;3];pd=p+[0;0;2];v=[.2;-.1;.05];before=zeros(28,1);before(1:3)=p+[2;-.4;.6];before(5:7)=[.1;.2;-.1];before(9:28)=(1:20)'*.01;
active=struct('active',true,'returnGate',false);quiet=struct('active',false,'returnGate',true);off=struct('active',false,'returnGate',false);
R=zeros(0,5);
for mode=1:3
 o.motion217=mode;s=phaseInit151();[s0,j0]=candidateStep164(s,quiet,p,v,pd,before,[],beta,o,'GUARDED_XYZ');assert(s0.mode==0&&isequal(j0,before),'REV217:NoTrigger');
 [s,j,d]=candidateStep164(s,active,p,v,pd,before,[],beta,o,'GUARDED_XYZ');
 assert(isequal(j(9:28),before(9:28))&&isequal(j([4 8]),before([4 8]))&&d.detourWeight==0,'REV217:Jets');
 if mode==1,assert(s.mode==0&&isequal(j,before),'REV217:CBFOnly');else,assert(s.mode==1&&isequal(j(1:3),p)&&norm(j(5:7)-v+(1-beta)*(v-before(5:7)))<1e-12,'REV217:Onset');end
 for k=1:20
  [s,j,d]=candidateStep164(s,quiet,p,v,pd,before,[],beta,o,'GUARDED_XYZ');assert(d.detourWeight==0,'REV217:NoGuide');
 end
 if mode==3,assert(s.mode==2&&s.returnAuthority174>0&&d.allowed,'REV217:FullReturn');elseif mode==2,assert(s.mode==1&&s.returnAuthority174==0&&norm(d.desiredTracking)==0,'REV217:Passive');end
 R(end+1,:)=[mode,s.mode,s.returnAuthority174,norm(j(5:7)-v),d.detourWeight]; %#ok<AGROW>
 [s,j,d]=candidateStep164(s,off,p,v,pd,before,[],beta,o,'GUARDED_XYZ');assert(s.mode~=2&&s.returnAuthority174==0&&d.detourWeight==0,'REV217:GateLoss');
end
% Direct partial consumer fixture: +X is blocked, +Y recovery is clear.
o.motion217=3;o.margin=0;o.pairs188=commonGeometry187([0;0;2],.1^2*eye(3),[1;.25;2],.45^2*eye(3),[],[]);o.ground188=inf;o.normal188=[];
e=[-2;-1;0];q=partial217(e,zeros(3,1),zeros(3,1),zeros(3,1),0,0,o,zeros(3,1),beta);
assert(q.applied&&q.mask(1)==0&&q.mask(2)==1&&dot(e,q.f)<0,'REV217:PartialFixture');
writetable(array2table(R,'VariableNames',{'mode','phaseAfterQuiet','authority','trackingNorm','guideWeight'}),fullfile(folder,'MOTION_SELFTEST_217.csv'));
end

function motionAudit217(folder,D,X,B,J,H,o)
% Offline exact identities and descriptive progress. No classification of
% unavoidable stall from displacement alone; no synthetic stall injection.
N=height(D);p=X(1:N,13:15);v=X(1:N,16:18);r=B(:,1:3);vr=B(:,5:7);e=p-r;eta=J(:,5:7)-v;phase=string(D.phase);corrected=phase~="NOMINAL";
assert(all(abs(D.governorCommand-1)<1e-12)&&all(abs(D.governorRate-1)<1e-12)&&max(abs(D.virtualTime-D.time))<1e-8,'REV217:ReferenceClock');
mode=o.motion217;prev=["NOMINAL";phase(1:end-1)];active=D.prevActive==1;gate=D.prevGate==1&~active;
anchor=zeros(N,3);anchor(2:end,:)=eta(1:end-1,:);ix=prev=="NOMINAL";anchor(ix,:)=vr(ix,:)-v(ix,:);
req=[D.desiredTrackingX,D.desiredTrackingY,D.desiredTrackingZ];beta=-expm1(-H/.15);res=vecnorm(eta-(1-beta)*anchor-beta*req,2,2);
passive=corrected&(~gate|mode==2)&mode>0;
if mode>0
 assert(~any(D.detourWeight>0),'REV217:UnexpectedGuide');
 assert(~any(corrected&(~isfinite(res)|res>1e-9)),'REV217:FilterIdentity');
 assert(~any(corrected&prev=="NOMINAL"&~active),'REV217:UnconfirmedTrigger');
 assert(~any(passive&vecnorm(req,2,2)>1e-12),'REV217:PassiveDemand');
 assert(~any(D.partialApplied>0&(~gate|mode<3)),'REV217:PartialGate');
 if mode==1,assert(isequal(B,J)&&~any(corrected),'REV217:NoCorrection');end
end
% Exact path length versus net chord, using only past completed intervals.
% Also report stopped-reference off-goal intervals; never mark these as a
% normal moving reference just because goal error is nonzero.
W=o.stallSamples;path=nan(N,1);chord=path;refPath=path;refChord=path;ratio=path;low=false(N,1);
for k=W+1:N
 a=k-W;path(k)=sum(vecnorm(diff(p(a:k,:),1,1),2,2));chord(k)=norm(p(k,:)-p(a,:));refPath(k)=sum(vecnorm(diff(r(a:k,:),1,1),2,2));refChord(k)=norm(r(k,:)-r(a,:));
 if refPath(k)>1e-9,ratio(k)=path(k)/refPath(k);end
 low(k)=path(k)/(W*H)<=o.stallSpeed&&norm(e(k,:))>.005;
end
moving=vecnorm(vr,2,2)>o.zeroDirectionSpeed;offGoal=vecnorm(e,2,2)>.005;
T=table(D.time,phase,active,gate,D.detourWeight,D.partialApplied,D.returnAuthority174,vecnorm(eta,2,2),vecnorm(req,2,2),res,path,chord,refPath,refChord,ratio,low,moving,offGoal,D.currentActive,D.rawOutOfBox,D.cbfSuccess,'VariableNames',{'time','phase','previousActive','gate','guideWeight','partial','authority','issuedTrackingNorm','demandNorm','filterError','actualPathWindow','actualChordWindow','referencePathWindow','referenceChordWindow','pathRatio','lowActualMotionOffGoal','movingReference','offGoal','currentActive','rawOut','cbfSuccess'});writetable(T,fullfile(folder,'MOTION_DETAIL_217.csv'));
M=table(mode,N,sum(corrected),sum(passive),sum(D.partialApplied>0),sum(D.detourWeight>0),sum(low&moving),sum(low&~moving),sum(low&active),max([0;res(corrected&isfinite(res))]),max(vecnorm(e,2,2)),norm(e(end,:)),sum(D.currentActive==1),sum(D.cbfSuccess==0),sum(D.rawOutOfBox>0),sum(D.controlCycleMs>25),'VariableNames',{'mode','intervals','correctedCycles','passiveCycles','partialCycles','guideCycles','movingLowMotionOffGoal','stoppedRefLowMotionOffGoal','lowMotionPriorIntervention','maxFilterError','maxPositionError','lastSampleError','interventionCycles','cbfFailures','rawOut','controlOver25'});writetable(M,fullfile(folder,'MOTION_SUMMARY_217.csv'));
end

function ablationSummary217(bundle,sections,methods,windows)
% Top-level compact summary even if an individual flight stops early.
rows=cell(numel(sections),15);
for k=1:numel(sections)
 rows(k,:)={string(sections{k}),string(methods{k}),windows(k),0,false,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN,"MISSING"};
 f=fullfile(bundle,sections{k},'SUMMARY.csv');if ~isfile(f),continue;end
 try,T=readtable(f,'TextType','string');if height(T)~=1,continue;end
 rows(k,:)={string(sections{k}),string(methods{k}),windows(k),T.cycles(1),T.completed(1),T.firstSettledTime(1),T.finalGoalError(1),T.actualPathLength(1),T.positionErrorRms(1),T.cbfFailure(1),T.rawOut(1),T.interventions(1),T.detourCycles(1),T.stageNegative(1),string(T.finalPhase(1))};catch,end
end
writetable(cell2table(rows,'VariableNames',{'section','method','window','cycles','completed','settledTime','finalGoalError','actualPathLength','rmsPositionError','cbfFailure','rawOut','interventions','guideCycles','stageNegative','finalPhase'}),fullfile(bundle,'ABLATION_SUMMARY_217.csv'));
end

function ok=referenceParity217(bundle,sections)
% Compare original jets on identical sample prefix. Missing/truncated data
% are visible, not treated as a positive parity result.
A=[];R=cell(numel(sections),5);ok=true;
for k=1:numel(sections)
 f=dir(fullfile(bundle,sections{k},'**','JETS.mat'));N=0;m=0;err=NaN;pass=false;
 if numel(f)==1
  try,L=load(fullfile(f.folder,f.name),'B');N=size(L.B,1);if k==1,A=L.B;end;m=min(N,size(A,1));if m>0,err=max(abs(A(1:m,:)-L.B(1:m,:)),[],'all');pass=err<=1e-10&&N==1600&&size(A,1)==1600;end;catch,end
 end
 R(k,:)={string(sections{k}),N,m,err,pass};ok=ok&&pass;
end
writetable(cell2table(R,'VariableNames',{'section','samples','commonPrefix','originalJetMaxDifference','fullMatchedReference'}),fullfile(bundle,'REFERENCE_PARITY_217.csv'));
end

function [ve,use]=resumeDemand218(ve,ev,enabled,gate,blocked,partial)
use=enabled&&gate&&blocked&&~partial;
if use,ve=-ev;end
end

function resumeSelftest218(folder)
R=zeros(16,6);ev=[.2;-.4;.1];old=[.1;.02;-.03];beta=-expm1(-.025/.15);v=[1;2;3];vr=v-ev;anchor=[-.1;.05;.2];
for k=0:15
 enabled=logical(bitget(k,1));gate=logical(bitget(k,2));blocked=logical(bitget(k,3));partial=logical(bitget(k,4));
 [ve,use]=resumeDemand218(old,ev,enabled,gate,blocked,partial);expected=enabled&&gate&&blocked&&~partial;
 assert(use==expected,'REV218:ResumeGate','Incorrect eligibility.');
 if use
  assert(isequal(ve,-ev),'REV218:ResumeDemand','Demand not original velocity error.');
  vc=v+(1-beta)*anchor+beta*ve;err=norm(vc-((1-beta)*(v+anchor)+beta*vr));
 else
  assert(isequal(ve,old),'REV218:Untouched','Changed unrelated demand.');err=0;
 end
 assert(err<1e-12,'REV218:VelocityIdentity','Velocity blend mismatch.');R(k+1,:)=[enabled,gate,blocked,partial,use,err];
end
writetable(array2table(R,'VariableNames',{'enabled','gate','blocked','partial','used','blendError'}),fullfile(folder,'RESUME_SELFTEST_218.csv'));
end

function resumeAudit218(folder,D,X,B,J,H,o)
N=height(D);v=X(1:N,16:18);vr=B(:,5:7);vc=J(:,5:7);phase=string(D.phase);corrected=phase~="NOMINAL";gate=D.prevGate==1&D.prevActive==0;
use=o.motion217==4&corrected&gate&D.returnGeometryBlocked==1&D.partialApplied==0;
req=[D.desiredTrackingX,D.desiredTrackingY,D.desiredTrackingZ];anchor=zeros(N,3);anchor(2:end,:)=vc(1:end-1,:)-v(1:end-1,:);prev=["NOMINAL";phase(1:end-1)];ix=prev=="NOMINAL";anchor(ix,:)=vr(ix,:)-v(ix,:);beta=-expm1(-H/.15);
err=vecnorm(req+v-vr,2,2);blendErr=vecnorm(vc-(1-beta)*(v+anchor)-beta*vr,2,2);
assert(~any(use&(~isfinite(err)|err>1e-9|~isfinite(blendErr)|blendErr>1e-9)),'REV218:ResumeAudit','Nominal velocity resume identity failed.');
T=table(D.time,phase,gate,D.returnGeometryBlocked,D.partialApplied,use,vecnorm(v-vr,2,2),vecnorm(vc-vr,2,2),err,blendErr,D.currentActive,D.cbfSuccess,D.rawOutOfBox,'VariableNames',{'time','phase','gate','blocked','partial','resumeUsed','actualVelocityError','commandVelocityError','demandError','blendError','currentActive','cbfSuccess','rawOut'});writetable(T,fullfile(folder,'RESUME_DETAIL_218.csv'));
S=table(sum(use),sum(use&D.currentActive==1),sum(use&D.cbfSuccess==0),sum(use&D.rawOutOfBox==1),max([0;err(use)]),max([0;blendErr(use)]),'VariableNames',{'resumeCycles','resumeInterventionCycles','resumeFailures','resumeRawOut','maxDemandError','maxBlendError'});writetable(S,fullfile(folder,'RESUME_SUMMARY_218.csv'));
end

function ok=referencePair218(bundle,sections)
% Common prefix is valid even if a physical limit stopped either flight.
f1=dir(fullfile(bundle,sections{1},'**','JETS.mat'));f2=dir(fullfile(bundle,sections{2},'**','JETS.mat'));m=0;err=NaN;N1=0;N2=0;ok=false;
if numel(f1)==1&&numel(f2)==1
 a=load(fullfile(f1.folder,f1.name),'B');b=load(fullfile(f2.folder,f2.name),'B');N1=size(a.B,1);N2=size(b.B,1);m=min(N1,N2);
 if m>0,err=max(abs(a.B(1:m,:)-b.B(1:m,:)),[],'all');ok=isfinite(err)&&err<=1e-10;end
end
writetable(table(N1,N2,m,err,ok,'VariableNames',{'firstSamples','secondSamples','matchedPrefixSamples','originalJetMaxDifference','prefixMatches'}),fullfile(bundle,'REFERENCE_PARITY_218.csv'));
end


function dampingSelftest219(folder)
% Algebra of legacy open-gate blocked CARRY (no partial); not a plant proof.
rng(219,'twister');N=1000;R=zeros(N,6);o=directionOptions158();
for k=1:N
 v=randn(3,1);vr=randn(3,1)*10^(-3+3*rand);e=v-vr;[n,w]=localDirection(vr,o);
 K=o.crossDamping*eye(3)+(.5-o.crossDamping)*w*(n*n.');
 d=-.5*w*n*dot(n,e)-o.crossDamping*(e-w*n*dot(n,e));
 err=norm(d+K*e);lo=min(eig(K));hi=max(eig(K));
 assert(err<1e-12&&lo>=.25-1e-12&&hi<=.5+1e-12&&dot(e,d)<=1e-12,'REV219:DampingIdentity');
 R(k,:)=[norm(vr),w,err,lo,hi,dot(e,d)];
end
writetable(array2table(R,'VariableNames',{'refSpeed','weight','identityError','minEigenvalue','maxEigenvalue','errorDotDemand'}),fullfile(folder,'DAMPING_SELFTEST_219.csv'));
end

function dampingAudit219(folder,D,X,B,J,H,o)
if ~o.noGuide219,return;end
N=height(D);p=X(1:N,13:15);v=X(1:N,16:18);r=B(:,1:3);vr=B(:,5:7);e=v-vr;
phase=string(D.phase);corrected=phase~="NOMINAL";gate=D.prevGate==1&D.prevActive==0;
req=[D.desiredTrackingX,D.desiredTrackingY,D.desiredTrackingZ];eta=J(:,5:7)-v;
base=corrected&gate&D.returnGeometryBlocked==1&D.partialApplied==0;
expected=nan(N,3);err=nan(N,1);work=nan(N,1);
for k=find(base).'
 [n,w]=localDirection(vr(k,:).',o);ek=e(k,:).';K=o.crossDamping*eye(3)+(.5-o.crossDamping)*w*(n*n.');
 expected(k,:)=(-K*ek).';err(k)=norm(req(k,:)-expected(k,:));work(k)=dot(e(k,:),req(k,:));
end
anchor=zeros(N,3);anchor(2:end,:)=eta(1:end-1,:);prev=["NOMINAL";phase(1:end-1)];ix=prev=="NOMINAL";anchor(ix,:)=vr(ix,:)-v(ix,:);beta=-expm1(-H/.15);
expected=(1-beta)*anchor+beta*req;if isfield(o,'reset224')&&o.reset224,expected(corrected&D.prevActive==1&~ix,:)=0;end
filterError=vecnorm(eta-expected,2,2);positionError=vecnorm(J(:,1:3)-p,2,2);
assert(~any(D.detourWeight~=0),'REV219:UnexpectedGuide');
assert(~any(corrected&ix&D.prevActive~=1),'REV219:UnconfirmedTrigger');
assert(~any(base&(~isfinite(err)|err>1e-9|work>1e-9)),'REV219:DemandMismatch');
assert(~any(corrected&(~isfinite(filterError)|filterError>1e-9|positionError>1e-9)),'REV219:LocalJetMismatch');
assert(isequal(B(:,9:end),J(:,9:end)),'REV219:HigherJetChanged');
T=table(D.time,phase,gate,base,D.partialApplied,D.detourWeight,vecnorm(e,2,2),vecnorm(req,2,2),err,work,filterError,positionError,D.currentActive,D.cbfSuccess,D.rawOutOfBox,'VariableNames',{'time','phase','gate','blockedNoPartial','partial','guideWeight','velocityError','demandNorm','dampingIdentityError','velocityErrorDotDemand','filterError','positionAnchorError','currentActive','cbfSuccess','rawOut'});writetable(T,fullfile(folder,'DAMPING_DETAIL_219.csv'));
S=table(sum(base),sum(base&D.currentActive==1),sum(base&D.rawOutOfBox==1),sum(base&D.cbfSuccess==0),max([0;err(base)]),max([0;filterError(corrected)]),sum(D.detourWeight>0),'VariableNames',{'dampingCycles','dampingInterventions','dampingRawOut','dampingFailures','maxDampingError','maxFilterError','guideCycles'});writetable(S,fullfile(folder,'DAMPING_SUMMARY_219.csv'));
end

function ok=prefix219(bundle,sections)
% Compare the common D/F prefix BEFORE any guide in D. No dynamics rerun.
N1=0;N2=0;m=0;refErr=NaN;jetErr=NaN;stateErr=NaN;rawErr=NaN;guideCycles=NaN;ok=false;
a=dir(fullfile(bundle,sections{1},'**','JETS.mat'));b=dir(fullfile(bundle,sections{2},'**','JETS.mat'));
if numel(a)==1&&numel(b)==1
 U=load(fullfile(a.folder,a.name),'B','J');V=load(fullfile(b.folder,b.name),'B','J');
 A=readtable(fullfile(a.folder,'DETAIL.csv'));D=readtable(fullfile(b.folder,'DETAIL.csv'));
 N1=size(U.B,1);N2=size(V.B,1);m=min([N1,N2,height(A),height(D)]);
 if m>0
  guideCycles=sum(D.detourWeight(1:m)>0);first=find(D.detourWeight(1:m)>0,1);if ~isempty(first),m=first-1;end
  if m>0
   refErr=max(abs(U.B(1:m,:)-V.B(1:m,:)),[],'all');jetErr=max(abs(U.J(1:m,:)-V.J(1:m,:)),[],'all');
   vars={'pDx','pDy','pDz','roll','pitch','yaw','vDx','vDy','vDz','wX','wY','wZ','pLx','pLy','pLz','vLx','vLy','vLz','qLx','qLy','qLz','wLx','wLy','wLz'};
   stateErr=max(abs(A{1:m,vars}-D{1:m,vars}),[],'all');vars={'Traw','tauXraw','tauYraw','tauZraw'};rawErr=max(abs(A{1:m,vars}-D{1:m,vars}),[],'all');
   ok=m==640&&guideCycles==0&&all(isfinite([refErr,jetErr,stateErr,rawErr]))&&max([refErr,jetErr,stateErr,rawErr])<=1e-9;
  end
 end
end
writetable(table(N1,N2,m,guideCycles,refErr,jetErr,stateErr,rawErr,ok,'VariableNames',{'fSamples','dSamples','comparedSamples','dGuideCycles','originalJetError','modifiedJetError','stateError','rawInputError','prefixMatches'}),fullfile(bundle,'PREFIX_PARITY_219.csv'));
end


function diversity220(bundle,sections,routes,planes,windows)
% Offline only, measured pre-state samples, no extrapolation or dynamics.
% Terminal window uses existing stallTime, not a new control parameter.
H=.025;o=stallOptions162(directionOptions158(),H);W=o.stallSamples;
R=cell(0,28);
for k=1:numel(sections)
 f=dir(fullfile(bundle,sections{k},'**','DETAIL.csv'));
 if numel(f)~=1
  writeText152(fullfile(bundle,sections{k},'DIVERSITY_MISSING_220.txt'),'No unique DETAIL.csv; see section failure and summary.');continue;
 end
 D=readtable(fullfile(f.folder,f.name),'TextType','string');N=height(D);
 if N<1,continue;end
 assert(all(string(D.phase)=="NOMINAL" | string(D.phase)=="CARRY" | string(D.phase)=="RETURN"),'REV220:UnknownPhase');
 assert(~any(D.detourWeight~=0),'REV220:UnexpectedGuide');
 p=[D.pLx,D.pLy,D.pLz];r=[D.baseX,D.baseY,D.baseZ];v=[D.vLx,D.vLy,D.vLz];vr=[D.baseVx,D.baseVy,D.baseVz];
 e=p-r;last=max(1,N-W):N;span=D.time(end)-D.time(last(1));
 ap=sum(vecnorm(diff(p(last,:),1,1),2,2));rp=sum(vecnorm(diff(r(last,:),1,1),2,2));
 avel=NaN;if span>0,avel=ap/span;end
 gate=D.prevGate==1 & D.prevActive==0;block=D.returnGeometryBlocked==1;
 partial=D.partialApplied==1;moving=vecnorm(vr,2,2)>o.zeroDirectionSpeed;
 M=[D.partialMask1,D.partialMask2,D.partialMask3];
 % Projection of actual velocity error, descriptive, not a fixed-P proof.
 erate=sum((M.*e).*(v-vr),2);en=vecnorm(e,2,2);
 % Current-reference error in terminal pre-state window. Distinguish
 % current and final goal; SUMMARY contains exact last integrated goal error.
 dP=p(end,:)-p(last(1),:);dR=r(end,:)-r(last(1),:);
 stopRef=all(~moving(last));low=span>=o.stallTime-1e-9&&avel<=o.stallSpeed&&en(end)>.005;
 terminalFlag=low&&stopRef&&all(gate(last)&block(last))&&~any(D.currentActive(last)==1);
 T=readtable(fullfile(bundle,sections{k},'SUMMARY.csv'),'TextType','string');
 assert(height(T)==1,'REV220:UnexpectedSummary');
 % Direction coverage is measured on original jet; actual clearance and
 % intervention are independent. Nonzero vertical motion is not proof of bypass.
 R(end+1,:)={string(sections{k}),string(routes{k}),string(planes{k}),windows(k),N,string(T.stopReason(1)),string(T.referenceFinished(1)),string(T.finalPhase(1)),T.finalGoalError(1),T.firstSettledTime(1),sum(vr(:,3)>o.zeroDirectionSpeed),sum(vr(:,3)<-o.zeroDirectionSpeed),min(p(:,3)),max(p(:,3)),sum(D.currentActive==1),sum(D.cbfSuccess==0),sum(D.rawOutOfBox>0),sum(partial),sum(partial&erate<0),span,ap,rp,avel,en(end),sum(gate(last)&block(last)),sum(partial(last)),sum(D.currentActive(last)==1),terminalFlag}; %#ok<AGROW>
 A=table(D.time,string(D.phase),gate,block,partial,en,vr(:,3),v(:,3),erate,vecnorm(v,2,2),D.currentActive,'VariableNames',{'time','phase','gate','blocked','partial','currentPositionError','referenceVz','actualVz','selectedErrorDotActualVelocityError','actualSpeed','currentActive'});
 writetable(A(last,:),fullfile(f.folder,'TERMINAL_DETAIL_220.csv'));
 Q=table(dP(1),dP(2),dP(3),dR(1),dR(2),dR(3),norm((e(end,:)-e(last(1),:))-(dP-dR)),stopRef,low,terminalFlag,'VariableNames',{'actualDx','actualDy','actualDz','referenceDx','referenceDy','referenceDz','displacementIdentityError','stoppedReferenceWindow','lowMotionOffReferenceWindow','terminalBlockedQuietLowMotion'});
 writetable(Q,fullfile(f.folder,'TERMINAL_DISPLACEMENT_220.csv'));
end
writetable(cell2table(R,'VariableNames',{'section','route','plane','window','cycles','stopReason','referenceFinished','finalPhase','finalGoalError','settledTime','refUpSamples','refDownSamples','minActualLoadZ','maxActualLoadZ','interventions','cbfFailures','rawOut','partialCycles','partialActualDescentCycles','terminalWindowSeconds','terminalActualPath','terminalReferencePath','terminalMeanSpeed','terminalCurrentError','terminalGateBlockedSamples','terminalPartialSamples','terminalInterventionSamples','terminalBlockedQuietLowMotion'}),fullfile(bundle,'DIRECTION_DIVERSITY_220.csv'));
end


function ref=curveRoute221(kind,speed)
% Test reference only. s=R*theta; R bounds ||dP/dtheta||. It is a
% reference parameter scale, NOT a physical input or velocity constraint.
% Same original C6 time law, analytic spatial jets, Bell composition.
switch kind
 case {'ELLIPSE221','VCIRCLE_YZ221','VCIRCLE_XZ221','VELLIPSE_YZ221'},R=8;
 case 'SADDLE221',R=sqrt(64+9);
 case 'HELIX221',R=hypot(8,3/(2*pi));
 case 'FIGURE8221',R=hypot(12,8);
 case 'COMPOUND221',R=sqrt(12^2+8^2+2.4^2);
 otherwise,error('REV221:UnknownCurve','%s',kind);
end
L=2*pi*R;ramp=12;[~,T]=wp_progress_law(0,L,speed,ramp,false);
ref=struct('evaluate',@evalTime,'evaluateWarped',@evalWarped,'order',6,'duration',T,'curveType',kind);
 function xd=evalTime(t)
  sd=wp_progress_law(t,L,speed,ramp,false);xd=wp_pack_reference(curveSpatial221(kind,sd(1)/R,R),sd,0);
 end
 function xd=evalWarped(t,tauDer)
  sd=wp_compose_scalar(wp_progress_law(t,L,speed,ramp,false),tauDer);xd=wp_pack_reference(curveSpatial221(kind,sd(1)/R,R),sd,0);
 end
end

function P=curveSpatial221(kind,th,R)
% Exact derivative of constant + harmonic terms + linear pitch, 0..6.
% Vertical circle/ellipse: rotate the horizontal harmonic axes into a
% vertical plane, translate to z=23. Identical scalar time law; no online use.
if any(strcmp(kind,{'VCIRCLE_YZ221','VCIRCLE_XZ221','VELLIPSE_YZ221'}))
 Z=8;if strcmp(kind,'VELLIPSE_YZ221'),Z=6;end
 P=zeros(3,7);axis=2;if strcmp(kind,'VCIRCLE_XZ221'),axis=1;end
 P(axis,1)=-8*cos(th);P(3,1)=23+Z*sin(th);
 for j=1:6,P(axis,j+1)=-8*cos(th+j*pi/2)/R^j;P(3,j+1)=Z*sin(th+j*pi/2)/R^j;end
 return;
end
A=8;freq=1;zA=0;zf=1;pitch=0;
switch kind
 case 'ELLIPSE221',A=6;
 case 'SADDLE221',zA=1.5;zf=2;
 case 'HELIX221',pitch=3/(2*pi);
 case 'FIGURE8221',A=6;freq=2;
 case 'COMPOUND221',A=6;freq=2;zA=.8;zf=3;
end
P=zeros(3,7);P(:,1)=[A*sin(freq*th);15-8*cos(th);3+zA*(1-cos(zf*th))+pitch*th];
for j=1:6
 P(:,j+1)=[A*freq^j*sin(freq*th+j*pi/2);-8*cos(th+j*pi/2);-zA*zf^j*cos(zf*th+j*pi/2)]/R^j;
end
P(3,2)=P(3,2)+pitch/R;
end

function curveSelftest221(folder)
% Run after dependency paths are available (top-level may not have them).
% Pure spatial test independent of external MATLAB project paths.
kinds={'ELLIPSE221','SADDLE221','HELIX221','FIGURE8221','COMPOUND221'};Rs=[8,sqrt(73),hypot(8,3/(2*pi)),hypot(12,8),sqrt(12^2+8^2+2.4^2)];
R=zeros(numel(kinds),4);d=1e-5;
for k=1:numel(kinds)
 E=0;V=0;F=0;rr=Rs(k);
 for th=linspace(0,2*pi,241)
  P=curveSpatial221(kinds{k},th,rr);lo=curveSpatial221(kinds{k},th-d,rr);hi=curveSpatial221(kinds{k},th+d,rr);
  E=max(E,max(abs((hi(:,1:6)-lo(:,1:6))/(2*d*rr)-P(:,2:7)),[],'all'));V=max(V,norm(P(:,2)));F=max(F,max(abs(P),[],'all'));
 end
 assert(E<1e-8&&V<=1+1e-12&&isfinite(F),'REV221:SpatialJet');
 a=curveSpatial221(kinds{k},0,rr);b=curveSpatial221(kinds{k},2*pi,rr);goal=[0;7;3];if strcmp(kinds{k},'HELIX221'),goal(3)=6;end
 endpoint=max(norm(a(:,1)-[0;7;3]),norm(b(:,1)-goal));assert(endpoint<1e-10,'REV221:Endpoint');R(k,:)=[rr,E,V,endpoint];
end
T=array2table(R,'VariableNames',{'parameterScale','maxSpatialFiniteDiffError','maxSpatialSpeedRatio','endpointError'});T.kind=string(kinds(:));writetable(T,fullfile(folder,'CURVE_SPATIAL_SELFTEST_221.csv'));
end

function curvePairAudit221(bundle,sections)
% Compare exactly the same original 0..6 jet on the observed common prefix.
% A stopped/missing flight is NOT an equivalent successful result.
R=cell(numel(sections)/2,12);
for k=1:2:numel(sections)
 a=sections{k};b=sections{k+1};f1=dir(fullfile(bundle,a,'**','JETS.mat'));f2=dir(fullfile(bundle,b,'**','JETS.mat'));
 N1=0;N2=0;m=0;err=NaN;ok=false;raw1=NaN;raw2=NaN;fail1=NaN;fail2=NaN;int1=NaN;int2=NaN;
 if numel(f1)==1&&numel(f2)==1
  A=load(fullfile(f1.folder,f1.name),'B');B=load(fullfile(f2.folder,f2.name),'B');N1=size(A.B,1);N2=size(B.B,1);m=min(N1,N2);
  if m>0,err=max(abs(A.B(1:m,:)-B.B(1:m,:)),[],'all');ok=isfinite(err)&&err<=1e-10;end
 end
 if isfile(fullfile(bundle,a,'SUMMARY.csv')),T=readtable(fullfile(bundle,a,'SUMMARY.csv'),'TextType','string');raw1=T.rawOut(1);fail1=T.cbfFailure(1);int1=T.interventions(1);end
 if isfile(fullfile(bundle,b,'SUMMARY.csv')),T=readtable(fullfile(bundle,b,'SUMMARY.csv'),'TextType','string');raw2=T.rawOut(1);fail2=T.cbfFailure(1);int2=T.interventions(1);end
 R((k+1)/2,:)={string(a),string(b),N1,N2,m,err,ok,raw1,raw2,fail1,fail2,int2-int1};
end
writetable(cell2table(R,'VariableNames',{'clearSection','obstacleSection','clearSamples','obstacleSamples','commonPrefixSamples','maxOriginalJetDifference','prefixParity','clearRawOut','obstacleRawOut','clearCBFFail','obstacleCBFFail','additionalInterventionCycles'}),fullfile(bundle,'CURVE_PAIR_PARITY_221.csv'));
end

function verticalSelftest222(folder)
kinds={'VCIRCLE_YZ221','VCIRCLE_XZ221','VELLIPSE_YZ221'};A=zeros(3,5);d=1e-5;
for k=1:3
 err=0;sp=0;lo=inf;hi=-inf;
 for t=linspace(0,2*pi,241)
  P=curveSpatial221(kinds{k},t,8);P0=curveSpatial221(kinds{k},t-d,8);P1=curveSpatial221(kinds{k},t+d,8);
  err=max(err,max(abs((P1(:,1:6)-P0(:,1:6))/(16*d)-P(:,2:7)),[],'all'));sp=max(sp,norm(P(:,2)));lo=min(lo,P(3,1));hi=max(hi,P(3,1));
 end
 a=curveSpatial221(kinds{k},0,8);b=curveSpatial221(kinds{k},2*pi,8);goal=[0;-8;23];if k==2,goal=[-8;0;23];end
 e=max(norm(a(:,1)-goal),norm(b(:,1)-goal));assert(err<1e-8&&sp<=1+1e-12&&e<1e-10,'REV222:VerticalJet');A(k,:)=[err,sp,lo,hi,e];
end
T=array2table(A,'VariableNames',{'spatialError','speedRatio','minVehicleRefZ','maxVehicleRefZ','endpointError'});T.kind=string(kinds(:));writetable(T,fullfile(folder,'VERTICAL_SELFTEST_222.csv'));
end

function dwellSelftest222(folder)
% Test actual command function. No new dwell or gain: existing 16 samples.
o=stallOptions162(directionOptions158(),.025);o.phase200=true;o.dwell222=true;o.track211=true;
s=phaseInit151();s.mode=1;ep=[1;0;0];ev=zeros(3,1);n=[0;1;0];w=1;b=-expm1(-.025/.15);q=emptyPartial164();A=zeros(o.quietSamples+2,4);
for k=1:o.quietSamples+2
 gate=k<=o.quietSamples;[~,s,~,ve]=generalCore(s,~gate,gate,gate,ep,ev,n,w,b,o,zeros(3,1),0,q);
 A(k,:)=[k,s.mode,s.returnAuthority174,norm(ve)];
 if k<o.quietSamples,assert(s.mode==1&&s.returnAuthority174==0&&norm(ve)==0,'REV222:PrematureReturn');elseif k==o.quietSamples,assert(s.mode==2&&abs(s.returnAuthority174-b)<1e-12,'REV222:ReturnStart');else,assert(s.mode==1&&s.returnAuthority174==0,'REV222:GateLoss');end
end
writetable(array2table(A,'VariableNames',{'sample','mode','authority','demandNorm'}),fullfile(folder,'DWELL_SELFTEST_222.csv'));
end

function pairAndRepeat222(bundle,sections,methods,windows)
% Actual resets and physical identity events remain distinct. Evidence is
% nominal-row attribution, NOT a proof of cause. SINGLE_A/E have exactly
% one scene obstacle; missing evidence is kept unresolved.
R=cell(0,16);P=cell(0,7);pairs=[4 5;6 7;8 9;10 11;12 13];
for k=1:numel(sections)
 f=dir(fullfile(bundle,sections{k},'**','DETAIL.csv'));g=dir(fullfile(bundle,sections{k},'**','RETURN_INTERRUPTION_IDENTITY_202.csv'));e=dir(fullfile(bundle,sections{k},'**','INTERVENTION_EVENTS_202.csv'));
 if numel(f)~=1||numel(g)~=1||numel(e)~=1,continue;end
 D=readtable(fullfile(f.folder,f.name),'TextType','string');I=readtable(fullfile(g.folder,g.name),'TextType','string');E=readtable(fullfile(e.folder,e.name),'TextType','string');
 same=I.interruptionClass=="SAME_SET";ret=I.phase=="RETURN";carry=I.phase=="CARRY";early=string(D.phase)=="CARRY"&D.returnAuthority174>0;
 if strcmp(methods{k},'MOTION_DWELL222'),assert(~any(early),'REV222:PrematureAuthority');end
 % Include partial-return use before each physical burst, not just authority resets.
 prev=nan(height(E),1);part=prev;auth=prev;phase=strings(height(E),1);
 for j=1:height(E),ix=find(abs(D.time-E.time(j))<1e-9,1);if isempty(ix),continue;end;prev(j)=D.prevActive(ix);part(j)=D.partialApplied(ix);auth(j)=D.returnAuthority174(ix);phase(j)=string(D.phase(ix));end
 E.prevActive222=prev;E.partialApplied222=part;E.authority222=auth;E.issuedPhase222=phase;writetable(E,fullfile(f.folder,'REINTERVENTION_DETAIL_222.csv'));
 S=readtable(fullfile(bundle,sections{k},'SUMMARY.csv'),'TextType','string');
 R(end+1,:)={string(sections{k}),string(methods{k}),height(D),sum(early),sum(same&carry),sum(same&ret),sum(I.interruptionClass=="DIFFERENT_ONLY"),sum(I.interruptionClass=="OVERLAP_MIXED"),sum(I.interruptionClass=="NO_PHYSICAL_INTERVENTION"),sum(I.interruptionClass=="UNRESOLVED_OR_PARTIAL"|startsWith(I.interruptionClass,"IDENTITY_GAP_")),sum(E.relation=="SAME_SET"&E.prevActive222==0),sum(E.relation=="SAME_SET"&E.prevActive222==0&E.partialApplied222==1),S.finalGoalError(1),string(S.finalPhase(1)),S.cbfFailure(1),S.rawOut(1)};
end
for i=1:size(pairs,1)
 a=pairs(i,1);b=pairs(i,2);f1=dir(fullfile(bundle,sections{a},'**','JETS.mat'));f2=dir(fullfile(bundle,sections{b},'**','JETS.mat'));m=0;err=NaN;complete=false;ok=false;
 if numel(f1)==1&&numel(f2)==1,L=load(fullfile(f1.folder,f1.name),'B');Q=load(fullfile(f2.folder,f2.name),'B');m=min(size(L.B,1),size(Q.B,1));complete=size(L.B,1)==round(windows(a)/.025)&&size(Q.B,1)==round(windows(b)/.025);if m>0,err=max(abs(L.B(1:m,:)-Q.B(1:m,:)),[],'all');ok=err<=1e-10;end,end
 P(end+1,:)={string(sections{a}),string(sections{b}),m,err,ok,complete,ok&&complete};
end
writetable(cell2table(R,'VariableNames',{'section','method','cycles','carryWithAuthority','sameCarryResets','sameReturnAborts','differentResets','mixedResets','geometryResets','unknownResets','sameNewBursts','sameNewBurstsWithPartial','finalGoalError','finalPhase','cbfFailure','rawOut'}),fullfile(bundle,'REINTERVENTION_SUMMARY_222.csv'));
writetable(cell2table(P,'VariableNames',{'sectionA','sectionB','commonSamples','maxOriginalJetDiff','prefixParity','complete','fullParity'}),fullfile(bundle,'PAIR_PARITY_222.csv'));
end


function d=pointCylinder223(P,o)
% Signed Euclidean distance of POINT to solid finite circular cylinder.
% R and height convention identical to geometry152. Not finite load radius.
A=(P-o.position)*o.R;
u=vecnorm(A(:,1:2),2,2)-o.params.radius;
v=abs(A(:,3))-o.params.height/2;
d=hypot(max(u,0),max(v,0))+min(max(u,v),0);
end

function swingSelftest223(folder)
o=struct('position',[0 0 0],'R',eye(3),'params',struct('radius',2,'height',6));
p=[0 0 0;3 0 0;0 0 5;3 0 5;2 0 3];
expected=[-2;1;2;sqrt(5);0];actual=pointCylinder223(p,o);
assert(max(abs(actual-expected))<1e-12,'REV223:CylinderDistance');
% Two paths through endpoint combinations; symmetric additive attribution.
a=[4 0 0];b=[3 0 0];r=[0 0 -1];s=[-.5 0 -1];
d00=pointCylinder223(a+r,o);d10=pointCylinder223(b+r,o);d01=pointCylinder223(a+s,o);d11=pointCylinder223(b+s,o);
translation=.5*((d10-d00)+(d11-d01));swing=.5*((d01-d00)+(d11-d10));
assert(abs(translation+ swing-(d11-d00))<1e-12&&abs(translation+1)<1e-12&&abs(swing+.5)<1e-12,'REV223:Decomposition');
writetable(table(actual,expected),fullfile(folder,'SWING_SELFTEST_223.csv'));
end

function swingAudit223(D,X,world,folder,H)
% Completed intervals only. No extra HLC, QP or plant calls.
n=height(D);assert(size(X,1)==n+1,'REV223:StateLength');
a=X(1:n,1:3);b=X(2:end,1:3);
r=X(1:n,13:15)-a;s=X(2:end,13:15)-b;
vrel=X(:,16:18)-X(:,7:9);
omega=vecnorm(X(:,22:24),2,2);
phase=string(D.phase);
K=D(:,{'time','phase','reason','prevActive','currentActive','currentGate','cbfSuccess','cbfStatus','rawOutOfBox','returnAllowed','returnGeometryBlocked','returnAuthority174','partialApplied','minObstacleH','minObstacleStage','Traw','T0','Tdot0','nu','Tend','peakDeltaT','peakDeltaTauX','peakDeltaTauY','peakDeltaTauZ','tauXraw','tauYraw','tauZraw','tauX','tauY','tauZ','bodyTiltDeg','cableTiltDeg','targetVx','targetVy','targetVz','baseVx','baseVy','baseVz','pLx','pLy','pLz','vLx','vLy','vLz'});
K.relativeX=r(:,1);K.relativeY=r(:,2);K.relativeZ=r(:,3);
K.relativeVx=vrel(1:n,1);K.relativeVy=vrel(1:n,2);K.relativeVz=vrel(1:n,3);
K.relativeStepM=vecnorm(s-r,2,2);K.cableOmega=omega(1:n);K.nextCableOmega=omega(2:end);
K.nextCableTiltDeg=acosd(max(-1,min(1,-X(2:end,21)./max(vecnorm(X(2:end,19:21),2,2),realmin))));
K.deltaTauNorm=vecnorm([D.tauX-D.tauXraw,D.tauY-D.tauYraw,D.tauZ-D.tauZraw],2,2);
writetable(K,fullfile(folder,'SWING_TIME_223.csv'));
P=table;R=cell(0,13);
for j=1:numel(world.objects)
 o=world.objects(j);assert(strcmp(o.type,'cylinder'),'REV223:CylinderOnly');
 d00=pointCylinder223(a+r,o);d10=pointCylinder223(b+r,o);d01=pointCylinder223(a+s,o);d11=pointCylinder223(b+s,o);
 delta=d11-d00;translation=.5*((d10-d00)+(d11-d01));swing=.5*((d01-d00)+(d11-d10));
 err=translation+swing-delta;tol=128*eps(max(1,max(abs([d00,d10,d01,d11]),[],2)));
 assert(all(abs(err)<=tol),'REV223:DecompositionResidual');
 % Negative swing contribution means relative load movement reduces point
 % gap for this fixed obstacle. This is a symmetric endpoint decomposition,
 % not a unique physical work/causality decomposition or a safety bound.
 Q=table(D.time,repmat(string(o.name),n,1),phase,D.currentActive,D.prevActive,D.cbfSuccess,d00,d11,delta,translation,swing,err,omega(1:n),omega(2:end),'VariableNames',{'time','obstacle','phase','currentActive','prevActive','cbfSuccess','gapStartM','gapEndM','deltaGapM','bodyTranslationM','relativeSwingM','identityErrorM','cableOmega','nextCableOmega'});
 if isempty(P),P=Q;else,P=[P;Q];end %#ok<AGROW>
 for ph=["ALL","NOMINAL","CARRY","RETURN"]
  for active=[-1 0 1]
   mask=true(n,1);if ph~="ALL",mask=phase==ph;end;if active>=0,mask=mask&D.currentActive==active;end
   if ~any(mask),continue;end
   R(end+1,:)={string(o.name),ph,active,sum(mask),min([d00(mask);d11(mask)]),sum(max(-delta(mask),0)),sum(max(-swing(mask),0)),sum(max(swing(mask),0)),sum(abs(swing(mask))),sum(swing(mask)),sum(translation(mask)),sqrt(mean(omega(find(mask)).^2)),max(abs(err(mask)))}; %#ok<AGROW>
  end
 end
end
if ~isempty(P),writetable(P,fullfile(folder,'SWING_OBSTACLE_223.csv'));end
writetable(cell2table(R,'VariableNames',{'obstacle','phase','active','cycles','minPointGapM','totalGapApproachM','relativeApproachM','relativeRetreatM','relativeVariationM','netRelativeM','netTranslationM','omegaRMS','maxIdentityErrorM'}),fullfile(folder,'SWING_OBSTACLE_SUMMARY_223.csv'));
S=cell(0,12);
for ph=["ALL","NOMINAL","CARRY","RETURN"]
 for active=[-1 0 1]
  mask=true(n,1);if ph~="ALL",mask=phase==ph;end;if active>=0,mask=mask&D.currentActive==active;end
  if ~any(mask),continue;end
  S(end+1,:)={ph,active,sum(mask),max(D.cableTiltDeg(mask)),sqrt(mean(omega(find(mask)).^2)),max(omega(find(mask))),sqrt(mean(vecnorm(vrel(find(mask),:),2,2).^2)),sum(K.relativeStepM(mask)),max(K.deltaTauNorm(mask)),sum(D.rawOutOfBox(mask)),sum(~logical(D.cbfSuccess(mask))),sum(D.minObstacleH(mask)<0)}; %#ok<AGROW>
 end
end
writetable(cell2table(S,'VariableNames',{'phase','active','cycles','maxCableTiltDeg','omegaRMS','maxOmega','relativeVelocityRMS','relativePathM','maxRawAppliedTauDiff','rawOut','cbfFailure','negativeObstacleH'}),fullfile(folder,'SWING_PHASE_SUMMARY_223.csv'));
end

function pairedSwing223(bundle,sections)
% Same original route comparison; stopped traces use a common prefix.
pairs=reshape(1:numel(sections),2,[]).';
R=cell(0,15);
for k=1:size(pairs,1)
 a=sections{pairs(k,1)};b=sections{pairs(k,2)};
 f=dir(fullfile(bundle,a,'**','DETAIL.csv'));g=dir(fullfile(bundle,b,'**','DETAIL.csv'));
 j=dir(fullfile(bundle,a,'**','JETS.mat'));l=dir(fullfile(bundle,b,'**','JETS.mat'));
 assert(numel(f)==1&&numel(g)==1&&numel(j)==1&&numel(l)==1,'REV223:MissingPair');
 A=readtable(fullfile(f.folder,f.name),'TextType','string');B=readtable(fullfile(g.folder,g.name),'TextType','string');
 J=load(fullfile(j.folder,j.name),'B','J');L=load(fullfile(l.folder,l.name),'B','J');
 n=min([height(A),height(B),size(J.B,1),size(L.B,1)]);assert(n>0,'REV223:EmptyPair');
 A=A(1:n,:);B=B(1:n,:);
 assert(max(abs(A.time-B.time))<1e-10,'REV223:TimeParity');
 e=max(abs(J.B(1:n,:)-L.B(1:n,:)),[],'all');
 ij=find(max(abs(J.J(1:n,:)-L.J(1:n,:)),[],2)>1e-9,1);
 cols={'Traw','tauXraw','tauYraw','tauZraw'};
 ir=find(max(abs(A{:,cols}-B{:,cols}),[],2)>1e-9,1);
 cols={'pDx','pDy','pDz','roll','pitch','yaw','vDx','vDy','vDz','wX','wY','wZ','pLx','pLy','pLz','vLx','vLy','vLz','qLx','qLy','qLz','wLx','wLy','wLz'};
 ix=find(max(abs(A{:,cols}-B{:,cols}),[],2)>1e-9,1);
 tj=NaN;tr=NaN;tx=NaN;if ~isempty(ij),tj=A.time(ij);end;if ~isempty(ir),tr=A.time(ir);end;if ~isempty(ix),tx=A.time(ix);end
 oa=sqrt(mean(sum(A{:,{'wLx','wLy','wLz'}}.^2,2)));ob=sqrt(mean(sum(B{:,{'wLx','wLy','wLz'}}.^2,2)));
 R(end+1,:)={string(a),string(b),n,e,e<=1e-10,tj,tr,tx,max(A.cableTiltDeg),max(B.cableTiltDeg),oa,ob,sum(A.currentActive),sum(B.currentActive),A.time(end)}; %#ok<AGROW>
end
writetable(cell2table(R,'VariableNames',{'sectionA','sectionB','commonCycles','originalJetError','prefixParity','firstIssuedDifference','firstRawDifference','firstStateDifference','cableMaxA','cableMaxB','omegaRmsA','omegaRmsB','activeA','activeB','lastCommonTime'}),fullfile(bundle,'SWING_PAIR_PARITY_223.csv'));
assert(all(cell2mat(R(:,5))),'REV223:OriginalReferenceMismatch');
end


function resetSelftest224(folder)
% F and H share every branch except the confirmed-intervention residual reset.
o=directionOptions158();o.track211=true;o.phase200=true;
H=.025;beta=-expm1(-H/.15);ep=[.8;-.4;.3];ev=[.2;-.7;.1];n=[1;0;0];w=1;
F=o;F.reset224=false;G=o;G.reset224=true;
s=phaseInit151();s.mode=1;s.trackingError(:,2)=[.05;.3;-.07];s.returnAuthority174=.2;
[c,a,~,v]=generalCore(s,true,false,false,ep,ev,n,w,beta,F,zeros(3,1),0,emptyPartial164());
[d,b,~,u]=generalCore(s,true,false,false,ep,ev,n,w,beta,G,zeros(3,1),0,emptyPartial164());
r=false(6,1);
r(1)=norm(c(:,2)-ev-(1-beta)*s.trackingError(:,2))<1e-12&&norm(v)==0;
r(2)=norm(d(:,2)-ev)<1e-12&&norm(b.trackingError(:,2))==0&&norm(u)==0;
r(3)=a.mode==1&&b.mode==1&&a.returnAuthority174==0&&b.returnAuthority174==0;
s0=phaseInit151();[c,a]=generalCore(s0,true,false,false,ep,ev,n,w,beta,F,zeros(3,1),0,emptyPartial164());[d,b]=generalCore(s0,true,false,false,ep,ev,n,w,beta,G,zeros(3,1),0,emptyPartial164());r(4)=isequaln(c,d)&&isequaln(a,b);
[c,a]=generalCore(s,false,false,false,ep,ev,n,w,beta,F,zeros(3,1),0,emptyPartial164());[d,b]=generalCore(s,false,false,false,ep,ev,n,w,beta,G,zeros(3,1),0,emptyPartial164());r(5)=isequaln(c,d)&&isequaln(a,b);
[c,a]=generalCore(s,false,true,true,ep,ev,n,w,beta,F,zeros(3,1),0,emptyPartial164());[d,b]=generalCore(s,false,true,true,ep,ev,n,w,beta,G,zeros(3,1),0,emptyPartial164());r(6)=isequaln(c,d)&&isequaln(a,b);
writetable(table(["F_decay";"H_reset";"return_closed";"same_first_onset";"same_no_active";"same_open_gate"],r,'VariableNames',{'test','passed'}),fullfile(folder,'RESET_SELFTEST_224.csv'));
assert(all(r),'REV224:ResetSelftest');
end

function failureSelftest224(folder)
% Actual archived physical packet/event functions, synthetic committed
% bounded input fixtures. Neither a new solver nor a real failure replay.
H=.025;cfg=struct('inputProfileKind','ZOH','cbfEnabled',true);
cr=struct('tmp',[8;0;0;0],'input',[8;0;0;0],'physicalApplicationCommitted',true,'cbf',struct('success',false));
names=["ZOH_FAIL_SAME";"ZOH_FAIL_DIFFERENT";"ZOH_NOT_COMMITTED";"QUAD_FAIL_SAME";"QUAD_FAIL_DIFFERENT";"QUAD_RATE_RESET";"QUAD_SUCCESS_SAME"];
want=[1 0 0;1 1 0;0 0 0;1 0 0;1 1 0;0 0 0;1 0 1];
actual=false(7,3);status=strings(7,1);
for j=1:7
 a=cr;c=cfg;
 if j==2,a.input(2)=.1;end
 if j==3,a.physicalApplicationCommitted=false;end
 if j>=4
  c.inputProfileKind='QUADRATIC_THRUST';c.paperTorqueBounds=[-1 1;-1 1;-1 1];
  a.cbf.paperAdmissibleNuAfterViability=[-100;100];a.cbf.paperNominalNuRaw=0;
  nu=0;if j==5,nu=2;end
  a.cbf.paperHold=struct('active',true,'T0',8,'q0',.1,'nu',nu,'Tend',8+H*.1+.5*H^2*nu,'qEnd',.1+H*nu,'dt',H);
  if j==6,a.cbf.paperActuatorFallbackRateReset=true;end
  if j==7,a.cbf.success=true;a.cbf.appliedWithoutCertificate=false;a.cbf.nominalFeasible=true;a.cbf.maxViolation=0;a.cbf.stageValues=0;end
 end
 p=CBF_TRAJ_PHYSICAL_PACKET(a,H,c);d=CBF_TRAJ_PHYSICAL_EVENT(p);
 actual(j,:)=[d.valid,d.active,d.returnGate];status(j)=string(d.returnGateReason);
end
ok=all(actual==want,2);
writetable(table(names,actual(:,1),actual(:,2),actual(:,3),status,ok,'VariableNames',{'test','valid','active','returnGate','reason','passed'}),fullfile(folder,'FAILURE_PACKET_SELFTEST_224.csv'));
assert(all(ok),'REV224:FailurePacketContract');
end

function systemAudit224(D,X,world,folder,H,o)
% Whole system, all world axes. Pure post-flight diagnostic.
% Signed point-to-cylinder gaps for two centres are NOT protected-body/cable
% clearances. Preserve existing finite shape and CBF diagnostics unchanged.
N=height(D);assert(size(X,1)==N+1,'REV224:StateLength');
pD=X(:,1:3);pL=X(:,13:15);vD=X(:,7:9);vL=X(:,16:18);
phase=string(D.phase);prev=["NOMINAL";phase(1:end-1)];
active=D.prevActive==1;corrected=phase~="NOMINAL";
reset=false(N,1);if isfield(o,'reset224')&&o.reset224,reset=corrected&active&prev~="NOMINAL";end
eta=[D.targetVx,D.targetVy,D.targetVz]-vL(1:N,:);
assert(~any(reset&vecnorm(eta,2,2)>1e-9),'REV224:ResetIdentity');
assert(~any(D.cbfSuccess==0&D.currentGate==1),'REV224:FailureGateOpen');
ix=find(D.cbfSuccess==0);hasNext=ix<N;nextPhase=strings(numel(ix),1);nextGate=nan(numel(ix),1);nextAuthority=nextGate;nextPartial=nextGate;
ni=ix(hasNext)+1;nextPhase(hasNext)=phase(ni);nextGate(hasNext)=D.prevGate(ni);nextAuthority(hasNext)=D.returnAuthority174(ni);nextPartial(hasNext)=D.partialApplied(ni);
assert(~any(nextGate(hasNext)~=0|nextPhase(hasNext)=="RETURN"|nextAuthority(hasNext)~=0|nextPartial(hasNext)~=0),'REV224:FailureReturn');
Q=table(D.time(ix),D.cbfStatus(ix),phase(ix),D.currentValid(ix),D.currentActive(ix),D.currentGate(ix),hasNext,nextPhase,nextGate,nextAuthority,nextPartial,'VariableNames',{'time','status','phase','valid','active','gate','hasNext','nextPhase','nextPrevGate','nextReturnAuthority','nextPartial'});
writetable(Q,fullfile(folder,'QP_FAILURE_REFERENCE_224.csv'));
dpD=diff(pD,1,1);dpL=diff(pL,1,1);dvD=diff(vD,1,1);dvL=diff(vL,1,1);
K=table(D.time,phase,D.prevActive,D.currentActive,D.cbfSuccess,reset,vecnorm(eta,2,2),vecnorm(X(1:N,10:12),2,2),vecnorm(X(1:N,22:24),2,2),dpD(:,1),dpD(:,2),dpD(:,3),dpL(:,1),dpL(:,2),dpL(:,3),vecnorm(dvD,2,2),vecnorm(dvL,2,2),D.rawTorqueJump,D.appliedTorqueJump,'VariableNames',{'time','phase','prevActive','currentActive','cbfSuccess','resetApplied','issuedTrackingErrorNorm','bodyRateNorm','cableRateNorm','bodyDX','bodyDY','bodyDZ','loadDX','loadDY','loadDZ','bodyVelocityChange','loadVelocityChange','rawTorqueJump','appliedTorqueJump'});
writetable(K,fullfile(folder,'SYSTEM_MOTION_TIME_224.csv'));
R=cell(0,13);
for ph=["ALL","NOMINAL","CARRY","RETURN"]
 m=true(N,1);if ph~="ALL",m=phase==ph;end
 for act=[-1 0 1]
  use=m;if act>=0,use=use&D.currentActive==act;end;if ~any(use),continue;end
  for j=1:3
   a=dpD(use,j);b=dpL(use,j);upD=sum(max(a,0));dnD=sum(max(-a,0));upL=sum(max(b,0));dnL=sum(max(-b,0));
   R(end+1,:)={ph,act,j,sum(use),upD,dnD,min(upD,dnD),upL,dnL,min(upL,dnL),sum(abs(dvD(use,j))),sum(abs(dvL(use,j))),sum(reset&use)}; %#ok<AGROW>
  end
 end
end
writetable(cell2table(R,'VariableNames',{'phase','active','axis','cycles','bodyPositiveTravel','bodyNegativeTravel','bodyBalancedTravel','loadPositiveTravel','loadNegativeTravel','loadBalancedTravel','bodyVelocityTV','loadVelocityTV','resets'}),fullfile(folder,'SYSTEM_AXES_224.csv'));
R=cell(0,10);P=table;
for j=1:numel(world.objects)
 ob=world.objects(j);assert(strcmp(ob.type,'cylinder'),'REV224:CylinderOnly');
 a=pointCylinder223(pD,ob);b=pointCylinder223(pL,ob);g=[a,b,min(a,b)];dg=diff(g,1,1);
 Z=table(D.time,repmat(string(ob.name),N,1),phase,D.currentActive,D.cbfSuccess,g(1:N,1),g(2:end,1),g(1:N,2),g(2:end,2),g(1:N,3),g(2:end,3),'VariableNames',{'time','obstacle','phase','currentActive','cbfSuccess','bodyGapStart','bodyGapEnd','loadGapStart','loadGapEnd','minEndpointGapStart','minEndpointGapEnd'});
 if isempty(P),P=Z;else,P=[P;Z];end %#ok<AGROW>
 for ph=["ALL","NOMINAL","CARRY","RETURN"]
  m=true(N,1);if ph~="ALL",m=phase==ph;end
  for act=[-1 0 1]
   use=m;if act>=0,use=use&D.currentActive==act;end;if ~any(use),continue;end
   for c=1:3
    d=dg(use,c);pos=sum(max(d,0));neg=sum(max(-d,0));mn=min([g(find(use),c);g(find(use)+1,c)]);
    R(end+1,:)={string(ob.name),ph,act,c,sum(use),mn,neg,pos,min(neg,pos),sum(reset&use)}; %#ok<AGROW>
   end
  end
 end
end
if ~isempty(P),writetable(P,fullfile(folder,'SYSTEM_GAPS_TIME_224.csv'));end
writetable(cell2table(R,'VariableNames',{'obstacle','phase','active','component1Body2Load3MinEndpoint','cycles','minPointGap','approachM','retreatM','balancedTravelM','resets'}),fullfile(folder,'SYSTEM_GAPS_SUMMARY_224.csv'));
end

function pairedSystem224(bundle,sections)
% Same elapsed time after first issued difference, never compare longer
% successful trace against a short failed trace for oscillation metrics.
R=cell(0,15);
for k=1:2:numel(sections)
 D=cell(2,1);S=D;J=D;
 for j=1:2
  f=dir(fullfile(bundle,sections{k+j-1},'**','DETAIL.csv'));g=dir(fullfile(bundle,sections{k+j-1},'**','STATES.csv'));h=dir(fullfile(bundle,sections{k+j-1},'**','JETS.mat'));
  assert(numel(f)==1&&numel(g)==1&&numel(h)==1,'REV224:MissingPair');
  D{j}=readtable(fullfile(f.folder,f.name),'TextType','string');S{j}=readtable(fullfile(g.folder,g.name),'TextType','string');J{j}=load(fullfile(h.folder,h.name),'B','J');
 end
 n=min([height(D{1}),height(D{2}),size(J{1}.B,1),size(J{2}.B,1)]);
 assert(n>0&&max(abs(D{1}.time(1:n)-D{2}.time(1:n)))<1e-10,'REV224:TimeParity');
 assert(max(abs(J{1}.B(1:n,:)-J{2}.B(1:n,:)),[],'all')<1e-10,'REV224:BaseParity');
 i0=find(max(abs(J{1}.J(1:n,:)-J{2}.J(1:n,:)),[],2)>1e-9,1);different=~isempty(i0);if ~different,i0=1;end
 for j=1:2
  a=D{j}(i0:n,:);x=S{j}(i0:n+1,:);
  p=x{:,{'pDx','pDy','pDz'}};q=x{:,{'pLx','pLy','pLz'}};
  v=x{:,{'vDx','vDy','vDz'}};u=x{:,{'vLx','vLy','vLz'}};
  zD=diff(p(:,3));zL=diff(q(:,3));
  b=sqrt(mean(sum(a{:,{'wX','wY','wZ'}}.^2,2)));c=sqrt(mean(sum(a{:,{'wLx','wLy','wLz'}}.^2,2)));
  R(end+1,:)={string(sections{k+j-1}),different,a.time(1),a.time(end),height(a),b,c,sum(vecnorm(diff(v,1,1),2,2)),sum(vecnorm(diff(u,1,1),2,2)),min(sum(max(zD,0)),sum(max(-zD,0))),min(sum(max(zL,0)),sum(max(-zL,0))),sum(a.currentActive),sum(a.rawOutOfBox),sum(a.cbfSuccess==0),max(a.bodyTiltDeg)}; %#ok<AGROW>
 end
end
writetable(cell2table(R,'VariableNames',{'section','issuedDifference','start','end','cycles','bodyRateRMS','cableRateRMS','bodyVelocityTV','loadVelocityTV','bodyZBalancedTravel','loadZBalancedTravel','interventions','rawOut','failures','maxBodyTilt'}),fullfile(bundle,'SYSTEM_PAIR_224.csv'));
end


function d=partialChord225(v,o)
% A continuous geometric test segment, NOT a predicted plant displacement.
% Existing spatial and time scales: no new tuning or fixed future input.
sp=norm(v);scale=o.lookTimeCap;if sp>o.forwardLook/o.lookTimeCap,scale=o.forwardLook/sp;end;d=scale*v;
end

function partialSelftest225(folder)
o=stallOptions162(directionOptions158(),.025);o.smoothReturn=true;o.margin=0;
o.returnScale195=1;s=phaseInit151();s.mode=1;beta=-expm1(-.025/.15);
p=[0;0;2];pd=p+[0;0;2];z=zeros(3,1);Q=.1^2*eye(3);
[o.pairs188,o.ground188]=commonGeometry187(p,Q,[1.5;0;2],.2^2*eye(3),[],[]);o.normal188=[];
o.partial225=false;old=chooseGuarded169([],p,pd,[-2;0;0],z,z,z,0,0,o,s,beta);
o.partial225=true;blocked=chooseGuarded169([],p,pd,[-2;0;0],z,z,z,0,0,o,s,beta);
clear=chooseGuarded169([],p,pd,[0;-2;0],z,z,z,0,0,o,s,beta);
assert(old.applied&&~blocked.applied&&clear.applied&&clear.mask(2)==1,'REV225:StationaryProjection');
assert(norm(partialChord225(z,o))==0,'REV225:ZeroChord');
R=zeros(0,4);for sp=[0,1e-12,.001,.005,.04,.12,.5,2]
 v=sp*[1;2;3]/sqrt(14);d=partialChord225(v,o);want=min(o.forwardLook,o.lookTimeCap*sp);
 assert(abs(norm(d)-want)<1e-12&&norm(cross(v,d))<1e-12,'REV225:Chord');
 R(end+1,:)=[sp,norm(d),want,abs(norm(d)-want)]; %#ok<AGROW>
end
writetable(array2table(R,'VariableNames',{'candidateSpeed','chordLength','expectedLength','error'}),fullfile(folder,'PARTIAL_CHORD_SELFTEST_225.csv'));
writetable(table(old.applied,blocked.applied,clear.applied,'VariableNames',{'legacyCrossingSelected','candidateCrossingSelected','candidateClearSelected'}),fullfile(folder,'PARTIAL_STATIONARY_SELFTEST_225.csv'));
end

function lowSpeedAudit225(folder,D,X,B,J,H,o)
% Reference speed and actual load speed are separate. Post-flight only.
N=height(D);p=X(1:N,13:15);v=X(1:N,16:18);r=B(:,1:3);vr=B(:,5:7);vc=J(:,5:7);e=p-r;
refSpeed=vecnorm(vr,2,2);actualSpeed=vecnorm(v,2,2);phase=string(D.phase);corrected=phase~="NOMINAL";
gate=D.prevGate==1&D.prevActive==0;blocked=D.returnGeometryBlocked==1;partial=D.partialApplied==1;
E=e.*D{:,{ 'partialMask1','partialMask2','partialMask3'}};
cmdRate=sum(e.*(vc-vr),2);selectedRate=sum(E.*(vc-vr),2);actualRate=sum(e.*(v-vr),2);
exactGrowth=nan(N,1);if N>1,exactGrowth(1:N-1)=.5*diff(sum(e.^2,2));end
band=repmat("REF_MOVING",N,1);band(refSpeed<o.fullDirectionSpeed)="REF_TRANSITION";band(refSpeed<=o.zeroDirectionSpeed)="REF_STILL";
offgoal=vecnorm(e,2,2)>.005;slowActual=actualSpeed<=o.stallSpeed;
quietBlocked=corrected&gate&blocked&offgoal&slowActual&D.currentActive==0;
if o.noGuide219,assert(~any(D.detourWeight~=0),'REV225:UnexpectedGuide');end
if o.partial225,assert(~any(partial&(cmdRate>1e-9|selectedRate>1e-9)),'REV225:PartialCommandDescent');end
T=table(D.time,phase,band,refSpeed,actualSpeed,gate,blocked,partial,offgoal,slowActual,quietBlocked,vecnorm(e,2,2),cmdRate,selectedRate,actualRate,exactGrowth,D.currentActive,D.rawOutOfBox,D.cbfSuccess,'VariableNames',{'time','phase','band','referenceSpeed','actualSpeed','gate','blocked','partial','offGoal','slowActual','quietBlockedSlow','errorNorm','commandRate','selectedRate','actualRate','exactDeltaEnergy','currentIntervention','rawOut','cbfSuccess'});
writetable(T,fullfile(folder,'LOW_SPEED_DETAIL_225.csv'));
labels=["REF_STILL";"REF_TRANSITION";"REF_MOVING"];R=cell(3,13);
for j=1:3
 ix=corrected&band==labels(j);b=ix&gate&blocked;z=ix&quietBlocked;
 edges=diff([false;z;false]);longest=max([0;find(edges==-1)-find(edges==1)])*H;
 R(j,:)={labels(j),sum(ix),sum(ix&slowActual),sum(b),sum(b&partial),sum(b&~partial),sum(b&partial&selectedRate>=0),sum(ix&exactGrowth>1e-10),sum(ix&cmdRate<0&exactGrowth>1e-10),sum(z),longest,sum(ix&D.currentActive==1),sum(ix&D.rawOutOfBox==1)};
end
writetable(cell2table(R,'VariableNames',{'referenceBand','correctedCycles','actualSlowCycles','openBlockedCycles','partialCycles','noPartialCycles','selectedNonDescent','actualErrorGrowth','commandDescentActualGrowth','quietBlockedSlowCycles','longestQuietBlockedSlowSeconds','currentInterventions','rawOut'}),fullfile(folder,'LOW_SPEED_SUMMARY_225.csv'));
end


function slack=groundSlack226(hg,ng,d)
% Frozen-shape segment minimum, exact for the declared plane and geometry.
% Starting outside: no worsening of existing violation (not recovery proof).
% Starting inside: stay within the plane's safe halfspace over this segment.
slack=inf;if isempty(ng),return;end
slack=min(hg(:)+min(0,dot(ng(:),d(:)))-min(hg(:),0));
end

function groundSelftest226(folder)
% Independent direct evaluation of the same geometry along finite segments.
rngOld=rng;cl=onCleanup(@()rng(rngOld));rng(226,'twister'); %#ok<NASGU>
err=0;
for k=1:250
 n=randn(3,1);n=n/norm(n);h=randn(5,1);d=randn(3,1);
 samples=h+dot(n,d)*linspace(0,1,51)-min(h,0);
 err=max(err,abs(groundSlack226(h,n,d)-min(samples,[],'all')));
end
o=stallOptions162(directionOptions158(),.025);o.smoothReturn=true;o.margin=0;o.returnScale195=1;
n=[0;0;1];z=zeros(3,1);p=[0;0;.2];pd=p+[0;0;2];s=phaseInit151();s.mode=1;beta=-expm1(-.025/.15);
o.pairs188=struct([]);o.ground188=.05;o.normal188=n;o.partial225=false;
% Legacy stationary partial screen can fail to inspect the selected endpoint.
% J uses exact full selected vertical displacement, independent of speed.
o.floorGaps226=.05;o.floorNormal226=n;o.normal188=[];
veto=chooseGuarded169([],p,pd,[0;0;1],z,z,z,0,0,o,s,beta);
horizontal=chooseGuarded169([],p,pd,[1;0;0],z,z,z,0,0,o,s,beta);
up=chooseGuarded169([],p,pd,[0;0;-1],z,z,z,0,0,o,s,beta);
ok=[err<1e-12;groundSlack226(.05,n,[0;0;-.1])<0;groundSlack226(.05,n,[1;0;0])>=0; ...
 groundSlack226(-.05,n,[0;0;.2])>=0;groundSlack226(-.05,n,[0;0;-.1])<0; ...
 isinf(groundSlack226([],[],z));~veto.applied;horizontal.applied;up.applied];
writetable(table((1:numel(ok)).',ok,'VariableNames',{'fixture','pass'}),fullfile(folder,'GROUND_SELFTEST_226.csv'));
writetable(table(err,'VariableNames',{'maxSegmentIdentityError'}),fullfile(folder,'GROUND_SEGMENT_IDENTITY_226.csv'));
assert(all(ok),'REV226:GroundSelftest');
end

function groundAudit226(folder,D,X,B,J,H,o,goalLoad)
% Offline audit in both arms: common physical geometry, no CBF or HLC call.
% Distinguish actual state gap, frozen return geometry, and true target gap.
N=height(D);A=nan(N,7);p=X(1:N,13:15);pd=X(1:N,1:3);
assert(size(X,1)>=N&&size(B,1)==N&&size(J,1)==N,'REV226:AuditSize');
if isfield(o,'geometrySpec205')&&~isempty(o.geometrySpec205.groundNormal)
 spec=o.geometrySpec205;ng=spec.groundNormal;pg=spec.groundPoint;
 for k=1:N
  [C,Q]=worldShapes205(spec.groundDefinitions,p(k,:).',pd(k,:).');
  h=zeros(size(C,2),1);
  for j=1:size(C,2),h(j)=dot(ng,C(:,j)-pg)-supportMatrix194(Q(:,:,j),ng);end
  e=p(k,:).'-B(k,1:3).';mask=D{k,{'partialMask1','partialMask2','partialMask3'}}.';
  A(k,:)=[min(h),groundSlack226(h,ng,-e),groundSlack226(h,ng,-mask.*e), ...
     groundSlack226(h,ng,partialChord225(J(k,5:7).',o)), ...
     min(h)+dot(ng,-e),D.minGroundH(k),min(h)-D.minGroundH(k)];
 end
 [C,Q]=worldShapes205(spec.groundDefinitions,goalLoad(:),goalLoad(:)+[0;0;norm(pd(1,:)-p(1,:))]);
 goalGap=inf;for j=1:size(C,2),goalGap=min(goalGap,dot(ng,C(:,j)-pg)-supportMatrix194(Q(:,:,j),ng));end
else,goalGap=NaN;
end
full=D.returnAllowed==1&string(D.phase)~="NOMINAL";partial=D.partialApplied==1;active=D.currentActive==1;
T=[table(D.time,string(D.phase),full,partial,active,D.prevGate,D.groundVeto226,'VariableNames',{'time','phase','fullAllowed','partialApplied','currentActive','previousGate','groundVeto'}), ...
 array2table(A,'VariableNames',{'shapeGap','fullTranslationSlack','selectedTranslationSlack','issuedChordSlack','frozenFullEndpointGap','reportedGroundH','reportedGapDifference'})];
writetable(T,fullfile(folder,'GROUND_DETAIL_226.csv'));
finite=isfinite(A(:,7));parity=NaN;if any(finite),parity=max(abs(A(finite,7)));end
R=table(goalGap,minfinite152(A(:,1)),parity,sum(D.groundTest226==1),sum(D.groundVeto226==1), ...
 sum(full&A(:,2)< -1e-10),sum(partial&A(:,3)< -1e-10),sum((full|partial)&A(:,4)< -1e-10), ...
 H*sum(active&isfinite(A(:,1))&A(:,1)<.15), ...
 'VariableNames',{'verticalGoalGap','minShapeGap','maxReportedGapDifference','groundChecks','groundVetoes','fullTranslationNegative','partialTranslationNegative','returnIssuedChordNegative','interventionSecondsNearFloor'});
writetable(R,fullfile(folder,'GROUND_SUMMARY_226.csv'));
end


function transverseSelftest227(folder)
% Pure algebra: exact sampled cross-track energy split, including drift.
n=[0;1;0];P=eye(3)-n*n.';e=[2;4;-.4];dc=[-.1;.2;0];da=[.05;.15;.02];rho=P*(da-dc);u=P*dc;x=P*e;
actual=.5*(norm(x+P*da)^2-norm(x)^2);cmd=dot(x,u)+.5*dot(u,u);res=dot(x+u,rho)+.5*dot(rho,rho);
assert(abs(actual-cmd-res)<1e-12&&cmd<0&&actual>0,'REV227:EnergySplit');
writeText152(fullfile(folder,'TRANSVERSE_SELFTEST_227.txt'),sprintf('PASS: commanded %.16g, actual %.16g, residual %.16g, identity %.16g',cmd,actual,res,actual-cmd-res));
end

function transverseAudit227(folder,D,X,B,J,H,o,world,n)
% Fixed straight route transverse projector, including stopped reference.
% No closest-point path planner, no added online computation. b passed means
% all current enabled shape projections AND both centres beyond b support.
% This is a spatial ordering diagnostic, not continuous clearance or proof.
N=height(D);P=eye(3)-n*n.';p=X(1:N,13:15);pd=X(1:N,1:3);v=X(1:N,16:18);vr=B(:,5:7);vc=J(:,5:7);
e=(p-B(:,1:3))*P;ed=(pd-B(:,1:3))*P; % on vertical routes body nominal offset is along axis
% For horizontal/oblique lines, body reference is load reference + vertical cable.
L=norm(X(1,1:3)-X(1,13:15));ed=(pd-B(:,1:3)-repmat([0 0 L],N,1))*P;
cmdRate=sum(e.*((vc-vr)*P),2);actualRate=sum(e.*((v-vr)*P),2);trackRate=sum(e.*((v-vc)*P),2);
assert(max(abs(actualRate-cmdRate-trackRate))<1e-8,'REV227:RateSplit');
cmdDV=nan(N,1);actualDV=cmdDV;resDV=cmdDV;
if N>1
 a=1:N-1;dr=diff(B(:,1:3));u=(H*vc(a,:)-dr)*P;da=(diff(p)-dr)*P;rho=da-u;
 cmdDV(a)=sum(e(a,:).*u,2)+.5*sum(u.^2,2);actualDV(a)=.5*diff(sum(e.^2,2));resDV(a)=sum((e(a,:)+u).*rho,2)+.5*sum(rho.^2,2);
 assert(max(abs(actualDV(a)-cmdDV(a)-resDV(a)))<1e-8,'REV227:DiscreteSplit');
end
bEnd=NaN;bGap=nan(N,1);parts=world.baseParts;ib=find(strcmp({parts.obstacleName},'b'));
if ~isempty(ib)
 bEnd=-inf;for i=ib(:).',[c,Q]=dtPart178(parts(i),i);bEnd=max(bEnd,dot(n,c)+supportMatrix194(Q,n));end
 for k=1:N
  [C,Q]=worldShapes205(o.shapes186,p(k,:).',pd(k,:).');lo=min(dot(n,p(k,:).'),dot(n,pd(k,:).'));
  for j=1:size(C,2),lo=min(lo,dot(n,C(:,j))-supportMatrix194(Q(:,:,j),n));end
  bGap(k)=lo-bEnd;
 end
end
past=bGap>0;gate=D.prevGate==1&D.prevActive==0;quiet=gate&D.currentActive==0&D.cbfSuccess==1;corrected=string(D.phase)~="NOMINAL";
T=D(:,{'time','phase','prevActive','prevGate','currentActive','cbfSuccess','returnAllowed','returnGeometryBlocked','blockingObstacle','partialApplied','returnAuthority174','detourWeight','rawOutOfBox','peakDeltaT','peakDeltaTauX','peakDeltaTauY','peakDeltaTauZ'});
T.bodyCrossError=vecnorm(ed,2,2);T.loadCrossError=vecnorm(e,2,2);T.loadCrossX=e(:,1);T.loadCrossY=e(:,2);T.loadCrossZ=e(:,3);z=vc*P;T.commandCrossVx=z(:,1);T.commandCrossVy=z(:,2);T.commandCrossVz=z(:,3);z=v*P;T.actualCrossVx=z(:,1);T.actualCrossVy=z(:,2);T.actualCrossVz=z(:,3);T.cmdRate=cmdRate;T.actualRate=actualRate;T.trackingRate=trackRate;T.cmdDeltaV=cmdDV;T.actualDeltaV=actualDV;T.residualDeltaV=resDV;T.bRearProjection=repmat(bEnd,N,1);T.bProjectionGap=bGap;T.pastB=past;T.quiet=quiet;
writetable(T,fullfile(folder,'TRANSVERSE_DETAIL_227.csv'));
R=cell(0,12);
for k=1:4
 switch k,case 1,sel=true(N,1);label="ALL";case 2,sel=past;label="PAST_B";case 3,sel=past&quiet&corrected;label="PAST_B_QUIET_CORRECTED";otherwise,sel=quiet&corrected;label="QUIET_CORRECTED";end
 ix=find(sel);if isempty(ix),R(end+1,:)={label,0,NaN,NaN,NaN,NaN,NaN,0,0,0,0,0};continue;end
 R(end+1,:)={label,numel(ix),D.time(ix(1)),D.time(ix(end)),T.loadCrossError(ix(1)),max(T.loadCrossError(ix)),T.loadCrossError(ix(end)),sum(sel&cmdRate>1e-9),sum(sel&cmdRate<=1e-9&actualRate>1e-9),sum(sel&actualDV>1e-9),sum(sel&D.currentActive==1),sum(sel&D.returnGeometryBlocked==1)};
end
writetable(cell2table(R,'VariableNames',{'scope','cycles','firstTime','lastTime','firstCrossError','maxCrossError','lastCrossError','outwardCommandCycles','nonOutwardCommandOutwardActualCycles','exactGrowthCycles','interventionCycles','blockedCycles'}),fullfile(folder,'TRANSVERSE_SUMMARY_227.csv'));
end

function pairAudit227(bundle,pairs)
R=cell(0,12);
for k=1:size(pairs,1)
 a=pairs{k,1};b=pairs{k,2};f=dir(fullfile(bundle,a,'**','JETS.mat'));g=dir(fullfile(bundle,b,'**','JETS.mat'));h=dir(fullfile(bundle,a,'**','DETAIL.csv'));i=dir(fullfile(bundle,b,'**','DETAIL.csv'));
 if numel(f)~=1||numel(g)~=1||numel(h)~=1||numel(i)~=1,R(end+1,:)={string(a),string(b),0,NaN,false,NaN,NaN,NaN,NaN,NaN,NaN,"MISSING"};continue;end
 A=load(fullfile(f.folder,f.name),'B','J');B=load(fullfile(g.folder,g.name),'B','J');D=readtable(fullfile(h.folder,h.name),'TextType','string');E=readtable(fullfile(i.folder,i.name),'TextType','string');N=min([size(A.B,1),size(B.B,1),height(D),height(E)]);
 if N==0,R(end+1,:)={string(a),string(b),0,NaN,false,NaN,NaN,NaN,NaN,NaN,NaN,"EMPTY"};continue;end
 err=max(abs(A.B(1:N,:)-B.B(1:N,:)),[],'all');assert(max(abs(D.time(1:N)-E.time(1:N)))<1e-10,'REV227:PairTime');
 ix=find(max(abs(A.J(1:N,:)-B.J(1:N,:)),[],2)>1e-9,1);t=NaN;if ~isempty(ix),t=D.time(ix);end
 cols={'Traw','tauXraw','tauYraw','tauZraw'};ix=find(max(abs(D{1:N,cols}-E{1:N,cols}),[],2)>1e-9,1);u=NaN;if ~isempty(ix),u=D.time(ix);end
 cols={'pDx','pDy','pDz','pLx','pLy','pLz','vDx','vDy','vDz','vLx','vLy','vLz'};ix=find(max(abs(D{1:N,cols}-E{1:N,cols}),[],2)>1e-9,1);v=NaN;if ~isempty(ix),v=D.time(ix);end
 R(end+1,:)={string(a),string(b),N,err,err<1e-10,t,u,v,sum(D.currentActive(1:N)),sum(E.currentActive(1:N)),D.time(N),"RECORDED"};
 sub=fullfile(bundle,'PAIR_227',sprintf('PAIR_%02d',k));mkdir(sub); % preserve existing whole-system pair audit in dedicated output
 % Existing paired helpers resolve section folders from bundle and write in bundle;
 % instead use same-prefix copies of the key system metrics here.
 W=cell(2,10);for j=1:2,if j==1,F=D;tag=a;else,F=E;tag=b;end;F=F(1:N,:);W(j,:)={string(tag),N,sqrt(mean(sum(F{:,{'wX','wY','wZ'}}.^2,2))),sqrt(mean(sum(F{:,{'wLx','wLy','wLz'}}.^2,2))),sum(vecnorm(diff(F{:,{'vDx','vDy','vDz'}},1,1),2,2)),sum(vecnorm(diff(F{:,{'vLx','vLy','vLz'}},1,1),2,2)),sum(F.currentActive),sum(F.rawOutOfBox),sum(F.cbfSuccess==0),max(F.originalPError)};end
 writetable(cell2table(W,'VariableNames',{'section','cycles','bodyRateRMS','cableRateRMS','bodyVelocityTV','loadVelocityTV','interventions','rawOut','failures','maxReferenceError'}),fullfile(sub,'SYSTEM_COMMON_PREFIX.csv'));
end
T=cell2table(R,'VariableNames',{'sectionA','sectionB','commonCycles','originalJetMaxDifference','prefixParity','firstIssuedDifference','firstRawDifference','firstStateDifference','interventionsA','interventionsB','lastCommonTime','status'});writetable(T,fullfile(bundle,'PAIR_SUMMARY_227.csv'));assert(all(T.prefixParity),'REV227:IncompleteOrMismatchedPair','Missing or mismatched reference prefix.');
end


function progressCarrySelftest228(folder)
o=stallOptions162(directionOptions158(),.025);o.phase200=true;o.track211=false;o.geoDamping=false;o.progressCarry228=true;
o.detourEnabled=false;o.stallAssist178=false;o.stallContinuous180=false;
j=o;j.track211=true;j.progressCarry228=false;
beta=-expm1(-.025/.15);q=emptyPartial164();ep=[2;-3;.4];z=zeros(3,1);R=zeros(0,8);
for speed=[0,.004,.005,.02,.04,.05,.5]
 for a=[-.8,0,.8]
  for active=[false,true]
   for old=[0,1,2]
    for gate=[false,true]
     vr=[0;speed;0];[n,w]=localDirection(vr,o);ev=[.2;a;-.1];st=phaseInit151();st.mode=old;st.trackingError(:,2)=[.03;-.04;.05];
     [c,ss,~,d]=generalCore(st,active,gate,gate,ep,ev,n,w,beta,o,z,0,q);
     [cj,sj,~,dj]=generalCore(st,active,gate,gate,ep,ev,n,w,beta,j,z,0,q);
     closed=~gate||active;err=0;ferr=0;
     if old==0&&~active
      assert(isequaln(c,st.corr)&&ss.mode==0,'REV228:Trigger','No unconfirmed activation.');
     elseif closed
      da=-.5*w*dot(n,ev);if ~active,da=min(0,da);end;want=n*da;
      anchor=st.trackingError(:,2);if old==0,anchor=-ev;end
      err=norm(d-want);ferr=norm(c(:,2)-ev-((1-beta)*anchor+beta*want));
      assert(err<1e-12&&ferr<1e-12&&ss.mode==1&&ss.returnAuthority174==0,'REV228:ClosedGate','Longitudinal demand/filter mismatch.');
      assert(dot(ev,d)<=1e-12,'REV228:Dissipation','Positive velocity-error demand work.');
     else
      assert(isequaln(c,cj)&&isequaln(ss,sj)&&isequaln(d,dj),'REV228:GatedParity','Gated branch changed.');
     end
     R(end+1,:)=[speed,a,active,old,gate,err,ferr,ss.mode]; %#ok<AGROW>
    end
   end
  end
 end
end
writetable(array2table(R,'VariableNames',{'referenceSpeed','alongError','active','oldMode','gate','demandError','filterError','nextMode'}),fullfile(folder,'PROGRESS_CARRY_SELFTEST_228.csv'));
end

function progressCarryAudit228(folder,D,X,B,J,H,o)
if ~o.progressCarry228,return;end
N=height(D);v=X(1:N,16:18);vr=B(:,5:7);ev=v-vr;eta=J(:,5:7)-v;
phase=string(D.phase);active=D.prevActive==1;gate=D.prevGate==1&~active;use=phase=="CARRY"&~gate;
req=[D.desiredTrackingX,D.desiredTrackingY,D.desiredTrackingZ];want=nan(N,3);work=nan(N,1);alongError=nan(N,1);wgt=nan(N,1);
for k=find(use).'
 [n,w]=localDirection(vr(k,:).',o);ek=ev(k,:).';a=dot(n,ek);d=-.5*w*a;if ~active(k),d=min(0,d);end
 if isfield(o,'progressGuard229')&&o.progressGuard229
  assert(isfinite(D.progressScale229(k))&&D.progressScale229(k)>=0&&D.progressScale229(k)<=1,'REV229:ScaleRecord');d=d*D.progressScale229(k);
 end
 want(k,:)=(n*d).';if isfield(o,'hierarchy233')&&o.hierarchy233,want(k,:)=hierarchyDemand233(n,w,ek,active(k)).';end;if isfield(o,'preflight234')&&o.preflight234,want(k,:)=preflightDemand234(n,w,ek,active(k),o.calibration234).';end;work(k)=dot(ek,req(k,:));alongError(k)=a;wgt(k)=w;
end
err=vecnorm(req-want,2,2);prev=["NOMINAL";phase(1:end-1)];anchor=[zeros(1,3);eta(1:end-1,:)];ix=prev=="NOMINAL";anchor(ix,:)=-ev(ix,:);beta=-expm1(-H/.15);ferr=vecnorm(eta-(1-beta)*anchor-beta*req,2,2);
assert(~any(use&(~isfinite(err)|err>1e-9|~isfinite(ferr)|ferr>1e-9|work>1e-9|D.returnAuthority174~=0|D.partialApplied~=0)),'REV228:ProgressAudit','Closed gate identity failed.');
assert(~any(D.detourWeight~=0),'REV228:Guide','Unexpected independent guidance.');
T=table(D.time,phase,active,gate,use,wgt,alongError,want(:,1),want(:,2),want(:,3),req(:,1),req(:,2),req(:,3),err,ferr,work,D.currentActive,D.cbfSuccess,D.originalPError,'VariableNames',{'time','phase','previousActive','gate','checked','directionWeight','alongError','expectedX','expectedY','expectedZ','demandX','demandY','demandZ','demandError','filterError','errorDemandWork','currentActive','cbfSuccess','positionError'});
writetable(T,fullfile(folder,'PROGRESS_CARRY_DETAIL_228.csv'));
S=table(sum(use),sum(use&active),sum(use&active&alongError<0&wgt>0),sum(use&~active),max([0;err(use)]),max([0;ferr(use)]),sum(use&D.currentActive==1),sum(use&D.rawOutOfBox==1),'VariableNames',{'closedCarryCycles','physicalInterventionCycles','progressRestoringCycles','otherClosedGateCycles','maxDemandError','maxFilterError','currentInterventions','rawOut'});
writetable(S,fullfile(folder,'PROGRESS_CARRY_SUMMARY_228.csv'));
if isfield(o,'progressGuard229')&&o.progressGuard229
 checked=D.progressGuardChecked229==1;scale=D.progressScale229;slack=D.progressChordSlack229;
 assert(~any(checked&(~use|~isfinite(slack)&~isinf(slack)|slack< -1e-9)), 'REV229:ScreenRecord');
 assert(~any(use&(~isfinite(scale)|scale<0|scale>1)),'REV229:ScaleBounds');
 S229=table(sum(checked),sum(checked&scale<1),sum(checked&scale==0),min([1;scale(checked)]),min([inf;slack(checked)]),'VariableNames',{'checkedCycles','attenuatedCycles','zeroDemandCycles','minScale','minWitnessSlack'});
 writetable(S229,fullfile(folder,'PROGRESS_GUARD_SUMMARY_229.csv'));
end
end


function [lambda,slack]=progressScale229(B,hg,ng,delta)
% Maximal common fraction for the finite existing separating-axis witnesses.
% A fixed witness must remain valid along the entire incremental chord.
% Preserve min(h0,0), not a new reserve; h0<0 is only a support lower bound.
% No assertion about the actual moving/rotating system or CBF feasibility.
lambda=1;
for j=1:numel(B)
 b=B(j);g=b.A.'*b.d-b.offset;req=min(b.h0,0);s=b.A.'*delta;
 ok=g>=req;cap=zeros(size(g));cap(ok)=1;
 ix=ok&s<0;cap(ix)=min(1,max(0,(g(ix)-req)./(-s(ix))));
 lambda=min(lambda,max(cap));
end
if ~isempty(ng)
 s=dot(ng,delta);if s<0,lambda=min(lambda,min(max(hg,0))/(-s));end
end
lambda=max(0,min(1,lambda));slack=inf;
for j=1:numel(B)
 slack=min(slack,chordGap186(B(j),zeros(3,1),lambda*delta,false)-min(B(j).h0,0));
end
if ~isempty(ng),slack=min(slack,min(hg+min(0,lambda*dot(ng,delta))-min(hg,0)));end
assert(isfinite(lambda)&&lambda>=0&&lambda<=1&&slack>=-1e-9,'REV229:GeometricWitness');
end

function progressGuardSelftest229(folder)
o=directionOptions158();Q=.25^2*eye(3);ng=[0;0;1];pg=zeros(3,1);C=[1;0;1];Co=[0;0;1];
[B,h]=commonGeometry187(C,Q,Co,Q,ng,pg);
[a,sa]=progressScale229(B,h,ng,[-1;0;0]);[b,sb]=progressScale229(B,h,ng,[1;0;0]);
[c,sc]=progressScale229(B,h,ng,[0;0;-1.5]);[d,sd]=progressScale229(B,h,ng,zeros(3,1));
assert(max(abs([a,b,c,d]-[.5,1,.5,1]))<1e-12,'REV229:SphereFloorFixtures');
[B0,h0]=commonGeometry187([.5;0;1],Q,Co,Q,ng,pg);[e,se]=progressScale229(B0,h0,ng,[-.1;0;0]);assert(e==0,'REV229:Contact');
[Bn,hn]=commonGeometry187([.4;0;1],Q,Co,Q,ng,pg);[f,sf]=progressScale229(Bn,hn,ng,[.1;0;0]);assert(f==1,'REV229:NonWorsening');
R=[cos(.7),-sin(.7),0;sin(.7),cos(.7),0;0,0,1];[Br,hr]=commonGeometry187(R*C,Q,R*Co,Q,R*ng,R*pg);[g,sg]=progressScale229(Br,hr,R*ng,R*[-1;0;0]);assert(abs(g-a)<1e-12,'REV229:Rotation');
% No normalization of zero demand, unchanged nominal/quiet branches.
assert(isequal(partialChord225(zeros(3,1),o),zeros(3,1)),'REV229:ZeroDemand');
writetable(table(["INWARD";"OUTWARD";"FLOOR";"ZERO";"CONTACT";"OVERLAP_OUTWARD";"ROTATED"],[a;b;c;d;e;f;g],[sa;sb;sc;sd;se;sf;sg],'VariableNames',{'fixture','scale','witnessSlack'}),fullfile(folder,'PROGRESS_GUARD_SELFTEST_229.csv'));
end


function continuationAudit230(folder,D,ST,H,cfg)
% Reported h at interval start; tilt/height at end. Keep both clocks.
N=height(D);assert(height(ST)==N+1,'REV230:StateClock');
t=D.time;te=ST.time(2:end);
assert(max(abs(te-t-H))<1e-8,'REV230:IntervalClock');
values=[D.minObstacleH,D.minGroundH,cfg.paperBodyTiltMaxDeg+1e-8-ST.bodyTiltDeg(2:end),cfg.paperCableTiltMaxDeg+1e-8-ST.cableTiltDeg(2:end),min([ST.pDz(2:end),ST.pLz(2:end)],[],2),min([D.thrustMin+1e-8,20+1e-8-D.thrustMax],[],2),1+1e-8-max(abs(D{:,{'tauX','tauY','tauZ'}}),[],2)];
labels=["REPORTED_OBSTACLE_H","REPORTED_GROUND_H","BODY_TILT","CABLE_TILT","CENTER_HEIGHT","THRUST_BOX","TORQUE_BOX"];
clock=[t,t,te,te,te,t,t];available=isfinite(values);bad=available&values<0;
flagNames={'obstacleHNegative','groundHNegative','bodyTiltExceeded','cableTiltExceeded','centerHeightNegative','thrustOutside','torqueOutside'};
F=array2table(bad,'VariableNames',flagNames);
A=table(t,te,string(D.phase),D.prevActive,D.prevGate,D.currentActive,D.cbfSuccess,D.rawOutOfBox,D.returnAllowed,D.originalPError,D.actualSpeed,D.minObstacleH,D.minGroundH,ST.bodyTiltDeg(2:end),ST.cableTiltDeg(2:end),available(:,1),available(:,2),any(bad,2),'VariableNames',{'intervalStart','intervalEnd','phase','prevActive','prevGate','currentActive','cbfSuccess','rawOut','returnAllowed','positionErrorAtStart','actualSpeedAtStart','reportedObstacleH','reportedGroundH','nextBodyTiltDeg','nextCableTiltDeg','obstacleHAvailable','groundHAvailable','anyRecordedViolation'});
writetable([A,F],fullfile(folder,'CONTINUATION_DETAIL_230.csv'));
R=cell(0,10);E=cell(0,12);
for j=1:numel(labels)
 x=bad(:,j);a=available(:,j);tc=clock(:,j);v=values(:,j);
 st=find(x&~[false;x(1:end-1)]);en=find(x&~[x(2:end);false]);assert(numel(st)==numel(en),'REV230:EpisodePair');
 recovered=0;unknown=0;censored=0;
 for k=1:numel(st)
  i=st(k);q=en(k);r=NaN;status="END_OF_TRACE";
  if q<N
   if a(q+1)&&~x(q+1),status="NEXT_SAMPLE_NONNEGATIVE";r=tc(q+1);recovered=recovered+1;
   else,status="NEXT_SAMPLE_UNAVAILABLE";unknown=unknown+1;end
  else,censored=censored+1;end
  E(end+1,:)={labels(j),tc(i),tc(q),q-i+1,(q-i+1)*H,min(v(i:q)),r,status,string(D.phase(i)),sum(D.cbfSuccess(i:q)==0),sum(D.currentActive(i:q)==1),D.originalPError(q)}; %#ok<AGROW>
 end
 first=NaN;last=NaN;mn=NaN;if any(x),first=tc(st(1));last=tc(en(end));mn=min(v(x));end
 R(end+1,:)={labels(j),sum(a),sum(x),sum(x)*H,numel(st),first,last,mn,recovered,unknown+censored}; %#ok<AGROW>
end
writetable(cell2table(R,'VariableNames',{'kind','availableSamples','negativeSamples','negativeSampleSeconds','episodes','firstSampleTime','lastSampleTime','minNegativeMargin','nextSampleNonnegativeEpisodes','unresolvedOrCensoredEpisodes'}),fullfile(folder,'CONTINUATION_SUMMARY_230.csv'));
writetable(cell2table(E,'VariableNames',{'kind','firstSampleTime','lastSampleTime','samples','sampleSeconds','minMargin','nextNonnegativeSampleTime','endStatus','phaseAtFirst','qpFailures','interventions','lastPositionErrorAtStart'}),fullfile(folder,'CONTINUATION_EPISODES_230.csv'));
first=find(any(bad,2),1);tFirst=NaN;post=0;postFail=0;postActive=0;postRaw=0;postReturn=0;postNominal=0;
if ~isempty(first),tFirst=min(clock(first,bad(first,:)));ix=(first+1):N;post=numel(ix);postFail=sum(D.cbfSuccess(ix)==0);postActive=sum(D.currentActive(ix)==1);postRaw=sum(D.rawOutOfBox(ix)>0);postReturn=sum(string(D.phase(ix))=="RETURN");postNominal=sum(string(D.phase(ix))=="NOMINAL");end
writetable(table(N,sum(any(bad,2)),tFirst,post,postFail,postActive,postRaw,postReturn,postNominal,'VariableNames',{'recordedIntervals','violationIntervals','firstViolationSampleTime','laterIntervals','laterQPFailures','laterInterventions','laterRawOut','laterReturnIntervals','laterNominalIntervals'}),fullfile(folder,'CONTINUATION_AFTER_FIRST_230.csv'));
end

function continuationBundle230(bundle,sections)
R=table();M=cell(0,2);
for k=1:numel(sections)
 f=dir(fullfile(bundle,sections{k},'**','CONTINUATION_AFTER_FIRST_230.csv'));
 if numel(f)~=1,M(end+1,:)={string(sections{k}),"MISSING_OR_DUPLICATE"};continue;end %#ok<AGROW>
 T=readtable(fullfile(f.folder,f.name));T=addvars(T,string(sections{k}),'Before',1,'NewVariableNames','section');
 if isempty(R),R=T;else,R=[R;T];end %#ok<AGROW>
 M(end+1,:)={string(sections{k}),"RECORDED"}; %#ok<AGROW>
end
if ~isempty(R),writetable(R,fullfile(bundle,'CONTINUATION_ALL_230.csv'));end
writetable(cell2table(M,'VariableNames',{'section','auditStatus'}),fullfile(bundle,'CONTINUATION_COVERAGE_230.csv'));
end


function [lambda,slack,T,Db,Dd]=issuedProgressScale231(B,hg,ng,v,anchor,demand,beta,o)
% Frozen-shape relative screen on ACTUAL issued velocity, not a prediction.
% v_b is the same-state, same-filter zero-additional-demand comparator;
% not the independently flown J trajectory.
vb=v+(1-beta)*anchor;dv=beta*demand;
sp=max(norm(vb),norm(vb+dv));T=o.lookTimeCap;
if sp>o.forwardLook/T,T=o.forwardLook/sp;end
Db=T*vb;Dd=T*dv;
assert(all(isfinite([Db;Dd]))&&isfinite(beta)&&beta>=0&&beta<=1,'REV231:Finite');
lambda=1;
for j=1:numel(B)
 b=B(j);g=b.A.'*b.d-b.offset;x=b.A.'*Db;y=b.A.'*Dd;
 base=g+min(0,x);req=min(0,max(base));
 ok=base>=req;cap=zeros(size(g));cap(ok)=1;
 ix=ok&y<0;cap(ix)=min(1,max(0,(g(ix)+x(ix)-req)./(-y(ix))));
 lambda=min(lambda,max(cap));
end
if ~isempty(ng)
 x=dot(ng,Db);y=dot(ng,Dd);req=min(0,hg+min(0,x));
 if y<0,lambda=min(lambda,min(max(0,(hg+x-req)/(-y))));end
end
lambda=max(0,min(1,lambda));slack=inf;
for j=1:numel(B)
 b=B(j);g=b.A.'*b.d-b.offset;x=b.A.'*Db;y=b.A.'*Dd;
 req=min(0,max(g+min(0,x)));
 slack=min(slack,max(g+min(0,x+lambda*y))-req);
end
if ~isempty(ng)
 x=dot(ng,Db);y=dot(ng,Dd);req=min(0,hg+min(0,x));
 slack=min(slack,min(hg+min(0,x+lambda*y)-req));
end
assert(isfinite(lambda)&&lambda>=0&&lambda<=1&&slack>=-1e-9,'REV231:GeometricWitness');
assert(norm(Db)<=o.forwardLook+1e-10&&norm(Db+Dd)<=o.forwardLook+1e-10,'REV231:ChordBound');
end

function issuedGuardSelftest231(folder)
o=directionOptions158();z=zeros(3,1);ng=[0;0;1];beta=.5;
B=struct('A',{},'d',{},'offset',{});
[l1,s1]=issuedProgressScale231(B,.01,ng,[0;0;-.1],z,[0;0;-.1],beta,o);
[l2,s2]=issuedProgressScale231(B,.01,ng,[0;0;-.1],z,[0;0;.1],beta,o);
[l3,s3]=issuedProgressScale231(B,.01,ng,z,z,z,beta,o);
[l4,s4]=issuedProgressScale231(B,.05,ng,z,z,[0;0;-.1],beta,o);
assert(max(abs([l1 l2 l3 l4]-[0 1 1 2/3]))<1e-12,'REV231:GroundFixtures');
% First intervention: anchor=-ev, not stored zero. Reuse the real core filter.
v=[.3;.2;.1];vr=[.1;.5;0];a=vr-v;d=[0;.1;0];h=.025;b=-expm1(-h/.15);
[l,~,~,Db,Dd]=issuedProgressScale231(B,inf,[],v,a,d,b,o);
assert(l==1&&norm((Db+Dd)/min(o.lookTimeCap,o.forwardLook/max(norm(v+(1-b)*a),norm(v+(1-b)*a+b*d)))-(v+a+b*(d-a)))<1e-12,'REV231:OnsetAnchor');
old=rng;cl=onCleanup(@()rng(old)); %#ok<NASGU>
rng(231,'twister');N=10000;worst=0;maxChord=0;count=zeros(1,3);
for k=1:N
 P=repmat(struct('A',[],'d',[],'offset',[]),4,1);
 for j=1:4
  A=randn(3,5);A=A./vecnorm(A,2,1);
  P(j).A=A;P(j).d=2*rand(3,1)-1;P(j).offset=2*rand(5,1);
 end
 v=2*rand(3,1)-1;a=2*rand(3,1)-1;d=2*rand(3,1)-1;b=rand;
 hg=2*rand(3,1)-1;
 [l,sl,~,Db,Dd]=issuedProgressScale231(P,hg,ng,v,a,d,b,o);
 worst=min(worst,sl);count(1)=count(1)+(l==0);count(2)=count(2)+(l>0&&l<1);count(3)=count(3)+(l==1);
 for t=linspace(0,l,11)
  D=Db+t*Dd;maxChord=max(maxChord,norm(D));
  for j=1:4
   q=P(j);g=q.A.'*q.d-q.offset;req=min(0,max(g+min(0,q.A.'*Db)));
   worst=min(worst,max(g+min(0,q.A.'*D))-req);
  end
  req=min(0,hg+min(0,dot(ng,Db)));
  worst=min(worst,min(hg+min(0,dot(ng,D))-req));
 end
end
assert(worst>=-1e-9&&maxChord<=o.forwardLook+1e-10,'REV231:RandomFixture');
writetable(table(N,N*5*11,worst,maxChord,count(1),count(2),count(3),'VariableNames',{'cases','pairChecks','worstResidual','maxChord','zeroScale','partialScale','fullScale'}),fullfile(folder,'ISSUED_GUARD_SELFTEST_231.csv'));
writetable(table(["GROUND_INWARD";"GROUND_OUTWARD";"ZERO";"GROUND_PARTIAL"],[l1;l2;l3;l4],[s1;s2;s3;s4],'VariableNames',{'fixture','scale','slack'}),fullfile(folder,'ISSUED_GUARD_FIXTURES_231.csv'));
end

function compactArchive231(bundle,out)
% After all flight/pair audits. Never prune live flight logs before analysis.
% No MAT or full high-dimensional time-series in the submitted archive.
root=tempname;mkdir(root);cl=onCleanup(@()remove179(root)); %#ok<NASGU>
F=dir(fullfile(bundle,'**','*'));F=F(~[F.isdir]);
rows=cell(0,4);
for k=1:numel(F)
 f=F(k);p=fullfile(f.folder,f.name);rel=p(numel(bundle)+2:end);
 n=upper(f.name);top=strcmp(f.folder,bundle);
 % Root compact summaries, exact per-flight statistics, stop/episode files,
 % and source/audit evidence. No large binary snapshots.
 keep=~endsWith(n,'.MAT')&&( ...
  (top&&(endsWith(n,'.TXT')||endsWith(n,'.CSV')))|| ...
  endsWith(n,'ERROR.TXT')|| ...
  any(strcmp(n,{'REPORT.TXT','SCOPE.TXT','BUILD_ID.TXT','METHODS.TXT','PLAN.CSV','SOURCE_HASH_AFTER.CSV','SOURCE_HASH_CHECK.CSV','BASELINE_SOURCE_190.CSV','PATH_CHECK.CSV','SAMPLED_LIMIT_STOP_218.CSV','SYSTEM_AXES_224.CSV','SYSTEM_COMMON_PREFIX.CSV','OSCILLATION_AXES_193.CSV','PARTIAL_MASKS_192.CSV','MOVING_STALL_COVERAGE.CSV','INTERVENTION_EVENTS_202.CSV','RETURN_INTERRUPTION_IDENTITY_202.CSV','SAFETY_EVENTS.CSV','PHASE_EVENTS.CSV','RETURN_EVENTS_200.CSV','CALL_COUNTS_190.CSV','CONTINUATION_AFTER_FIRST_230.CSV'}))|| ...
  (endsWith(n,'.CSV')&&(contains(n,'SUMMARY')||contains(n,'SELFTEST')||contains(n,'EPISODES')||contains(n,'COVERAGE'))));
 if keep
  dest=fullfile(root,rel);parent=fileparts(dest);if ~isfolder(parent),mkdir(parent);end
  copyfile(p,dest);
  rows(end+1,:)={string(rel),f.bytes,"EXACT",f.bytes}; %#ok<AGROW>
 elseif strcmp(n,'DETAIL.CSV')
  try
  D=readtable(p,'TextType','string');N=height(D);
  if N>0
   % 0.25 s background trace; retain full-rate +/-0.5 s at first/last
   % violation, failure, intervention and raw-input events; +/-2 ticks at
   % phase transitions. Exact all-cycle counts are kept separately.
   take=false(N,1);take(1:10:N)=true;take(N)=true;
   event=[D.cbfSuccess==0,D.currentActive==1,D.rawOutOfBox==1,D.minObstacleH<0,D.minGroundH<0];
   for j=1:size(event,2)
    a=find(event(:,j),1);b=find(event(:,j),1,'last');
    for u=[a(:);b(:)].',take(max(1,u-20):min(N,u+20))=true;end
   end
   ph=string(D.phase);ix=find(ph(2:end)~=ph(1:end-1))+1;
   for u=ix(:).',take(max(1,u-2):min(N,u+2))=true;end
   cols={'time','phase','reason','pDx','pDy','pDz','vDx','vDy','vDz','pLx','pLy','pLz','vLx','vLy','vLz','bodyTiltDeg','cableTiltDeg','wX','wY','wZ','wLx','wLy','wLz','baseX','baseY','baseZ','baseVx','baseVy','baseVz','targetX','targetY','targetZ','targetVx','targetVy','targetVz','desiredTrackingX','desiredTrackingY','desiredTrackingZ','Traw','tauXraw','tauYraw','tauZraw','T0','Tend','nu','tauX','tauY','tauZ','prevActive','prevGate','currentActive','cbfSuccess','rawOutOfBox','minObstacleH','minGroundH','minStage','tensionN','originalPError','returnAllowed','returnGeometryBlocked','blockingObstacle','partialApplied','returnAuthority174','progressGuardChecked229','progressScale229','progressChordSlack229','referenceCorrectionMs','controlCycleMs'};
   assert(all(ismember(cols,D.Properties.VariableNames)),'REV231:CompactTraceSchema');
   dest=fullfile(root,fileparts(rel),'TRACE_COMPACT_231.csv');parent=fileparts(dest);if ~isfolder(parent),mkdir(parent);end
   T=D(take,cols);T=addvars(T,find(take),'Before',1,'NewVariableNames','sourceRow');writetable(T,dest);
   dd=dir(dest);rows(end+1,:)={string(rel),f.bytes,"SAMPLED_TRACE",dd.bytes}; %#ok<AGROW>
  else
   rows(end+1,:)={string(rel),f.bytes,"EMPTY_TRACE",0}; %#ok<AGROW>
  end
  catch ME
   dest=fullfile(root,fileparts(rel),'COMPACT_TRACE_ERROR_231.txt');parent=fileparts(dest);if ~isfolder(parent),mkdir(parent);end
   writeText152(dest,getReport(ME,'extended','hyperlinks','off'));
   rows(end+1,:)={string(rel),f.bytes,"TRACE_ERROR",0}; %#ok<AGROW>
  end
 else
  rows(end+1,:)={string(rel),f.bytes,"OMITTED",0}; %#ok<AGROW>
 end
end
% Convenience table; the original individual SUMMARY.csv files remain exact.
try
 Fsum=dir(fullfile(bundle,'*','SUMMARY.csv'));S=table();
 for k=1:numel(Fsum)
  q=readtable(fullfile(Fsum(k).folder,Fsum(k).name),'TextType','string');
  if isempty(S),S=q;else,S=[S;q];end %#ok<AGROW>
 end
 if ~isempty(S),writetable(S,fullfile(root,'ALL_RUN_SUMMARY_231.csv'));end
catch ME
 writeText152(fullfile(root,'COMPACT_SUMMARY_ERROR_231.txt'),getReport(ME,'extended','hyperlinks','off'));
end
M=cell2table(rows,'VariableNames',{'sourceFile','sourceBytes','disposition','outputBytes'});
writetable(M,fullfile(root,'COMPACT_MANIFEST_231.csv'));
writeText152(fullfile(root,'COMPACT_README_231.txt'),sprintf(['All summary metrics calculated on full-rate data before compaction.\n' ...
 'TRACE_COMPACT_231 is NOT uniformly sampled. sourceRow/time retained. Do not compute vibration/counts from it.\n' ...
 'No MAT snapshots or full DETAIL/STATES copies retained. Old diagnostic filenames are intentionally retained.\n' ...
 'Source bytes %.3f MiB; selected/derived bytes %.3f MiB before ZIP.\n'],sum(M.sourceBytes)/2^20,sum(M.outputBytes)/2^20));
archive179(root,out);
end


function d=hierarchyDemand233(n,w,e,active)
% Closed-gate CARRY only. Exact first-layer nullspace of this HLC.
% The existing N demand is -0.5*w*n*(n'*e).
% P=I-e3*e3', the nullspace projector of the velocity-to-Vfd map.
% Use minmod to keep a correction along P*n dissipative and no larger
% than the projected N demand; no new bypass direction or gain.
p=n;p(3)=0;
a=dot(n,e);b=dot(p,e);
m=0;
if a>0&&b>0,m=min(a,b);elseif a<0&&b<0,m=max(a,b);end
q=-.5*w*m;
if ~active,q=min(0,q);end
d=p*q;
end

function hierarchySelftest233(folder)
old=rng;cl=onCleanup(@()rng(old)); %#ok<NASGU>
rng(233,'twister');N=10000;worstWork=0;worstNorm=0;worstZ=0;worstHorizontal=0;worstRot=0;
for k=1:N
 n=randn(3,1);n=n/norm(n);e=randn(3,1);w=rand;active=mod(k,2)==0;
 if mod(k,5)==0,n(3)=0;n=n/norm(n);end
 if mod(k,7)==0,n=[0;0;1];end
 q=-.5*w*dot(n,e);if ~active,q=min(0,q);end
 orig=n*q;proj=orig;proj(3)=0;
 d=hierarchyDemand233(n,w,e,active);
 worstWork=max(worstWork,dot(e,d));worstNorm=max(worstNorm,norm(d)-norm(proj));worstZ=max(worstZ,abs(d(3)));
 if n(3)==0,worstHorizontal=max(worstHorizontal,norm(d-orig));end
 if abs(n(3))==1,assert(norm(d)==0,'REV233:PureFirstLayer');end
 th=2*pi*rand;R=[cos(th),-sin(th),0;sin(th),cos(th),0;0,0,1];
 worstRot=max(worstRot,norm(hierarchyDemand233(R*n,w,R*e,active)-R*d));
end
assert(max([worstWork,worstNorm,worstZ,worstHorizontal,worstRot])<1e-12,'REV233:DemandFixture');
% Exercise the actual generalCore, including first-onset anchor, gated
% return parity with N, and inactive fast path.
o=stallOptions162(directionOptions158(),.025);o.phase200=true;o.track211=false;o.geoDamping=false;o.detourEnabled=false;o.stallAssist178=false;o.stallContinuous180=false;
r=o;r.hierarchy233=true;beta=-expm1(-.025/.15);z=zeros(3,1);q=emptyPartial164();checks=0;filterErr=0;
for i=1:200
 vr=randn(3,1)*.1;[n,w]=localDirection(vr,o);e=randn(3,1);ep=randn(3,1);
 for active=[false,true]
 for gate=[false,true]
 for mode=[0,1,2]
  st=phaseInit151();st.mode=mode;st.trackingError(:,2)=randn(3,1)*.1;
  [c,ss,~,d]=generalCore(st,active,gate,gate,ep,e,n,w,beta,r,z,0,q);
  [cb,sb,~,db]=generalCore(st,active,gate,gate,ep,e,n,w,beta,o,z,0,q);
  if mode==0&&~active
   assert(isequaln(c,cb)&&isequaln(ss,sb)&&isequaln(d,db),'REV233:Onset');
  elseif gate&&~active
   assert(isequaln(c,cb)&&isequaln(ss,sb)&&isequaln(d,db),'REV233:GatedParity');
  else
   want=hierarchyDemand233(n,w,e,active);a=st.trackingError(:,2);if mode==0,a=-e;end
   f=norm(c(:,2)-e-((1-beta)*a+beta*want));filterErr=max(filterErr,f);
   assert(norm(d-want)<1e-12&&f<1e-12&&ss.mode==1,'REV233:Core');
  end
  checks=checks+1;
 end
 end
 end
end
writetable(table(N,checks,worstWork,worstNorm,worstZ,worstHorizontal,worstRot,filterErr,'VariableNames',{'randomCases','coreCases','maxPositiveWork','maxNormExcess','maxFirstLayerDemand','maxHorizontalDifference','maxYawRotationResidual','maxFilterError'}),fullfile(folder,'HIERARCHY_SELFTEST_233.csv'));
end

function checkHierarchySource233(folder)
% Source-specific certificate for the algebraic nullspace, not a safety certificate.
root=fileparts(which('HLC_SUSPENDED_LOAD_CBF_REAL'));
names={'HLC_SUSPENDED_LOAD_CBF_REAL.m','Vfd_SuspendedLoadxyDst.m','Vs_SuspendedLoadxyDst.m','Uf_SuspendedLoadxyDst.m','Beta2_SuspendedLoadxyDst.m','V2_alpha2_SuspendedLoadxyDst.m'};
expected={'db06d033ecf1bc1639bfb7f8aa84dccdf79e0c362908cd92cf8fb52b812ec4f3','1e449c6165412692895aee2abf769bf4bd08f9eba61df0a4045e31dace203e5c','780d7e83ec099da2b005f5bddf07b2c9553f14fea60a41a68d1360eca7bbea97','2e8d53881045046ce6ef8451834517ac43ed721d02b06e0ed98ea07475751c63','12f7bea641e30ccec044bbffac7e375c4238a537d7db0a9bd0cea07a9c10d4ed','1aeb6c07441e8eb46cc6cb6a7c1a1b8babdbe3c9a80b4c54b2c3813a461fe361'};
actual=cell(numel(names),1);paths=actual;
for k=1:numel(names)
 paths{k}=fullfile(root,names{k});actual{k}=hash169(readUtf8169(paths{k}));
end
ok=strcmp(actual,expected(:));writetable(table(names(:),paths,actual,expected(:),ok,'VariableNames',{'source','path','actualSHA256','expectedSHA256','match'}),fullfile(folder,'HIERARCHY_SOURCE_CHECK_SUMMARY_233.csv'));
assert(all(ok),'REV233:HLCSourceChanged','HLC hierarchy has not been verified for this source revision.');
end

function hierarchyAudit233(folder,D,H,hlc,par,P,S,A,Raw)
% Offline only, compare the actual jet with the same-state baseline with
% ONLY this tick's new progress demand removed. Not a separately flown J.
use=string(D.phase)=="CARRY"&~(D.prevGate==1&D.prevActive~=1);
ix=find(use);eta=[D.desiredTrackingX,D.desiredTrackingY,D.desiredTrackingZ];
beta=-expm1(-H/.15);zerr=max([0;abs(eta(ix,3))]);assert(zerr<1e-12,'REV233:FirstLayerDemand');
% Full-rate Vfd parity; bounded number of additional exact raw-map probes.
vfdErr=0;finiteVfd=0;
for k=ix.'
 x=S(k,:).';j=A(k,:).';j0=j;j0(5:7)=j(5:7)-beta*eta(k,:).';
 vf=hlc.Vfd_SuspendedLoadxyDst(par.dt,x,j.',par.F1);
 vf0=hlc.Vfd_SuspendedLoadxyDst(par.dt,x,j0.',par.F1);
 if all(isfinite([vf(:);vf0(:)])),vfdErr=max(vfdErr,norm(vf-vf0,inf));finiteVfd=finiteVfd+1;end
end
assert(vfdErr==0&&finiteVfd==numel(ix),'REV233:VirtualLayerParity');
sample=[];
if ~isempty(ix)
 sample0=ix(round(linspace(1,numel(ix),min(64,numel(ix)))));sample=unique([sample0(:);ix(find(D.rawOutOfBox(ix)>0,1));ix(find(D.rawOutOfBox(ix)>0,1,'last'))]);
end
R=zeros(0,9);
for k=sample.'
 x=S(k,:).';j=A(k,:).';j0=j;j0(5:7)=j(5:7)-beta*eta(k,:).';jm=(j+j0)/2;
 [u,rc,vf]=rawMap212(hlc,par,P,x,j);[u0,rc0,vf0]=rawMap212(hlc,par,P,x,j0);[um,~,~]=rawMap212(hlc,par,P,x,jm);
 M=hlc.Beta2_SuspendedLoadxyDst(x,j.',vf,P);M0=hlc.Beta2_SuspendedLoadxyDst(x,j0.',vf0,P);
 finite=all(isfinite([u;u0;um;M(:);M0(:)]));
 R(end+1,:)=[D.time(k),finite,norm(u-Raw(k,:).',inf),abs(u(1)-u0(1)),norm(M-M0,inf),norm(um-(u+u0)/2,inf),rc,rc0,norm(u-u0,inf)]; %#ok<AGROW>
end
T=array2table(R,'VariableNames',{'time','finite','actualRawParityError','thrustDifference','betaMatrixDifference','midpointAffineResidual','rcondActual','rcondBaseline','rawChange'});
writetable(T,fullfile(folder,'HIERARCHY_PROBE_SUMMARY_233.csv'));
ok=R(:,2)==1;
assert(all(R(ok,4)==0)&all(R(ok,5)==0),'REV233:FirstLayerInputParity');
writetable(table(numel(ix),finiteVfd,zerr,vfdErr,size(R,1),sum(ok),max([0;R(ok,3)]),max([0;R(ok,4)]),max([0;R(ok,5)]),max([0;R(ok,6)]),'VariableNames',{'closedCarryCycles','finiteVfdChecks','maxAddedZ','maxVfdDifference','rawProbes','finiteRawProbes','maxRawParityError','maxThrustDifference','maxBetaDifference','maxMidpointResidual'}),fullfile(folder,'HIERARCHY_SUMMARY_233.csv'));
end


% ---- REV235: prepare once per flight, no additional HLC evaluation online ----
function par=weightVariant234(par,scale,folder)
% Test-only variation of R in the actual archived SIM LQR factory.
% The live factory output is always used when scale==1. The returned gains,
% not assumed Q/R values, are consumed by the trajectory calibration.
file=which('Controller_HL_Suspended_Load');
assert(~isempty(file),'REV235:ControllerFactory','Cannot locate the active HLC gain factory.');
h=hash169(readUtf8169(file));
if scale~=1
 assert(strcmp(h,'db883a87e65ae97d6952ae4a5f16383d227661d204dcb6ab92d991179f1834ea'),'REV235:WeightFactoryChanged','Test weight variation requires the archived SIM factory.');
 A2=[0 1;0 0];B2=[0;1];A6=diag(ones(5,1),1);B6=[zeros(5,1);1];
 Q1=diag([150,10]);Q2=diag([100,150,100,10,1,.1]);Q3=Q2;Q4=diag([10,1]);
 R=scale*[.01,.001,.001,.01];
 par.F1=lqrd(A2,B2,Q1,R(1),par.dt);
 par.F2=lqrd(A6,B6,Q2,R(2),par.dt);
 par.F3=lqrd(A6,B6,Q3,R(3),par.dt);
 par.F4=lqrd(A2,B2,Q4,R(4),par.dt);
 rows=cell(4,4);Q={Q1,Q2,Q3,Q4};
 for k=1:4,rows(k,:)={k,string(mat2str(diag(Q{k}).',17)),R(k),scale};end
 writetable(cell2table(rows,'VariableNames',{'layer','Qdiag','R','Rscale'}),fullfile(folder,'TEST_LQR_WEIGHT_SUMMARY_235.csv'));
end
writetable(table(string(file),string(h),scale,'VariableNames',{'factoryPath','factorySHA256','testRscale'}),fullfile(folder,'HLC_FACTORY_SUMMARY_235.csv'));
end

function writeFlightConfig234(folder,a,par,profile)
% These are the actual instance values, not an assumed flight setup.
keys=["mass","jx","jy","jz","gravity","loadmass","cableL"];
p=a.parameter.get(keys);p=double(p(:));
assert(numel(p)==7&&all(isfinite(p))&&all(p>0),'REV235:PhysicalParameters','Invalid flight physical parameters.');
writetable(table(keys(:),p,'VariableNames',{'parameter','value'}),fullfile(folder,'FLIGHT_PHYSICAL_SUMMARY_235.csv'));
f={par.F1,par.F2,par.F3,par.F4};rows=cell(0,3);
for j=1:4
 assert(isnumeric(f{j})&&isreal(f{j})&&all(isfinite(f{j}(:))),'REV235:Gain','Invalid HLC gain.');
 for k=1:numel(f{j}),rows(end+1,:)={j,k,double(f{j}(k))};end %#ok<AGROW>
end
writetable(cell2table(rows,'VariableNames',{'layer','index','gain'}),fullfile(folder,'FLIGHT_GAIN_SUMMARY_235.csv'));
writetable(array2table([par.dt,profile(:).'],'VariableNames',{'dt','loadScale','cableScale','massScale','inertiaScale','testRscale'}),fullfile(folder,'FLIGHT_PROFILE_SUMMARY_235.csv'));
end

function cal=prepareFlight234(a,hlc,folder)
% Actual HLC instance, actual physical parameter vector and current hover state.
% Use the verified generated HLC equations. A_f is EXACT for this affine Vfd.
% G is a LOCAL finite-difference sensitivity at the preflight equilibrium.
% No claim about its value later in flight or closed-loop stability.
tt234=tic;par=hlc.param;P=[a.parameter.get(["mass","jx","jy","jz","gravity","loadmass","cableL"]),0,0];
st=a.plant.state;x=[st.getq('compact');st.w;st.pL;st.vL;st.pT;st.wL];
x=double(x(:));j=zeros(28,1);j(1:3)=st.pL;j(4)=st.q(3);
assert(numel(x)==19&&all(isfinite(x))&&norm(st.vL)+norm(st.w)+norm(st.wL)<1e-10,'REV235:PreflightRest','Preflight calibration requires a finite 19-state rest condition.');
% Input limits are READ from the verified HLC source, not new limits.
f=which('HLC_SUSPENDED_LOAD_CBF_REAL');
assert(~isempty(f),'REV235:InputBoxSource','Cannot locate the active HLC source.');
txt=readUtf8169(f);
[lo,hi]=readInputBox235(txt);
writetable(table(["T";"tauX";"tauY";"tauZ"],lo,hi,'VariableNames',{'input','lower','upper'}),fullfile(folder,'INPUT_BOUNDS_SOURCE_SUMMARY_235.csv'));
writetable(table(string(f),string(hash169(txt)),'VariableNames',{'sourcePath','sourceSHA256'}),fullfile(folder,'INPUT_BOUNDS_PROVENANCE_SUMMARY_235.csv'));
[u0,rc,vf0]=rawMap212(hlc,par,P,x,j);
assert(all(isfinite(u0))&&isfinite(rc)&&rc>sqrt(eps),'REV235:PreflightMap','HLC nominal map is nonfinite or ill-conditioned at preflight.');
head=min(u0-lo,hi-u0);
assert(all(head>0),'REV235:NoHoverHeadroom','Nominal HLC input has no positive symmetric input headroom.');
% The characteristic speed sqrt(g L) only sets numerical differentiation
% step size, not the controller gain or an input bound.
h=eps^(1/3)*sqrt(P(5)*P(7));assert(isfinite(h)&&h>0,'REV235:DiffStep','Invalid numerical differentiation step.');
A=zeros(numel(vf0),3);
for k=1:3
 q=j;q(4+k)=q(4+k)+1;
 vf=hlc.Vfd_SuspendedLoadxyDst(par.dt,x,q.',par.F1);
 A(:,k)=vf(:)-vf0(:);
 % Exact-affine structural witness at a second value.
 q=j;q(4+k)=q(4+k)-.5;
 vm=hlc.Vfd_SuspendedLoadxyDst(par.dt,x,q.',par.F1);
 assert(norm(vm(:)-vf0(:)+.5*A(:,k),inf)<=1e-10*max(1,norm(A(:,k),inf)),'REV235:VfdAffine','First-layer affine-map check failed.');
end
assert(all(isfinite(A(:))),'REV235:FirstLayerSensitivity','Nonfinite first-layer sensitivity.');
[~,S,V]=svd(A,0);sv=diag(S);
tol=max(size(A))*eps(max([sv;0]));rk=sum(sv>tol);
Pf=eye(3)-V(:,1:rk)*V(:,1:rk).';Pf=(Pf+Pf.')/2;
assert(norm(A*Pf,'fro')<=1e-10*max(1,norm(A,'fro')),'REV235:Projector','Nullspace residual exceeded tolerance.');
J1=jac234(hlc,par,P,x,j,h);J2=jac234(hlc,par,P,x,j,h/2);
G1=diag(1./head)*J1;G=diag(1./head)*J2;
rel=norm(G-G1,'fro')/max(1,norm(G,'fro'));
assert(isfinite(rel)&&rel<1e-3,'REV235:DerivativeRefinement','Local sensitivity failed numerical refinement.');
sh=norm(G*Pf,2);sf=norm(G*(eye(3)-Pf),2);
rho=blendWeight234(sh,sf);
cal=struct('Pf',Pf,'rho',rho,'A',A,'G',G,'sh',sh,'sf',sf,'rank',rk);
writetable(array2table(A,'VariableNames',{'vx','vy','vz'}),fullfile(folder,'FIRST_LAYER_MATRIX_SUMMARY_235.csv'));
writetable(array2table(Pf,'VariableNames',{'vx','vy','vz'}),fullfile(folder,'NULLSPACE_MATRIX_SUMMARY_235.csv'));
writetable(array2table(G,'VariableNames',{'vx','vy','vz'}),fullfile(folder,'NORMALIZED_INPUT_JACOBIAN_SUMMARY_235.csv'));
writetable(table(["T";"tauX";"tauY";"tauZ"],lo,hi,u0,head,'VariableNames',{'input','lower','upper','hoverInput','symmetricHeadroom'}),fullfile(folder,'INPUT_HEADROOM_SUMMARY_235.csv'));
writetable(table(rk,sh,sf,rho,h,rel,rc,norm(A*Pf,'fro'),1000*toc(tt234),'VariableNames',{'firstLayerRank','nullSensitivity','firstLayerSensitivity','rho','differenceStep','relativeRefinement','hoverRcond','nullResidual','preflightMs'}),fullfile(folder,'PREFLIGHT_CALIBRATION_SUMMARY_235.csv'));
fprintf('[REV235 preflight] rank=%d sh=%.9g sf=%.9g rho=%.9g\n',rk,sh,sf,rho);
end


function [lo,hi]=readInputBox235(txt)
% Verified HLC source declares one literal numeric vector per line.
% No eval, no defaults, no guessed bounds. Fail explicitly for unsupported syntax.
lo=readBound235(txt,'low');hi=readBound235(txt,'high');
assert(all(hi>lo),'REV235:InputBox','HLC input upper limits must exceed lower limits.');
end

function v=readBound235(txt,name)
L=regexp(char(txt),'\r\n|\n|\r','split');
pat=['^[ \t]*',name,'[ \t]*=[ \t]*\[([^\]]+)\][ \t]*;[ \t]*(%.*)?$'];
hits={};
for k=1:numel(L)
 t=regexp(L{k},pat,'tokens','once');
 if ~isempty(t),hits{end+1}=t{1};end %#ok<AGROW>
end
assert(numel(hits)==1,'REV235:InputBoxSource',...
 'Expected exactly one literal numeric assignment for HLC %s; found %d.',name,numel(hits));
tokens=regexp(strtrim(hits{1}),'[ \t,;]+','split');
assert(numel(tokens)==4,'REV235:InputBox','HLC %s must contain four numeric entries.',name);
p='^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?$';
for k=1:4
 assert(~isempty(regexp(tokens{k},p,'once')),'REV235:InputBox','Nonliteral HLC %s entry: %s',name,tokens{k});
end
v=str2double(tokens(:));
assert(isreal(v)&&all(isfinite(v)),'REV235:InputBox','Invalid numeric entries in HLC %s.',name);
end

function inputBoxSelftest235(folder)
% Literal fixture is for parser validation only. Flight bounds always come from actual HLC.
fixture=sprintf('%% low = [9;9;9;9];\r\n    low  = [0;-1;-1;-1];\r\n\thigh = [20;1;1;1]; %% actual\r\n');
[lo,hi]=readInputBox235(fixture);
assert(isequal(lo,[0;-1;-1;-1])&&isequal(hi,[20;1;1;1]),'REV235:ParserFixture','Known HLC-format fixture failed.');
[lo,hi]=readInputBox235(sprintf(' low = [ -2e-1, -1, -.5, -2 ];\n high = [ 2e1, 2, .5, 3 ];\n'));
assert(isequal(lo,[-.2;-1;-.5;-2])&&isequal(hi,[20;2;.5;3]),'REV235:ParserFixture','Numeric syntax fixture failed.');
bad={sprintf('high=[20;1;1;1];\n'),...
 [fixture sprintf('low=[0;-1;-1;-1];\n')],...
 strrep(fixture,'[0;-1;-1;-1]','[0;-1;foo;-1]'),...
 strrep(fixture,'[20;1;1;1]','[0;1;1;1]'),...
 strrep(fixture,'[20;1;1;1]','[20;1;1]')};
for k=1:numel(bad)
 rejected=false;
 try,readInputBox235(bad{k});catch ME,rejected=startsWith(ME.identifier,'REV235:InputBox');end
 assert(rejected,'REV235:ParserFixture','Invalid input-box fixture %d was not rejected.',k);
end
writetable(table(2,5,true,'VariableNames',{'validCases','invalidCases','passed'}),fullfile(folder,'INPUT_BOX_SELFTEST_235.csv'));
end

function J=jac234(hlc,par,P,x,j,h)
J=zeros(4,3);
for k=1:3
 jp=j;jm=j;jp(4+k)=jp(4+k)+h;jm(4+k)=jm(4+k)-h;
 [up,rp]=rawMap212(hlc,par,P,x,jp);[um,rm]=rawMap212(hlc,par,P,x,jm);
 assert(all(isfinite([up;um]))&&min(rp,rm)>sqrt(eps),'REV235:DiffMap','Perturbed HLC map is nonfinite or ill-conditioned.');
 J(:,k)=(up-um)/(2*h);
end
end

function rho=blendWeight234(sh,sf)
assert(isfinite(sh)&&isfinite(sf)&&sh>=0&&sf>=0,'REV235:Scale','Invalid normalized input sensitivity.');
m=hypot(sh,sf);
if m==0,rho=1;else,rho=(sh/m)^2;end
end

function [d,dR,dN,dB]=preflightDemand234(n,w,e,active,cal)
% Closed-gate only. Blend two existing dissipative demands.
% The additional first-layer term is not required to vanish.
% All calibration is frozen for this flight.
p=cal.Pf*n;a=dot(n,e);b=dot(p,e);m=0;
if a>0&&b>0,m=min(a,b);elseif a<0&&b<0,m=max(a,b);end
q=-.5*w*m;qn=-.5*w*a;
if ~active,q=min(0,q);qn=min(0,qn);end
dR=p*q;dN=n*qn;
dB=dR;
if isfield(cal,'block236')&&cal.block236
 % Keep both within-layer demands, reduce only cross-layer coupling.
 % Same preflight rho, no new gain, no additional HLC evaluation.
 qf=n-p;
 qh=-.5*w*dot(p,e);qv=-.5*w*dot(qf,e);
 if ~active,qh=min(0,qh);qv=min(0,qv);end
 dB=p*qh+qf*qv;
 d=dB+cal.rho*(dN-dB);
else
 d=dR+cal.rho*(dN-dR);
end
end

function preflightSelftest234(folder)
old=rng;cl=onCleanup(@()rng(old));rng(234,'twister'); %#ok<NASGU>
N=10000;positiveWork=0;normExcess=0;nullErr=0;blendErr=0;rotErr=0;horizontalErr=0;costErr=0;
for k=1:N
 [U,~]=qr(randn(3));rk=mod(k,3);Pf=U(:,1:3-rk)*U(:,1:3-rk).';
 G=randn(4,3);sh=norm(G*Pf,2);sf=norm(G*(eye(3)-Pf),2);
 rho=blendWeight234(sh,sf);cal=struct('Pf',Pf,'rho',rho);
 n=randn(3,1);n=n/norm(n);e=randn(3,1);w=rand;active=mod(k,2)==0;
 [d,dR,dN]=preflightDemand234(n,w,e,active,cal);
 positiveWork=max(positiveWork,dot(e,d));normExcess=max(normExcess,norm(d)-norm(dN));
 nullErr=max(nullErr,norm((eye(3)-Pf)*dR));
 blendErr=max(blendErr,norm((eye(3)-Pf)*(d-rho*dN)));
 [O,~]=qr(randn(3));c2=struct('Pf',O*Pf*O.','rho',rho);
 rotErr=max(rotErr,norm(preflightDemand234(O*n,w,O*e,active,c2)-O*d));
 n=U(:,1);[d,~,dN]=preflightDemand234(n,w,e,active,cal);
 horizontalErr=max(horizontalErr,norm(d-dN));
 fun=@(r)sh^2*(1-r)^2+sf^2*r^2;
 costErr=max(costErr,fun(rho)-min(fun(0),fun(1)));
end
assert(max([positiveWork,normExcess,nullErr,blendErr,rotErr,horizontalErr,costErr])<1e-10,'REV235:AlgebraFixture','Preflight algebra fixture failed.');
% Exercise the actual generalCore, including onset, carry filter and open gate parity.
o=stallOptions162(directionOptions158(),.025);o.phase200=true;o.track211=false;o.geoDamping=false;o.detourEnabled=false;o.stallAssist178=false;o.stallContinuous180=false;
r=o;r.preflight234=true;beta=-expm1(-.025/.15);z=zeros(3,1);q=emptyPartial164();checks=0;filterErr=0;
for i=1:200
 [n,w]=localDirection(randn(3,1)*.1,o);e=randn(3,1);ep=randn(3,1);
 r.calibration234=struct('Pf',diag([1,1,0]),'rho',rand);
 for active=[false,true]
 for gate=[false,true]
 for mode=[0,1,2]
  st=phaseInit151();st.mode=mode;st.trackingError(:,2)=randn(3,1)*.1;
  [c,ss,~,d]=generalCore(st,active,gate,gate,ep,e,n,w,beta,r,z,0,q);
  [cb,sb,~,db]=generalCore(st,active,gate,gate,ep,e,n,w,beta,o,z,0,q);
  if mode==0&&~active||gate&&~active
   assert(isequaln(c,cb)&&isequaln(ss,sb)&&isequaln(d,db),'REV235:UnchangedBranch','Unchanged trajectory branch differs from comparator.');
  else
   want=preflightDemand234(n,w,e,active,r.calibration234);a=st.trackingError(:,2);if mode==0,a=-e;end
   f=norm(c(:,2)-e-((1-beta)*a+beta*want));filterErr=max(filterErr,f);
   assert(norm(d-want)<1e-12&&f<1e-12&&ss.mode==1,'REV235:Core','Preflight core/filter fixture failed.');
  end
  checks=checks+1;
 end
 end
 end
end
writetable(table(N,checks,positiveWork,normExcess,nullErr,blendErr,rotErr,horizontalErr,costErr,filterErr,'VariableNames',{'randomCases','coreCases','maxPositiveWork','maxNormExcess','maxNullResidual','maxBlendResidual','maxRotationResidual','maxNullDirectionDifference','maxCostExcess','maxFilterError'}),fullfile(folder,'PREFLIGHT_SELFTEST_235.csv'));
end

function preflightAudit234(folder,D,X,B,o)
N=height(D);e=X(1:N,16:18)-B(:,5:7);active=D.prevActive==1;gate=D.prevGate==1&~active;
ix=find(string(D.phase)=="CARRY"&~gate);R=zeros(numel(ix),9);cal=o.calibration234;isBlock=isfield(cal,'block236')&&cal.block236;
for u=1:numel(ix)
 k=ix(u);[n,w]=localDirection(B(k,5:7).',o);ek=e(k,:).';
 [d,dR,dN,dB]=preflightDemand234(n,w,ek,active(k),cal);
 actual=[D.desiredTrackingX(k);D.desiredTrackingY(k);D.desiredTrackingZ(k)];
 if isBlock
  p=cal.Pf*n;q=n-p;
  ch=-.5*w*dot(p,ek);cf=-.5*w*dot(q,ek);
  if ~active(k),ch=min(0,ch);cf=min(0,cf);end
  expectedB=p*ch+q*cf;
  layerResidual=norm(cal.A*(d-cal.rho*dN-(1-cal.rho)*q*cf));
  blockResidual=norm(dB-expectedB);
 else
  layerResidual=norm(cal.A*(d-cal.rho*dN));blockResidual=0;
 end
 boundExcess=max(0,norm(d)-.5*w*norm(ek));
 inactiveAdvance=0;if ~active(k),inactiveAdvance=max(0,dot(n,d));end
 R(u,:)=[D.time(k),norm(actual-d),dot(ek,d),norm(dN),norm(dR),layerResidual,blockResidual,boundExcess,inactiveAdvance];
end
assert(max([0;R(:,2)])<1e-9&&max([0;R(:,3)])<1e-9&&max([0;R(:,6)])<1e-7&&max([0;reshape(R(:,7:9),[],1)])<1e-9,'REV236:ActualDemand','Recorded preflight demand or algebraic property failed.');
writetable(table(numel(ix),cal.rho,max([0;R(:,2)]),max([0;R(:,3)]),max([0;R(:,6)]),'VariableNames',{'closedCarryCycles','rho','maxDemandError','maxPositiveWork','maxLayerBlendResidual'}),fullfile(folder,'PREFLIGHT_FLIGHT_AUDIT_SUMMARY_235.csv'));
if isBlock
 writetable(table(numel(ix),cal.rho,max([0;R(:,7)]),max([0;R(:,8)]),max([0;R(:,9)]),'VariableNames',{'closedCarryCycles','crossLayerRho','maxBlockResidual','maxNormBoundExcess','maxInactiveAdvance'}),fullfile(folder,'BLOCK_FLIGHT_AUDIT_SUMMARY_236.csv'));
end
end


function blockSelftest236(folder)
% Independent algebra and actual core/filter check. No flight or HLC solves.
old=rng;cl=onCleanup(@()rng(old));rng(236,'twister'); %#ok<NASGU>
N=10000;work=0;bound=0;rotate=0;pure=0;inactive=0;blockErr=0;psdErr=0;
for k=1:N
 [U,~]=qr(randn(3));r=1+mod(k,2);Pf=U(:,1:r)*U(:,1:r).';G=randn(4,3);
 rho=blendWeight234(norm(G*Pf,2),norm(G*(eye(3)-Pf),2));
 cal=struct('Pf',Pf,'rho',rho,'block236',true);
 n=randn(3,1);n=n/norm(n);e=randn(3,1);w=rand;active=mod(k,2)==0;
 [d,~,dn,db]=preflightDemand234(n,w,e,active,cal);
 p=Pf*n;q=n-p;K=p*p.'+q*q.';K=rho*(n*n.')+(1-rho)*K;
 psdErr=max([psdErr,-min(eig((K+K.')/2)),norm(K,2)-1]);
 if active,blockErr=max(blockErr,norm(d+.5*w*K*e));end
 work=max(work,dot(e,d));bound=max(bound,norm(d)-.5*w*norm(e));
 if ~active,inactive=max(inactive,dot(n,d));end
 [O,~]=qr(randn(3));c2=cal;c2.Pf=O*Pf*O.';
 rotate=max(rotate,norm(preflightDemand234(O*n,w,O*e,active,c2)-O*d));
 for i=[1,3]
  [dd,~,nn]=preflightDemand234(U(:,i),w,e,active,cal);
  pure=max(pure,norm(dd-nn));
 end
end
assert(max([work,bound,rotate,pure,inactive,blockErr,psdErr])<1e-10,...
 'REV236:Algebra','Layer block algebra fixture failed.');
o=stallOptions162(directionOptions158(),.025);o.phase200=true;o.track211=false;o.geoDamping=false;o.detourEnabled=false;o.stallAssist178=false;o.stallContinuous180=false;
r=o;r.preflight234=true;beta=-expm1(-.025/.15);z=zeros(3,1);part=emptyPartial164();checks=0;ferr=0;
for i=1:200
 [n,w]=localDirection(randn(3,1)*.1,o);e=randn(3,1);ep=randn(3,1);
 r.calibration234=struct('Pf',diag([1,1,0]),'rho',rand,'block236',true);
 for active=[false,true]
  for gate=[false,true]
   for mode=[0,1,2]
    st=phaseInit151();st.mode=mode;st.trackingError(:,2)=randn(3,1)*.1;
    [c,ss,~,d]=generalCore(st,active,gate,gate,ep,e,n,w,beta,r,z,0,part);
    [cb,sb,~,db]=generalCore(st,active,gate,gate,ep,e,n,w,beta,o,z,0,part);
    if (mode==0&&~active)||(gate&&~active)
     assert(isequaln(c,cb)&&isequaln(ss,sb)&&isequaln(d,db),'REV236:Branch','Unchanged branch differs.');
    else
     want=preflightDemand234(n,w,e,active,r.calibration234);a=st.trackingError(:,2);if mode==0,a=-e;end
     f=norm(c(:,2)-e-((1-beta)*a+beta*want));ferr=max(ferr,f);
     assert(norm(d-want)<1e-12&&f<1e-12&&ss.mode==1,'REV236:Core','Core/filter fixture failed.');
    end
    checks=checks+1;
   end
  end
 end
end
writetable(table(N,checks,work,bound,rotate,pure,inactive,blockErr,psdErr,ferr,...
 'VariableNames',{'randomCases','coreCases','maxPositiveWork','maxNormBoundExcess','maxRotationResidual','maxPureLayerDifference','maxInactiveAdvance','maxActiveMatrixResidual','maxPSDOrNormViolation','maxFilterError'}),fullfile(folder,'BLOCK_SELFTEST_236.csv'));
end


function commonSource238(root,folder)
f=which('CBF_TRAJ_T238_COMMON');
expected=fullfile(root,'CBF_TRAJ_T238_COMMON.m');
assert(~isempty(f)&&strcmpi(f,expected),'REV238:CommonPath','Extracted common kernel must resolve to the file beside the test.');
h=hash169(readUtf8169(f));
want='5c18cab1373f1512683499b6fbab385665181268d8d1fceeb15efff112489022';
writetable(table(string(f),string(h),string(want),strcmp(h,want),'VariableNames',{'source','actualSHA256','expectedSHA256','match'}),fullfile(folder,'COMMON_SOURCE_SUMMARY_238.csv'));
assert(strcmp(h,want),'REV238:CommonHash','Extracted common kernel source differs from the verified test bundle.');
f=which('CBF_TRAJ_REFERENCE_T239');expected=fullfile(root,'CBF_TRAJ_REFERENCE_T239.m');
assert(~isempty(f)&&strcmpi(f,expected),'REV239:WrapperPath','Wrapper must resolve beside test.');
h=hash169(readUtf8169(f));want='9296c62a86bf5e4d655e5b7f0d54298af39cd1065f9a791468eec0ae19a68e12';
writetable(table(string(f),string(h),string(want),strcmp(h,want),'VariableNames',{'source','actualSHA256','expectedSHA256','match'}),fullfile(folder,'WRAPPER_SOURCE_SUMMARY_239.csv'));
assert(strcmp(h,want),'REV239:WrapperHash','Unexpected wrapper source.');
end

function d=stripTime238(d)
% Timing is measured separately, all other returned fields must match.
for name={'geometryMs','detourMs'}
 if isfield(d,name{1}),d=rmfield(d,name{1});end
end
% In T cont204 is disabled; its time entry is zero in both implementations.
end

function migrationFixture238(o,beta,folder)
% No flight, no plant propagation. Exercise external step and actual event
% conversion on synthetic physical profiles; do not invent a CBF direction.
s0=CBF_TRAJ_T238_COMMON('reset');s=s0;
j=zeros(28,1);j(1:3)=[1;2;3];j(4)=.3;j(5:7)=[.2;.1;0];j(8)=.01;j(9:28)=(1:20)'*.001;
p=j(1:3)+[.1;-.2;0];v=j(5:7);pd=p+[0;0;2];
nom=[8;0;0;0]*[1,0,0];
pkt=struct('status','FIXTURE','valid',false,'nominal',nom,'applied',nom,'returnEligible',false);
P=repmat(pkt,6,1);
P(2).valid=true;P(2).returnEligible=false; % failed but no physical change
P(3).valid=true;P(3).returnEligible=false;P(3).applied(1,:)=[8,4,-4]; % failed but physical change
P(4).valid=false; % invalid while carrying
P(5).valid=true;P(5).returnEligible=false; % no return authority
P(6).valid=true;P(6).returnEligible=true;
R=nan(6,6);
for k=1:6
 d=CBF_TRAJ_PHYSICAL_EVENT(P(k));
 ev=struct('active',d.active,'returnGate',d.returnGate,'same204',false);
 [ss,jj,dd,qq]=candidateStep164(s,ev,p,v,pd,j,[],beta,o,'GUARDED_XYZ');
 [sn,jn,dn,qn]=CBF_TRAJ_T238_COMMON('step',s,ev,p,v,pd,j,[],beta,o);
 assert(isequaln(ss,sn)&&isequaln(jj,jn)&&isequaln(stripTime238(dd),stripTime238(dn))&&isequaln(rmfield(qq,'ms'),rmfield(qn,'ms')),'REV238:FixtureParity','Fixture %d differs.',k);
 assert(isequal(jn([4,8:28]),j([4,8:28])),'REV238:FixtureJet','Unexpected non-PV correction.');
 if k<=2,assert(isequaln(sn,s0)&&isequaln(jn,j),'REV238:FalseOnset','Unconfirmed intervention started correction.');end
 if k>=3&&k<=5,assert(sn.mode==1&&sn.returnAuthority174==0&&~qn.applied,'REV238:FailedGate','Invalid/failed interval started return.');end
 s=sn;R(k,:)=[k,double(d.valid),double(d.active),double(d.returnGate),sn.mode,sn.returnAuthority174];
end
assert(isequaln(CBF_TRAJ_T238_COMMON('reset'),s0),'REV238:ResetParity','Reset did not restore initial state.');
writetable(array2table(R,'VariableNames',{'fixture','valid','active','returnGate','phase','returnAuthority'}),fullfile(folder,'COMMON_FIXTURE_SUMMARY_238.csv'));
end

function writeParity238(folder,A,n,N,H)
A=A(1:n,:);ok=isfinite(A(:,1));bad=ok&(A(:,1)~=1|A(:,2)~=0|A(:,3)~=1);
m=A(ok,4);
writetable(table(N,n,nnz(ok),nnz(bad),max([0;A(ok,2)]),max([0;m]),pct152(m,95),nnz(ok)==n&&~any(bad)&&n==N,'VariableNames',{'plannedIntervals','recordedIntervals','comparedIntervals','mismatches','maxJetDifference','maxShadowMs','p95ShadowMs','fullParity'}),fullfile(folder,'COMMON_PARITY_SUMMARY_238.csv'));
ix=find(bad|~ok);
if ~isempty(ix)
 writetable(array2table([(ix-1)*H,A(ix,:)],'VariableNames',{'time','stateMatch','jetError','diagnosticMatch','shadowMs'}),fullfile(folder,'COMMON_PARITY_MISMATCH_SUMMARY_238.csv'));
end
end

function R=sameState238(s,ev,p,v,pd,before,parts,beta,o,method,after,g,hlc,par,P,x,j,raw)
% N shadow: ONLY closed-gate preflight demand differs. Retain all N/T common
% geometry, filters and state. HLC formula probes on already saved state
% and its actual yaw-adjusted jet. Not a physical rollout or alternate input.
R=nan(1,19);R(1)=1;
on=o;on.preflight234=false;
[~,jn,gn,~]=candidateStep164(s,ev,p,v,pd,before,parts,beta,on,method);
dj=jn(5:7)-after(5:7);
R(2:4)=dj(:).';R(5)=norm(dj);R(6:8)=g.desiredTracking(:).';R(9:11)=gn.desiredTracking(:).';
% First establish exact correspondence to the recorded HLC raw evaluation.
try
 [ut,rt]=rawMap212(hlc,par,P,x,j);
 jnH=j;jnH(5:7)=j(5:7)+dj;
 [un,rn]=rawMap212(hlc,par,P,x,jnH);
 R(12)=max(abs(ut-raw));R(13)=rt;R(14)=rn;
 if all(isfinite([ut;un;raw]))&&isfinite(rt)&&isfinite(rn)&&R(12)<=1e-8*(1+norm(raw,inf))
  R(15:18)=(un-ut).';R(19)=1;
 else,R(19)=0;end
catch
 R(19)=0;
end
end

function writeShadow238(folder,A,n,H)
A=A(1:n,:);ix=find(A(:,1)==1);
cols={'checked','deltaVx_N_minus_T','deltaVy_N_minus_T','deltaVz_N_minus_T','deltaVNorm','T_demandX','T_demandY','T_demandZ','N_demandX','N_demandY','N_demandZ','rawReplayError','rcondT','rcondN','deltaThrustNminusT','deltaTauX','deltaTauY','deltaTauZ','validRawReplay'};
Q=array2table([(ix-1)*H,A(ix,:)],'VariableNames',[{'time'},cols]);
% Full-rate focused data only. Small compared to previous archives.
writetable(Q,fullfile(folder,'XZ_SAME_STATE_TRACE_SUMMARY_238.csv'));
valid=Q.validRawReplay==1;changed=Q.deltaVNorm>1e-10;first=find(changed,1);firstTime=NaN;if ~isempty(first),firstTime=Q.time(first);end
d=Q{valid,{'deltaThrustNminusT','deltaTauX','deltaTauY','deltaTauZ'}};
peak=max([zeros(1,4);abs(d)],[],1);
writetable(table(height(Q),nnz(changed),firstTime,nnz(valid),nnz(~valid),max([0;Q.deltaVNorm]),peak(1),peak(2),peak(3),peak(4),'VariableNames',{'checked','changed','firstChangedTime','validRawReplays','invalidRawReplays','maxDeltaV','maxAbsDeltaThrust','maxAbsDeltaTauX','maxAbsDeltaTauY','maxAbsDeltaTauZ'}),fullfile(folder,'XZ_SAME_STATE_SUMMARY_238.csv'));
end

function coverage238(bundle,sections,method,windows)
R=cell(0,7);
for k=1:numel(sections)
 if ~strcmp(method{k},'MOTION_LAYER_BLOCK236'),continue;end
 F=dir(fullfile(bundle,sections{k},'**','COMMON_PARITY_SUMMARY_238.csv'));planned=round(windows(k)/.025);
 if numel(F)~=1,R(end+1,:)={string(sections{k}),planned,0,0,NaN,NaN,false};continue;end
 T=readtable(fullfile(F.folder,F.name));
 R(end+1,:)={string(sections{k}),planned,T.recordedIntervals,T.comparedIntervals,T.mismatches,T.maxJetDifference,logical(T.fullParity)&&T.comparedIntervals==planned};
end
T=cell2table(R,'VariableNames',{'section','planned','recorded','compared','mismatches','maxJetDifference','fullParity'});
writetable(T,fullfile(bundle,'COMMON_PARITY_ALL_SUMMARY_238.csv'));writetable(T,fullfile(bundle,'WRAPPER_PARITY_ALL_SUMMARY_239.csv'));
assert(all(T.fullParity),'REV238:Coverage','At least one planned T run lacks complete extracted-kernel parity.');
end
