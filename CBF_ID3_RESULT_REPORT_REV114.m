function report = CBF_ID3_RESULT_REPORT_REV114(logMatPath)
% CBF_ID3_RESULT_REPORT_REV114 (REV114 display only)
% Single-file result analysis and plot generator for ID3 simulation logs.
% - No new folders are created in the working directory.
% - Display only: no files or folders are written.
% - Prints a compact summary and auto-generated discussion notes.
% - Primary statistics are flight only; repair = nominal infeasible or QP failure.
% - Original reference is reconstructed from rounded display pre or xd when no TRAJ record.
% - Geometry/angle bounds in local_default_config are supplied scenario settings.
%
% Usage:
%   CBF_ID3_RESULT_REPORT_REV114
%   CBF_ID3_RESULT_REPORT_REV114('iikannji_Log(27-Nov-2026_05_48_07).mat')
%
% Assumptions for the current project:
%   sensor.output = [pUAV(3), attEuler(3), pLoad(3), qCable(3)]
%   controller.xd(1:3) = corrected load target position
%   controller.input(1:4) = applied [T, tau_x, tau_y, tau_z]
%   controller.cbf.nominalRaw(1:4) = nominal input before CBF correction
%   display lines contain CBF and TRAJ information.

% Default file: change this name for another run, or pass a full path.
if nargin < 1 || isempty(logMatPath)
    logMatPath = 'iikannji_Log(27-Nov-2026_05_48_07).mat';
end
logMatPath = char(logMatPath);
[~,~,ext] = fileparts(logMatPath);
if isempty(ext), logMatPath = [logMatPath '.mat']; end
rootDir = fileparts(mfilename('fullpath'));
[folderArg,~,~] = fileparts(logMatPath);
if isempty(folderArg)
    candidate = fullfile(rootDir,'Data','Sim_data',logMatPath);
    if exist(candidate,'file')==2, logMatPath=candidate;
    elseif exist(logMatPath,'file')~=2, logMatPath=fullfile(rootDir,logMatPath); end
elseif exist(logMatPath,'file')~=2
    logMatPath=fullfile(rootDir,logMatPath);
end
assert(exist(logMatPath,'file')==2,'File not found: %s (current folder: %s)',logMatPath,pwd);
[okPath,pathInfo] = fileattrib(logMatPath);
assert(okPath,'Cannot resolve log path: %s',logMatPath);
logMatPath = pathInfo.Name;
fprintf('Reading: %s\n',logMatPath);

cfg = local_default_config();

S = load(logMatPath,'log');
assert(isfield(S,'log'),'MAT file does not contain variable "log".');
log = S.log;

agent = log.Data.agent(1);
ctrl = agent.controller.result;
sens = agent.sensor.result;
N = min(numel(ctrl), numel(sens));
assert(N>0,'No controller/sensor samples found.');

rawDisplay = {};
if isfield(log.Data,'display') && ~isempty(log.Data.display)
    d = log.Data.display;
    d = d(:);
    rawDisplay = cell(numel(d),1);
    for i = 1:numel(d)
        rawDisplay{i} = char(local_item(d,i));
    end
end
if ~isempty(rawDisplay)
    N = min(N, numel(rawDisplay));
    rawDisplay = rawDisplay(1:N);
else
    rawDisplay = repmat({''},N,1);
end
ctrl = ctrl(1:N);
sens = sens(1:N);

% The logger includes initialization, takeoff, and a final stop record at t=0.
% Use the longest contiguous flight sequence, excluding the startup duplicate.
parsedAll = local_parse_display(rawDisplay);
isFlight = cellfun(@(v) ~isempty(regexp(v,'^f\s+','once')),rawDisplay);
valid = isFlight & isfinite(parsedAll.time);
starts = find(valid & [true; ~valid(1:end-1) | diff(parsedAll.time)<=0]);
ends = find(valid & [~valid(2:end) | diff(parsedAll.time)<=0; true]);
assert(~isempty(starts) && numel(starts)==numel(ends),'No contiguous flight records found in display.');
[~,longest] = max(ends-starts+1);
idx = (starts(longest):ends(longest)).';
assert(numel(idx)>1,'No valid flight interval.');
rawDisplay = rawDisplay(idx);
ctrl = ctrl(idx); sens = sens(idx);
N = numel(idx);
rawt = [];
if isfield(log.Data,'t') && numel(log.Data.t)>=max(idx)
    rawt = double(log.Data.t(idx)); rawt = rawt(:);
end
fprintf('Flight samples: %d (original indices %d..%d)\n',N,idx(1),idx(end));

% ---------- extract numeric arrays ----------
inputU = nan(N,4);
nominalU = nan(N,4);
cbfU = nan(N,4);
cbfMod = false(N,1);
cbfElapsedMs = nan(N,1);
ctrlTotalMs = nan(N,1);
cbfSuccess = nan(N,1);
nominalFeasible = nan(N,1);
cbfStatus = cell(N,1);
cbfMaxViolation = nan(N,1);
xd = nan(N,28);
x  = nan(N,19);
sensorY = nan(N,12);

for i = 1:N
    c = local_item(ctrl,i);
    s = local_item(sens,i);
    inputU(i,:) = local_row(c.input,4);
    nominalU(i,:) = local_row(c.cbf.nominalRaw,4);
    cbfU(i,:) = local_row(c.cbf.input,4);
    cbfMod(i,1) = logical(c.cbf.modified);
    cbfElapsedMs(i,1) = double(c.cbf.elapsedMs);
    ctrlTotalMs(i,1) = 1000*double(c.controllertime_total);
    cbfSuccess(i,1) = double(c.cbf.success);
    nominalFeasible(i,1) = double(c.cbf.nominalFeasible);
    cbfStatus{i,1} = char(c.cbf.status);
    cbfMaxViolation(i,1) = double(c.cbf.maxViolation);
    xd(i,1:min(numel(c.xd),28)) = local_row(c.xd,min(numel(c.xd),28));
    x(i,1:min(numel(c.x),19)) = local_row(c.x,min(numel(c.x),19));
    sensorY(i,1:min(numel(s.output),12)) = local_row(s.output,min(numel(s.output),12));
end

% sensor.output convention used in this project
pDrone = sensorY(:,1:3);
eulerRPY = sensorY(:,4:6);   % [roll pitch yaw]
pLoad  = sensorY(:,7:9);
qCable = sensorY(:,10:12);   % [qx qy qz], nominally [0 0 -1]

% corrected target from controller
corrTarget = xd(:,1:3);

% parse display lines
parsed = local_parse_display(rawDisplay);

time = parsed.time;
assert(all(isfinite(time)) && all(diff(time)>0),'Invalid flight timestamps.');
if numel(rawt)==N && all(isfinite(rawt)) && all(abs(rawt-time)<0.00051)
    time = rawt;
end
cfg.sampleTimeFallback = median(diff(time));
geom = local_geometry(sens,cfg.obstacles);

% Corrected reference: exact controller xd. Original reference: display pre
% (rounded to 3 decimals) when present. In non-correction records xd is
% the original reference; missing values during correction are not imputed.
trajTarget = corrTarget;
nomTarget = parsed.sloadPre;
missNom = any(isnan(nomTarget),2);
noCorrection = cellfun(@isempty,parsed.mode) | strcmp(parsed.mode,'NOMINAL');
useXd = missNom & noCorrection;
nomTarget(useXd,:) = corrTarget(useXd,:);
nomSource = repmat({'DISPLAY_PRE_ROUNDED'},N,1);
nomSource(useXd) = {'XD_NO_TRAJ_RECORD'};
nomSource(missNom & ~useXd) = {'MISSING'};

% trajectory correction offset
trajOffset = trajTarget - nomTarget;

% input correction
if all(all(isnan(nominalU)))
    dU = nan(N,4);
else
    dU = inputU - nominalU;
end
% Primary timing: nominal infeasible or failed (not tiny numerical dU).
repairMask = nominalFeasible==0 | cbfSuccess==0;
modifiedMask = cbfMod;


% angle constraints
roll = eulerRPY(:,1);
pitch = eulerRPY(:,2);
% UAV tilt angle relative to world z-axis: acos(e3^T R e3) = acos(cos(phi)cos(theta))
droneTiltDeg = real(acosd(max(-1,min(1,cos(roll).*cos(pitch)))));
droneTiltMarginDeg = cfg.maxDroneTiltDeg - droneTiltDeg;

qz = qCable(:,3);
qz = max(-1,min(1,qz));
cableTiltDeg = real(acosd(max(-1,min(1,-qz))));
cableTiltMarginDeg = cfg.maxCableTiltDeg - cableTiltDeg;

groundMargin = pLoad(:,3) - cfg.groundHeight;

% active obstacle chain parsed from display
[chainNames,chains,chainSummary] = local_chains(ctrl,time);
obsIdx = startsWith(chainNames,'CABLE_') & ~strcmp(chainNames,'CABLE_TILT') | ...
    startsWith(chainNames,'DRONE_SPHERE_') | startsWith(chainNames,'LOAD_SPHERE_') | startsWith(chainNames,'LOAD_PROTECT_SPHERE_');
hPsi = nan(N,5);
if any(obsIdx), hPsi = min(chains(:,:,obsIdx),[],3,'omitnan'); end
% No observed row is NaN, never a fabricated zero. Different relative degrees
% are kept separate in chainSummary. Ground is the saved support constraint.
ig = find(strcmp(chainNames,'GROUND_CABLE'),1);
if ~isempty(ig), groundMargin = chains(:,1,ig); else, groundMargin(:)=nan; end


% mode information
mode = parsed.mode;
modeCode = zeros(N,1);
for i = 1:N
    if strcmp(mode{i},'CARRY'),  modeCode(i)=1; end
    if strcmp(mode{i},'RETURN'), modeCode(i)=2; end
    if strcmp(mode{i},'NOMINAL') || isempty(mode{i}),modeCode(i)=3; end
end

% timing statistics
statsAllCBF = local_stats(cbfElapsedMs);
statsRepCBF = local_stats(cbfElapsedMs(repairMask));
statsAllTot = local_stats(ctrlTotalMs);
statsRepTot = local_stats(ctrlTotalMs(repairMask));

% basic position metrics
finalLoad = pLoad(end,:);
finalDrone = pDrone(end,:);
finalNomTarget = nomTarget(end,:);
finalCorrTarget = trajTarget(end,:);
finalErrNom = finalLoad - finalNomTarget;
finalErrCorr = finalLoad - finalCorrTarget;

maxLoadZ = max(pLoad(:,3));
maxDroneZ = max(pDrone(:,3));
maxAbsXDev = max(abs(pLoad(:,1)-nomTarget(:,1)),[],'omitnan');
maxLagY = max(nomTarget(:,2)-pLoad(:,2),[],'omitnan');
maxLeadY = max(pLoad(:,2)-nomTarget(:,2),[],'omitnan');

% constraint summaries
obsMin = nan(1,5);
obsNegCount = zeros(1,5);
if ~isempty(hPsi)
    for j = 1:5
        c = hPsi(:,j);
        obsMin(j) = min(c,[],'omitnan');
        obsNegCount(j) = sum(c < 0);
    end
end

% per-obstacle simple payload clearance proxy (for visualization/report only)
proxyObs = local_payload_cylinder_proxy(pLoad, cfg.obstacles);

% mode counts
modeNames = {'UNKNOWN','CARRY','RETURN','NOMINAL'};
modeCount = [sum(modeCode==0), sum(modeCode==1), sum(modeCode==2), sum(modeCode==3)];

% ---------- console summary ----------
fprintf('\n============================================================\n');
fprintf('CBF ID3 Result Report REV111\n');
fprintf('File: %s\n', logMatPath);
fprintf('Samples: %d\n', N);
fprintf('Time span: %.3f s -> %.3f s (duration %.3f s)\n', time(1), time(end), time(end)-time(1));
fprintf('------------------------------------------------------------\n');
fprintf('Final payload position [x y z] = [%+.4f, %+.4f, %+.4f] m\n', finalLoad);
fprintf('Final drone   position [x y z] = [%+.4f, %+.4f, %+.4f] m\n', finalDrone);
fprintf('Final nominal target          = [%+.4f, %+.4f, %+.4f] m\n', finalNomTarget);
fprintf('Final corrected target        = [%+.4f, %+.4f, %+.4f] m\n', finalCorrTarget);
fprintf('Final payload error to nominal target  = [%+.4f, %+.4f, %+.4f] m\n', finalErrNom);
fprintf('Final payload error to corrected target= [%+.4f, %+.4f, %+.4f] m\n', finalErrCorr);
fprintf('Max payload z = %.4f m, Max drone z = %.4f m\n', maxLoadZ, maxDroneZ);
fprintf('Max |payload x - nominal x| = %.4f m\n', maxAbsXDev);
fprintf('Max y lag/lead vs nominal   = [lag %.4f, lead %.4f] m\n', maxLagY, maxLeadY);
fprintf('------------------------------------------------------------\n');
fprintf('Constraint summary\n');
if ~all(isnan(obsMin))
    fprintf(' Active obstacle chain min [h psi1 psi2 psi3 psi4] = [');
    fprintf(' %.4g', obsMin);
    fprintf(' ]\n');
    fprintf(' Active obstacle chain negative counts             = [');
    fprintf(' %d', obsNegCount);
    fprintf(' ]\n');
else
    fprintf(' Active obstacle chain values: not available in saved named constraints.\n');
end
fprintf(' UAV tilt:   max = %.3f deg, margin min = %.3f deg (limit %.1f deg)\n', ...
    max(droneTiltDeg,[],'omitnan'), min(droneTiltMarginDeg,[],'omitnan'), cfg.maxDroneTiltDeg);
fprintf(' Cable tilt: max = %.3f deg, margin min = %.3f deg (limit %.1f deg)\n', ...
    max(cableTiltDeg,[],'omitnan'), min(cableTiltMarginDeg,[],'omitnan'), cfg.maxCableTiltDeg);
fprintf(' Ground:     min payload z = %.4f m, saved ground CBF h min = %.4f m\n', ...
    min(pLoad(:,3),[],'omitnan'), min(groundMargin,[],'omitnan'));
for k = 1:numel(cfg.obstacles)
    fprintf(' Payload point distance to cylinder (not CBF) %s: min = %.4f m\n', ...
        cfg.obstacles(k).name, min(proxyObs(:,k),[],'omitnan'));
end
fprintf('------------------------------------------------------------\n');
fprintf('Input / timing summary\n');
fprintf(' Max |dU| = [dT %.4g, dTx %.4g, dTy %.4g, dTz %.4g]\n', ...
    max(abs(dU(:,1)),[],'omitnan'), max(abs(dU(:,2)),[],'omitnan'), max(abs(dU(:,3)),[],'omitnan'), max(abs(dU(:,4)),[],'omitnan'));
fprintf(' Repair-required (nominal infeasible or failure) = %d / %d\n', sum(repairMask), N);
fprintf(' CBF modified flag = %d; failures = %d\n',sum(modifiedMask),sum(cbfSuccess==0));
chainSummary.Constraint = cellfun(@local_label,chainSummary.Constraint,'UniformOutput',false);
disp(chainSummary);
fprintf(' Angle violation counts: UAV=%d, cable=%d\n',sum(droneTiltMarginDeg<0),sum(cableTiltMarginDeg<0));
fprintf(' CBF elapsed ms     all    : med %.3f, p95 %.3f, max %.3f, >25ms %d\n', ...
    statsAllCBF.median, statsAllCBF.p95, statsAllCBF.max, statsAllCBF.nOver25);
fprintf(' CBF elapsed ms     repair : med %.3f, p95 %.3f, max %.3f, >25ms %d\n', ...
    statsRepCBF.median, statsRepCBF.p95, statsRepCBF.max, statsRepCBF.nOver25);
fprintf(' Controller total ms all    : med %.3f, p95 %.3f, max %.3f, >25ms %d\n', ...
    statsAllTot.median, statsAllTot.p95, statsAllTot.max, statsAllTot.nOver25);
fprintf(' Repair mean CBF / controller total [ms]: %.3f / %.3f\n',statsRepCBF.mean,statsRepTot.mean);
fprintf(' Controller total ms repair : med %.3f, p95 %.3f, max %.3f, >25ms %d\n', ...
    statsRepTot.median, statsRepTot.p95, statsRepTot.max, statsRepTot.nOver25);
fprintf(' Trajectory-correction modes: UNKNOWN=%d, CARRY=%d, RETURN=%d, NOMINAL=%d\n', modeCount);
fprintf('============================================================\n\n');

% ---------- auto discussion ----------
discussion = {};
if norm(finalErrNom) < 0.15
    discussion{end+1} = sprintf('最終時刻では牽引物が元の目標軌道終点へほぼ復帰しており、目標到達性は良好です（終端誤差 %.4f m）。', norm(finalErrNom));
else
    discussion{end+1} = sprintf('終端誤差が %.4f m 残っており、復帰性能または飛行時間の見直しが必要です。', norm(finalErrNom));
end
if ~all(isnan(obsMin))
    if obsMin(1) < 0
        discussion{end+1} = sprintf('障害物制約のアクティブ最小 h が %.4g と負になっており、微小な制約違反が残っています。原因の特定には区間内の解析が必要です。離散時間化・推定誤差・ソルバ公差は候補です。', obsMin(1));
    else
        discussion{end+1} = sprintf('アクティブ障害物の h 最小値は %.4g で、記録時刻における制約維持が確認できます。', obsMin(1));
    end
end
if min(droneTiltMarginDeg) >= 0 && min(cableTiltMarginDeg) >= 0
    discussion{end+1} = sprintf('角度制約は余裕をもって満たされています。機体傾斜余裕 %.2f deg、ケーブル傾斜余裕 %.2f deg です。', ...
        min(droneTiltMarginDeg), min(cableTiltMarginDeg));
else
    discussion{end+1} = '角度制約の一部で違反があり、姿勢系の安全保証または入力飽和の見直しが必要です。';
end
if statsRepCBF.max <= 25 && statsRepTot.max <= 25
    discussion{end+1} = sprintf('リアルタイム性は 25 ms 周期に対して概ね良好です。ただし修正時中央値は CBF %.3f ms, 全制御 %.3f ms であり、将来的な制約追加を考えると更なる軽量化余地があります。', ...
        statsRepCBF.median, statsRepTot.median);
else
    discussion{end+1} = sprintf('修正時に25 ms超過があります。95%%点は CBF %.3f ms, 全制御 %.3f ms です。最大値も確認してください。', ...
        statsRepCBF.p95, statsRepTot.p95);
end
if max(abs(trajOffset(:,1)),[],'omitnan') > 0.1 || max(abs(trajOffset(:,2)),[],'omitnan') > 0.1
    discussion{end+1} = sprintf('回避は主に水平面で実行され、最大補正量は [dx %.3f, dy %.3f, dz %.3f] m でした。特に x-y 平面の回避軌道と RETURN による復帰の成否を示すと考察しやすいです。', ...
        max(abs(trajOffset(:,1)),[],'omitnan'), max(abs(trajOffset(:,2)),[],'omitnan'), max(abs(trajOffset(:,3)),[],'omitnan'));
end
if any(modeCode==2)
    discussion{end+1} = sprintf('TRAJ RETURN が %d サンプル存在するため、今回のログでは回避後の復帰挙動まで観測できています。CARRY に留まり続けるケースとの比較に有用です。', sum(modeCode==2));
end

fprintf('--- Auto discussion / 考察案 ---\n');
for i = 1:numel(discussion)
    fprintf('(%d) %s\n', i, discussion{i});
end
fprintf('--------------------------------\n\n');

% Keep all results in memory, not on disk.
report = struct('file',logMatPath,'time',time,'flightIndices',idx, ...
    'pLoad',pLoad,'pDrone',pDrone,'nomTarget',nomTarget,'corrTarget',trajTarget, ...
    'nomSource',{nomSource},'input',inputU,'nominalInput',nominalU,'dU',dU, ...
    'chainNames',{chainNames},'chains',chains,'chainSummary',chainSummary, ...
    'repairMask',repairMask,'statsRepCBF',statsRepCBF,'statsRepTot',statsRepTot, ...
    'discussion',{discussion},'geometry',geom);
report.cbfElapsedMs=cbfElapsedMs;
report.ctrlTotalMs=ctrlTotalMs;
report.cbfSuccess=cbfSuccess;
report.modeCode=modeCode;
report.droneTiltDeg=droneTiltDeg;
report.cableTiltDeg=cableTiltDeg;
report.groundMargin=groundMargin;
report.trajOffset=trajOffset;
report.statsAllCBF=statsAllCBF;
report.statsAllTot=statsAllTot;
report.obstacleProxy=proxyObs;
report.cfg=cfg;
local_dashboard(report);
fprintf('Display only: no files were saved. Use MATLAB figure tools for manual export.\n');
end

function cfg = local_default_config()
cfg.sampleTimeFallback = 0.025;
cfg.maxDroneTiltDeg = 40;
cfg.maxCableTiltDeg = 60;
cfg.groundHeight = 0;
cfg.thrustMin = 0;
cfg.thrustMax = 20;
cfg.torqueMin = -1;
cfg.torqueMax = 1;
cfg.inputModTol = 1e-9;
obs(1) = struct('name','a','center',[ 0.2, 10.0, 2.0],'radius',1.0,'height',4.0);
obs(2) = struct('name','b','center',[-1.8, 15.0, 3.0],'radius',2.0,'height',6.0);
obs(3) = struct('name','c','center',[-0.3, 17.0, 2.0],'radius',1.0,'height',4.0);
cfg.obstacles = obs;
end

function row = local_row(v,n)
row = nan(1,n);
v = double(v(:).');
row(1:min(n,numel(v))) = v(1:min(n,numel(v)));
end

function parsed = local_parse_display(rawDisplay)
N = numel(rawDisplay);
parsed.time = nan(N,1);
parsed.hPsi = nan(N,5);
parsed.mode = repmat({''},N,1);
parsed.sloadPre = nan(N,3);
parsed.sloadPost = nan(N,3);

for i = 1:N
    s = rawDisplay{i};
    tok = regexp(s,'^[atf]\s+([0-9eE+\-.]+)','tokens','once');
    if ~isempty(tok)
        parsed.time(i) = str2double(tok{1});
    end
    tok = regexp(s,'h/psi1\.\.4=\[([^\]]+)\]','tokens','once');
    if ~isempty(tok)
        vals = sscanf(tok{1},'%f').';
        if numel(vals) >= 5
            parsed.hPsi(i,:) = vals(1:5);
        end
    end
    tok = regexp(s,'TRAJ\s+(\w+)','tokens','once');
    if ~isempty(tok)
        parsed.mode{i} = tok{1};
    end
    tok = regexp(s,'SLOADpre=\[([^\]]+)\]','tokens','once');
    if ~isempty(tok)
        vals = sscanf(strrep(tok{1},',',' '),'%f').';
        if numel(vals) >= 3, parsed.sloadPre(i,:) = vals(1:3); end
    end
    tok = regexp(s,'SLOADpost=\[([^\]]+)\]','tokens','once');
    if ~isempty(tok)
        vals = sscanf(strrep(tok{1},',',' '),'%f').';
        if numel(vals) >= 3, parsed.sloadPost(i,:) = vals(1:3); end
    end
end
end

function S = local_stats(x)
x = x(:);
x = x(isfinite(x));
if isempty(x)
    S = struct('n',0,'mean',nan,'median',nan,'p95',nan,'max',nan,'nOver3',0,'nOver25',0);
    return;
end
S = struct();
S.n = numel(x);
S.mean = mean(x);
S.median = median(x);
S.p95 = prctile(x,95);
S.max = max(x);
S.nOver3 = sum(x > 3);
S.nOver25 = sum(x > 25);
end

function proxy = local_payload_cylinder_proxy(pLoad, obstacles)
N = size(pLoad,1);
K = numel(obstacles);
proxy = nan(N,K);
for k = 1:K
    c = obstacles(k).center;
    r = obstacles(k).radius;
    h = obstacles(k).height;
    z0 = c(3) - h/2;
    z1 = c(3) + h/2;
    dx = pLoad(:,1) - c(1);
    dy = pLoad(:,2) - c(2);
    dxy = sqrt(dx.^2 + dy.^2) - r;
    dz = max([z0 - pLoad(:,3), pLoad(:,3) - z1, zeros(N,1)], [], 2);
    outside = (dxy > 0) | (dz > 0);
    dist = zeros(N,1);
    dist(outside) = hypot(max(dxy(outside),0), dz(outside));
    insideV = ~outside;
    if any(insideV)
        radialInside = r - sqrt(dx(insideV).^2 + dy(insideV).^2);
        verticalInside = min(pLoad(insideV,3)-z0, z1-pLoad(insideV,3));
        dist(insideV) = -min(radialInside, verticalInside);
    end
    proxy(:,k) = dist;
end
end

function v=local_item(a,i)
if iscell(a), v=a{i}; else, v=a(i); end
end

function [names,V,T]=local_chains(ctrl,time)
names={}; N=numel(ctrl); V=nan(N,5,0);
for i=1:N
    c=local_item(ctrl,i); b=c.cbf;
    if ~isfield(b,'constraintNames') || ~isfield(b,'paperAllStages'), continue; end
    nm=b.constraintNames; st=b.paperAllStages;
    if ischar(nm), nm=cellstr(nm); end
    assert(numel(nm)==numel(st),'Constraint name/stage count mismatch at sample %d',i);
    for j=1:numel(nm)
        name=char(local_item(nm,j));
        % Observed-part number changes as detection set changes. For this
        % single-ellipsoid-per-object log, identify physical object by suffix.
        name=regexprep(name,'^(CABLE|DRONE_SPHERE|LOAD_SPHERE|LOAD_PROTECT_SPHERE)_\d+_','$1_');
        v=double(local_item(st,j)); v=v(:).';
        assert(numel(v)<=5,'Unsupported HOCBF order in %s',name);
        k=find(strcmp(names,name),1);
        if isempty(k), names{end+1}=name; k=numel(names); V(:,:,k)=nan(N,5); end
        % If several parts share a name, retain minimum at each stage.
        V(i,1:numel(v),k)=min([V(i,1:numel(v),k);v],[],1,'omitnan');
    end
end
C={}; stage=[]; n=[]; nneg=[]; nnegTol=[]; mn=[]; tmin=[]; first=[]; last=[];
for j=1:numel(names)
    for k=1:5
        v=V(:,k,j); good=find(isfinite(v)); if isempty(good), continue; end
        [a,b]=min(v(good)); neg=find(v<0);
        C{end+1,1}=names{j}; stage(end+1,1)=k-1; n(end+1,1)=numel(good);
        nneg(end+1,1)=numel(neg); nnegTol(end+1,1)=sum(v < -1e-8);
        mn(end+1,1)=a; tmin(end+1,1)=time(good(b));
        first(end+1,1)=nan; last(end+1,1)=nan;
        if ~isempty(neg), first(end)=time(neg(1)); last(end)=time(neg(end)); end
    end
end
T=table(C,stage,n,nneg,nnegTol,mn,tmin,first,last,'VariableNames', ...
    {'Constraint','Stage','Samples','Negative','BelowMinus1e_8','Minimum','TimeOfMin','FirstNegative','LastNegative'});
end

function label=local_label(n)
if strcmp(n,'BODY_TILT'), label='UAV tilt';
elseif strcmp(n,'CABLE_TILT'), label='Cable tilt';
elseif strcmp(n,'GROUND_CABLE'), label='Ground (cable)';
else
    token=regexp(n,'^(CABLE|DRONE_SPHERE|LOAD_SPHERE|LOAD_PROTECT_SPHERE)_(.+)$','tokens','once');
    if isempty(token), label=n;
    else
        label=['Obstacle ' upper(token{2})];
        if ~strcmp(token{1},'CABLE'), label=[label ' (' strrep(token{1},'_',' ') ')']; end
    end
end
end

function g=local_geometry(sens,obs)
% Physical cylinder settings checked against saved world objects when present.
% Use first recorded ellipsoid of each object, never invent an enlargement.
g=obs;
for j=1:numel(g)
    g(j).ellCenter=[]; g(j).Q=[]; g(j).R=[]; g(j).axes=[];
    g(j).source='not observed'; g(j).varying=false; g(j).objectChecked=false;
end
for i=1:numel(sens)
    se=local_item(sens,i);
    if ~isfield(se,'cbfObservedWorld'), continue; end
    w=se.cbfObservedWorld;
    if ~isstruct(w), continue; end
    if isfield(w,'objects')
        for k=1:numel(w.objects)
            o=local_item(w.objects,k);
            j=find(strcmpi({g.name},char(o.name)),1);
            if isempty(j), continue; end
            if ~strcmpi(char(o.type),'cylinder'), error('Expected cylinder %s.',g(j).name); end
            pos=double(o.position(:)).';
            if norm(pos-g(j).center)>1e-8 || abs(o.params.radius-g(j).radius)>1e-8 || abs(o.params.height-g(j).height)>1e-8
                error('Cylinder settings differ from saved object %s. Update local_default_config.',g(j).name);
            end
            if norm(double(o.R)-eye(3),'fro')>1e-8, error('Rotated cylinder not supported by this report.'); end
            g(j).objectChecked=true;
        end
    end
    if ~isfield(w,'parts'), continue; end
    for k=1:numel(w.parts)
        p=local_item(w.parts,k);
        if ~strcmpi(char(p.kind),'ellipsoid'), continue; end
        j=find(strcmpi({g.name},char(p.obstacleName)),1);
        if isempty(j), continue; end
        a=double(p.params.axes(:)); R=double(p.R); c=double(p.center(:)).';
        assert(numel(a)==3 && all(a>0) && isequal(size(R),[3 3]),'Invalid stored ellipsoid.');
        Q=R*diag(a.^2)*R.';
        if isempty(g(j).Q)
            g(j).Q=Q; g(j).ellCenter=c; g(j).axes=a; g(j).R=R;
            g(j).source='first observed ellipsoid';
        elseif norm(Q-g(j).Q,'fro')>1e-7 || norm(c-g(j).ellCenter)>1e-7
            g(j).varying=true;
        end
    end
end
for j=1:numel(g)
    if isempty(g(j).Q)
        fprintf('Obstacle %s: no saved ellipsoid, cylinder only.\n',upper(g(j).name));
    else
        fprintf('Obstacle %s saved ellipsoid semi-axes [m]: %.6f %.6f %.6f; varying=%d\n',upper(g(j).name),g(j).axes,g(j).varying);
    end
    if ~g(j).objectChecked, fprintf('Obstacle %s cylinder from configured scene (not observed).\n',upper(g(j).name)); end
end
end

function local_dashboard(r)
tag='CBF_RESULT_DISPLAY_REV114';
f=findall(groot,'Type','figure','Tag',tag);
if isempty(f)
    f=figure('Name','CBF ID3 | Simulation results','NumberTitle','off','Color','w', ...
        'Tag',tag,'Position',[80 60 1250 820]);
else
    f=f(1); clf(f); figure(f);
end
% All views in a single normal MATLAB window; no timers or animation.
grp=uitabgroup(f);
colors=[0.85 0.33 0.10;0.49 0.18 0.56;0.00 0.60 0.50];
for k=1:2
    if k==1, name='3D setup'; cap='Nominal target trajectory and obstacle configuration';
    else, name='3D result'; cap='Nominal and corrected targets and measured flight trajectories'; end
    tb=uitab(grp,'Title',name);
    ax=axes('Parent',tb,'Position',[.07 .15 .86 .76]); local_style(ax);
    local_scene3d(ax,r.geometry,colors);
    local_path(ax,r,[1 2 3],k==1);
    axis(ax,'equal'); axis(ax,'tight'); view(ax,[-40 24]);
    xlabel(ax,'x [m]'); ylabel(ax,'y [m]'); zlabel(ax,'z [m]');
    title(ax,cap,'FontWeight','normal');
    legend(ax,'Location','southoutside','NumColumns',3,'Interpreter','none');
    rotate3d(f,'off');
end
% Separate equal-scale panels, plus an obstacle-region zoom.
planes={[1 2],[2 3],[1 3],[1 2]}; names={'XY','ZY','ZX','XY close-up'};
for k=1:4
    tb=uitab(grp,'Title',names{k}); ax=axes('Parent',tb,'Position',[.09 .17 .85 .74]); local_style(ax);
    dim=planes{k}; local_scene2d(ax,r.geometry,colors,dim);
    local_path(ax,r,dim,false);
    axis(ax,'equal'); axis(ax,'tight');
    if k==4
        centers=vertcat(r.geometry.center); rad=[r.geometry.radius].';
        for j=1:numel(rad)
            if ~isempty(r.geometry(j).Q), rad(j)=max(rad(j),sqrt(r.geometry(j).Q(2,2))); end
        end
        ylim(ax,[min(centers(:,2)-rad)-1,max(centers(:,2)+rad)+1]);
    end
    xl=xlim(ax); yl=ylim(ax); daspect(ax,[1 1 1]); xlim(ax,xl); ylim(ax,yl);
    xyz={'x [m]','y [m]','z [m]'}; xlabel(ax,xyz{dim(1)}); ylabel(ax,xyz{dim(2)});
    title(ax,[names{k} ' projection of flight trajectories and obstacles'],'FontWeight','normal');
    legend(ax,'Location','southoutside','NumColumns',3,'Interpreter','none');
end
% Position histories together.
tb=uitab(grp,'Title','XYZ position'); tl=tiledlayout(tb,3,1,'Padding','compact','TileSpacing','compact');
for j=1:3
    ax=nexttile(tl); local_style(ax);
    local_timeseries_paths(ax,r,j); ylabel(ax,sprintf('%c [m]', 'x'+j-1));
    if j==1, legend(ax,'Location','northoutside','NumColumns',4); end
    if j==3, xlabel(ax,'Time [s]'); end
end
title(tl,'Position tracking of the payload and UAV');
% Obstacle stages together; non-obstacle stages separately, preserving degree.
% Payload XYZ trajectories in a single plot
tb = uitab(grp,'Title','Payload XYZ');
ax = axes('Parent',tb);
local_style(ax);

% Colors for each coordinate axis
xyzColors = [
    0.000 0.447 0.741
    0.850 0.325 0.098
    0.466 0.674 0.188
    ];

xyzNames = {'x','y','z'};

for j = 1:3

    % Original reference trajectory
    plot(ax,r.time,r.nomTarget(:,j), ...
        '--','Color',xyzColors(j,:), ...
        'LineWidth',1.5, ...
        'DisplayName',['Nominal ' xyzNames{j}]);

    % Corrected reference trajectory
    plot(ax,r.time,r.corrTarget(:,j), ...
        ':','Color',xyzColors(j,:), ...
        'LineWidth',1.5, ...
        'DisplayName',['Corrected ' xyzNames{j}]);

    % Measured payload trajectory
    plot(ax,r.time,r.pLoad(:,j), ...
        '-','Color',xyzColors(j,:), ...
        'LineWidth',1.8, ...
        'DisplayName',['Payload ' xyzNames{j}]);

end

xlabel(ax,'Time [s]');
ylabel(ax,'Position [m]');

title(ax,'Reference and actual trajectories of the payload', ...
    'FontWeight','normal');

xlim(ax,[r.time(1),r.time(end)]);

legend(ax,'Location','northoutside', ...
    'NumColumns',3,'FontSize',11);

set(ax,'FontSize',14,'LineWidth',1.0);
for group=1:2
    if group==1, name='Obstacle HOCBF'; cap='HOCBF stages for obstacle avoidance';
        sel=find(startsWith(r.chainNames,'CABLE_') & ~strcmp(r.chainNames,'CABLE_TILT') | startsWith(r.chainNames,'DRONE_SPHERE_') | startsWith(r.chainNames,'LOAD_SPHERE_') | startsWith(r.chainNames,'LOAD_PROTECT_SPHERE_'));
    else, name='Other HOCBF'; cap='HOCBF stages for attitude and ground constraints';
        sel=find(~(startsWith(r.chainNames,'CABLE_') & ~strcmp(r.chainNames,'CABLE_TILT') | startsWith(r.chainNames,'DRONE_SPHERE_') | startsWith(r.chainNames,'LOAD_SPHERE_') | startsWith(r.chainNames,'LOAD_PROTECT_SPHERE_')));
    end
    tb=uitab(grp,'Title',name); tl=tiledlayout(tb,3,2,'Padding','compact','TileSpacing','compact');
    for st=1:5
        ax=nexttile(tl); local_style(ax);
        for j=1:numel(sel)
            id=sel(j); val=r.chains(:,st,id);
            if ~any(isfinite(val)), continue; end
            col=colors(mod(j-1,size(colors,1))+1,:);
            for k=1:numel(r.geometry)
                if endsWith(lower(r.chainNames{id}),['_',lower(r.geometry(k).name)]), col=colors(mod(k-1,size(colors,1))+1,:); end
            end
            plot(ax,r.time,val,'LineWidth',1.2,'Color',col,'DisplayName',local_label(r.chainNames{id}));
        end
        yline(ax,0,'k--','HandleVisibility','off');
        if st==1, lab='h'; else, lab=sprintf('\\psi_%d',st-1); end
        ylabel(ax,lab); title(ax,lab); xlabel(ax,'Time [s]');
        xlim(ax,[r.time(1) r.time(end)]);
        if st==1 && ~isempty(sel), legend(ax,'Location','best','Interpreter','none'); end
    end
    ax=nexttile(tl); local_style(ax);
    for j=1:numel(sel)
        id=sel(j); val=r.chains(:,1,id); val(val>=0)=nan;
        plot(ax,r.time,val,'.','DisplayName',local_label(r.chainNames{id}));
    end
    yline(ax,0,'k--','HandleVisibility','off'); title(ax,'Negative h samples'); xlabel(ax,'Time [s]'); ylabel(ax,'h');
    xlim(ax,[r.time(1) r.time(end)]); title(tl,cap);
end
% Actual physical angle, ground, input and timing histories.
tb=uitab(grp,'Title','Tilt & ground'); tl=tiledlayout(tb,3,1,'Padding','compact','TileSpacing','compact');
v={r.droneTiltDeg,r.cableTiltDeg,r.groundMargin}; lim=[r.cfg.maxDroneTiltDeg,r.cfg.maxCableTiltDeg,0];
lab={'UAV tilt [deg]','Cable tilt [deg]','Ground h [m]'};
for j=1:3
    ax=nexttile(tl); local_style(ax); plot(ax,r.time,v{j},'LineWidth',1.3);
    yline(ax,lim(j),'r--','Limit'); ylabel(ax,lab{j}); xlabel(ax,'Time [s]');
end
title(tl,'Physical tilt angles and recorded ground barrier');
for typ=1:2
    if typ==1, tb=uitab(grp,'Title','Thrust'); ids=1; cap='Nominal and applied thrust and its modification';
    else, tb=uitab(grp,'Title','Torques'); ids=2:4; cap='Nominal and applied torques and their modifications'; end
    tl=tiledlayout(tb,numel(ids),2,'Padding','compact','TileSpacing','compact');
    lab={'T [N]','\tau_x [N m]','\tau_y [N m]','\tau_z [N m]'};
    for j=ids
        ax=nexttile(tl); local_style(ax);
        plot(ax,r.time,r.nominalInput(:,j),'r--','DisplayName','Nominal HLC');
        plot(ax,r.time,r.input(:,j),'b-','DisplayName','Applied'); ylabel(ax,lab{j}); xlabel(ax,'Time [s]');
        if j==ids(1), legend(ax,'Location','best'); end
        ax=nexttile(tl); local_style(ax); plot(ax,r.time,r.dU(:,j),'LineWidth',1.2); yline(ax,0,'k--');
        ylabel(ax,['\Delta ' lab{j}]); xlabel(ax,'Time [s]');
    end
    title(tl,cap);
end
tb=uitab(grp,'Title','Correction & timing'); tl=tiledlayout(tb,3,1,'Padding','compact','TileSpacing','compact');
ax=nexttile(tl); local_style(ax); plot(ax,r.time,r.trajOffset,'LineWidth',1.1); legend(ax,{'x','y','z'}); ylabel(ax,'Offset [m]');
ax=nexttile(tl); local_style(ax); stairs(ax,r.time,r.modeCode); yticks(ax,0:3); yticklabels(ax,{'Unknown','Carry','Return','Nominal'}); ylabel(ax,'Mode');
ax=nexttile(tl); local_style(ax); m=r.repairMask; plot(ax,r.time(m),r.cbfElapsedMs(m),'.','DisplayName','CBF'); plot(ax,r.time(m),r.ctrlTotalMs(m),'.','DisplayName','Controller total');
yline(ax,25,'r--','25 ms','HandleVisibility','off'); legend(ax,'Location','best'); ylabel(ax,'Time [ms]'); xlabel(ax,'Time [s]'); title(tl,'Trajectory correction and computation time (repair-required cycles)');
grp.SelectedTab=grp.Children(end); drawnow;
end

function local_style(ax)
hold(ax,'on'); grid(ax,'on'); box(ax,'on'); set(ax,'FontSize',12,'LineWidth',0.8,'Color','w');
end
function local_path(ax,r,d,setupOnly)
P={r.nomTarget,r.corrTarget,r.pLoad,r.pDrone};
labels={'Nominal target (reconstructed)','Corrected target','Payload (sensor)','UAV (sensor)'};
cols=[.82 .12 .12;.15 .55 .25;.05 .34 .78;.24 .24 .24]; styles={'--','-.','-',':'};
if setupOnly, n=1; else, n=4; end
for j=1:n
    p=P{j};
    if numel(d)==3, plot3(ax,p(:,1),p(:,2),p(:,3),'LineStyle',styles{j},'Color',cols(j,:),'LineWidth',1.7,'DisplayName',labels{j});
    else, plot(ax,p(:,d(1)),p(:,d(2)),'LineStyle',styles{j},'Color',cols(j,:),'LineWidth',1.7,'DisplayName',labels{j}); end
end
end
function local_timeseries_paths(ax,r,j)
plot(ax,r.time,r.nomTarget(:,j),'r--','DisplayName','Nominal target (reconstructed)','LineWidth',1.2);
plot(ax,r.time,r.corrTarget(:,j),'-.','Color',[.15 .55 .25],'DisplayName','Corrected target','LineWidth',1.3);
plot(ax,r.time,r.pLoad(:,j),'b-','DisplayName','Payload (sensor)','LineWidth',1.4);
plot(ax,r.time,r.pDrone(:,j),':','Color',[.24 .24 .24],'DisplayName','UAV (sensor)','LineWidth',1.4);
xlim(ax,[r.time(1) r.time(end)]);
end
function local_scene3d(ax,g,colors)
for j=1:numel(g)
    o=g(j); col=colors(mod(j-1,size(colors,1))+1,:); c=o.center;
    [X,Y,Z]=cylinder(o.radius,48); X=X+c(1);Y=Y+c(2);Z=Z*o.height+c(3)-o.height/2;
    surf(ax,X,Y,Z,'FaceColor',col,'FaceAlpha',.48,'EdgeColor','none','DisplayName',['Obstacle ' upper(o.name) ' cylinder']);
    for k=1:2, patch(ax,X(k,:),Y(k,:),Z(k,:),col,'FaceAlpha',.48,'EdgeColor','none','HandleVisibility','off'); end
    if ~isempty(o.Q)
        [u,v,w]=sphere(32); p=o.R*diag(o.axes)*[u(:)';v(:)';w(:)']+o.ellCenter(:);
        surf(ax,reshape(p(1,:),size(u)),reshape(p(2,:),size(u)),reshape(p(3,:),size(u)), ...
            'FaceColor',col,'FaceAlpha',.13,'EdgeColor','none','DisplayName',['Obstacle ' upper(o.name) ' CBF ellipsoid']);
    end
    text(ax,c(1),c(2),c(3)+o.height/2,[' ' upper(o.name)],'FontWeight','bold');
end
end
function local_scene2d(ax,g,colors,d)
t=linspace(0,2*pi,181); unit=[cos(t);sin(t)];
for j=1:numel(g)
    o=g(j); c=o.center; col=colors(mod(j-1,size(colors,1))+1,:);
    if isequal(d,[1 2]), p=c(d).'+o.radius*unit;
    else, p=c(d).'+[-o.radius o.radius o.radius -o.radius;-o.height/2 -o.height/2 o.height/2 o.height/2]; end
    patch(ax,p(1,:),p(2,:),col,'FaceAlpha',.20,'EdgeColor',col,'DisplayName',['Obstacle ' upper(o.name) ' cylinder']);
    if ~isempty(o.Q)
        % Orthogonal projection of ellipsoid: shape matrix principal submatrix.
        A=chol(o.Q(d,d),'lower'); p=o.ellCenter(d).'+A*unit;
        plot(ax,p(1,:),p(2,:),'--','Color',col,'LineWidth',1.6,'DisplayName',['Obstacle ' upper(o.name) ' CBF ellipsoid']);
    end
    text(ax,c(d(1)),c(d(2)),upper(o.name),'Color',col,'FontWeight','bold');
end
end
