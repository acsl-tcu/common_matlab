function report = CBF_ID3_RESULT_REPORT_REV111(logMatPath)
% CBF_ID3_RESULT_REPORT_REV111 (REV112 compatibility and data audit fix)
% Single-file result analysis and plot generator for ID3 simulation logs.
% - No new folders are created in the working directory.
% - Saves figures, CSV, MAT, and TXT next to the input log.
% - Prints a compact summary and auto-generated discussion notes.
% - Primary statistics are flight only; repair = nominal infeasible or QP failure.
% - Original reference is reconstructed from rounded display pre or xd when no TRAJ record.
% - Geometry/angle bounds in local_default_config are supplied scenario settings.
%
% Usage:
%   CBF_ID3_RESULT_REPORT_REV111
%   CBF_ID3_RESULT_REPORT_REV111('iikannji_Log(27-Nov-2026_05_48_07).mat')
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
if exist(logMatPath,'file') ~= 2
    [folderArg,~,~] = fileparts(logMatPath);
    if isempty(folderArg)
        candidate = fullfile(fileparts(mfilename('fullpath')),logMatPath);
        if exist(candidate,'file') == 2, logMatPath = candidate; end
    end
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
    fprintf(' Active obstacle chain values: not available from display parse.\n');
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
        discussion{end+1} = sprintf('アクティブ障害物の h 最小値は %.4g で、表示ベースでは制約維持が確認できます。', obsMin(1));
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

% ---------- save outputs ----------
[folder, baseNoExt, ~] = fileparts(logMatPath);
base = fullfile(folder, [baseNoExt '_REPORT_REV111']);

% metrics table
metricNames = {
    'duration_s'; 'final_load_x'; 'final_load_y'; 'final_load_z';
    'final_error_nom_norm_m'; 'max_payload_z_m'; 'max_drone_z_m';
    'max_abs_x_dev_m'; 'max_y_lag_m'; 'max_y_lead_m';
    'obs_h_min'; 'obs_psi1_min'; 'obs_psi2_min'; 'obs_psi3_min'; 'obs_psi4_min';
    'uav_tilt_max_deg'; 'uav_tilt_margin_min_deg';
    'cable_tilt_max_deg'; 'cable_tilt_margin_min_deg';
    'ground_margin_min_m';
    'cbf_elapsed_all_median_ms'; 'cbf_elapsed_all_p95_ms'; 'cbf_elapsed_all_max_ms';
    'cbf_elapsed_repair_median_ms'; 'cbf_elapsed_repair_p95_ms'; 'cbf_elapsed_repair_max_ms';
    'ctrl_total_all_median_ms'; 'ctrl_total_all_p95_ms'; 'ctrl_total_all_max_ms';
    'ctrl_total_repair_median_ms'; 'ctrl_total_repair_p95_ms'; 'ctrl_total_repair_max_ms';
    'repair_sample_count'; 'sample_count'};
metricValues = [
    time(end)-time(1); finalLoad(1); finalLoad(2); finalLoad(3); norm(finalErrNom);
    maxLoadZ; maxDroneZ; maxAbsXDev; maxLagY; maxLeadY;
    obsMin(:); max(droneTiltDeg); min(droneTiltMarginDeg); max(cableTiltDeg); min(cableTiltMarginDeg);
    min(groundMargin); statsAllCBF.median; statsAllCBF.p95; statsAllCBF.max; ...
    statsRepCBF.median; statsRepCBF.p95; statsRepCBF.max; ...
    statsAllTot.median; statsAllTot.p95; statsAllTot.max; ...
    statsRepTot.median; statsRepTot.p95; statsRepTot.max; ...
    sum(repairMask); N];
metricTbl = table(metricNames, metricValues, 'VariableNames', {'Metric','Value'});

% time-series table
TS = table(time, ...
    pLoad(:,1), pLoad(:,2), pLoad(:,3), ...
    pDrone(:,1), pDrone(:,2), pDrone(:,3), ...
    nomTarget(:,1), nomTarget(:,2), nomTarget(:,3), ...
    trajTarget(:,1), trajTarget(:,2), trajTarget(:,3), ...
    trajOffset(:,1), trajOffset(:,2), trajOffset(:,3), ...
    droneTiltDeg, droneTiltMarginDeg, cableTiltDeg, cableTiltMarginDeg, groundMargin, ...
    inputU(:,1), inputU(:,2), inputU(:,3), inputU(:,4), ...
    dU(:,1), dU(:,2), dU(:,3), dU(:,4), ...
    cbfElapsedMs, ctrlTotalMs, repairMask, modeCode, ...
    hPsi(:,1), hPsi(:,2), hPsi(:,3), hPsi(:,4), hPsi(:,5), ...
    'VariableNames', {'time_s', ...
    'load_x','load_y','load_z','drone_x','drone_y','drone_z', ...
    'nom_target_x','nom_target_y','nom_target_z', ...
    'corr_target_x','corr_target_y','corr_target_z', ...
    'target_offset_x','target_offset_y','target_offset_z', ...
    'uav_tilt_deg','uav_tilt_margin_deg','cable_tilt_deg','cable_tilt_margin_deg','ground_margin_m', ...
    'u_T','u_tau_x','u_tau_y','u_tau_z', ...
    'dT','dTau_x','dTau_y','dTau_z', ...
    'cbf_elapsed_ms','controller_total_ms','repair_active','traj_mode_code', ...
    'obs_h_active','obs_psi1_active','obs_psi2_active','obs_psi3_active','obs_psi4_active'});

writetable(metricTbl, [base '_METRICS.csv']);
TS.nominal_source = nomSource;
TS.nominalFeasible = nominalFeasible;
TS.cbfSuccess = cbfSuccess;
TS.cbfModified = modifiedMask;
TS.cbfStatus = cbfStatus;
writetable(chainSummary,[base '_CONSTRAINTS.csv']);
for j=1:numel(chainNames)
    for k=1:5
        TS.(matlab.lang.makeValidName(sprintf('%s_stage%d',chainNames{j},k-1)))=chains(:,k,j);
    end
end
writetable(TS,[base '_TIMESERIES.csv']);

% text summary
fid = fopen([base '_SUMMARY.txt'],'w');
fprintf(fid,'CBF ID3 Result Report REV111\n');
fprintf(fid,'Source file: %s\n\n', logMatPath);
fprintf(fid,'Final payload position [x y z] = [%+.6f, %+.6f, %+.6f] m\n', finalLoad);
fprintf(fid,'Final nominal target          = [%+.6f, %+.6f, %+.6f] m\n', finalNomTarget);
fprintf(fid,'Final corrected target        = [%+.6f, %+.6f, %+.6f] m\n', finalCorrTarget);
fprintf(fid,'Final error to nominal target = [%+.6f, %+.6f, %+.6f] m\n', finalErrNom);
fprintf(fid,'\nConstraint summary\n');
fprintf(fid,'Active min [h psi1 psi2 psi3 psi4] = [ %.6g %.6g %.6g %.6g %.6g ]\n', obsMin);
fprintf(fid,'Negative counts                 = [ %d %d %d %d %d ]\n', obsNegCount);
fprintf(fid,'UAV tilt max / margin min       = %.6f / %.6f deg\n', max(droneTiltDeg), min(droneTiltMarginDeg));
fprintf(fid,'Cable tilt max / margin min     = %.6f / %.6f deg\n', max(cableTiltDeg), min(cableTiltMarginDeg));
fprintf(fid,'Ground margin min               = %.6f m\n', min(groundMargin));
fprintf(fid,'\nTiming summary\n');
fprintf(fid,'Repair count=%d; QP failures=%d; CBF mean=%.6f ms; total mean=%.6f ms\n',sum(repairMask),sum(cbfSuccess==0),statsRepCBF.mean,statsRepTot.mean);
fprintf(fid,'CBF repair median/p95/max ms     = %.6f / %.6f / %.6f\n', statsRepCBF.median, statsRepCBF.p95, statsRepCBF.max);
fprintf(fid,'CTRL repair median/p95/max ms    = %.6f / %.6f / %.6f\n', statsRepTot.median, statsRepTot.p95, statsRepTot.max);
fprintf(fid,'\nPer-constraint stage summary (sampled, negative < 0):\n%s\n',evalc('disp(chainSummary)'));
fprintf(fid,'\nAuto discussion\n');
for i = 1:numel(discussion)
    fprintf(fid,'(%d) %s\n', i, discussion{i});
end
fclose(fid);

% save report mat
report = struct();
report.file = logMatPath;
report.N = N;
report.time = time;
report.metrics = metricTbl;
report.discussion = discussion;
report.modeCount = modeCount;
report.modeNames = modeNames;
report.obstacles = cfg.obstacles;
report.TS = TS;
report.chainSummary = chainSummary;
report.chainNames = chainNames;
report.chains = chains;
report.flightIndices = idx;
report.finalLoad = finalLoad;
report.finalNomTarget = finalNomTarget;
report.finalCorrTarget = finalCorrTarget;
report.statsAllCBF = statsAllCBF;
report.statsRepCBF = statsRepCBF;
report.statsAllTot = statsAllTot;
report.statsRepTot = statsRepTot;
save([base '_DATA.mat'],'report');

% ---------- figures ----------
figs = gobjects(0,1);

% Fig 1: separate equal-scale views, fitted to coordinate extent.
for plane=1:3
    f=figure('Name','Trajectory projection','Color','w','Position',[50 50 1100 500]);
    ax=axes(f); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
    if plane==1
        local_plot_xy(ax,nomTarget,trajTarget,pLoad,pDrone,cfg.obstacles);
        local_set_xy_limits(ax,[nomTarget(:,1:2);trajTarget(:,1:2);pLoad(:,1:2);pDrone(:,1:2)],cfg.obstacles,1:2,0.5);
        title(ax,'XY trajectory'); xlabel(ax,'x [m]'); ylabel(ax,'y [m]'); tag='XY';
    elseif plane==2
        local_plot_zx(ax,nomTarget,trajTarget,pLoad,pDrone,cfg.obstacles);
        local_set_side_limits(ax,[nomTarget(:,[1 3]);trajTarget(:,[1 3]);pLoad(:,[1 3]);pDrone(:,[1 3])],cfg.obstacles,'zx',0.4);
        title(ax,'ZX projection (y hidden)'); xlabel(ax,'x [m]'); ylabel(ax,'z [m]'); tag='ZX';
    else
        local_plot_zy(ax,nomTarget,trajTarget,pLoad,pDrone,cfg.obstacles);
        local_set_side_limits(ax,[nomTarget(:,[2 3]);trajTarget(:,[2 3]);pLoad(:,[2 3]);pDrone(:,[2 3])],cfg.obstacles,'zy',0.4);
        title(ax,'ZY projection (x hidden)'); xlabel(ax,'y [m]'); ylabel(ax,'z [m]'); tag='ZY';
    end
    xl=xlim(ax); yl=ylim(ax); daspect(ax,[1 1 1]); xlim(ax,xl); ylim(ax,yl);
    scale=min(850/diff(xl),730/diff(yl));
    f.Position=[50 50 max(400,scale*diff(xl)+140) max(300,scale*diff(yl)+130)];
    legend(ax,'Location','southoutside','NumColumns',2,'Interpreter','none');
    local_savefig(f,[base '_FIG01_' tag]);
    figs(end+1)=f;
end

% Fig 2: XYZ position tracking
figs(end+1) = figure('Name','Position tracking','Color','w','Position',[60 60 1200 760]); %#ok<AGROW>
tl = tiledlayout(3,1,'Padding','compact','TileSpacing','compact');
labels = {'x [m]','y [m]','z [m]'};
for k = 1:3
    ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
    plot(ax,time,nomTarget(:,k),'k--','LineWidth',1.2,'DisplayName','Original target (reconstructed)');
    plot(ax,time,trajTarget(:,k),'Color',[0 0.45 0.74],'LineWidth',1.2,'DisplayName','Corrected target');
    plot(ax,time,pLoad(:,k),'Color',[0.85 0.33 0.10],'LineWidth',1.3,'DisplayName','Payload (sensor)');
    plot(ax,time,pDrone(:,k),'Color',[0.47 0.67 0.19],'LineWidth',1.0,'DisplayName','UAV (sensor)');
    ylabel(ax,labels{k});
    if k==1, title(ax,'Target and actual positions'); end
    if k==3, xlabel(ax,'time [s]'); end
    if k==1, legend(ax,'Location','best'); end
end
local_savefig(figs(end), [base '_FIG02_POSITION_TRACKING']);

% Fig 3: active obstacle chain values
figs(end+1) = figure('Name','Active obstacle chain','Color','w','Position',[80 80 1200 800]); %#ok<AGROW>
tl = tiledlayout(5,1,'Padding','compact','TileSpacing','compact');
obsNames = {'h','psi_1','psi_2','psi_3','psi_4'};
for k = 1:5
    ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
    for j=1:numel(chainNames)
        v=chains(:,k,j);
        if any(isfinite(v)), plot(ax,time,v,'LineWidth',1.1,'DisplayName',chainNames{j}); end
    end
    if k==1, legend(ax,'Interpreter','none','Location','eastoutside'); end
    yline(ax,0,'k--','LineWidth',1);
    ylabel(ax, strrep(obsNames{k},'\n','')); %#ok<STRCLFH>
    if k==1, title(ax,'Saved constraint stages (by constraint)'); end
    if k==5, xlabel(ax,'time [s]'); end
end
local_savefig(figs(end), [base '_FIG03_OBS_CHAIN']);

% One figure per physical constraint, avoiding mixed units/relative degrees.
for j=1:numel(chainNames)
    nc=find(any(isfinite(chains(:,:,j)),1),1,'last');
    if isempty(nc), continue; end
    f=figure('Name',chainNames{j},'Color','w','Position',[80 80 900 180*nc+80]);
    tt=tiledlayout(nc,1,'Padding','compact','TileSpacing','compact');
    for k=1:nc
        ax=nexttile(tt); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
        plot(ax,time,chains(:,k,j),'LineWidth',1.1); yline(ax,0,'k--');
        ylabel(ax,obsNames{k});
        if k==1, title(ax,chainNames{j},'Interpreter','none'); end
        if k==nc, xlabel(ax,'time [s]'); end
    end
    local_savefig(f,[base '_CHAIN_' matlab.lang.makeValidName(chainNames{j})]);
end

% Fig 4: angle and ground constraints
figs(end+1) = figure('Name','Angle and ground constraints','Color','w','Position',[100 100 1200 760]); %#ok<AGROW>
tl = tiledlayout(3,1,'Padding','compact','TileSpacing','compact');
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax,time,droneTiltMarginDeg,'LineWidth',1.2,'DisplayName','UAV tilt margin'); yline(ax,0,'k--');
ylabel(ax,'margin [deg]'); title(ax,'UAV tilt constraint'); legend(ax,'Location','best');
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax,time,cableTiltMarginDeg,'LineWidth',1.2,'DisplayName','Cable tilt margin','Color',[0.85 0.33 0.10]); yline(ax,0,'k--');
ylabel(ax,'margin [deg]'); title(ax,'Cable tilt constraint'); legend(ax,'Location','best');
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax,time,groundMargin,'LineWidth',1.2,'DisplayName','Ground margin','Color',[0.47 0.67 0.19]); yline(ax,0,'k--');
ylabel(ax,'margin [m]'); xlabel(ax,'time [s]'); title(ax,'Saved ground CBF h'); legend(ax,'Location','best');
local_savefig(figs(end), [base '_FIG04_ANGLE_GROUND']);

% Fig 5: input modifications
figs(end+1) = figure('Name','Input modifications','Color','w','Position',[110 110 1200 760]); %#ok<AGROW>
tl = tiledlayout(2,1,'Padding','compact','TileSpacing','compact');
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax,time,dU(:,1),'LineWidth',1.2,'DisplayName','dT'); yline(ax,0,'k-');
ylabel(ax,'dT [N]'); title(ax,'CBF input modification'); legend(ax,'Location','best');
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax,time,dU(:,2),'LineWidth',1.1,'DisplayName','d\tau_x');
plot(ax,time,dU(:,3),'LineWidth',1.1,'DisplayName','d\tau_y');
plot(ax,time,dU(:,4),'LineWidth',1.1,'DisplayName','d\tau_z');
yline(ax,0,'k-'); ylabel(ax,'d\tau [N m]'); xlabel(ax,'time [s]'); legend(ax,'Location','best');
local_savefig(figs(end), [base '_FIG05_INPUT_MOD']);

% Fig 6: actual inputs
figs(end+1) = figure('Name','Applied inputs','Color','w','Position',[120 120 1200 760]); %#ok<AGROW>
tl = tiledlayout(2,1,'Padding','compact','TileSpacing','compact');
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax,time,inputU(:,1),'LineWidth',1.2,'DisplayName','T'); yline(ax,cfg.thrustMin,'k--'); yline(ax,cfg.thrustMax,'k--');
ylabel(ax,'T [N]'); title(ax,'Applied control input'); legend(ax,'Location','best');
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax,time,inputU(:,2),'LineWidth',1.1,'DisplayName','\tau_x');
plot(ax,time,inputU(:,3),'LineWidth',1.1,'DisplayName','\tau_y');
plot(ax,time,inputU(:,4),'LineWidth',1.1,'DisplayName','\tau_z');
yline(ax,cfg.torqueMin,'k--'); yline(ax,cfg.torqueMax,'k--');
ylabel(ax,'\tau [N m]'); xlabel(ax,'time [s]'); legend(ax,'Location','best');
local_savefig(figs(end), [base '_FIG06_APPLIED_INPUTS']);

% Fig 7: correction, mode, timing
figs(end+1) = figure('Name','Correction and timing','Color','w','Position',[130 130 1200 900]); %#ok<AGROW>
tl = tiledlayout(3,1,'Padding','compact','TileSpacing','compact');
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax,time,trajOffset(:,1),'LineWidth',1.1,'DisplayName','offset x');
plot(ax,time,trajOffset(:,2),'LineWidth',1.1,'DisplayName','offset y');
plot(ax,time,trajOffset(:,3),'LineWidth',1.1,'DisplayName','offset z');
yline(ax,0,'k-'); ylabel(ax,'offset [m]'); title(ax,'Trajectory-correction offset'); legend(ax,'Location','best');
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
stairs(ax,time,modeCode,'LineWidth',1.2,'Color',[0.49 0.18 0.56]);
yticks(ax,0:3); yticklabels(ax,modeNames); ylabel(ax,'mode'); title(ax,'Trajectory-correction mode');
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax,time,cbfElapsedMs,'LineWidth',1.0,'DisplayName','CBF elapsed');
plot(ax,time,ctrlTotalMs,'LineWidth',1.0,'DisplayName','Controller total');
yline(ax,25,'r--','25 ms'); ylabel(ax,'time [ms]'); xlabel(ax,'time [s]'); title(ax,'Computation time'); legend(ax,'Location','best');
local_savefig(figs(end), [base '_FIG07_CORRECTION_TIMING']);

fprintf('Saved outputs:\n');
fprintf('  %s_METRICS.csv\n', base);
fprintf('  %s_TIMESERIES.csv\n', base);
fprintf('  %s_SUMMARY.txt\n', base);
fprintf('  %s_DATA.mat\n', base);
fprintf('  %s_FIG01..07_*.png / .fig\n', base);

end

% ========================= helpers =========================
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

function local_plot_xy(ax, nomTarget, trajTarget, pLoad, pDrone, obstacles)
theta = linspace(0,2*pi,181);
for k = 1:numel(obstacles)
    c = obstacles(k).center;
    r = obstacles(k).radius;
    fill(ax, c(1)+r*cos(theta), c(2)+r*sin(theta), [0.95 0.6 0.2], ...
        'FaceAlpha',0.25,'EdgeColor',[0.9 0.5 0.1],'LineWidth',1.1, ...
        'DisplayName', sprintf('Obstacle %s', obstacles(k).name));
    text(ax,c(1),c(2),[' ' obstacles(k).name],'FontWeight','bold');
end
plot(ax, nomTarget(:,1), nomTarget(:,2),'k--','LineWidth',1.2,'DisplayName','Original target (reconstructed)');
plot(ax, trajTarget(:,1), trajTarget(:,2),'Color',[0 0.45 0.74],'LineWidth',1.2,'DisplayName','Corrected target');
plot(ax, pLoad(:,1), pLoad(:,2),'Color',[0.85 0.33 0.10],'LineWidth',1.4,'DisplayName','Payload (sensor)');
plot(ax, pDrone(:,1), pDrone(:,2),'Color',[0.47 0.67 0.19],'LineWidth',1.0,'DisplayName','UAV (sensor)');
end

function local_plot_zx(ax, nomTarget, trajTarget, pLoad, pDrone, obstacles)
for k = 1:numel(obstacles)
    c = obstacles(k).center; r = obstacles(k).radius; h = obstacles(k).height;
    xx = [c(1)-r c(1)+r c(1)+r c(1)-r]; zz = [c(3)-h/2 c(3)-h/2 c(3)+h/2 c(3)+h/2];
    patch(ax, xx, zz, [0.95 0.6 0.2], 'FaceAlpha',0.25,'EdgeColor',[0.9 0.5 0.1], ...
        'LineWidth',1.1, 'DisplayName', sprintf('Obstacle %s', obstacles(k).name));
end
plot(ax, nomTarget(:,1), nomTarget(:,3),'k--','LineWidth',1.2,'DisplayName','Original target (reconstructed)');
plot(ax, trajTarget(:,1), trajTarget(:,3),'Color',[0 0.45 0.74],'LineWidth',1.2,'DisplayName','Corrected target');
plot(ax, pLoad(:,1), pLoad(:,3),'Color',[0.85 0.33 0.10],'LineWidth',1.4,'DisplayName','Payload (sensor)');
plot(ax, pDrone(:,1), pDrone(:,3),'Color',[0.47 0.67 0.19],'LineWidth',1.0,'DisplayName','UAV (sensor)');
end

function local_plot_zy(ax, nomTarget, trajTarget, pLoad, pDrone, obstacles)
for k = 1:numel(obstacles)
    c = obstacles(k).center; r = obstacles(k).radius; h = obstacles(k).height;
    yy = [c(2)-r c(2)+r c(2)+r c(2)-r]; zz = [c(3)-h/2 c(3)-h/2 c(3)+h/2 c(3)+h/2];
    patch(ax, yy, zz, [0.95 0.6 0.2], 'FaceAlpha',0.25,'EdgeColor',[0.9 0.5 0.1], ...
        'LineWidth',1.1, 'DisplayName', sprintf('Obstacle %s', obstacles(k).name));
end
plot(ax, nomTarget(:,2), nomTarget(:,3),'k--','LineWidth',1.2,'DisplayName','Original target (reconstructed)');
plot(ax, trajTarget(:,2), trajTarget(:,3),'Color',[0 0.45 0.74],'LineWidth',1.2,'DisplayName','Corrected target');
plot(ax, pLoad(:,2), pLoad(:,3),'Color',[0.85 0.33 0.10],'LineWidth',1.4,'DisplayName','Payload (sensor)');
plot(ax, pDrone(:,2), pDrone(:,3),'Color',[0.47 0.67 0.19],'LineWidth',1.0,'DisplayName','UAV (sensor)');
end

function local_set_xy_limits(ax, XY, obstacles, cols, margin)
if nargin < 5, margin = 0.5; end
x = XY(:,1); y = XY(:,2);
for k = 1:numel(obstacles)
    c = obstacles(k).center; r = obstacles(k).radius;
    x = [x; c(cols(1)) + [-r; r]]; %#ok<AGROW>
    y = [y; c(cols(2)) + [-r; r]]; %#ok<AGROW>
end
x = x(isfinite(x)); y = y(~isnan(y));
if isempty(x), x=[-1 1]; y=[-1 1]; end
xlim(ax,[min(x)-margin max(x)+margin]);
ylim(ax,[min(y)-margin max(y)+margin]);
end

function local_set_side_limits(ax, XZ, obstacles, mode, margin)
if nargin < 4, margin = 0.4; end
x = XZ(:,1); z = XZ(:,2);
for k = 1:numel(obstacles)
    c = obstacles(k).center; r = obstacles(k).radius; h = obstacles(k).height;
    if strcmp(mode,'zx')
        x = [x; c(1)+[-r; r]]; %#ok<AGROW>
    else
        x = [x; c(2)+[-r; r]]; %#ok<AGROW>
    end
    z = [z; c(3)+[-h/2; h/2]]; %#ok<AGROW>
end
x = x(isfinite(x)); z = z(~isnan(z));
if isempty(x), x=[-1 1]; z=[-1 1]; end
xlim(ax,[min(x)-margin max(x)+margin]);
ylim(ax,[min(z)-margin max(z)+margin]);
end

function local_savefig(fig, fileBase)
set(fig,'PaperPositionMode','auto');
exportgraphics(fig,[fileBase '.png'],'Resolution',220,'BackgroundColor','white');
savefig(fig,[fileBase '.fig']);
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
