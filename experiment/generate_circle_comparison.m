function outputFolder = generate_circle_comparison(dataFolder, outputFolder)
%GENERATE_CIRCLE_COMPARISON Compare three supplied circle-flight logs.
% MATLAB R2024b. Default inputs are the three November 19 saved logs.
% Figures and RMSE use a common set of valid flight-phase timestamps.
repoRoot = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1 || isempty(dataFolder)
    dataFolder = 'C:/Users/yuriy/Desktop/００研究室/報告会/１１月中間報告会/data';
end
if nargin < 2 || isempty(outputFolder)
    outputFolder = fullfile(repoRoot,'results','circle_comparison_20261119', ...
        char(datetime('now','Format','yyyyMMdd_HHmmss')));
end
assert(~isfolder(outputFolder),'Choose a new output folder to preserve previous results.');
mkdir(outputFolder);
addpath(fullfile(repoRoot,'assets'));
labels = ["HL (without MEC)","KMEC","LKMEC"];
fileNames = [ ...
 "done_HL_circle_001_ME6_0p2_ME7_0p2_Log(19-Nov-2026_15_50_27).mat", ...
 "done_KMEC_circle_001_ME6_0p2_ME7_0p2_4reiki_last_KL_err_20261106_173753_gain_controllable_dlqr_QW_0p5_R_95_20261119_172222_850_Log(19-Nov-2026_17_24_43).mat", ...
 "done_LKMEC_circle_001_ME6_0p2_ME7_0p2_4reiki_last_LYKL_err_20261106_163610_gain_controllable_dlqr_QW_0.5_R_10_20261119_173557_829_Log(19-Nov-2026_17_36_49).mat"];
methods = ["HL","KMEC","LKMEC"];
runs = struct([]);
for runIndex = 1:3
    sourceFile = fullfile(dataFolder,fileNames(runIndex));
    loaded = load(sourceFile,'log');
    d = loaded.log.Data;
    n = min(numel(d.t),loaded.log.k);
    t = d.t(1:n); t = t(:);
    phase = d.phase(1:n); phase = phase(:);
    % Zero-time initialization entries are not recorded flight samples.
    ids = find(isfinite(t) & t>0 & phase==double('f'));
    a = d.agent(1);
    p = read_series(a,'estimator.result.state.p',ids,3);
    ref = read_series(a,'reference.result.state.p',ids,3);
    input = read_series(a,'input',ids,4);
    controllerInput = read_series(a,'controller.result.input',ids,4);
    assert(isequaln(input,controllerInput),'agent.input differs from controller.result.input.');
    if runIndex==1
        compensation = zeros(numel(ids),4); % No MEC: defined zero, not a recorded delta_u.
    else
        compensation = read_series(a,'controller.result.delta_u',ids,4);
        assert(all(isfinite(compensation),'all'),'Missing compensation input.');
    end
    valid = all(isfinite([p ref input compensation]),2);
    runs(runIndex).method = methods(runIndex);
    runs(runIndex).sourceFile = sourceFile;
    runs(runIndex).storedFExp = loaded.log.fExp;
    runs(runIndex).candidateSamples = numel(ids);
    runs(runIndex).excludedSamples = sum(~valid);
    runs(runIndex).t = t(ids(valid));
    runs(runIndex).p = p(valid,:);
    runs(runIndex).reference = ref(valid,:);
    runs(runIndex).input = input(valid,:);
    runs(runIndex).compensation = compensation(valid,:);
    assert(all(diff(runs(runIndex).t)>0),'Flight timestamps must increase strictly.');
end
commonTime = runs(1).t;
for runIndex=2:3, commonTime = intersect(commonTime,runs(runIndex).t); end
assert(numel(commonTime)>1,'No shared valid flight timestamps.');
assert(max(diff(commonTime)) < 1.5*median(diff(commonTime)), ...
    'Common flight samples have gaps; review the evaluation interval.');
rmseAxis = zeros(3,3); rmseXy = zeros(3,1); rmse3d = zeros(3,1);
for runIndex=1:3
    [present,indices] = ismember(commonTime,runs(runIndex).t); assert(all(present));
    for fieldName = ["p","reference","input","compensation"]
        runs(runIndex).(fieldName) = runs(runIndex).(fieldName)(indices,:);
    end
    runs(runIndex).t = commonTime;
    error = runs(runIndex).p-runs(runIndex).reference;
    runs(runIndex).error = error;
    rmseAxis(runIndex,:) = sqrt(mean(error.^2,1));
    rmseXy(runIndex) = sqrt(mean(sum(error(:,1:2).^2,2)));
    rmse3d(runIndex) = sqrt(mean(sum(error.^2,2)));
    values = [commonTime commonTime-commonTime(1) runs(runIndex).p ...
        runs(runIndex).reference error runs(runIndex).input runs(runIndex).compensation];
    names = ["time_absolute_s","time_from_flight_start_s", ...
        "x_m","y_m","z_m","reference_x_m","reference_y_m","reference_z_m", ...
        "error_x_m","error_y_m","error_z_m", ...
        "input_thrust_N","input_roll_Nm","input_pitch_Nm","input_yaw_Nm", ...
        "compensation_thrust_N","compensation_roll_Nm","compensation_pitch_Nm","compensation_yaw_Nm"];
    writetable(array2table(values,'VariableNames',cellstr(names)), ...
        fullfile(outputFolder,methods(runIndex)+"_flight_data.csv"));
end
improvement = 100*(1-rmse3d/rmse3d(1));
summary = table(methods',repmat(numel(commonTime),3,1),repmat(commonTime(1),3,1), ...
    repmat(commonTime(end),3,1),rmseAxis(:,1),rmseAxis(:,2),rmseAxis(:,3), ...
    rmseXy,rmse3d,improvement,'VariableNames', ...
    {'Method','Samples','Start_s','End_s','RMSE_x_m','RMSE_y_m','RMSE_z_m', ...
    'RMSE_xy_m','RMSE_3D_m','Improvement_3D_vs_HL_percent'});
writetable(summary,fullfile(outputFolder,'RMSE_comparison.csv'));
save(fullfile(outputFolder,'comparison_data.mat'),'runs','summary','commonTime','fileNames');
disp(summary);

colors = [0.12 0.35 0.75;0.85 0.28 0.12;0.12 0.58 0.35];
reportFile = fullfile(outputFolder,'00_all_figures_and_RMSE.pdf');
fig = new_figure([100 100 1100 620]); ax=axes(fig); axis(ax,'off');
hold(ax,'on');
patch(ax,[-.04 1.08 1.08 -.04],[-.08 -.08 1.08 1.08],'w','EdgeColor','none');
xlim(ax,[-.04 1.08]); ylim(ax,[-.08 1.08]);
text(ax,0,0.98,'Circle flight: supplied-log comparison','FontSize',20,'FontWeight','bold');
text(ax,0,0.88,sprintf('Flight phase f | %.3f to %.3f s | %d common samples', ...
    commonTime(1),commonTime(end),numel(commonTime)),'FontSize',13);
reportLines = compose('%-18s  x=%9.6f  y=%9.6f  z=%9.6f  3D=%9.6f m', ...
    labels',rmseAxis(:,1),rmseAxis(:,2),rmseAxis(:,3),rmse3d);
for runIndex=1:3
    text(ax,0,0.73-0.12*(runIndex-1),reportLines(runIndex),'FontSize',12,'FontName','Consolas');
end
text(ax,0,0.28,sprintf('3D RMSE reduction vs HL: KMEC %.2f%%; LKMEC %.2f%%',improvement(2:3)), 'FontSize',13);
text(ax,0,0.15,{'Position error: estimator.result.state.p - reference.result.state.p'; ...
    '3D RMSE = sqrt(mean(ex^2 + ey^2 + ez^2)); no translation or time fitting.'; ...
    'One supplied log per method; reductions describe these logs only (stored fExp = 0).'},'FontSize',12);
exportgraphics(fig,reportFile,'ContentType','vector'); close(fig);

% Draw each logged reference if they differ; otherwise show one common reference.
sameReference = true;
for runIndex=2:3
    sameReference = sameReference && max(abs(runs(runIndex).reference-runs(1).reference),[],'all')<1e-9;
end
for dimension = [3 2]
    fig = new_figure([100 100 900 700]); ax=axes(fig); hold(ax,'on');
    for runIndex=1:3
        if runIndex==1 || ~sameReference
            r = runs(runIndex).reference;
            refLabel = 'Reference';
            if ~sameReference, refLabel = char(methods(runIndex)+" reference"); end
            if dimension==3
                plot3(ax,r(:,1),r(:,2),r(:,3),'--','Color',[.25 .25 .25],'LineWidth',1.6,'DisplayName',refLabel);
            else
                plot(ax,r(:,1),r(:,2),'--','Color',[.25 .25 .25],'LineWidth',1.6,'DisplayName',refLabel);
            end
        end
        p = runs(runIndex).p;
        if dimension==3
            plot3(ax,p(:,1),p(:,2),p(:,3),'Color',colors(runIndex,:),'LineWidth',1.3,'DisplayName',labels(runIndex));
        else
            plot(ax,p(:,1),p(:,2),'Color',colors(runIndex,:),'LineWidth',1.3,'DisplayName',labels(runIndex));
        end
    end
    style_axes(ax); axis(ax,'equal'); xlabel(ax,'x [m]'); ylabel(ax,'y [m]');
    if dimension==3
        allPositions = [vertcat(runs.p);vertcat(runs.reference)];
        axis(ax,'normal');
        xlim(ax,[min(allPositions(:,1))-0.15 max(allPositions(:,1))+0.15]);
        ylim(ax,[min(allPositions(:,2))-0.15 max(allPositions(:,2))+0.15]);
        zlim(ax,[min(allPositions(:,3))-0.5 max(allPositions(:,3))+0.5]);
        daspect(ax,[1 1 1]);
        zlabel(ax,'z [m]'); view(ax,40,25); title(ax,'(a) Three-dimensional flight trajectory');
        name='01_trajectory_3D';
    else
        title(ax,'(b) Flight trajectory in the xy plane'); name='02_trajectory_xy';
    end
    legend(ax,'Location','southoutside','NumColumns',2);
    save_figure(fig,outputFolder,name,reportFile);
end
componentNames = ["Thrust","Roll","Pitch","Yaw"];
for componentIndex=1:4
    fig = new_figure([100 100 1100 820]); layout=tiledlayout(fig,3,1,'TileSpacing','compact');
    for runIndex=1:3
        ax=nexttile(layout); hold(ax,'on');
        plot(ax,commonTime-commonTime(1),runs(runIndex).input(:,componentIndex), ...
            'Color',colors(runIndex,:),'LineWidth',1.1,'DisplayName','Input u (logged total)');
        compensationLabel = 'MEC compensation delta u';
        if runIndex==1, compensationLabel='No MEC: delta u = 0 (defined)'; end
        plot(ax,commonTime-commonTime(1),runs(runIndex).compensation(:,componentIndex), ...
            '--','Color',[.15 .15 .15],'LineWidth',1.1,'DisplayName',compensationLabel);
        style_axes(ax); xlim(ax,[0 commonTime(end)-commonTime(1)]);
        if componentIndex==1, ylabel(ax,'Thrust [N]'); else, ylabel(ax,componentNames(componentIndex)+" torque [Nm]"); end
        title(ax,labels(runIndex)); legend(ax,'Location','eastoutside');
    end
    xlabel(layout,'Time from flight-phase start [s]');
    title(layout,componentNames(componentIndex)+": input and MEC compensation");
    save_figure(fig,outputFolder,sprintf('%02d_input_%s',componentIndex+2,lower(componentNames(componentIndex))),reportFile);
end
write_readme(outputFolder,summary,runs,sameReference);
fprintf('OUTPUT_FOLDER=%s\n',outputFolder);
end

function y = read_series(agent,path,ids,width)
fields = split(string(path),'.'); y=nan(numel(ids),width);
for sampleIndex=1:numel(ids)
    value=agent;
    for fieldIndex=1:numel(fields)
        if isempty(value), break; end
        field=char(fields(fieldIndex));
        if (isstruct(value) && ~isfield(value,field)) || (isobject(value) && ~isprop(value,field))
            value=[]; break;
        end
        value=value.(field);
        if iscell(value)
            if numel(value)<ids(sampleIndex), value=[]; break; end
            value=value{ids(sampleIndex)};
        end
    end
    if isempty(value), continue; end
    assert(isnumeric(value) && isreal(value) && numel(value)==width,'Invalid vector in %s.',path);
    y(sampleIndex,:)=double(value(:)');
end
end

function fig = new_figure(position)
fig=figure('Visible','off','Color','w','Position',position);
end

function style_axes(ax)
grid(ax,'on'); box(ax,'on'); ax.FontSize=12; ax.TickLabelInterpreter='none';
end

function save_figure(fig,folder,name,reportFile)
exportgraphics(fig,fullfile(folder,string(name)+".pdf"),'ContentType','vector');
exportgraphics(fig,reportFile,'ContentType','vector','Append',true);
exportgraphics(fig,fullfile(folder,string(name)+".png"),'Resolution',140);
close(fig);
end

function write_readme(folder,summary,runs,sameReference)
fid=fopen(fullfile(folder,'README.md'),'w','n','UTF-8'); assert(fid>=0);
cleanup=onCleanup(@() fclose(fid));
fprintf(fid,'# 円軌道飛行のログ比較\n\n');
fprintf(fid,'MATLAB R2024bでユーザー指定の3つの保存ログを再解析。検証用の合成データは使用していません。実機での新たな実験検証も行っていません。\n\n');
fprintf(fid,'## ファイル\n\n- `00_all_figures_and_RMSE.pdf`: RMSEと全6図をまとめた7ページのPDF\n');
fprintf(fid,'- `01_trajectory_3D.pdf`, `02_trajectory_xy.pdf`: 3手法と目標軌道の比較\n');
fprintf(fid,'- `03_input_thrust.pdf`〜`06_input_yaw.pdf`: 各ページにHL/KMEC/LKMECの3段。各段に入力と補償入力を重ねて表示\n');
fprintf(fid,'- `RMSE_comparison.csv`: 軸別、xy、3Dの位置RMSEとHLに対する3D改善率\n');
fprintf(fid,'- `*_flight_data.csv`: 図とRMSEに使用した全数値（時刻、位置、目標、誤差、入力、補償入力）\n');
fprintf(fid,'- `comparison_data.mat`: 同じ数値、元ファイルパス、評価表\n- PNGはPDFの確認用プレビュー\n\n');
fprintf(fid,'## 評価方法\n\nagent 1、phase=f、共通の有効タイムスタンプ %.3f〜%.3f s、各%d点。\n',summary.Start_s(1),summary.End_s(1),summary.Samples(1));
fprintf(fid,'離着陸、NaNフェーズ、時刻0の初期化項目を除外。各手法で位置・目標・入力・補償入力が有限の点を抽出し、その共通時刻を使用。補間、時間合わせ、位置の平行移動は行っていません。\n\n');
fprintf(fid,'位置誤差 e = estimator.result.state.p - reference.result.state.p [m]。\n');
fprintf(fid,'軸別RMSE=sqrt(mean(e_axis.^2))、xy RMSE=sqrt(mean(ex.^2+ey.^2))、3D RMSE=sqrt(mean(ex.^2+ey.^2+ez.^2))。軸別RMSEの和は用いません。\n\n');
fprintf(fid,'inputはagent.input（controller.result.inputとの一致を検査）、補償入力はcontroller.result.delta_u。スラスト[N]、roll/pitch/yawトルク[Nm]であり角度ではありません。inputは補償込みの保存値です。\n');
fprintf(fid,'HLにはdelta_uの保存項目がないため、補償なしの定義として0を表示・CSV保存しています。HLの補償入力は実測された列ではありません。\n');
fprintf(fid,'時系列の横軸は共通飛行開始時刻からの経過時間。CSVにはログ絶対時刻も保存。座標系とzの符号はログのまま。共通目標の一致=%d（許容差1e-9 m）。\n\n',sameReference);
fprintf(fid,'|手法|x RMSE [m]|y RMSE [m]|z RMSE [m]|xy RMSE [m]|3D RMSE [m]|対HL改善率|\n|---|---:|---:|---:|---:|---:|---:|\n');
for runIndex=1:3
    fprintf(fid,'|%s|%.6f|%.6f|%.6f|%.6f|%.6f|%.2f%%|\n',summary.Method(runIndex), ...
        summary.RMSE_x_m(runIndex),summary.RMSE_y_m(runIndex),summary.RMSE_z_m(runIndex), ...
        summary.RMSE_xy_m(runIndex),summary.RMSE_3D_m(runIndex),summary.Improvement_3D_vs_HL_percent(runIndex));
end
fprintf(fid,'\n各手法1試行のログ比較です。改善率は今回のログ間の記述的比較で、統計的有意差や補償器単独の因果効果を示すものではありません。\n\n## 元データ\n\n');
for runIndex=1:3
    fprintf(fid,'- %s: `%s`（飛行候補%d点、非有限データ除外%d点、保存されたfExp=%d）\n', ...
        runs(runIndex).method,runs(runIndex).sourceFile,runs(runIndex).candidateSamples,runs(runIndex).excludedSamples,runs(runIndex).storedFExp);
end
fprintf(fid,'\n保存メタデータfExpは3ファイルとも0です。実機実験データとしての検証済みという意味ではなく、提供されたログの数値を解析した結果です。\n');
fprintf(fid,'\n## 再生成\n\nリポジトリ直下でMATLAB R2024bの `-batch` を使用:\n\n```matlab\naddpath(''experiment'');\ngenerate_circle_comparison;\n```\n\n引数で入力フォルダと新規出力フォルダを指定できます。既存の出力フォルダは上書きしません。\n');
end
