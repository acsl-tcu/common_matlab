% plot_from_saved_result
% 説明
% Exp / Simデータをプロット・解析するための実行ファイル
% このファイルには「設定」と「何を実行するか」だけを書く．処理の中身は別ファイル．
%   plot_targets.m  : settings.target のプロット
%   disp_analysis.m : 位置RMSE / θのRMSE / Bode / FFT (settings.run でON/OFF)
% 最初は全てのセクションを実行する．
% データの読み込みができたら，プロット・解析セクションだけ実行すれば手間が省ける．
% プロットセクションのsettingsを変更して調整することでmainGUIの画面上とは違ういい感じのグラフが取れる
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 50行付近のsettingsは色々見てください！！  %
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 分からないことや追加したい機能などあったらSlackで聞いてください
% 凡例に関しては，書き方・位置を要検討

%% 初期化&パスの設定
clear all
cf = pwd;

if contains(mfilename('fullpath'), "mainGUI")
    cd(fileparts(mfilename('fullpath')));
else
    tmp = matlab.desktop.editor.getActive;
    cd(fileparts(erase(tmp.Filename, "plot\plot_from_saved_result.m")));
end

[~, tmp] = regexp(genpath('.'), '\.\\\.git.*?;', 'match', 'split');
cellfun(@(xx) addpath(xx), tmp, 'UniformOutput', false);
close all hidden; clear; clc;
userpath('clear');

%% データの読み込み
fprintf('MATファイルを選択してください:')
[filename, pathname] = uigetfile('*.mat', 'MATファイルを選択してください');
fprintf(filename);
fullpath = fullfile(pathname, filename);
logger = LOGGER(fullpath);

%% プロット・解析
clearvars -except logger filename
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% settings %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%%%%%%%%%%%%%%%%%%%%%%% 実行する処理 (1:実行, 0:しない) %%%%%%%%%%%%%%%%%%%%%%%
settings.run.plot       = 1;   % settings.target のプロット (plot_targets.m)
settings.run.rmse_pos   = 1;   % 位置RMSE (pL推定 - p参照)
settings.run.rmse_theat = 1;   % 紐角度 theatx/theaty の0基準RMSE
settings.run.bode       = 0;   % Bode線図・コヒーレンス
settings.run.fft        = 0;   % FFT (phase指定)
settings.run.fft_time   = 0;   % FFT (時間区間指定)

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% プロットの設定 %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
settings.fsave = 0;

% [Recomendation] Initially, you should check the figure with fsave = 0, then chose save style.
% [推奨] 最初はfsave = 0でfigureを確認し，その後 保存形式を選択
% 0:no save
% 1:save as ".fig"
% 2:save as ".png"
% 3:save as ".jpg"
% 4:save as ".pdf"
% 5:save as ".eps"

settings.ftitle = 0;   % default=1 -> グラフタイトルあり
settings.fcolor = 0;   % default=1 -> フェーズごとの背景色あり

%%%%%%%%%%%%%%%%%%%%%%%% chose target %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% settings.target = ["p", "v", "q", "w", "input", "input2:4", "p1-p2"];
% settings.target = ["p",  "input", "estimator.result.state.pL",{{"p", "r"},{"estimator.result.state.pL", "e"}}, "p1-p2"];
settings.target = {"p","q", "input", {"estimator.result.state.pL","p"},{"controller.result.input_hinf","controller.result.input_lqr"} "estimator.result.state.mL","controller.result.theatx","controller.result.theaty","v"};
% settings.target = ["estimator.result.state.mL"];
% settings.target = {"p","q","p1-p2", "input"};
% settings.target = { "p", "estimator.result.state.pL"};
% settings.target = ["p","q", "input"];
% settings.target = ["p", "input", "inner_input", "p1-p2","estimator.result.state.pL","estimator.result.state.mL"]; %質量推定用 exp
% settings.target = ["p", "v", "q", "w","input", "p1-p2", "p1-p2-p3"];
% settings.target = ["p1-p2",];
% settings.target = "controller.result.xd";
% settings.target = ["input", "input2:4"];
% settings.target = ["p"];
% settings.target = ["controller.result.norm","controller.result.normF","controller.result.cond","controller.result.rcond","controller.result.sigmin"];
% プロットしたいグラフの情報                                        %
% p: position    q: angle    v: velocity    w: angular velocity     %
% input: controller input    inner_input1:4: transmitter input      %
% p1-p2: x-y 2D plot    p1-p2-p3: x-y-z 3D plot                     %
% {"p","estimator.result.state.pL"}: 重ね書き (1つ目 実線, 2つ目 破線) %
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% settings.phase = "tfl";
settings.phase = "f";          % プロット用のphase。"" なら全区間
settings.fontsize = 18;        % default=11 オススメ=18　
% settings.fontsize = 22;      % 報告書向け
% settings.fontsize = 24;      % スライド向け
settings.legend_fontsize = settings.fontsize - 4;   % 凡例のフォントサイズ（ここを変えれば全プロットに反映）
% settings.legend_fontsize = 8;
settings.legend_ncol_th = 4;   % 凡例の項目数がこの値より多いとき(>)2列にする (4は含まない)
settings.linewidth = 1.5;      % default=0.5 オススメ=1.5
settings.agent_id = 1;
settings.savefolder = 'plot\fig';  % default
% settings.savefolder = "\\192.168.100.209\ws2025\Work2025\YosukeKOSEKI\Drone results(Exp_data)\2025.10.21_DNNMEC triangle and saddle\6_fig\png";
settings.savename = '2_HLonly_triangle';

%======================= 解析の設定===================================
% ----- 共通の phase と時間区間 (すべての解析で使う) -----
settings.analysis_phase  = "f";   % "tf", "tfl", "f" など。"" なら全区間
settings.analysis_trange = [];    % 時間区間 [開始 終了][s]。空なら phase 区間すべて (例: [0 18])

% ----- 個別の設定 -----
settings.theat_unit   = "deg";    % ログの theatx/theaty の単位: "rad" or "deg" (RMSEは常にdegで表示)

settings.bode_method  = 1;        % 1=tfestimate, 2=etfe, 3=spa, 4=cpsd/pwelch, 5=ssest, 6=tfest

% FFT の対象: {フィールド名, 属性} のペア。属性なしは ""
settings.fft_items = {["estimator.result.state.pL","e"], ["input",""]};

% estimator, sensor, reference, (plant) どの値を表示するかは
% 途中のキーボード入力で決定します．
%==========================================================================

if logger.fExp == 1
    settings.attribute = ["e", "s", "r"];
else
    settings.attribute = ["e", "s", "r", "p"];
end

% 実行
if settings.run.plot
    plot_targets(logger, filename, settings);
end
disp_analysis(logger, settings);