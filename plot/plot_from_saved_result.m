% plot_from_saved_result
% 説明
% Exp / Simデータをプロット・解析するための実行ファイル
% このファイルには「設定」と「何を実行するか」だけを書く．処理の中身は別ファイル．
%   plot_targets.m  : settings.target のプロット
%   disp_analysis.m : 位置RMSE / θのRMSE / Bode / FFT (settings.run でON/OFF)
% 最初は全てのセクションを実行する．
% データの読み込みができたら，「プロット・解析」セクションだけ実行すれば手間が省ける．
% settingsを変更して調整することで，mainGUIの画面上とは違ういい感じのグラフが取れる
% 分からないことや追加したい機能などあったらSlackで聞いてください

%% 初期化&パスの設定
clear all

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
logger = LOGGER(fullfile(pathname, filename));

%% プロット・解析
clearvars -except logger filename

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% settings %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%----------------------- 実行する処理 (1:実行, 0:しない) -----------------------
settings.run.plot       = 1;   % settings.target のプロット (plot_targets.m)
settings.run.rmse_pos   = 1;   % 位置RMSE (pL推定 - p参照)
settings.run.rmse_theat = 1;   % 紐角度 theatx/theaty の0基準RMSE
settings.run.bode       = 0;   % Bode線図・コヒーレンス
settings.run.fft        = 0;   % FFT (phase指定)
settings.run.fft_time   = 0;   % FFT (時間区間指定)

%----------------------------- プロットする対象 ------------------------------
% p: position    q: angle    v: velocity    w: angular velocity
% input: controller input    inner_input1:4: transmitter input
% p1-p2: x-y 2D plot    p1-p2-p3: x-y-z 3D plot
% {"A","B"}: 重ね書き (1つ目 実線, 2つ目 破線, 3つ目以降 点線・一点鎖線)
% estimator, sensor, reference, (plant) どの値を表示するかは途中のキーボード入力で決定します．
% (sensor.p / sensor.pL / sensor.pT は属性を聞かず、sensor.result.output の実データを読みます)

% settings.target = {"p", "q", "input",{"estimator.result.state.pL", "p"},{"controller.result.input_hinf2:3", "controller.result.input_lqr2:3"},"estimator.result.state.mL","controller.result.theatx","controller.result.theaty","v"};
% 例:
% settings.target = {"p","controller.result.theatx","controller.result.theaty"};
% settings.target = {"p",{"estimator.result.state.pL", "p"}, "q", "w", "input", "input2:4", "p1-p2","estimator.result.state.mL", "v"};
% settings.target={"controller.result.xdresult5:8","controller.result.xdresult9:11","controller.result.xdresult12:14",...
%     "controller.result.xdresult15:17","controller.result.xdresult18:20","controller.result.xdresult21:23","controller.result.xdresult24:26",...
%     "controller.result.xdresult27:28"};
settings.target ={"p1-p2"};
settings.target ={"q"};

% settings.target = {"controller.result.xdresult1","controller.result.xdresult2","controller.result.xdresult3",...
% "controller.result.xdresult4","controller.result.xdresult5","controller.result.xdresult6",...
% "controller.result.xdresult7","controller.result.xdresult8","controller.result.xdresult9",...
% "controller.result.xdresult10","controller.result.xdresult11","controller.result.xdresult12",...
% "controller.result.xdresult13","controller.result.xdresult14","controller.result.xdresult15",...
% "controller.result.xdresult16","controller.result.xdresult17","controller.result.xdresult18",...
% "controller.result.xdresult19","controller.result.xdresult20","controller.result.xdresult21",...
% "controller.result.xdresult22","controller.result.xdresult23","controller.result.xdresult24",...
% "controller.result.xdresult25","controller.result.xdresult26","controller.result.xdresult27",...
% "controller.result.xdresult28"};

% settings.target = {"p", "input", "inner_input", "p1-p2", "estimator.result.state.pL", "estimator.result.state.mL"};  % 質量推定用 exp
% settings.target = {"controller.result.norm", "controller.result.normF", "controller.result.cond", "controller.result.rcond", "controller.result.sigmin"};

settings.phase    = "f";    % プロット用のphase ("tfl", "tf", "f" など。"" なら全区間)
settings.agent_id = 1;
settings.fcolor   = 0;      % 1: フェーズごとの背景色あり
settings.ftitle   = 0;      % 1: グラフタイトルあり
settings.overlay_ylabel = "";   % 重ね書きの縦軸ラベル (例: "Position [m]")

%----------------------------- 見た目 (文字・線) ------------------------------
settings.fontsize        = 18;                        % default=11, オススメ=18, 報告書=22, スライド=24
settings.legend_fontsize = settings.fontsize - 4;     % 凡例の文字サイズ (全プロットに反映)
settings.legend_ncol_th  = 4;                         % 凡例の項目数がこの値より多いとき 2列にする
settings.linewidth       = 1.5;                       % default=0.5, オススメ=1.5

%------------------------------------ 保存 ------------------------------------
% [推奨] 最初は fsave = 0 で図を確認し，その後に保存形式を選ぶ
% 0:保存しない  1:.fig  2:.png  3:.jpg  4:.pdf  5:.eps
settings.fsave      = 0;
settings.savefolder = 'plot\fig';
% settings.savefolder = "\\192.168.100.209\ws2025\Work2025\YosukeKOSEKI\Drone results(Exp_data)\2025.10.21_DNNMEC triangle and saddle\6_fig\png";
settings.savename   = '2_HLonly_triangle';

%------------------------------------ 解析 ------------------------------------
% 共通の phase と時間区間 (すべての解析で使う)
settings.analysis_phase  = "f";   % "tf", "tfl", "f" など。"" なら全区間
settings.analysis_trange = [];    % 時間区間 [開始 終了][s]。空なら phase 区間すべて (例: [0 18])

% 個別の設定
settings.theat_unit  = "deg";     % ログの theatx/theaty の単位: "rad" or "deg" (RMSEは常にdegで表示)
settings.bode_method = 1;         % 1=tfestimate, 2=etfe, 3=spa, 4=cpsd/pwelch, 5=ssest, 6=tfest
settings.fft_items   = {["estimator.result.state.pL", "e"], ["input", ""]};   % FFTの対象 {フィールド名, 属性}。属性なしは ""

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