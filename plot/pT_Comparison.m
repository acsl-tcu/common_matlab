%紐のベクトルを位置から求めるプログラム　世界座標系(world)と機体座標系(body)
%% 説明
% 1) センサ値から求めた紐ベクトル (牽引物位置 - ドローン位置) と estimator.result.state.pT の比較 (world)
% 2) センサのドローン位置と推定値(p)の比較 (world)
% 3) センサの牽引物位置と推定値(estimator.result.state.pL)の比較 (world)
% 4) x-z平面, y-z平面での紐と鉛直のなす角 (atan2d) の比較 (world, センサ vs 推定)
% 5) 機体座標系での紐ベクトルの比較 (body, 機体の傾き q の回転行列で変換)
% 6) 機体座標系での x-z平面, y-z平面の角度の比較 (body)
% 7) 鉛直からの紐の角度 (world / body)
% ※ plot_from_saved_result.m と同じplotフォルダに置くこと

%% 初期化&パスの設定
clear all
cf = pwd;

if contains(mfilename('fullpath'), "mainGUI")
    cd(fileparts(mfilename('fullpath')));
else
    tmp = matlab.desktop.editor.getActive;
    cd(fileparts(erase(tmp.Filename, "plot\plot_cable_vector.m")));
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

%% プロット
clearvars -except logger filename
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% settings %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
fsave = 0;                  % 0:no save, 1:".fig", 2:".png", 3:".jpg", 4:".pdf", 5:".eps"
settings.phase = "tf";
settings.fontsize = 11;
settings.legend_fontsize = settings.fontsize - 4;
settings.linewidth = 1.5;
settings.savefolder = 'plot\fig';
settings.savename = 'cable_vector';

settings.col_drone = 1:3;   % sensor.result.output 内のドローン位置の列
settings.col_load  = 7:9;   % sensor.result.output 内の牽引物位置の列
settings.cable_sign = 1;    % 1: 牽引物 - ドローン, -1: ドローン - 牽引物 (pTの向きに合わせる)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% ===== データ取得 =====
[t, idx] = get_phase_time(logger, settings.phase);
get = @(field, att) align_rows(logger, logger.data(1, field, att, "phase", settings.phase), idx);

so   = get("sensor.result.output", "s");
pT   = get("estimator.result.state.pT", "e");
p_e  = get("p", "e");
pL_e = get("estimator.result.state.pL", "e");

N = min([size(so,1), size(pT,1), size(p_e,1), size(pL_e,1), numel(t)]);
t    = t(1:N);
p_s  = so(1:N, settings.col_drone);
pL_s = so(1:N, settings.col_load);
v_s  = settings.cable_sign * (pL_s - p_s);   % センサ由来の紐ベクトル (world)
v_e  = pT(1:N, 1:3);                         % 推定の紐ベクトル (world)
p_e  = p_e(1:N, 1:3);
pL_e = pL_e(1:N, 1:3);

% ===== 図1: 紐ベクトル (センサ由来 vs pT) [world] =====
fig1 = compare_plot(1, t, v_s, v_e, 'Cable vector (world)', settings);
save_figure(fig1, fsave, settings, filename, 'cable_vector_world');

% ===== 図2: ドローン位置 (センサ vs 推定) [world] =====
fig2 = compare_plot(2, t, p_s, p_e, 'Drone position (world) [m]', settings);
save_figure(fig2, fsave, settings, filename, 'drone_position_world');

% ===== 図3: 牽引物位置 (センサ vs 推定) [world] =====
fig3 = compare_plot(3, t, pL_s, pL_e, 'Load position (world) [m]', settings);
save_figure(fig3, fsave, settings, filename, 'load_position_world');

% ===== 図4: x-z平面, y-z平面での紐と鉛直のなす角 (atan2d, センサ vs 推定) [world] =====
% |vz| を使い、紐が真下に垂れていれば0deg、傾く向きは符号で表す
ang_s = [atan2d(v_s(:,1), abs(v_s(:,3))), atan2d(v_s(:,2), abs(v_s(:,3)))];
ang_e = [atan2d(v_e(:,1), abs(v_e(:,3))), atan2d(v_e(:,2), abs(v_e(:,3)))];

fig4 = figure(4); clf
ylabels = {'Angle in x-z plane (world) [deg]', 'Angle in y-z plane (world) [deg]'};
for k = 1:2
    subplot(2,1,k)
    plot(t, ang_s(:,k), '--', 'LineWidth', settings.linewidth)
    hold on
    ax = gca; ax.ColorOrderIndex = 1;
    plot(t, ang_e(:,k), '-', 'LineWidth', settings.linewidth)
    hold off
    grid on
    ylabel(ylabels{k}, 'FontSize', settings.fontsize)
    legend({'world sen.','world est.'}, 'Location','southeast', 'FontSize', settings.legend_fontsize)
    set(gca, 'FontSize', settings.fontsize)
end
xlabel('$t$ [s]', 'Interpreter','latex', 'FontSize', settings.fontsize)
save_figure(fig4, fsave, settings, filename, 'cable_angle_world');

% ===== 追加: 機体座標系(body)での牽引物(紐)の角度 =====
% 機体の傾きは q (オイラー角 [roll pitch yaw] [rad]) で保管されている前提。
% R = Rz(yaw)*Ry(pitch)*Rx(roll) (body→world) として、body座標系のベクトルは R' * v
q_e = get("q", "e");
Nb  = min(N, size(q_e,1));
q_e = q_e(1:Nb, 1:3);
tb  = t(1:Nb);

vb_s = zeros(Nb,3);   vb_e = zeros(Nb,3);
for k = 1:Nb
    r = q_e(k,1);  pt = q_e(k,2);  y = q_e(k,3);
    Rx = [1 0 0; 0 cos(r) -sin(r); 0 sin(r) cos(r)];
    Ry = [cos(pt) 0 sin(pt); 0 1 0; -sin(pt) 0 cos(pt)];
    Rz = [cos(y) -sin(y) 0; sin(y) cos(y) 0; 0 0 1];
    R  = Rz*Ry*Rx;
    vb_s(k,:) = (R.' * v_s(k,:).').';
    vb_e(k,:) = (R.' * v_e(k,:).').';
end

% body座標系の角度 [deg] (既存コードの theatx, theaty と同じ式)
body_ang = @(v) [atan2d(v(:,1), -v(:,3)), atan2d(v(:,2), -v(:,3))];
bang_s = body_ang(vb_s);
bang_e = body_ang(vb_e);

% 角度のRMSE (基準 0 deg)
ok = all(isfinite([bang_s bang_e]), 2);
fprintf('\n===== body座標系の紐角度 RMSE (phase=%s, 基準0deg) =====\n', settings.phase);
fprintf(' センサ: x-z=%.4f, y-z=%.4f [deg]\n', sqrt(mean(bang_s(ok,:).^2, 1)));
fprintf(' 推定  : x-z=%.4f, y-z=%.4f [deg]\n\n', sqrt(mean(bang_e(ok,:).^2, 1)));

% ===== 図5: body座標系の紐ベクトル =====
fig5 = compare_plot(5, tb, vb_s, vb_e, 'Cable vector (body)', settings);
save_figure(fig5, fsave, settings, filename, 'cable_vector_body');

% ===== 図6: body座標系の角度 (x-z, y-z) =====
fig6 = figure(6); clf
ylabels_b = {'Angle in x-z plane (body) [deg]', 'Angle in y-z plane (body) [deg]'};
for kk = 1:2
    subplot(2,1,kk)
    plot(tb, bang_s(:,kk), '--', 'LineWidth', settings.linewidth)
    hold on
    ax = gca; ax.ColorOrderIndex = 1;
    plot(tb, bang_e(:,kk), '-', 'LineWidth', settings.linewidth)
    hold off
    grid on
    ylabel(ylabels_b{kk}, 'FontSize', settings.fontsize)
    legend({'body sen.','body est.'}, 'Location','southeast', 'FontSize', settings.legend_fontsize)
    set(gca, 'FontSize', settings.fontsize)
end
xlabel('$t$ [s]', 'Interpreter','latex', 'FontSize', settings.fontsize)
save_figure(fig6, fsave, settings, filename, 'cable_angle_body');

% ===== 追加: 紐の角度の図 (判定なし) =====
% 鉛直(z軸)からの全体の角度 [deg]
tilt_w  = atan2d(sqrt(v_e(:,1).^2  + v_e(:,2).^2),  -v_e(:,3));      % world, 推定
tilt_ws = atan2d(sqrt(v_s(:,1).^2  + v_s(:,2).^2),  -v_s(:,3));      % world, センサ
tilt_b  = atan2d(sqrt(vb_e(:,1).^2 + vb_e(:,2).^2), -vb_e(:,3));     % body, 推定
tilt_bs = atan2d(sqrt(vb_s(:,1).^2 + vb_s(:,2).^2), -vb_s(:,3));     % body, センサ
nb = numel(tb);
tilt_w = tilt_w(1:nb);   tilt_ws = tilt_ws(1:nb);

% ===== 図7: 鉛直からの紐の角度 (world / body) =====
fig7 = figure(7); clf
plot(tb, tilt_ws, '--', 'LineWidth', settings.linewidth); hold on
ax = gca; ax.ColorOrderIndex = 1;
plot(tb, tilt_w,  '-',  'LineWidth', settings.linewidth)
plot(tb, tilt_bs, '--', 'LineWidth', settings.linewidth)
ax.ColorOrderIndex = 2;
plot(tb, tilt_b,  '-',  'LineWidth', settings.linewidth)
hold off
grid on
xlabel('$t$ [s]', 'Interpreter','latex', 'FontSize', settings.fontsize)
ylabel('Cable angle from vertical [deg]', 'FontSize', settings.fontsize)
legend({'world sen.','world est.','body sen.','body est.'}, ...
    'Location','northwest', 'FontSize', settings.legend_fontsize)
set(gca, 'FontSize', settings.fontsize)
save_figure(fig7, fsave, settings, filename, 'cable_angle_total');
%% Local functions

function fig = compare_plot(num, t, d_sen, d_est, ylab, settings)
% センサ(破線)と推定(実線)を x, y, z で色を揃えて重ねる
% ylab に (world) / (body) を含めて座標系を明示する
if contains(ylab, 'body')
    frame = 'body';
else
    frame = 'world';
end
fig = figure(num); clf
plot(t, d_sen, '--', 'LineWidth', settings.linewidth)
hold on
ax = gca; ax.ColorOrderIndex = 1;
plot(t, d_est, '-', 'LineWidth', settings.linewidth)
hold off
grid on
xlabel('$t$ [s]', 'Interpreter','latex', 'FontSize', settings.fontsize)
ylabel(ylab, 'FontSize', settings.fontsize)
legend({['$x$ ' frame ' sen.'], ['$y$ ' frame ' sen.'], ['$z$ ' frame ' sen.'], ...
        ['$x$ ' frame ' est.'], ['$y$ ' frame ' est.'], ['$z$ ' frame ' est.']}, ...
    'Interpreter','latex', 'Location','southeast', 'FontSize', settings.legend_fontsize)
set(gca, 'FontSize', settings.fontsize)
end

function [t, idx] = get_phase_time(logger, phase)
% LOGGER内部(C_Logger_Plot.get_data_range)と同じ方法でphase区間の添字と時刻を求める
phaseString = char(phase);
ids = contains(string(char(logger.Data.phase)), string(phaseString(:)));
idx = 4 + find(ids(5:end), 1):4 + find(ids(5:end), 1, 'last');   % 空回しの4つ分を除く
t = logger.Data.t(idx);
t = t(:);
end

function d = align_rows(logger, d, idx)
% 記録全体の長さで返ってきたデータは，phase区間に切り出す
if size(d,1) == numel(logger.Data.t) && size(d,1) ~= numel(idx)
    d = d(idx, :);
end
end

function save_figure(fig, fsave, settings, filename, tag)
if fsave < 1 || fsave > 5, return; end
if ~exist('plot/fig', 'dir'), mkdir('plot/fig'); end
exts = {'.fig','.png','.jpg','.pdf','.eps'};
str = [char(settings.savefolder), '\', char(settings.savename), '_', tag, exts{fsave}];
if fsave == 1
    savefig(fig, str);
else
    exportgraphics(fig, str);
end
end