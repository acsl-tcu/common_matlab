%% 説明
% 回転行列(機体の傾き q)でワールド座標系の紐ベクトルを機体座標系に変換し，紐の角度を比較する．
%   センサ由来の紐ベクトル : 牽引物位置 - ドローン位置 (sensor.result.output)
%   推定の紐ベクトル       : estimator.result.state.pT
%   機体の傾き             : q (オイラー角 [roll pitch yaw] [rad]) , R = Rz*Ry*Rx (機体→ワールド)
%   機体座標系のベクトル   : v_body = R' * v_world
% ※ plot_from_saved_result.m と同じplotフォルダに置くこと

%% 初期化&パスの設定
clear all
cf = pwd;

if contains(mfilename('fullpath'), "mainGUI")
    cd(fileparts(mfilename('fullpath')));
else
    tmp = matlab.desktop.editor.getActive;
    cd(fileparts(erase(tmp.Filename, "plot\plot_cable_angle_body.m")));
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
settings.phase = "tf";      % "tfl", "tf", "f" など
settings.fontsize = 18;
settings.legend_fontsize = settings.fontsize - 4;
settings.linewidth = 2;
settings.savefolder = 'plot\fig';
settings.savename = 'cable_angle_body';

settings.col_drone = 1:3;   % sensor.result.output 内のドローン位置の列
settings.col_load  = 7:9;   % sensor.result.output 内の牽引物位置の列
settings.cable_sign = 1;    % 1: 牽引物 - ドローン (pTの向きに合わせる), -1: 逆向き
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% ===== データ取得 =====
[t, idx] = get_phase_time(logger, settings.phase);
get = @(field, att) align_rows(logger, logger.data(1, field, att, "phase", settings.phase), idx);

so = get("sensor.result.output", "s");
pT = get("estimator.result.state.pT", "e");
q  = get("q", "e");                       % [roll pitch yaw] [rad]

N  = min([size(so,1), size(pT,1), size(q,1), numel(t)]);
t  = t(1:N);
q  = q(1:N, 1:3);
vw_s = settings.cable_sign * (so(1:N, settings.col_load) - so(1:N, settings.col_drone));  % ワールド, センサ
vw_e = pT(1:N, 1:3);                                                                      % ワールド, 推定

% ===== 回転行列で機体座標系へ変換 (v_body = R' * v_world) =====
vb_s = zeros(N,3);   vb_e = zeros(N,3);
for k = 1:N
    R = rotation_matrix(q(k,1), q(k,2), q(k,3));
    vb_s(k,:) = (R.' * vw_s(k,:).').';
    vb_e(k,:) = (R.' * vw_e(k,:).').';
end

% ===== 角度 [deg] =====
plane_angle = @(v) [atan2d(v(:,1), -v(:,3)), atan2d(v(:,2), -v(:,3))];            % x-z, y-z 平面
total_angle = @(v) atan2d(sqrt(v(:,1).^2 + v(:,2).^2), -v(:,3));                  % 鉛直からの全体の角度

aw_s = plane_angle(vw_s);   aw_e = plane_angle(vw_e);
ab_s = plane_angle(vb_s);   ab_e = plane_angle(vb_e);

% ===== 図1: ワールド座標系の角度 =====
fig1 = angle_plot(1, t, aw_s, aw_e, {'x-z plane angle (world) [deg]','y-z plane angle (world) [deg]'}, settings);
save_figure(fig1, fsave, settings, filename, 'angle_world');

% ===== 図2: 機体座標系の角度 =====
fig2 = angle_plot(2, t, ab_s, ab_e, {'x-z plane angle (body) [deg]','y-z plane angle (body) [deg]'}, settings);
save_figure(fig2, fsave, settings, filename, 'angle_body');

% ===== 図3: 鉛直からの全体の角度 (ワールド / 機体) =====
fig3 = figure(3); clf
plot(t, total_angle(vw_s), '--', 'LineWidth', settings.linewidth); hold on
ax = gca; ax.ColorOrderIndex = 1;
plot(t, total_angle(vw_e), '-',  'LineWidth', settings.linewidth)
plot(t, total_angle(vb_s), '--', 'LineWidth', settings.linewidth)
ax.ColorOrderIndex = 2;
plot(t, total_angle(vb_e), '-',  'LineWidth', settings.linewidth)
hold off
grid on
xlabel('$t$ [s]', 'Interpreter','latex', 'FontSize', settings.fontsize)
ylabel('Cable angle from vertical [deg]', 'FontSize', settings.fontsize)
legend({'world sen.','world est.','body sen.','body est.'}, ...
    'Location','northwest', 'FontSize', settings.legend_fontsize)
set(gca, 'FontSize', settings.fontsize)
save_figure(fig3, fsave, settings, filename, 'angle_total');

%% Local functions

function R = rotation_matrix(roll, pitch, yaw)
% 機体 → ワールド の回転行列 (Z-Y-X 順)
Rx = [1 0 0; 0 cos(roll) -sin(roll); 0 sin(roll) cos(roll)];
Ry = [cos(pitch) 0 sin(pitch); 0 1 0; -sin(pitch) 0 cos(pitch)];
Rz = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
R  = Rz * Ry * Rx;
end

function fig = angle_plot(num, t, a_sen, a_est, ylabs, settings)
% x-z, y-z 平面の角度を上下2段で描く (破線: センサ, 実線: 推定)
fig = figure(num); clf
for k = 1:2
    subplot(2,1,k)
    plot(t, a_sen(:,k), '--', 'LineWidth', settings.linewidth)
    hold on
    ax = gca; ax.ColorOrderIndex = 1;
    plot(t, a_est(:,k), '-', 'LineWidth', settings.linewidth)
    hold off
    grid on
    ylabel(ylabs{k}, 'FontSize', settings.fontsize)
    legend({'sen.','est.'}, 'Location','southeast', 'FontSize', settings.legend_fontsize)
    set(gca, 'FontSize', settings.fontsize)
end
xlabel('$t$ [s]', 'Interpreter','latex', 'FontSize', settings.fontsize)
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