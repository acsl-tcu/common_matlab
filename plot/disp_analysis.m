function disp_analysis(logger, settings)
% 解析(位置RMSE / θのRMSE / Bode / FFT)をまとめて実行する
% 実行するものは plot_from_saved_result.m の settings.run で選ぶ
% phase と時間区間は settings.analysis_phase / analysis_trange を共通で使う
sel    = settings.run;
phase  = norm_phase(settings.analysis_phase);
trange = settings.analysis_trange;

if sel.rmse_pos
    disp_rmse(logger, phase, trange);
end

if sel.rmse_theat
    disp_rmse_theat(logger, phase, settings.theat_unit, trange);
end

if sel.bode
    disp_bode(logger, phase, settings.bode_method, trange);
end

if sel.fft
    for k = 1:numel(settings.fft_items)
        it = string(settings.fft_items{k});          % [フィールド名, 属性]
        disp_fft(logger, it(1), it(2), phase, trange, settings.legend_fontsize);
    end
end

if sel.fft_time
    if isempty(trange)
        warning('fft_time は settings.analysis_trange の指定が必要です。スキップします。');
    else
        for k = 1:numel(settings.fft_items)
            it = string(settings.fft_items{k});
            disp_fft_time(logger, it(1), it(2), trange, settings.legend_fontsize);
        end
    end
end
end


%% Local functions

function phase = norm_phase(phase)
% 空文字・空配列のphaseは [] (全区間) にそろえる
if isempty(phase) || all(strlength(string(phase)) == 0)
    phase = [];
end
end

function txt = phase_text(phase)
% 表示用: 空なら "all"
if isempty(phase), txt = "all"; else, txt = string(phase); end
end

function opts = data_opts(phase, trange)
% logger.data() に渡すオプションを作る (phase と時間区間を両方指定できる)
opts = {};
if ~isempty(phase),  opts = [opts, {"phase", phase}];   end
if ~isempty(trange), opts = [opts, {"ranget", trange}]; end
end

function disp_rmse(logger, phase, trange)
% 位置RMSE (estimator.result.state.pL の推定値 - p の参照値)
if nargin < 3, trange = []; end
opts  = data_opts(phase, trange);
p_est = logger.data(1,"estimator.result.state.pL","e",opts{:});
p_ref = logger.data(1,"p","r",opts{:});
N = min(size(p_est,1), size(p_ref,1));
p_est = p_est(1:N,:);
p_ref = p_ref(1:N,:);
diff = p_est - p_ref;
RMSE_x = sqrt(mean(diff(:,1).^2));
RMSE_y = sqrt(mean(diff(:,2).^2));
RMSE_z = sqrt(mean(diff(:,3).^2));
fprintf('\n===== Position RMSE (phase="%s") =====\n', phase_text(phase));
if ~isempty(trange), fprintf(' time range = [%.2f, %.2f] s\n', trange(1), trange(2)); end
fprintf(' RMSE_x = %.6f [m]\n', RMSE_x);
fprintf(' RMSE_y = %.6f [m]\n', RMSE_y);
fprintf(' RMSE_z = %.6f [m]\n', RMSE_z);
fprintf('=====================================\n\n');
end

function [RMSE_x, RMSE_y] = disp_rmse_theat(logger, phase, unit, t_range)
% controller.result.theatx / theaty の 0 基準 RMSE [deg]
%   unit   : ログ値の単位 "rad" or "deg"
%   t_range: [開始 終了] [s] (空なら phase 区間すべて)
% 記録がない点(NaN)や、フィールドがないログは、estimator.result.state.pT から
%   theatx = atan2d(pT(1), -pT(3)),  theaty = atan2d(pT(2), -pT(3))  で作成する
if nargin < 3, unit = "deg"; end
if nargin < 4, t_range = []; end

% controller.result のセルから直接取り出す(行数が時間軸と必ずそろう)
cr = logger.Data.agent(1).controller.result;
n  = find(~cellfun(@isempty, cr), 1, 'last');
thx = nan(n,1);  thy = nan(n,1);
for k = 1:n
    if isfield(cr{k}, 'theatx') && ~isempty(cr{k}.theatx), thx(k) = cr{k}.theatx(1); end
    if isfield(cr{k}, 'theaty') && ~isempty(cr{k}.theaty), thy(k) = cr{k}.theaty(1); end
end
if string(unit) == "rad"
    thx = rad2deg(thx);   thy = rad2deg(thy);
end

% 記録がないサンプル(NaN)や、フィールドがないログは、pT から atan2d で作る (単位は deg)
nan_x = isnan(thx);   nan_y = isnan(thy);
if any(nan_x | nan_y)
    pT = nan(n,3);
    er = logger.Data.agent(1).estimator.result;
    for k = 1:min(n, numel(er))
        if ~isempty(er{k}) && isfield(er{k}, 'state') ...
                && isprop(er{k}.state, 'pT') && ~isempty(er{k}.state.pT)
            pT(k,:) = er{k}.state.pT(:).';
        end
    end
    ax_pT = atan2d(pT(:,1), -pT(:,3));
    ay_pT = atan2d(pT(:,2), -pT(:,3));
    thx(nan_x) = ax_pT(nan_x);
    thy(nan_y) = ay_pT(nan_y);
    fprintf(' (記録がない点を pT から作成: theatx %d / %d点, theaty %d / %d点)\n', ...
        nnz(nan_x & isfinite(ax_pT)), nnz(nan_x), nnz(nan_y & isfinite(ay_pT)), nnz(nan_y));
end

% phase 区間(空回しの先頭4つは除く) と 時間区間 のマスク
t    = logger.Data.t(1:n);
mask = false(n,1);
if isempty(phase)
    mask(:) = true;
else
    ph  = char(logger.Data.phase(1:n));
    ids = ismember(ph(:), char(phase));
    i1  = find(ids(5:end), 1);
    i2  = find(ids(5:end), 1, 'last');
    if ~isempty(i1), mask(4+i1 : 4+i2) = true; end
end
if ~isempty(t_range)
    mask = mask & (t(:) >= t_range(1)) & (t(:) <= t_range(2));
end

x = thx(mask);   x = x(isfinite(x));
y = thy(mask);   y = y(isfinite(y));
RMSE_x = sqrt(mean(x.^2));
RMSE_y = sqrt(mean(y.^2));

fprintf('\n===== Cable angle RMSE (ref = 0 deg, phase="%s") =====\n', phase_text(phase));
if ~isempty(t_range), fprintf(' time range = [%.2f, %.2f] s\n', t_range(1), t_range(2)); end
fprintf(' RMSE theatx (x-z) = %.4f [deg]  (N=%d)\n', RMSE_x, numel(x));
fprintf(' RMSE theaty (y-z) = %.4f [deg]  (N=%d)\n', RMSE_y, numel(y));
fprintf('====================================================\n\n');
end

function disp_bode(logger, phase, method, trange)
% 周波数応答(Bode線図)とコヒーレンスを確認する関数
% method: 1=tfestimate, 2=etfe, 3=spa, 4=cpsd/pwelch手動計算, 5=ssest, 6=tfest
% u(n-1) と y(n) を対応させる（一制御周期前の入力を使用）
% 区間長はデータ長に応じて自動調整（n_segments分割）
arguments
    logger
    phase
    method = 1   % 省略時はtfestimate（デフォルト）
    trange = []
end

Fs = 1/0.025;
dt = 1/Fs;
n_segments = 4;

opts = data_opts(phase, trange);
u   = logger.data(1, "controller.result.tmp", "", opts{:});
pL  = logger.data(1, "estimator.result.state.pL", "e", opts{:});
pLq = logger.data(1, "estimator.result.state.q", "e", opts{:});

for i = 1:4
    if i == 1
        ci = 1; co = 3; use_pLq = false; nm = 'z';
    elseif i == 2
        ci = 3; co = 1; use_pLq = false; nm = 'x';
    elseif i == 3
        ci = 2; co = 2; use_pLq = false; nm = 'y';
    else
        ci = 4; co = 3; use_pLq = true;  nm = 'yaw';
    end

    if use_pLq
        y_out = pLq(:,co);
    else
        y_out = pL(:,co);
    end

    % --- u(n-1) と y(n) を対応させる ---
    N = length(y_out);
    u_n_minus_1 = u(1:N-1, ci);
    y_n         = y_out(2:N);

    % --- 区間長をデータ長から自動計算 ---
    Nd = length(y_n);
    wl = floor(Nd / n_segments * 2);
    wl = 2^floor(log2(wl));
    window = hann(wl);
    noverlap = round(wl/2);
    nfft = wl*2;

    switch method
        case 1
            [h,f] = tfestimate(u_n_minus_1, y_n, window, noverlap, nfft, Fs);
            omega = 2*pi*f;
        case 2
            data_id = iddata(y_n, u_n_minus_1, dt);
            g = etfe(data_id);
            [mag, ph, w] = bode(g);
            h = squeeze(mag) .* exp(1j*deg2rad(squeeze(ph)));
            omega = squeeze(w);
        case 3
            data_id = iddata(y_n, u_n_minus_1, dt);
            g = spa(data_id);
            [mag, ph, w] = bode(g);
            h = squeeze(mag) .* exp(1j*deg2rad(squeeze(ph)));
            omega = squeeze(w);
        case 4
            [Pyx, f] = cpsd(y_n, u_n_minus_1, window, noverlap, nfft, Fs);
            [Pxx, ~] = pwelch(u_n_minus_1, window, noverlap, nfft, Fs);
            h = Pyx ./ Pxx;
            omega = 2*pi*f;
        case 5
            data_id = iddata(y_n, u_n_minus_1, dt);
            sys = ssest(data_id, 4);
            [mag, ph, w] = bode(sys);
            h = squeeze(mag) .* exp(1j*deg2rad(squeeze(ph)));
            omega = squeeze(w);
        case 6
            data_id = iddata(y_n, u_n_minus_1, dt);
            sys = tfest(data_id, 2, 2);
            [mag, ph, w] = bode(sys);
            h = squeeze(mag) .* exp(1j*deg2rad(squeeze(ph)));
            omega = squeeze(w);
    end

    % コヒーレンスは常にmscohereで計算
    [cxy, fc] = mscohere(u_n_minus_1, y_n, window, noverlap, nfft, Fs);
    omega_c = 2*pi*fc;

    omega_pos = omega(omega > 0);
    dec_min = floor(log10(omega_pos(1)));
    dec_max = ceil(log10(omega_pos(end)));
    xticks_dec = 10.^(dec_min:dec_max);

    % --- Bode線図 ---
    figure('Color','w', 'Position', [100 100 900 500]);
    tl = tiledlayout(2,1, 'TileSpacing','compact', 'Padding','compact');
    title(tl, sprintf('%s (u(n) \\rightarrow y(n+1)), phase=%s, wl=%d, method=%d', nm, phase_text(phase), wl, method), 'FontSize', 17);

    nexttile;
    semilogx(omega, 20*log10(abs(h)), 'LineWidth', 1.5);
    grid on; box on;
    ylabel('Gain [dB]', 'FontSize', 15);
    set(gca, 'FontSize', 13, 'XTick', xticks_dec);
    xlim([omega_pos(1) omega(end)]);

    nexttile;
    semilogx(omega, unwrap(angle(h))*180/pi, 'LineWidth', 1.5);
    grid on; box on;
    ylabel('Phase [deg]', 'FontSize', 15);
    xlabel('\omega [rad/s]', 'FontSize', 15);
    set(gca, 'FontSize', 13, 'XTick', xticks_dec);
    xlim([omega_pos(1) omega(end)]);

    % --- コヒーレンス ---
    figure('Color','w', 'Position', [1050 100 900 300]);
    semilogx(omega_c, cxy, 'LineWidth', 1.5);
    grid on; box on;
    ylim([0 1]);
    xlabel('\omega [rad/s]', 'FontSize', 15);
    ylabel('Coherence', 'FontSize', 15);
    title(sprintf('%s coherence (wl=%d)', nm, wl), 'FontSize', 15);
    set(gca, 'FontSize', 13, 'XTick', xticks_dec);
    xlim([omega_pos(1) omega(end)]);
end
end

function disp_fft(logger, target, att, phase, trange, legend_fontsize)
% plot(abs(fft(data))) (横軸はサンプル番号)
if nargin < 5, trange = []; end
if nargin < 6, legend_fontsize = 10; end

opts = data_opts(phase, trange);
data = logger.data(1, target, att, opts{:});

figure('Color','w', 'Position', [100 100 800 400]);
plot(abs(fft(data)), 'LineWidth', 1.5)

grid on; box on
xlabel('Sample index', 'FontSize', 13)
ylabel('$|FFT|$', 'Interpreter','latex', 'FontSize', 13)
if att == ""
    ttl = sprintf('FFT: %s, phase=%s', target, phase_text(phase));
else
    ttl = sprintf('FFT: %s (%s), phase=%s', target, att, phase_text(phase));
end
if ~isempty(trange)
    ttl = sprintf('%s, t=[%.2f, %.2f]s', ttl, trange(1), trange(2));
end
title(ttl, 'Interpreter','none')

legend(fft_labels(target, size(data,2)), 'FontSize', legend_fontsize, ...
    'NumColumns', 1 + (size(data,2) > 4))
set(gca, 'FontSize', 12)
end

function disp_fft_time(logger, target, att, t_range, legend_fontsize)
% 時間区間 t_range=[開始 終了][s] のデータでFFT (phaseは指定しない)
if nargin < 5, legend_fontsize = 10; end

data = logger.data(1, target, att, "ranget", t_range);

figure('Color','w', 'Position', [100 100 800 400]);
plot(abs(fft(data)), 'LineWidth', 1.5)
grid on; box on
xlabel('Sample index', 'FontSize', 13)
ylabel('$|FFT|$', 'Interpreter','latex', 'FontSize', 13)

ttl_time = sprintf('t=[%.2f, %.2f]s', t_range(1), t_range(2));
if att == ""
    ttl = sprintf('FFT: %s, %s', target, ttl_time);
else
    ttl = sprintf('FFT: %s (%s), %s', target, att, ttl_time);
end
title(ttl, 'Interpreter','none')

legend(fft_labels(target, size(data,2)), 'FontSize', legend_fontsize, ...
    'NumColumns', 1 + (size(data,2) > 4))
set(gca, 'FontSize', 12)
end

function labels = fft_labels(target, nCols)
% FFT図の凡例ラベル (列数とフィールド名から決める)
if nCols == 3 && contains(target, "input")
    labels = ["roll","pitch","yaw"];
elseif nCols == 3
    labels = ["x","y","z"];
elseif nCols == 4 && contains(target, "input")
    labels = ["thrust","roll","pitch","yaw"];
else
    labels = "ch" + string(1:nCols);
end
end