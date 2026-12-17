% plot_tmp_compare.m
% 保存データから vf, vs を読み込み、LQR と H∞ の tmp(制限前の実入力)を比較する
% 必要なもの: HLC_HINF_SUSPENDED_LOAD とそのメソッド、LOGGER などの保存に使ったクラスがパス上にあること
clear; close all;

% 設定(保存データに P, dt が無い場合だけ、実験時と同じ値を入れる)
P_manual  = [];   % [mass jx jy jz gravity loadmass cableL 0 0]
dt_manual = [];   % 刻み時間 [s]

% 読み込み
[file, folder] = uigetfile('*.mat', '保存データを選択');
if isequal(file, 0), return; end
S = load(fullfile(folder, file));

R = collectResults(S, 0);   % 比較用の値を持つ controller.result を順に集める
N = numel(R);
assert(N > 0, 'x, xd, cmp_vs_hinf を持つ result が見つかりません。');
fprintf('%d サンプル読み込みました。\n', N);

ctrl = HLC_HINF_SUSPENDED_LOAD([], [], true);   % メソッドを呼ぶためだけに生成
fprintf('\n');

%% tmp の再計算
tmpL = nan(4,N);  tmpH = nan(4,N);
vsLxy = nan(2,N); vsHxy = nan(2,N);
dtk = nan(1,N);
errVs = 0;        % 再現した vs_lqr と保存値の差
errTmp = 0;       % 再計算した tmp と保存値の差

for k = 1:N
    r  = R{k};
    x  = r.x;
    xd = r.xd;
    P  = getOr(r, 'P',  P_manual);
    dt = getOr(r, 'dt', dt_manual);
    assert(~isempty(P) && ~isempty(dt), 'P_manual と dt_manual を設定してください。');
    dtk(k) = dt;

    vf = getOr(r, 'vf', []);
    if isempty(vf)
        vf = ctrl.Vfd_SuspendedLoadxyDst(dt, x, xd', r.gain.F1);
    end

    vsL = getOr(r, 'vs_lqr', []);
    if isempty(vsL)
        vsL = ctrl.Vs_SuspendedLoadxyDst(x, xd', vf, P, r.gain.F2, r.gain.F3, r.gain.F4);
    end
    errVs = max(errVs, max(abs(reshape(vsL(1:2),2,1) - r.cmp_vs_lqr(:))));

    % H∞ は内部状態を持つので再計算せず、保存値を使う(yaw は LQR と共通)
    vsH = vsL;
    vsH(1:2) = r.cmp_vs_hinf;

    uf    = ctrl.Uf_SuspendedLoadxyDst(x, xd', vf, P);
    beta2 = ctrl.Beta2_SuspendedLoadxyDst(x, xd', vf, P);
    tmpL(:,k) = [uf(1); beta2 \ ctrl.V2_alpha2_SuspendedLoadxyDst(x, xd', vf, vsL', P)];
    tmpH(:,k) = [uf(1); beta2 \ ctrl.V2_alpha2_SuspendedLoadxyDst(x, xd', vf, vsH', P)];

    vsLxy(:,k) = vsL(1:2);
    vsHxy(:,k) = vsH(1:2);

    % 実際に使った側の tmp と一致するか確認
    if isfield(r, 'tmp') && isfield(r, 'useHinf')
        if r.useHinf, a = tmpH(:,k); else, a = tmpL(:,k); end
        errTmp = max(errTmp, max(abs(a - r.tmp(:))));
    end
end

t = [0, cumsum(dtk(1:end-1))];

fprintf('再現チェック: vs_lqr の最大差 = %.3g, tmp の最大差 = %.3g\n', errVs, errTmp);
if errVs > 1e-6 || errTmp > 1e-6
    warning('保存値と一致しません。P, dt, ゲイン、関数のバージョンを確認してください。');
end

%% tmp の比較(左: 重ね描き, 右: 差)
names = {'tmp(1) 推力', 'tmp(2) roll トルク', 'tmp(3) pitch トルク', 'tmp(4) yaw トルク'};
lims  = [0 20; -1 1; -1 1; -1 1];

figure('Name', 'tmp: LQR vs H∞', 'Position', [100 80 1100 800]);
tiledlayout(4, 2, 'TileSpacing', 'compact');
for i = 1:4
    nexttile;
    plot(t, tmpL(i,:), 'b-', t, tmpH(i,:), 'r--', 'LineWidth', 1.2);
    grid on; ylabel(names{i});
    if i == 1, legend('LQR', 'H∞'); end
    if i == 4, xlabel('time [s]'); end

    nexttile;
    plot(t, tmpH(i,:) - tmpL(i,:), 'k', 'LineWidth', 1.0);
    grid on; ylabel('H∞ - LQR');
    if i == 4, xlabel('time [s]'); end
end

%% 仮想入力 vs(x, y) の比較
figure('Name', 'vs: LQR vs H∞');
lab = {'vs(1) x', 'vs(2) y'};
for i = 1:2
    subplot(2,1,i);
    plot(t, vsLxy(i,:), 'b-', t, vsHxy(i,:), 'r--', 'LineWidth', 1.2);
    grid on; ylabel(lab{i});
    if i == 1, legend('LQR', 'H∞'); end
end
xlabel('time [s]');

%% 数値の比較
fprintf('\n%-20s %10s %10s %12s %12s\n', '入力', 'RMS LQR', 'RMS H∞', '制限超LQR[%]', '制限超H∞[%]');
for i = 1:4
    over = @(u) 100 * mean(u < lims(i,1) | u > lims(i,2));
    fprintf('%-20s %10.4f %10.4f %12.1f %12.1f\n', names{i}, ...
        sqrt(mean(tmpL(i,:).^2, 'omitnan')), sqrt(mean(tmpH(i,:).^2, 'omitnan')), ...
        over(tmpL(i,:)), over(tmpH(i,:)));
end

%% ローカル関数
function v = getOr(r, name, default)
    if isfield(r, name) && ~isempty(r.(name))
        v = r.(name);
    else
        v = default;
    end
end

function R = collectResults(v, depth)
    % 読み込んだデータを順にたどり、比較用の値を持つ構造体を集める
    R = {};
    if depth > 10, return; end
    if isobject(v) && ~isstring(v) && ~istable(v)
        w = warning('off', 'MATLAB:structOnObject');
        try
            v = struct(v);
        catch
            v = [];
        end
        warning(w);
    end
    if iscell(v)
        for i = 1:numel(v)
            R = [R, collectResults(v{i}, depth+1)]; %#ok<AGROW>
        end
    elseif isstruct(v)
        for i = 1:numel(v)
            if all(isfield(v(i), {'x', 'xd', 'cmp_vs_lqr', 'cmp_vs_hinf'}))
                R{end+1} = v(i); %#ok<AGROW>
            else
                f = fieldnames(v(i));
                for j = 1:numel(f)
                    R = [R, collectResults(v(i).(f{j}), depth+1)]; %#ok<AGROW>
                end
            end
        end
    end
end