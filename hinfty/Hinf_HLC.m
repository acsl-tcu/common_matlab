function v = Hinf_HLC(xi, dt, k_th,gravity)
% x,y 方向の仮想入力 v を H∞ 制御器で求める（階層型線形化の vs(1:2) を上書きする用）
% ctow_sim_impl_B の「制御器」部分（v を計算し、重みフィルタの状態 xw を更新する）を毎周期1回分行う。
%
%   xi   : 2x6  [x; y] 行ごとの ξ = 積荷位置の誤差の鎖（実際 - 目標、位置〜5階微分。ξ3 が加速度）
%   dt   : 制御周期 [s]
%   k_th : W_theta の重み（hinf_genplant に渡す）。最初の呼び出しだけで必要 ctowで確認したものを採用する
%   v    : 1x2  [vx, vy]
%
%   ctow_sim_impl_B と同じ（8次の拡張状態 xa = [ξ(6); xw(2)]）:
%       v  = -Kx*ξ - Kw*xw                 （K = [Kx(1:6) Kw(7:8)]）
%       xw = Awd*xw + Bwd*(ξ3/g)           （v を出した後に更新。Awd,Bwd は expm による ZOH 離散化）
%   K は最初の呼び出しで設計（hinf_genplant → hinf_gamma_opt → hlinf_hinf_sf, γ=1.05*γopt）。
%   リセット:  Hinf_HLC([])   または   clear Hinf_HLC
persistent Kx Kw Awd Bwd g xw dtd Aw Bw
if isempty(xi)       % リセット
    Kx = []; return
end
% --- 設計（最初の1回）: 設計 → 【評価】 → 設定 ---
if isempty(Kx)
    if nargin < 3, error('Hinf_HLC: 最初の呼び出しでは k_th を指定してください'); end
    P = hinf_params(gravity,dt);  %パラメータを設定
    G = hinf_genplant(P, struct('k_th', k_th)); %プラントを設計
    gopt  = hinf_gamma_opt(G.A, G.B1, G.B2, G.C1, G.rho_v); %plantから作られる最小のγを算出
    % gamma = 1.05*gopt;
    if gopt < 1 %gammaの設定
        gamma = max(1.05*gopt, min(1, 1.5*gopt));
    else
        gamma = 1.5*gopt;
    end
        [K, ~, ok] = hinf_hinf_sf(G.A, G.B1, G.B2, G.C1, G.rho_v, gamma); %算出したγでH∞でのゲインを設計
    assert(ok, 'Hinf_HLC: hlinf_hinf_sf が解を返しませんでした');
    K = K(:)';
    assert(numel(K) == 8, 'Hinf_HLC: K は 8 要素（[Kx(1:6) Kw(7:8)]）の前提です。hinf_genplant の次数を確認してください');
    % =================== ここから【設計の評価】（K が使えるかの確認。制御計算とは無関係） ===================
    E = eval_design(K, P, G, k_th, gopt, gamma);   % 指標を計算して表示（定義はファイル末尾）
    % ★重要1: 実装モデルで不安定なら止める（周期 25 ms・遅れで発散しないか）
    if any(E.rho >= 1)
        error('Hinf_HLC: 実装モデルで不安定 (rho>=1)。gamma や重みを見直すこと。');
    end
    % ★重要2: 質量比 r の範囲 [0.5, 3.5] の安定保証が成り立たないなら止める（H∞ にした理由）
    if E.TD >= 1
        error('Hinf_HLC: TD >= 1（質量比の保証が成り立たない）');
    end
    % 重要3: 応答が遅すぎないか（警告のみ）
    if E.sigma < 0.3
        warning('Hinf_HLC: sigma=%.3f < 0.3（応答が遅い）', E.sigma);
    end
    % =================== ここまで【設計の評価】（以降は制御器の初期設定） ===================

    Kx = K(1:6); Kw = K(7:8);          % 8次: [チェーン6, 重みxw 2] ゲインk
    Aw = G.Aw; Bw = G.Bw; g = P.g;
    xw = zeros(2,2);                   % 列: x, yの角度
    dtd = [];
end
% ---制御器の中の重みフィルタの離散化  ---
if isempty(dtd) || abs(dtd - dt) > 1e-12
    Md  = expm([Aw Bw; zeros(1,3)]*dt);
    Awd = Md(1:2,1:2); Bwd = Md(1:2,3);
    dtd = dt;
end
% --- 【制御計算（毎周期）】評価ではない。v を求める → xw を更新（ctow_sim_impl_B のループ1回分） ---
v = zeros(1,2); %初期の入力は0
for ax = 1:2    % x, y
    v(ax)    = -Kx*xi(ax,:)' - Kw*xw(:,ax); % --- 制御器: 入力を計算 ---
    xw(:,ax) = Awd*xw(:,ax) + Bwd*(xi(ax,3)/g); %揺れやすい成分を保管
end
end

% =====================================================================
function E = eval_design(K, P, G, k_th, gopt, gamma)
% 設計した K の評価（ctow_eval + run_stage4_designB の指標）を計算して表示する。設計時に 1 回だけ呼ぶ。
e1 = [1 0 0 0 0 0 0 0];  e2 = [0 1 0 0 0 0 0 0];  e3 = [0 0 1 0 0 0 0 0];   % 8 次の状態から p, p', x3 を取る行
[A1,  B, Ech] = hinf_chain(1);                   % 公称の質量比 r=1（評価・シミュレーション）
[Ar0, ~, ~]   = hinf_chain(P.r0);                % 設計点の質量比 r0
Ba = [B; 0; 0];  Ea = [Ech; 0; 0];
Aa1 = [A1  zeros(6,2); G.Bw*e3(1:6)/P.g  G.Aw];  % 8 次の拡張系（r=1）
Aa0 = [Ar0 zeros(6,2); G.Bw*e3(1:6)/P.g  G.Aw];  % 8 次の拡張系（r=r0）
Acl = Aa1 - Ba*K;                                % r=1 の閉ループ（連続時間）

% ---- 【評価A】実装モデル（周期 dt・遅れ・1 サンプル遅れ）の安定。rho と sigma が判定に使われる ----
E.rho   = arrayfun(@(t) hinf_impl_rho(K, P, G, t), P.tau_list);   % FC の遅れ 10/30/50 ms
E.sigma = -log(E.rho(2))/P.dt;                                    % 収束の速さ [1/s]
rs  = 0.05:0.05:8;                                                % 質量比 r を振って、安定でいられる上限を探す
okr = arrayfun(@(r) hinf_impl_rho(K, P, G, P.tau_r, r) < 1, rs);
if any(okr), E.r_max = rs(find(okr, 1, 'last')); else, E.r_max = NaN; end

% ---- 【評価B】連続時間の H∞ 指標。TD が判定に使われる（Twp, Twth, minReGv は参考表示） ----
E.TD    = norm(ss(Aa0 - Ba*K, Ea, [P.r0*P.Wr*e3], 0), Inf);       % < 1 で r の範囲の安定を保証
E.Twp   = norm(ss(Acl, Ea, e1, 0), Inf);                          % 外力 -> 位置
E.Twth  = norm(ss(Acl, Ea, e3/P.g, 0), Inf);                      % 外力 -> 振れ角
w       = logspace(-2, 3, 4000);
h       = squeeze(freqresp(ss(Acl, Ea, e2, 0), w));
E.minReGv = min(real(h));                                         % 外力 -> 吊り点速度の実部の最小（0 以上なら受動的）

% ---- 【評価C】時間応答 S2（外力ステップ 0.5 @ t=1 s）。参考表示のみ ----
wf   = @(t) 0.5*double(t >= 1);
s2   = hinf_sim_impl(K, P, G, wf, 40, P.tau_r);
E.S2 = max(abs(s2.theta));                                        % 最大振れ角 [rad]

% ---- 評価結果の表示（合否を [OK] / [NG] / [WARN] で示す） ----
ok_rho   = all(E.rho < 1);      % ★重要1 実装モデルで安定
ok_TD    = E.TD < 1;            % ★重要2 質量比の保証
ok_sigma = E.sigma >= 0.3;      % 重要3   速さ（満たさなくても警告のみ）
fprintf('\n[Hinf_HLC] 設計: k_th=%g  gopt=%.3f  gamma=%.3f (比 %.3f)\n', k_th, gopt, gamma, gamma/gopt);
fprintf('[Hinf_HLC]  %-6s 実装で安定   rho(10/30/50ms)=[%.4f %.4f %.4f]  （全部 1 未満であること）\n', mark(ok_rho,'NG'), E.rho);
fprintf('[Hinf_HLC]  %-6s 質量比の保証 TD=%.3f  （1 未満であること）\n', mark(ok_TD,'NG'), E.TD);
fprintf('[Hinf_HLC]  %-6s 応答の速さ   sigma=%.3f  （0.3 以上であること）\n', mark(ok_sigma,'WARN'), E.sigma);
fprintf('[Hinf_HLC]  参考   r_max=%.2f  Twp=%.3f  Twth=%.4f  minReGv=%.5f  S2最大振れ角=%.2f deg\n', ...
    E.r_max, E.Twp, E.Twth, E.minReGv, rad2deg(E.S2));
if ok_rho && ok_TD
    if ok_sigma, fprintf('[Hinf_HLC] ==== 総合判定: OK ====\n\n'); else, fprintf('[Hinf_HLC] ==== 総合判定: OK（ただし応答が遅い）====\n\n'); end
else
    fprintf('[Hinf_HLC] ==== 総合判定: NG ====\n\n');
end
end

function t = mark(ok, ng)
% 合格なら [OK]、不合格なら [NG] または [WARN] を返す
if ok, t = '[OK]'; else, t = ['[' ng ']']; end
end