classdef HLC_HINF_SUSPENDED_LOAD < handle
    % クアッドコプター用階層型線形化を使った入力算出
    % x,y の仮想入力 vs(1:2) を LQR（元の階層型線形化）と H∞（Hinf_HLC）で切り替えられる
    %   useHinf = true  : vs(1:2) を Hinf_HLC で上書き（H∞）
    %   useHinf = false : Vs_SuspendedLoadxyDst の結果のまま（LQR ゲイン F2, F3）
    % 使い方:
    %   HLC_HINF_SUSPENDED_LOAD(agent, Controller_HL_Suspended_Load(dt,agent), true)   % H∞
    %   HLC_HINF_SUSPENDED_LOAD(agent, Controller_HL_Suspended_Load(dt,agent), false)  % LQR
    %   実行中に変える場合: ctrl.useHinf = false;  （handle クラスなので、そのまま反映される）
 properties
        self
        result
        param
        useHinf = true   % true: H∞, false: LQR
        k_th = 3         % H∞ の W_theta の重み（Hinf_HLC の最初の呼び出しで使われる）
        logBoth = true   % true: 使っていない方の仮想入力・実入力も毎周期計算して result.compare に保存（比較用）
        started = false % H∞ の状態（K, xw）を初期化済みか（最初に H∞ を計算する周期で初期化する）
    end

    methods

        function obj = HLC_HINF_SUSPENDED_LOAD(self, param, useHinf)
            obj.self = self;
            obj.param = param;
            if nargin >= 3 && ~isempty(useHinf)
                obj.useHinf = logical(useHinf);
            end
            if obj.useHinf
                fprintf("このcontrollerはHLC_HINF_SUSPENDED_LOADでH∞制御");   % H∞
            else
                fprintf("このcontrollerはHLC_HINF_SUSPENDED_LOADでLQR");        % LQR
            end
        end

        function result = do(obj, varargin)
            Param = obj.param; % param (optional) : 構造体：ゲインF1-F4
            model = obj.self.estimator.result; % 推定した状態
            ref = obj.self.reference.result; % 目標値

            % 目標値を取得
            if isprop(ref.state, 'xd')
                xd = ref.state.xd; % 20次元の目標値に対応する用
            else
                xd = ref.state.get();
            end

            pL = model.state.pL;
            if isprop(model.state, "pT")
                pT = model.state.pT;
            else
                delta = pL - model.state.p;
                if norm(delta) > 1e-9
                    pT = delta / norm(delta);
                else
                    pT = [0; 0; -1];
                end
            end
            P = [obj.self.parameter.get(["mass", "jx", "jy", "jz", "gravity", "loadmass", "cableL"]), 0, 0];
            % P(7)=2.0 ;
            x = [model.state.getq('compact'); model.state.w; pL; model.state.vL; pT; model.state.wL]; % [q, w ,pL, vL, pT, wL]に並べ替え
            % [model.state.p, x(8:10), xd(1:3), x(8:10) - xd(1:3)]
            % yaw角の定義域の問題を回避,h4 = yaw - yawd(誤差)だがyawd = -(誤差)+yawの値を入れる．x,y,yawの仮想入力はVs_SuspendedLoadはクオータニオンで計算するため
            % yawサブシステムの入力を設計するときにyaw角を打ち消して定義域修正した誤差を反映
            yaw = wrapToPi(model.state.q(3)); % 機体yaw角[-pi,pi]にする特にyaw
            yawd = xd(4); % 目標yaw角
            yawUnit = [cos(yaw); sin(yaw); 0]; % yawの方向ベクトル
            yawdUnit = [cos(yawd); sin(yawd); 0]; % yawdの方向ベクトル
            deltaYaw = sign(cross(yawdUnit, yawUnit)) * acos(yawdUnit' * yawUnit); % 目標角度からみた機体角度との誤差
            xd(4) = -deltaYaw(3) + yaw; % yaw打ち消しと誤差をyawの目標角に入れる．
            %目標値の格納
            xd = [xd; zeros(28 - size(xd, 1), 1)]; % 足りない分は0で埋める．
            obj.result.xdresult=xd;

            % 階層型線形化による入力計算
            % 仮想入力のゲイン
            F1 = Param.F1; % z方向サブシステムのゲイン
            F2 = Param.F2; % x方向サブシステムのゲイン
            F3 = Param.F3; % y方向サブシステムのゲイン
            F4 = Param.F4; % yaw方向サブシステムのゲイン
            obj.result.gain.F1=F1;
            obj.result.gain.F2=F2;
            obj.result.gain.F3=F3;
            obj.result.gain.F4=F4;

            vf = obj.Vfd_SuspendedLoadxyDst(Param.dt, x, xd', F1); % 実験で刻み時間が変わったときに対応
            vs = obj.Vs_SuspendedLoadxyDst(x, xd', vf, P, F2, F3, F4); % 第二層x,y,yawサブシステムの仮想入力の計算（LQR）

          % ---- x,y の仮想入力: LQR（上の vs）と H∞（Hinf_HLC）を両方求め、useHinf で使う方を選ぶ ----
            vs_lqr   = vs;                                   % LQR の仮想入力
            needHinf = obj.useHinf || obj.logBoth;           % H∞ 側の計算が必要か
            xi       = nan(2,6);
            vs_hinf  = vs;  vs_hinf(1:2) = nan;
            if needHinf
                if ~obj.started
                    Hinf_HLC([]);   % 最初に H∞ を計算する周期: K と重みの状態 xw を初期化
                    obj.started = true;
                end
                xi = zeros(2,6);                                   % ξ（実際-目標）、行: x,y
                for i = 1:6
                    ei = zeros(1,6); ei(i) = 1;
                    vi = obj.Vs_SuspendedLoadxyDst(x, xd', vf, P, ei, ei, zeros(1,2));
                    xi(1,i) = -vi(1);                              % Vs は「目標-実際」を返すので符号を反転
                    xi(2,i) = -vi(2);
                end
                vs_hinf(1:2) = Hinf_HLC(xi, Param.dt, obj.k_th, P(5));
            end
            if obj.useHinf
                vs = vs_hinf;   % H∞ を使う
            end                 % useHinf = false なら vs は LQR のまま
            obj.result.useHinf = double(obj.useHinf);   % logical → double

            uf = obj.Uf_SuspendedLoadxyDst(x, xd', vf, P); % 第一層の仮想入力の実入力(推力)への変換
            beta2 = obj.Beta2_SuspendedLoadxyDst(x, xd', vf, P); % 第二層のbetaの逆行列
            vs_alpha2 = obj.V2_alpha2_SuspendedLoadxyDst(x, xd', vf, vs', P); % 第二層のvs - alpha
            us = beta2 \ vs_alpha2; % 第二層の実入力（roll,pitch,yawのトルク）への変換
            tmp = [uf(1); us]; % 実入力へ変換
            obj.result.tmp = tmp; % 入力に制限を付けてない値を格納

            % 安全のため入力値に制限を付ける
            obj.result.input = [max(0, min(20, tmp(1))); max(-1, min(1, tmp(2))); max(-1, min(1, tmp(3))); max(-1, min(1, tmp(4)))];

            % ---- 比較用: LQR / H∞ それぞれの仮想入力と実入力（制限つき）----
            sat = @(t) [max(0, min(20, t(1))); max(-1, min(1, t(2))); max(-1, min(1, t(3))); max(-1, min(1, t(4)))];

            input_lqr = sat([uf(1); beta2 \ obj.V2_alpha2_SuspendedLoadxyDst(x, xd', vf, vs_lqr', P)]);
            if needHinf
                input_hinf = sat([uf(1); beta2 \ obj.V2_alpha2_SuspendedLoadxyDst(x, xd', vf, vs_hinf', P)]);
            else
                input_hinf = nan(4,1);
            end

            % 構造体 compare をやめて、すべて result 直下に保存
            obj.result.cmp_xi         = xi;                % 2x6 double（H∞未計算ならNaN）
            obj.result.cmp_vs_lqr     = vs_lqr(1:2);       % 2x1 double
            obj.result.cmp_vs_hinf    = vs_hinf(1:2);      % 2x1 double
            obj.result.input_lqr      = input_lqr;         % 4x1 double
            obj.result.input_hinf     = input_hinf;        % 4x1 double
            obj.result.theatx=atan2d(model.state.pT(1), -model.state.pT(3));
            obj.result.theaty=atan2d(model.state.pT(2), -model.state.pT(3));

            obj.result.xd = xd;
            obj.result.x = x;
            result = obj.result;
        end

        function show(obj)
            obj.result
        end
    end
end