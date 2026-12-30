classdef HLC_SUSPENDED_LOAD_ACCBF < handle
% クアッドコプター用階層型線形化を使った入力算出
properties
    self
    result
    param
    CBFMode = 'OFF'
    CBFSpheres = []
    CBFGeometry = []
    CBFFailureReported = false
end

methods

    function obj = HLC_SUSPENDED_LOAD_ACCBF(self, param, mode, spheres, geometry)
        obj.self = self;
        obj.param = param;
        if nargin >= 3
            obj.CBFMode = validatestring(mode,{'OFF','M00','M01','M02','M03','M04','M05','M06'});
            if ~strcmp(obj.CBFMode,'OFF')
                obj.CBFSpheres = spheres;
                obj.CBFGeometry = geometry;
            end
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
        xd = [xd; zeros(28 - size(xd, 1), 1)];
        % CBFは通常飛行のみ。失敗時は公称参照を維持し診断を残す（安全保証なし）。
        tc = tic;
        cbf = struct('Accepted',false,'Status','off','MinResidual',NaN,'Time',0);
        if ~strcmp(obj.CBFMode,'OFF') && strcmp(char(obj.self.cha),'f')
            try
                ids = obj.self.sensor.obstacle_sensor.result.obstacleSphereIDs;
                mode = str2double(obj.CBFMode(2:end));
                cfg = SAFETY_MODE_CONFIG(mode);
                if isempty(ids) && ~cfg.BodyAngle.Enable && ~cfg.CableAngle.Enable
                    cbf.Status = 'no_obstacles'; cbf.Accepted = true;
                else
                    if isempty(ids), o=struct('Center',zeros(0,3),'Radius',zeros(0,1));
                    else, o = struct('Center',obj.CBFSpheres.Center(ids,:),'Radius',obj.CBFSpheres.Radius(ids)); end
                    z = [model.state.p(:);model.state.q(:);model.state.v(:);model.state.w(:);pL(:);model.state.vL(:);pT(:);model.state.wL(:)];
                    pH = obj.self.parameter.get();
                    p = pH; p(20) = obj.self.plant.param(20);
                    mode = str2double(obj.CBFMode(2:end));
                    [rt,cbf] = SAFETY_HLC_BRIDGE(mode,z,xd,p,Param,obj.CBFGeometry,o,@(~,r,~,~)obj.raw_cbf(x,r,P,Param),pH);
                    if mode==1 && ~cbf.Accepted && ~obj.CBFFailureReported
                        try
                            TEST_M01_QP_DIAGNOSTIC(z,xd,p,Param,obj.CBFGeometry,o,@(~,r,~,~)obj.raw_cbf(x,r,P,Param),ids);
                        catch MEdiag
                            fprintf('M01 diagnostic error: %s\n',MEdiag.message);
                        end
                    end
                    if cbf.Accepted, xd = rt; end
                    cfgLog=SAFETY_MODE_CONFIG(mode);
                    if cfgLog.Diagnostics.Enable
                        SAFETY_PRINT_CONSTRAINT_DIAGNOSTICS(mode,cbf,ids,cfgLog);
                    end
                end
            catch ME
                cbf.Status = 'exception'; cbf.Accepted = false; cbf.Message = ME.message;
            end
            if strcmp(cbf.Status,'applied_unverified') && ~obj.CBFFailureReported
                fprintf('CBF %s: corrected reference applied; instantaneous residual %.6g (not certified).\n',obj.CBFMode,cbf.MinResidual);
                obj.CBFFailureReported = true;
            elseif ~cbf.Accepted && ~obj.CBFFailureReported
                warning('ACCBF:Rejected','CBF %s: %s. 公称参照を使用（安全保証なし）。',obj.CBFMode,cbf.Status);
                obj.CBFFailureReported = true;
            elseif cbf.Accepted && ~strcmp(cbf.Status,'applied_unverified')
                obj.CBFFailureReported = false;
            end
        elseif ~strcmp(obj.CBFMode,'OFF')
            cbf.Status = 'nonflight';
        end
        obj.result.cbf = cbf;
        obj.result.cbfTime = toc(tc);
        tic
        % 階層型線形化による入力計算
        % 仮想入力のゲイン
        F1 = Param.F1; % z方向サブシステムのゲイン
        F2 = Param.F2; % x方向サブシステムのゲイン
        F3 = Param.F3; % y方向サブシステムのゲイン
        F4 = Param.F4; % yaw方向サブシステムのゲイン

        vf = obj.Vfd_SuspendedLoadxyDst(Param.dt, x, xd', F1); % 実験で刻み時間が変わったときに対応
        vs = obj.Vs_SuspendedLoadxyDst(x, xd', vf, P, F2, F3, F4); % 第二層x,y,yawサブシステムの仮想入力の計算
        uf = obj.Uf_SuspendedLoadxyDst(x, xd', vf, P); % 第一層の仮想入力の実入力(推力)への変換
        % h234  = obj.H234_SuspendedLoadxyDst(x,xd',vf,P);  % ただの単位行列なのでなくてもいい
        %tic
        beta2 = obj.Beta2_SuspendedLoadxyDst(x, xd', vf, P); % 第二層のbetaの逆行列
        vs_alpha2 = obj.V2_alpha2_SuspendedLoadxyDst(x, xd', vf, vs', P); % 第二層のvs - alpha
        us = beta2 \ vs_alpha2; % 第二層の実入力（roll,pitch,yawのトルク）への変換：bate^(-1)*(vs - alpha) %h234*invbeta2*a2;
        %obj.result.aa=toc;
        tmp = [uf(1); us]; % 実入力へ変換
        obj.result.tmp = tmp; % 入力に制限を付けてない値を格納
        obj.result.controllertime=toc;
        % 安全のため入力値に制限を付ける．推定した牽引物質量や紐の長さ，外乱などを表示．
        %disp("time: "+ num2str(t,2)+" z position of drone:
        %"+num2str(model.state.p(3),3)+" estimated load mass:
        %"+num2str(P(6),4)+" dst:(x,y) "+num2str(P(end-1:end),4))
        obj.result.input = [max(0, min(20, tmp(1))); max(-1, min(1, tmp(2))); max(-1, min(1, tmp(3))); max(-1, min(1, tmp(4)))]; %+[normrnd(0,0.01,1);normrnd(0,0.001,[3,1])]*1; %入力にノイズを付与可能
        % obj.result.input = [0.0,0,0,(0.5236+0.04)*9.81]';%
        obj.result.xd = xd;
        obj.result.x = x;
        result = obj.result;

    end

    function raw = raw_cbf(obj,x,r,P,K)
        % 同じ生成関数を飽和前評価に使用。状態とパラメータは周期内固定。
        r = r(:).';
        vf = obj.Vfd_SuspendedLoadxyDst(K.dt,x,r,K.F1);
        vs = obj.Vs_SuspendedLoadxyDst(x,r,vf,P,K.F2,K.F3,K.F4);
        uf = obj.Uf_SuspendedLoadxyDst(x,r,vf,P);
        B = obj.Beta2_SuspendedLoadxyDst(x,r,vf,P);
        a = obj.V2_alpha2_SuspendedLoadxyDst(x,r,vf,vs',P);
        raw = [uf(1);B\a];
    end

    function show(obj)
        obj.result
    end
end

end
