classdef HLC_SUSPENDED_LOAD_CBF_REAL < handle
% クアッドコプター用階層型線形化を使った入力算出
properties
    self
    result
    param
end
properties (SetAccess = private)
    cbfConfig
    pendingApplication = []
    lastAppliedInput = []
    applicationSerial = 0
    lastConfirmedApplicationId = 0
end

methods

    function obj = HLC_SUSPENDED_LOAD_CBF_REAL(self, param, cbfId, varargin)
        obj.self = self;
        obj.param = param;
    
        if nargin < 3 || isempty(cbfId)
            cbfId = 0;
        end
    
        if ismember(cbfId,[6 7 8 9])
            schemeOptions=struct();if ~isempty(varargin),schemeOptions=varargin{1};end
            physicalParameters=[self.parameter.get(["mass", "jx", "jy", "jz", "gravity", "loadmass", "cableL"]), 0, 0];
            obj.cbfConfig = CBF_REAL_INIT(cbfId,param,physicalParameters,schemeOptions,self);
        else
            obj.cbfConfig = CBF_REAL_INIT(cbfId, param);
        end
        obj.result = struct();
        if ~isempty(obj.cbfConfig.lifecycleFcn)
            % Only methods with an application lifecycle install instance hooks.
            % Keep the original MODEL_CLASS, plant RHS, and original solver.
            CBF_REAL_SIM_INPUT_ADAPTER(self, ...
                @(action,varargin)obj.application(action,varargin{:}));
        end
    end

    function result = do(obj, varargin)
        obj.confirmApplication(); % also works when trajectory correction is disabled
        obj.pendingApplication=[]; % unexecuted candidates may be replaced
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

        % Mode 9 SIM direct mass: same sampled mass for HLC and D1 objective.
        % Do not modify the estimator or shared parameters.
        if obj.cbfConfig.cbfId==9&&isfield(obj.cbfConfig.arpi,'massSource')&& ...
                strcmp(obj.cbfConfig.arpi.massSource,'SIM_TRUTH')
            qp=double(obj.self.plant.param(:));
            assert(numel(qp)==21&&isfinite(qp(20))&&qp(20)>=0,'CBFARPI:DirectMass','Invalid SIM mass.');
            P(6)=qp(20);
        end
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
        % Prepare a local working configuration. Never advance the committed
        % extension state just because a candidate has been evaluated.
        cfg=obj.cbfConfig; phase=char(obj.self.cha);
        if ~isempty(cfg.lifecycleFcn)
            % SimExp's pre-start pass iterates a/t/f/l but passes fCha='0'
            % to do() and skips the plant. It is not a physical flight step.
            % Never initialize a method-owned flight state from preview input.
            if numel(varargin)>=2 && strcmp(char(varargin{2}),'0')
                phase='0';
            end
            if cfg.legacyRpiReferenceTrial
                cfg.rpiRequest=[];
                if strcmp(phase,'f')&&isfield(ref,'rpiRequest')
                    req=ref.rpiRequest;
                    assert(~isempty(varargin)&&abs(req.time-double(varargin{1}.t))<=1e-8,'CBFRPI:StaleReference','The requested reference timestamp is stale.');
                    cfg.rpiRequest=req;
                end
            end
            if isfield(cfg,'referenceFcn')&&~isempty(cfg.referenceFcn)
                cfg=cfg.referenceFcn(cfg,ref,xd,phase,varargin{:});
            end
            [cfg,newResult,bypass]=cfg.lifecycleFcn('prepare',cfg,obj.result,tmp,x,xd,phase,obj.lastAppliedInput);
            obj.result=newResult;
            assert(~strcmp(phase,'0')||bypass,'CBFReal:PreviewContract', ...
                'A stateful method must bypass flight optimization during GUI preview.');
            if bypass
                obj.stageApplication(cfg,phase);
                result=obj.result;return
            end
        end
        % RPI + LOCAL_EXP_C6 only: read-only nominal trial. Reuse the exact
        % accepted proposal; never commit the trial or run the accepted hold twice.
        releaseAccepted=false;releaseMs=0;cbfOut=[];
        if cfg.legacyRpiReferenceTrial&&~isempty(cfg.rpiRequest)&&cfg.rpiRequest.trial
            rt=tic;trialCfg=cfg;trialXd=cfg.rpiRequest.base(:);
            trialXd(4:4:28)=xd(4:4:28); % same yaw branch as issued jet
            [trialRaw,rc]=obj.rpiNominalInput(x,trialXd,P);
            if isreal(trialRaw)&&all(isfinite(trialRaw))&&isfinite(rc)&&rc>0&& ...
                    all(trialRaw>=cfg.rpi.D.lo&trialRaw<=cfg.rpi.D.hi)
                trialCfg.rpiIssued=trialXd;
                trialOut=CBF_REAL_DISPATCH(obj.self,trialCfg,x,trialRaw,P,Param.dt,varargin{:});
                if trialOut.success&&trialOut.info.stepReport.direct&&isequal(trialOut.input,trialRaw)
                    cbfOut=trialOut;cfg=trialCfg;tmp=trialRaw;xd=trialXd;
                    obj.result.tmp=tmp;releaseAccepted=true;
                end
            end
            releaseMs=1000*toc(rt);
        end
        if isempty(cbfOut)
            cbfOut = CBF_REAL_DISPATCH(obj.self,cfg,x,tmp,P,Param.dt,varargin{:});
        end
        if cfg.legacyRpiReferenceTrial&&~isempty(cfg.rpiRequest)&&cbfOut.success
            req=cfg.rpiRequest;
            cbfOut.info.trajectoryActive=req.active&&~releaseAccepted;
            cbfOut.info.trajectoryNearCount=req.nearCount;
            cbfOut.info.trajectoryLastTrial=req.lastTrial;
            cbfOut.info.trajectoryReleaseAccepted=releaseAccepted;
            cbfOut.info.releaseTrialMs=releaseMs;
            % Publish the ACTUAL issued reference, not the unexecuted trial.
            % Reference logging is updated only on a successful direct trial.
            if releaseAccepted
                st=state_copy(ref.state);st.xd=req.base;st.p=req.base(1:3);st.v=req.base(5:7);
                ref.state=st;ref.cbfTraj.after28=req.base;ref.cbfTraj.afterXd=req.base;
                ref.cbfTraj.delta28=zeros(28,1);ref.cbfTraj.signedCarryPosition=zeros(3,1);
                ref.cbfTraj.signedCarryVelocity=zeros(3,1);ref.cbfTraj.mode='NOMINAL';
                ref.cbfTraj.sourceStatus='LOCAL_EXP_C6_RELEASE_ACCEPTED';ref.cbfTraj.returnAllowed=true;
                ref.cbfTraj.releaseAccepted=true;
            end
            ref.cbfTraj.releaseTrialMs=releaseMs;
            ref.cbfTraj.elapsedMs=ref.cbfTraj.elapsedMs+releaseMs;
            ref.cbfTraj.trajectoryOnlyMs=ref.cbfTraj.trajectoryOnlyMs+releaseMs;
            obj.self.reference.result=ref;
        end
        
        % CBF診断情報をLOGGERへ渡す
        obj.result.cbf = cbfOut.info;
        obj.result.cbfId = obj.cbfConfig.cbfId;
        
        % CBF方式に依存しない失敗時ポリシー
        policy = 'stop';
        
        if isfield(obj.cbfConfig,'failurePolicy')
            policy = char(obj.cbfConfig.failurePolicy);
        end
        candidate = cbfOut.input;
        if ~cbfOut.success && strcmp(policy,'continueBounded') && ~isempty(cfg.lifecycleFcn)
            [candidate,info]=cfg.lifecycleFcn('fallback',cfg,candidate,obj.result.cbf,tmp,Param.dt,cbfOut);
            obj.result.cbf=info;
        end

        low  = [0;-1;-1;-1];
        high = [20;1;1;1];
        
        isFinite4 = @(u) isnumeric(u) && isreal(u) && ...
            numel(u)==4 && all(isfinite(u(:)));
        
        if cbfOut.success
        
            % CBF成功時：従来の入力を採用
            if ~isFinite4(candidate)
                error('CBFReal:InvalidInput', ...
                    'CBF returned invalid input.');
            end
        
            % 大きな入力範囲違反は異常として扱う
            if any(candidate(:)<low-1e-9) || ...
               any(candidate(:)>high+1e-9)
                error('CBFReal:InputOutOfBounds', ...
                    'CBF returned input outside physical bounds.');
            end
        
            applied = min(max(double(candidate(:)),low),high);
            usedCandidate = true;
            continuedUncertified = false;
        
        else
        
            % CBF失敗時
            if ~strcmp(policy,'continueBounded')
                obj.result.input = [];
                error('CBFReal:NoFeasibleInput', ...
                    'CBF failed: %s',cbfOut.info.status);
            end
        
            % 研究用：入力上下限を維持して継続
            if isFinite4(candidate)
        
                applied = min(max(double(candidate(:)),low),high);
                usedCandidate = true;
        
            elseif isFinite4(tmp)
        
                % CBF出力が不正な場合のみHLC入力にフォールバック
                applied = min(max(double(tmp(:)),low),high);
                usedCandidate = false;
        
            else
                error('CBFReal:NoFiniteInput', ...
                    'Neither CBF nor HLC returned a finite input.');
            end
        
            continuedUncertified = true;
        
        end
        
        obj.result.cbf.inputApplied = usedCandidate;
        obj.result.cbf.appliedWithoutCertificate = continuedUncertified;
        
        % 最終物理入力
        obj.result.input = applied;
        obj.stageApplication(cfg,phase);
        % obj.result.input = [0.0,0,0,(0.5236+0.04)*9.81]';%
        obj.result.xd = xd;
        obj.result.x = x;
        result = obj.result;

    end

    function [u,rc]=rpiNominalInput(obj,x,Y,P)
        % Read-only evaluation for one release trial; same HLC arithmetic.
        Param=obj.param;
        vf=obj.Vfd_SuspendedLoadxyDst(Param.dt,x,Y',Param.F1);
        vs=obj.Vs_SuspendedLoadxyDst(x,Y',vf,P,Param.F2,Param.F3,Param.F4);
        uf=obj.Uf_SuspendedLoadxyDst(x,Y',vf,P);
        beta=obj.Beta2_SuspendedLoadxyDst(x,Y',vf,P);
        a2=obj.V2_alpha2_SuspendedLoadxyDst(x,Y',vf,vs',P);
        rc=rcond(beta);u=[NaN;NaN;NaN;NaN];
        if isfinite(rc)&&rc>0,u=[uf(1);beta\a2];end
    end

    function stageApplication(obj,cfg,phase)
        % Publish the actual physical hold, not the optimization coordinates.
        u=obj.result.input;
        if isempty(cfg.lifecycleFcn)
            profile=CBF_REAL_INPUT_PROFILE('zoh',u,cfg.dt);
        else
            [profile,info]=cfg.lifecycleFcn('profile',cfg,obj.result.cbf,u,phase);
            obj.result.cbf=info;
        end
        obj.result.inputProfile=profile;
        if ~isempty(cfg.lifecycleFcn)
            obj.result.physicalApplicationCommitted=false;
            obj.result.physicalIntervalIntegrated=false;
            obj.result.physicalProjectionCompleted=false;
            obj.result.lastConfirmedApplicationId=obj.lastConfirmedApplicationId;
            if strcmp(phase,'0')
                % GUI preview publishes a diagnostic input only. No candidate,
                % application serial, or previously applied input is advanced.
                obj.result.applicationId=0;
                obj.pendingApplication=[];
                return
            end
            % A serial identifies one candidate; only the plant may consume it.
            obj.applicationSerial=obj.applicationSerial+1;
            obj.result.applicationId=obj.applicationSerial;
            obj.pendingApplication=struct('id',obj.applicationSerial,'phase',phase, ...
                'cfg',cfg,'profile',profile,'input',u,'info',obj.result.cbf, ...
                'integrated',false,'projected',false,'endpoint',[],'expectedState',[]);
            if isfield(cfg,'privateInfoFields')
                private=intersect(fieldnames(obj.result.cbf),cfg.privateInfoFields);
                obj.result.cbf=rmfield(obj.result.cbf,private);
            end
        end
    end

    function confirmApplication(obj)
        % Called before the previous input is consumed by reference or HLC.
        % MODEL_CLASS is untouched and offers no post-do callback. Verify the
        % successful integration AND projection against its stored plant state.
        p=obj.pendingApplication;
        if isempty(p)||~p.integrated,return;end
        assert(p.projected,'CBFReal:ProjectionNotCompleted', ...
            'Previous ODE completed but the original projection did not.');
        cr=obj.self.controller.result;
        obj.validateApplication(p,cr,p.phase,p.profile.dt,p.input);
        x=obj.self.plant.state.get();
        assert(isequal(double(x(:)),double(p.expectedState(:))), ...
            'CBFReal:StateNotApplied','Previous projected endpoint was not stored in the original plant.');
        obj.pendingApplication=[]; % consume once, before method-owned commit
        [nextCfg,info,lastU]=p.cfg.lifecycleFcn('commit',p.cfg,p.info,p.profile,p.phase,obj.self.plant.state);
        obj.cbfConfig=nextCfg;obj.lastAppliedInput=lastU;
        obj.lastConfirmedApplicationId=p.id;
        obj.result.cbf=info;obj.result.physicalApplicationCommitted=true;
        obj.result.lastConfirmedApplicationId=p.id;
        cr.cbf=info;cr.physicalApplicationCommitted=true;cr.lastConfirmedApplicationId=p.id;
        obj.self.controller.result=cr;
    end

    function out=application(obj,action,phase,dt,u,varargin)
        % Called only by the instance solver/projection adapter; no scheme IDs.
        p=obj.pendingApplication;cr=obj.self.controller.result;
        obj.validateApplication(p,cr,phase,dt,u);out=[];
        switch char(action)
            case 'begin'
                assert(~p.integrated,'CBFReal:ApplicationMismatch','Candidate was already integrated.');
                out=p.cfg.lifecycleFcn('evaluator',p.cfg,p.profile);
            case 'integrated'
                assert(~p.integrated,'CBFReal:ApplicationMismatch','Candidate was already integrated.');
                p.integrated=true;p.endpoint=varargin{1}(:);obj.pendingApplication=p;
                obj.result.physicalIntervalIntegrated=true;cr.physicalIntervalIntegrated=true;
                obj.self.controller.result=cr;
            case 'projected'
                assert(p.integrated&&~p.projected&&isequal(double(varargin{1}(:)),double(p.endpoint(:))), ...
                    'CBFReal:ProjectionMismatch','Projection does not match the integrated endpoint.');
                y=varargin{2}(:);
                assert(numel(y)==numel(p.endpoint)&&isreal(y)&&all(isfinite(y)), ...
                    'CBFReal:ProjectionInvalid','Invalid projected plant state.');
                p.projected=true;p.expectedState=y;obj.pendingApplication=p;
                obj.result.physicalProjectionCompleted=true;cr.physicalProjectionCompleted=true;
                obj.self.controller.result=cr;
            otherwise,error('CBFReal:ApplicationAction','Unknown application action');
        end
    end

    function validateApplication(~,p,cr,phase,dt,u)
        assert(~isempty(p)&&isstruct(cr)&&isfield(cr,'applicationId')&& ...
            cr.applicationId==p.id&&isfield(cr,'inputProfile')&& ...
            isequaln(cr.inputProfile,p.profile)&&strcmp(p.phase,char(phase))&& ...
            abs(dt-p.profile.dt)<=1e-10&&isequal(double(u(:)),double(p.input(:)))&& ...
            isfield(cr,'input')&&isequal(double(cr.input(:)),double(p.input(:))), ...
            'CBFReal:ApplicationMismatch','Missing, stale or already consumed input candidate.');
    end

    function show(obj)
        obj.result
    end
end

end
