classdef ROMCBF_SIM_PRE_HLC < handle
    % Sim専用: ROM-CBFで参照を修正してから、既存HLCを1回だけ実行。
    % HLC本体・入力飽和・plantは変更しない。実機への導入は対象外。
    properties (Access=private)
        self
        hlc
        policy
        cells
        pythonExe
        ctx=[]
        mem=zeros(4,1)
        mass=[]
        prevU=zeros(4,1)
        prevX=zeros(24,1)
        planes=zeros(195,1)
        prevTime=NaN
        previousMatched=false
        lastNotice=''
    end
    methods
        function obj=ROMCBF_SIM_PRE_HLC(agent,hlc,policy,cells,pythonExe)
            if nargin<5,pythonExe='python';end
            obj.self=agent;obj.hlc=hlc;obj.policy=policy;
            obj.cells=cells;obj.pythonExe=pythonExe;
        end
        function prepare(obj)
            % 物理値の認証はSim初期化時。周期処理内では行わない。
            obj.ctx=ROMCBF_INIT(obj.self,obj.hlc,obj.policy,obj.cells,obj.pythonExe);
            obj.mass=obj.ctx.certificate(12:13);obj.clearHistory();
        end
        function result=do(obj,varargin)
            if numel(varargin)<2 || ~strcmp(varargin{2},'f')
                obj.clearHistory();
                result=obj.hlc.do(varargin{:});return
            end
            assert(~isempty(obj.ctx),'ROMCBF:NotPrepared','Run ROMCBF initialization before flight.');
            ts=tic;
            now=double(varargin{1}.t);
            info=struct('status',int32(0),'applied',false,'inputMatched',false, ...
                'reason','','nominalRef',nan(28,1),'refOut',nan(28,1), ...
                'uCheck',nan(4,1),'actualInput',nan(4,1),'inputError',NaN, ...
                'massInterval',nan(2,1),'diag',nan(8,1),'observationChanged',false, ...
                'historyConfirmed',false,'jointClosed',false,'massReset',false,'time',NaN);
            try
                [t,x,hx,P,g,r,e]=ROMCBF_snapshot(obj.self,obj.hlc,obj.ctx.certificate,obj.ctx.policy);
                info.nominalRef=r;
                sr=obj.self.sensor.result;
                assert(abs(sr.cbfSensorTime-now)<=1e-9,'ROMCBF:SensorTime','Sensor time mismatch.');
                [O,n,known,changed]=ROMCBF_obstacles(sr.cbfObservedWorld,obj.ctx.known);
                obj.ctx.known=known;info.observationChanged=changed;
                % 前周期の入力一致、時刻間隔、観測集合を全て確認する。
                % 新規観測・入力不一致・中断後は全質量域から再所属を検査。
                prior=obj.self.controller.result;
                sameInput=isstruct(prior) && isfield(prior,'input') && ...
                    numel(prior.input)==4 && all(isfinite(prior.input(:))) && ...
                    norm(prior.input(:)-obj.prevU,inf)<=1e-8;
                confirmed=obj.previousMatched && sameInput && ~changed && ...
                    abs(now-obj.prevTime-t(7))<=1e-9;
                if ~confirmed,obj.clearHistory();end
                info.historyConfirmed=confirmed;
                [s,rr,u,mo,nm,d,~,~,~,~,pn]=ROMCBF_step_mex(int32(5),t,x,e,obj.mass,O,int32(n), ...
                    P,g,hx,r,obj.mem,obj.prevU,obj.prevX,int32(confirmed), ...
                    zeros(4,24),int32(0),obj.ctx.graph,int32(obj.ctx.nCell),obj.planes);
                info.status=s;info.diag=d;info.massInterval=mo;
                info.jointClosed=(s==6||s==7);
                info.massReset=(d(1)==-1);
                if info.massReset,info.historyConfirmed=false;end
                if (s==6 || s==7 || s==8) && numel(rr)==28 && all(isfinite(rr(:))) && ...
                        numel(u)==4 && all(isfinite(u(:)))
                    % 参照をcopyしてから全28成分を置換し、HLCに同じジェットを渡す。
                    refState=obj.self.reference.result.state;
                    assert(numel(refState.xd)==28,'ROMCBF:ReferenceSize','Flight reference must contain 28 elements.');
                    newState=state_copy(refState);
                    newState.xd=rr(:);
                    newState.p=rr(1:3);
                    newState.v=rr(5:7);
                    if isprop(newState,'q') && numel(newState.q)==3
                        newState.q(3)=rr(4);
                    end
                    obj.self.reference.result.state=newState;
                    info.applied=true;info.refOut=rr(:);info.uCheck=u(:);
                    if info.massReset,info.reason='Mass observation inconsistent; restarted from full physical interval.';end
                    obj.mem=nm;obj.mass=mo;obj.prevU=u(:);obj.prevX=x;
                    obj.planes=pn;obj.prevTime=now;
                else
                    info.reason=sprintf('No ROM-CBF certificate (status %d, diagnostic %.0f/%.0f); nominal reference retained.',s,d(1),d(2));
                    obj.clearHistory();
                end
            catch ex
                info.status=int32(-9);info.reason=ex.message;obj.clearHistory();
            end
            info.time=toc(ts); % 前段のみ（既存HLC時間を含めない）
            % 実際の修正参照から既存HLCが算出した入力を同一周期で記録。
            result=obj.hlc.do(varargin{:});
            if isfield(result,'input') && numel(result.input)==4
                info.actualInput=result.input(:);
            end
            obj.previousMatched=false;
            if info.applied
                info.inputError=norm(info.actualInput-info.uCheck,inf);
                rawMatched=isfield(result,'tmp') && numel(result.tmp)==4 && ...
                    all(isfinite(result.tmp(:))) && norm(result.tmp(:)-info.uCheck,inf)<=1e-8;
                info.inputMatched=rawMatched && all(isfinite(info.actualInput)) && info.inputError<=1e-8;
                obj.previousMatched=info.inputMatched;
                if ~info.inputMatched
                    info.jointClosed=false;
                    info.reason='HLC input differs from ROM-CBF witness; history invalidated (simulation only).';
                    obj.clearHistory();
                end
            end
            % UNKNOWN時は公称参照でSimを継続するが、安全認証済みとはしない。
            % 同じ理由の警告を毎周期繰り返さない。
            if ~isempty(info.reason) && ~strcmp(info.reason,obj.lastNotice)
                warning('ROMCBF:SimulationDiagnostic','%s',info.reason);
            end
            obj.lastNotice=info.reason;
            result.romcbf=info;
        end
    end
    methods (Access=private)
        function clearHistory(obj)
            obj.mem=zeros(4,1);obj.planes=zeros(195,1);
            obj.prevU=zeros(4,1);obj.prevX=zeros(24,1);obj.prevTime=NaN;
            obj.previousMatched=false;
            if ~isempty(obj.ctx),obj.mass=obj.ctx.certificate(12:13);end
        end
    end
end
