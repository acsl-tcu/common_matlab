function out = CBF_REAL_DISPATCH(agent,cfg,x,uNom,P,dt,varargin)
% CBF_REAL_DISPATCH  公称物理入力が決まった直後の唯一のCBF分岐。
% cfg.cbfIdはSim初期化時に固定（飛行中に変更しない）。
% この関数に幾何・安全制約・最適化の実装を書かない。
attrs={'vector','numel',4,'real'};
if ~isfield(cfg,'acceptNonfiniteNominal')||~cfg.acceptNonfiniteNominal,attrs{end+1}='finite';end
validateattributes(uNom,{'numeric'},attrs);
if abs(double(dt)-cfg.dt)>1e-12
    error('CBFReal:DtMismatch','HLC dt and CBF init dt differ.');
end
if cfg.cbfId==0
    u=min(max(uNom(:),[0;-1;-1;-1]),[20;1;1;1]);
    info=struct('success',true,'status','CBF_OFF','cbfId',0, ...
        'nominal',uNom(:),'modified',any(u~=uNom(:)),'elapsedMs',0);
else
    [u,info]=feval(cfg.executeFcn,agent,cfg,x,uNom,P,dt,varargin{:});
end
% Every returned candidate (certified or not) must obey physical limits.
% This guard is scheme-agnostic; mode 00 clips at dispatch, others handle
% their own feasible input search and/or physical nominal clipping.
if ~isempty(u)
    limitsLow=[0;-1;-1;-1];limitsHigh=[20;1;1;1];
    if numel(u)~=4 || any(~isfinite(u)) || ...
            any(u(:)<limitsLow-1e-9) || any(u(:)>limitsHigh+1e-9)
        error('CBFReal:InputOutOfBounds', ...
            'CBF output exceeds physical thrust/torque limits');
    end
end
out=struct('success',logical(info.success),'input',u,'info',info);
end
