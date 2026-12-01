function packet=CBF_TRAJ_PHYSICAL_PACKET(cr,H,cfg)
% Adapter for existing physical hold kinds. A new CBF only supplies this
% contract (or extends this adapter), not changes to COMMON trajectory law.
% Profiles are physical inputs over normalized s in [0,1], not QP variables.
packet=struct('valid',false,'nominal',zeros(4,3),'applied',zeros(4,3), ...
    'returnEligible',false,'status','INVALID_INTERVAL','holdDiag',[]);
lo=[0;-1;-1;-1];hi=[20;1;1;1]; % existing applied physical box; not a new constraint
if ~isfield(cfg,'inputProfileKind'),packet.status='UNKNOWN_HOLD_KIND';return;end
if ~isstruct(cr)||~all(isfield(cr,{'tmp','input','cbf'}))||~isstruct(cr.cbf),return;end
% A stateful method publishes completion only after the plant state update.
% Offline fixtures / stateless legacy ZOH have no such field.
if isfield(cr,'physicalApplicationCommitted')&&~isequal(cr.physicalApplicationCommitted,true)
    packet.status='INPUT_INTERVAL_NOT_APPLIED';return
end
raw=double(cr.tmp(:));u=double(cr.input(:));c=cr.cbf;
if numel(raw)~=4||numel(u)~=4||~isreal([raw;u])||any(~isfinite([raw;u]))|| ...
        any(u<lo-1e-8|u>hi+1e-8),return;end
% A future scheme may publish its physical packet directly here. Do not
% infer a nonconstant hold from its first thrust sample alone.
switch char(cfg.inputProfileKind)
    case 'ZOH'
        packet.nominal(:,1)=min(hi,max(lo,raw));packet.applied(:,1)=u;
    case 'QUADRATIC_THRUST'
        if isfield(c,'paperActuatorFallbackRateReset')&&~isempty(c.paperActuatorFallbackRateReset)&&logical(c.paperActuatorFallbackRateReset)
            packet.status='ACTUATOR_RATE_RESET';return
        end
        if ~all(isfield(c,{'paperHold','paperAdmissibleNuAfterViability','paperNominalNuRaw'}))||~isstruct(c.paperHold),return;end
        h=c.paperHold;b=double(c.paperAdmissibleNuAfterViability(:));
        if ~all(isfield(h,{'active','T0','q0','nu','Tend','qEnd','dt'}))||~isscalar(h.active)||~h.active||numel(b)~=2,return;end
        a=[h.T0;h.q0;h.nu;h.Tend;h.qEnd;h.dt;c.paperNominalNuRaw;b];
        if numel(a)~=9||~isreal(a)||any(~isfinite(a))||b(1)>b(2)||abs(h.dt-H)>1e-10|| ...
                abs(u(1)-h.T0)>1e-8||abs(h.Tend-(h.T0+H*h.q0+.5*H^2*h.nu))>1e-8||abs(h.qEnd-(h.q0+H*h.nu))>1e-8,return;end
        if ~isfield(cfg,'paperTorqueBounds')||~isequal(size(cfg.paperTorqueBounds),[3,2]),return;end
        tb=cfg.paperTorqueBounds;
        if any(~isfinite(tb(:)))||any(tb(:,1)>tb(:,2)),return;end
        % Already computed by the CBF on this exact state: do not rerun kernel.
        nb=min(b(2),max(b(1),double(c.paperNominalNuRaw)));
        packet.nominal=[h.T0,H*h.q0,.5*H^2*nb;min(tb(:,2),max(tb(:,1),raw(2:4))),zeros(3,2)];
        packet.applied=[h.T0,H*h.q0,.5*H^2*h.nu;u(2:4),zeros(3,2)];
        packet.holdDiag=[h.T0;h.q0;h.nu;nb;h.Tend;h.T0+H*h.q0+.5*H^2*nb;h.qEnd;h.q0+H*nb];
    otherwise
        packet.status='UNSUPPORTED_PHYSICAL_ADAPTER';return
end
packet.valid=true;packet.status='RAW_INPUT_OUT_OF_BOX';
if any(raw<lo-1e-9|raw>hi+1e-9),return;end
packet.status='CBF_NOT_SUCCESS';if ~flag(c,'success',true),return;end
packet.status='UNCERTIFIED_OR_UNKNOWN';if ~flag(c,'appliedWithoutCertificate',false),return;end
if isfield(cfg,'cbfEnabled')&&~cfg.cbfEnabled,packet.returnEligible=true;packet.status='CBF_OFF';return;end
packet.status='NOMINAL_NOT_FEASIBLE';if ~flag(c,'nominalFeasible',true),return;end
packet.status='CBF_RESIDUAL';if ~isfield(c,'maxViolation')||~isscalar(c.maxViolation)||~isfinite(c.maxViolation)||c.maxViolation>1e-8,return;end
packet.status='CBF_STAGE_NEGATIVE_OR_UNKNOWN';if ~isfield(c,'stageValues')||any(~isfinite(c.stageValues(:))|c.stageValues(:)<-1e-8),return;end
packet.returnEligible=true;packet.status='PREVIOUS_SAMPLE_FEASIBLE';
end
function ok=flag(c,name,want)
ok=isfield(c,name)&&isscalar(c.(name))&&isfinite(c.(name))&&c.(name)==want;
end
