function packet=CBF_ARPI_TRAJECTORY_PACKET(A,t)
% Same normalized-interval physical event contract as existing GUI trajectory.
% Only committed hold, not a proposed command. No assumptions from CBF cost.
packet=struct('valid',false,'nominal',zeros(4,3),'applied',zeros(4,3), ...
    'returnEligible',false,'geometryClassified',false,'geometryActive',false,'status','INPUT_INTERVAL_NOT_APPLIED','holdDiag',[]);
if ~isstruct(A)||~isfield(A,'lastHold')||isempty(A.lastHold)||~A.S.certified,return;end
h=A.lastHold;
if ~isscalar(t)||~isfinite(t)||abs(t-h.end)>1e-8||abs(h.end-h.start-A.B.H)>1e-8,return;end
c=A.B.C{A.S.cell};raw=h.raw;u=h.applied;
if numel(raw)~=4||numel(u)~=4||~isreal([raw;u])||any(~isfinite([raw;u]))||any(u<c.lo|u>c.hi)
 packet.status='INVALID_INTERVAL';return
end
packet.valid=true;
if isfield(h,'geometryActive')&&islogical(h.geometryActive)&&isscalar(h.geometryActive)
 packet.geometryClassified=true;packet.geometryActive=h.geometryActive;
end
packet.nominal(:,1)=min(c.hi,max(c.lo,raw));packet.applied(:,1)=u;
packet.status='RAW_INPUT_OUT_OF_BOX';
if any(raw<c.lo|raw>c.hi),return;end
packet.status='NOMINAL_NOT_FEASIBLE';
if h.kind~=1||~isequal(raw,u),return;end
packet.returnEligible=true;packet.status='PREVIOUS_SAMPLE_FEASIBLE';
end
