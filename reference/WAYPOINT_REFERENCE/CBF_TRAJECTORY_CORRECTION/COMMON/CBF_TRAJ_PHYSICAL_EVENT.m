function d=CBF_TRAJ_PHYSICAL_EVENT(packet)
% Generic normalized-interval physical input polynomial, rows T,tx,ty,tz.
% No optimizer, CBF ID, or dynamic extension data in this common function.
d=CBF_TRAJ_PHYSICAL_DIAG(packet.status);
d.returnGateReason=packet.status;d.comparisonStatus='NOT_USED';
if ~packet.valid||~isequal(size(packet.nominal),[4,3])||~isequal(size(packet.applied),[4,3])|| ...
        any(~isfinite([packet.nominal(:);packet.applied(:)])),return;end
a=packet.applied-packet.nominal;peak=max(abs(a(:,1)),abs(sum(a,2)));
% Endpoint and, only if interior, stationary-point comparison.
for k=1:4
    if a(k,3)~=0
        s=-a(k,2)/(2*a(k,3));
        if s>0&&s<1,peak(k)=max(peak(k),abs(a(k,1)+s*(a(k,2)+s*a(k,3))));end
    end
end
d.valid=true;d.active=any(peak>1e-8);d.peakDeltaControl=peak;
d.baseline=packet.nominal(:,1);d.applied=packet.applied(:,1);d.deltaControl=sum(a,2);
d.returnGate=packet.returnEligible&&~d.active;
if d.active,d.status='PHYSICAL_INTERVENTION';d.returnGateReason='CBF_INTERVENTION';
else,d.status='EQUIVALENT_BOUNDED_ACTUATION';end
end
