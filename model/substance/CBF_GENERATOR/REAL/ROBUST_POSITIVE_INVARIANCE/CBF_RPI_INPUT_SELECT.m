function [ok,ud,mode,info]=CBF_RPI_INPUT_SELECT(z,raw,a,an,D,prior)
%#codegen
% RESEARCH ONLY. prior is a caller-owned proof token in a fixed-bank simulation,
% not an externally assertable safety flag. Requires independent offline audit,
% actual previous command applied under ZOH, bounded estimation and actuator error,
% reference contract, and no unmodelled dynamics. No obstacle or live admission.
ok=false;ud=zeros(4,1);mode=-1;info=zeros(12,1);
if any(~isfinite([z;raw;a;an])) || norm(a)>D.Amax || norm(an)>D.Amax || abs(a(3))>D.AZ || abs(an(3))>D.AZ || norm(an-a)>D.H*D.Jmax,return;end
[ge,qa]=trimQ(a,D.g);[~,qb]=trimQ(an,D.g);qd=qmult([qb(1);-qb(2:4)],qa);if qd(1)<0,qd=-qd;end
if norm(2*qd(2:4))>D.l(1),return;end
% Initialise only via a constructive uncertainty-box membership proof.
if ~prior,[init,~,~]=CBF_RPI_CURRENT(z,D);if ~init,mode=-2;return;end,end
[rawOK,info]=CBF_RPI_ADMISSION(z,raw,a,an,D);
if rawOK,ok=true;ud=raw;mode=1;return;end
% The previous certificate is for the true state, not the new estimate box.
% Conditional invariance of P under K*z supplies the backup; do NOT demand
% a fresh inner-zonotope certificate for the backup successor.
fb=D.K*z;u=fb+[(D.m+D.center)*ge;0;0;0];
if any(abs(fb)+D.DU>D.ct)||any(u-D.DU<D.lo)||any(u+D.DU>D.hi),mode=-3;return;end
ok=true;ud=fb;mode=2;
end
function [ge,Q]=trimQ(a,g)
s=a+[0;0;g];ge=norm(s);Q=[ge+s(3);-s(2);s(1);0];Q=Q/norm(Q);
end
function q=qmult(a,b)
q=[a(1)*b(1)-a(2:4)'*b(2:4);a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];
end
