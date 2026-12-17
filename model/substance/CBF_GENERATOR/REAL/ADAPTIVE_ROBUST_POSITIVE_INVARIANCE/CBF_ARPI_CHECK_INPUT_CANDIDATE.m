function [ok,margin]=CBF_ARPI_CHECK_INPUT_CANDIDATE(c,g,z,trim,u)
% Full independent MATLAB gate: never use the proposed command on failure.
ok=false;margin=[-Inf;-Inf;-Inf];z=z(:);trim=trim(:);u=u(:);
if numel(z)~=16||numel(trim)~=4||numel(u)~=4||any(~isfinite([z;trim;u])),return;end
v=u-trim;lb=max(c.lo+c.DU,trim-c.ct+c.DU);ub=min(c.hi-c.DU,trim+c.ct-c.DU);
if any(u<lb)||any(u>ub),return;end
f=c.A*z+c.B*v;h=abs(z)+c.E+g.qerr+c.tail*sum(g.derr)+g.rem+c.tail*sum(abs(f));
for k=1:size(c.Q,3),h=h+abs(c.Q(:,:,k)*f);end
margin=[min(c.h-h);1-max(abs(g.L*z+g.U*v)+g.b);min([u-lb;ub-u])];
ok=all(isfinite(margin))&&margin(1)>=1e-10&&margin(2)>=1e-7&&margin(3)>=0;
end
