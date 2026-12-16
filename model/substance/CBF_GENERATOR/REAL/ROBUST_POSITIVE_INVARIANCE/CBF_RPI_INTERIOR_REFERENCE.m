function [ok,pn,vn,an,margin] = CBF_RPI_INTERIOR_REFERENCE(p,v,a,des,N,b,ground)
%#codegen
% Fixed-plane reference update. N: observed row normals (rows); b: offsets.
% Caller must independently admit current reference region and all new obstacles.
% des is a causal preference, NOT an HLC target.
H=.025; Amax=.5; AZ=.15; Jmax=.1; lam=[.18;.36]; C=(1-H*lam/2)./lam;
pn=p+H*v+.5*H^2*a; vn=v+H*a;
vv1=(a+lam(2)*v)/(lam(2)-lam(1)); vv2=v-vv1;
aw=-lam(1)*(1-H*lam(1))*vv1-lam(2)*(1-H*lam(2))*vv2;
ok=false; an=aw; margin=-Inf;
if any(~isfinite([p;v;a;des;N(:);b(:);ground])), return; end
mw=evalRef(pn,vn,aw,a,N,b,ground,H,Amax,AZ,Jmax,lam,C);
if mw < -1e-10, return; end
md=evalRef(pn,vn,des,a,N,b,ground,H,Amax,AZ,Jmax,lam,C);
% Prefer an interior candidate near zero: reject roundoff-sized positive slack.
% This does not relax any constraint or change the witness admission.
interior=1e-8;
if md>=interior
    an=des; margin=md; ok=true; return;
end
lo=0; hi=1; margin=mw;
for k=1:10
    t=(lo+hi)/2; cand=aw+t*(des-aw);
    s=evalRef(pn,vn,cand,a,N,b,ground,H,Amax,AZ,Jmax,lam,C);
    if s>=interior
        lo=t; an=cand; margin=s;
    else
        hi=t;
    end
end
ok=true;
end

function s=evalRef(p,v,an,a,N,b,ground,H,Amax,AZ,Jmax,lam,C)
v1=(an+lam(2)*v)/(lam(2)-lam(1)); v2=v-v1;
x=C(1)*v1; y=C(2)*v2;
V=[p,p+x,p+y,p+x+y];
nv=[norm(v1);norm(v2)];
s=min([1.8-sum(nv); Amax-lam'*nv; Jmax-(lam.^2)'*nv; ...
    6-max(sqrt(sum((V-p).^2,1))); AZ-lam'*abs([v1(3);v2(3)]); ...
    min(V(3,:))-ground; Jmax*H-norm(an-a)]);
for j=1:size(N,1)
    s=min(s,min(N(j,:)*V-b(j)));
end
end
