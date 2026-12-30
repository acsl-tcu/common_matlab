function [h,dh,ddh,pair]=SAFETY_GEOMETRY(y,c,o,useMex)
% 共通球配置の中心・半径の時間微分（区分内で厳密）。
p=y.pQ(:); v=y.vQ(:); a=y.aQ(:); d=y.pL(:)-p; w=y.vL(:)-v; b=y.aL(:)-a;
L=norm(d); assert(L>0,'CBFには正の索長が必要');
[s,R,~,ds,dR]=SYSTEM_GEOMETRY_LAYOUT(L,c);
q=d/L; ld=q'*w; ldd=(w'*w+d'*b-ld^2)/L;
qd=(w-q*ld)/L; qdd=(b-q*ldd-2*qd*ld)/L;
C=p.'+s*q.'; V=v.'+(ds*ld)*q.'+s*qd.';
D=a.'+(ds*ldd)*q.'+2*(ds*ld)*qd.'+s*qdd.';
rd=dR*ld; rdd=dR*ldd;
if nargin>=4 && useMex && exist('SAFETY_PAIR_MEX','file')==3
 [h,dh,ddh,pair]=SAFETY_PAIR_MEX(C,V,D,R,rd,rdd,o.Center,o.Radius(:));return;
end
[J,I]=ndgrid(1:numel(R),1:numel(o.Radius)); J=J(:); I=I(:); pair=[J,I];
e=C(J,:)-o.Center(I,:); rr=R(J)+reshape(o.Radius(I),[],1);
h=.5*(sum(e.^2,2)-rr.^2); dh=sum(e.*V(J,:),2)-rr.*rd(J);
ddh=sum(V(J,:).^2+e.*D(J,:),2)-rd(J).^2-rr.*rdd(J);
end
