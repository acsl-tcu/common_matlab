function [h,dh,ddh,pair]=SAFETY_GEOMETRY(y,c,o)
% 現行被覆球と一致する距離関数。端点間距離・半径の微分も含む。
% y: SYSTEM_MODEL 出力、c: SYSTEM_GEOMETRY_CONFIG、o: Center/Radius
p=y.pQ(:); v=y.vQ(:); a=y.aQ(:); d=y.pL(:)-p; w=y.vL(:)-v; b=y.aL(:)-a;
L=norm(d); n=c.CableNumSpheres; A=c.DroneRadius; B=c.LoadRadius;
s=SYSTEM_GEOMETRY_SPHERES(p,y.pL,c); C=s.Center; R=s.Radius(:);
V=[v.';zeros(size(C,1)-2,3);y.vL(:).']; D=[a.';zeros(size(C,1)-2,3);y.aL(:).']; rd=zeros(size(R)); rdd=rd;
assert(abs(L-A-B)>1e-12,'索球数の切替境界では微分未定義');
if L>A+B
 q=d/L; ld=q'*w; ldd=(w'*w+d'*b-ld^2)/L; qd=(w-q*ld)/L; qdd=(b-q*ldd-2*qd*ld)/L;
 for j=1:n
  t=(j-.5)/n; k=A-t*(A+B);
  V(j+1,:)=(v+t*w+k*qd).'; D(j+1,:)=(a+t*b+k*qdd).';
 end
 rd(2:end-1)=ld/(2*n); rdd(2:end-1)=ldd/(2*n);
end
[J,I]=ndgrid(1:numel(R),1:numel(o.Radius)); J=J(:); I=I(:); pair=[J,I];
e=C(J,:)-o.Center(I,:); rr=R(J)+reshape(o.Radius(I),[],1);
h=.5*(sum(e.^2,2)-rr.^2); dh=sum(e.*V(J,:),2)-rr.*rd(J);
ddh=sum(V(J,:).^2+e.*D(J,:),2)-rd(J).^2-rr.*rdd(J);
end
