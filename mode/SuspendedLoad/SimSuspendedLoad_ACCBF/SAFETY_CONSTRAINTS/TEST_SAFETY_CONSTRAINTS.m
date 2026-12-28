function TEST_SAFETY_CONSTRAINTS(N)
% 固定索長の球配置と時間微分を中央差分で独立検証。保存なし。
if nargin<1,N=1000;end
c=SYSTEM_GEOMETRY_CONFIG(); old=rng;guard=onCleanup(@()rng(old));rng(42);
E=zeros(N,3); dt=1e-4; lengths=[.05 .1 .5 1 1.1 1.5 2 3 4 6];
for k=1:N
 L=lengths(mod(k-1,numel(lengths))+1); c.CableNumSpheres=1+mod(floor((k-1)/numel(lengths)),5);
 p=randn(3,1); v=randn(3,1); a=randn(3,1);
 q=randn(3,1); q=q/norm(q); e=randn(3,1); e=e-q*(q'*e); e=e/norm(e); w=randn; b=randn;
 o=struct('Center',randn(8,3),'Radius',.2+rand(8,1));
 [h,dh,ddh]=SAFETY_GEOMETRY(state(0),c,o); hp=direct(dt);hm=direct(-dt);h0=direct(0);
 E(k,:)=[max(abs(h-h0)),max(abs(dh-(hp-hm)/(2*dt))),max(abs(ddh-(hp-2*h0+hm)/dt^2))];
end
fprintf('固定索長: 有効=%d, h/dh/ddh 最大誤差\n',N);disp(max(E,[],1));
assert(all(max(E,[],1)<[1e-10 1e-5 1e-4]),'幾何微分不一致');
 function y=state(t)
 th=w*t+b*t^2/2; z=q*cos(th)+e*sin(th); zt=-q*sin(th)+e*cos(th); dz=zt*(w+b*t); ddz=zt*b-z*(w+b*t)^2;
 P=p+v*t+a*t^2/2; V=v+a*t;
 y=struct('pQ',P,'vQ',V,'aQ',a,'pL',P+L*z,'vL',V+L*dz,'aL',a+L*ddz);
 end
 function h=direct(t)
 y=state(t);s=SYSTEM_GEOMETRY_SPHERES(y.pQ,y.pL,c);[J,I]=ndgrid(1:numel(s.Radius),1:numel(o.Radius));J=J(:);I=I(:);h=.5*(sum((s.Center(J,:)-o.Center(I,:)).^2,2)-(s.Radius(J)+o.Radius(I)).^2);
 end
end
