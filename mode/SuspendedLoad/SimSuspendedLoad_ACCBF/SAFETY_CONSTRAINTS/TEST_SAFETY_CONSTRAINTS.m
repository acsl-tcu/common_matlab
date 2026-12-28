function TEST_SAFETY_CONSTRAINTS(N)
% 現行幾何との一致・時間微分の中央差分試験。保存なし。
if nargin<1,N=1000;end
c=SYSTEM_GEOMETRY_CONFIG(); old=rng;guard=onCleanup(@()rng(old));rng(42);
E=zeros(N,3); dt=1e-4;
for k=1:N
 p=randn(3,1); d=[.3*randn(2,1);-2]; v=randn(3,1); w=randn(3,1); a=randn(3,1); b=randn(3,1);
 o=struct('Center',randn(8,3),'Radius',.2+rand(8,1));
 [h,dh,ddh]=SAFETY_GEOMETRY(state(0),c,o); hp=direct(dt);hm=direct(-dt);h0=direct(0);
 E(k,:)=[max(abs(h-h0)),max(abs(dh-(hp-hm)/(2*dt))),max(abs(ddh-(hp-2*h0+hm)/dt^2))];
end
fprintf('有効=%d, h/dh/ddh 最大誤差\n',N);disp(max(E,[],1));
assert(all(max(E,[],1)<[1e-10 1e-5 1e-4]),'幾何微分不一致');
 function y=state(t)
 y=struct('pQ',p+v*t+a*t^2/2,'vQ',v+a*t,'aQ',a,'pL',p+d+(v+w)*t+(a+b)*t^2/2,'vL',v+w+(a+b)*t,'aL',a+b);
 end
 function h=direct(t)
 y=state(t);s=SYSTEM_GEOMETRY_SPHERES(y.pQ,y.pL,c);[J,I]=ndgrid(1:numel(s.Radius),1:numel(o.Radius));J=J(:);I=I(:);h=.5*(sum((s.Center(J,:)-o.Center(I,:)).^2,2)-(s.Radius(J)+o.Radius(I)).^2);
 end
end
