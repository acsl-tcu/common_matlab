function CBF_ARPI_D1_PREFLIGHT(D,mass,gain)
% Build and preflight regression only; no flight state or future route.
% Compare native 4x25 DAG with original generated MATLAB expression.
if nargin==0
 D=struct('m',1,'J',[.012;.014;.025],'L',1.8,'g',9.81);mass=.14;
 gain=struct('F1',[2,3],'F2',[12,24,36,28,12,4],'F4',[2,3]);
 count=96;
else
 count=16;
end
worst=0;
for k=1:count
 t=k*.618033988749895;
 p=struct('m',D.m,'ml',mass,'J',D.J(:),'g',D.g,'L',D.L);
 if nargin==0
  p.m=.5+abs(sin(t));p.ml=.05+.5*abs(cos(t));p.J=p.J.*(1+.5*sin(t+[1;2;3]));p.L=.7+abs(cos(t));
 end
 x=.3*sin(t+(1:24)'*.37);x(4:6)=.15*sin(t+(1:3)');
 x(19:21)=[.08*sin(t);.08*cos(t);-1];x(19:21)=x(19:21)/norm(x(19:21));
 x(22:24)=x(22:24)-x(19:21)*(x(19:21)'*x(22:24));
 Y=reshape(sin(t+(1:28)'*.19),4,7);
 F=gain.F1(:)';F2=gain.F2(:)';F4=gain.F4(:)';
 P=CBF_ARPI_HLC_COEFFICIENTS(x,p,Y,F,F2,F4);
 Q=CBF_ARPI_D1_MEX(x,[p.m;p.ml;p.J;p.g;p.L],Y,F,F2,F4);
 d=max(abs(P(:)-Q(:))./max(1,abs(P(:))));
 assert(all(isfinite([P(:);Q(:)]))&&d<=2e-10,'CBFARPI:D1Mismatch','Native coefficient error %g in preflight case %d.',d,k);
 worst=max(worst,d);
end
% Force actual adapter execution before flight, even on cache hit.
x=[1;0;0;0;zeros(3,1);0;0;max(1,D.L);zeros(3,1);0;0;-1;zeros(3,1)];
Y=zeros(28,1);Y(1:3)=x(8:10);
for k=1:12
 P=CBF_ARPI_HLC_COST(x,Y,mass,D,gain.F1,gain.F2,gain.F4);
 assert(all(isfinite(P(:))),'CBFARPI:D1Warmup','Invalid warmed coefficient.');
end
fprintf('[ARPI D1] Native coefficient preflight %d cases, max scaled error %.3g. Adapter warmed.\n',count,worst);
end
