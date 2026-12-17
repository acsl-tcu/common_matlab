function CBF_ARPI_GENERATED_SMOKE(banks,gain)
% Synthetic tests use neither actual obstacles nor future route.
for k=1:numel(banks)
 B=banks{k};I=repmat(mean(B.band),2,1);j=CBF_ARPI_FLIGHT_CELL(B,I);assert(~isempty(j),'CBFARPI:Smoke','Midpoint not admitted.');
 D=B.D;c=B.C{j};p=[0;0;max(5,D.ground+1)];v=zeros(3,1);x=[1;0;0;0;v;p;v;0;0;-1;v];Y=zeros(28,1);Y(1:3)=p;
 [S,ok]=CBF_ARPI_FLIGHT_INIT(B,I,p,v,v);assert(ok,'CBFARPI:Smoke','Synthetic initialization failed.');
 O=struct('ids',zeros(0,1),'c',zeros(3,0),'Q',zeros(3,3,0),'sensorCenter',p+[0;0;D.L]);u0=[(c.m+mean(I))*c.g;0;0;0];
 P=CBF_ARPI_HLC_COST(x,Y,mean(I),c,gain.F1,gain.F2,gain.F4);
 for m=1:2
  for raw=[u0,[30;0;0;0]]
   A=B;A.inputBackend='matlab';[u,~,r]=CBF_ARPI_ADAPTIVE_FLIGHT_STEP(S,A,x,raw,u0,Y,O,m,P);
   [um,~,rm]=CBF_ARPI_ADAPTIVE_FLIGHT_STEP(S,B,x,raw,u0,Y,O,m,P);
   assert(r.ok&&rm.ok&&r.kind==rm.kind&&max(abs(u-um))<=1e-8,'CBFARPI:Smoke','MATLAB/MEX disagreement in group %d.',k);
  end
 end
end
end
