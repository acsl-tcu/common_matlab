function [s,R,part,ds,dR,delta] = SYSTEM_GEOMETRY_LAYOUT(L,c)
% 索に沿った中心距離 s と半径 R。ds,dR は索長に対する区分微分。
% 設定半径は実物の包含球。吊荷球のみ中心移動と半径拡大を行う。
validateattributes(L,{'numeric'},{'scalar','real','finite','nonnegative'});
A=c.DroneRadius; B=c.LoadRadius; n=c.CableNumSpheres;
% 極短索では中心が機体を越えないように制限する。
if L<=0.05
 delta=L; dd=1;
elseif 0.025*L<=0.05
 delta=0.05; dd=0;
else
 delta=0.025*L; dd=0.025;
end
Le=L-A-B-2*delta;
if Le>16*eps(max([L,A,B,1]))
 t=((1:n)'-.5)/n;
 s=[0;A+t*Le;L-delta]; R=[A;repmat(Le/(2*n),n,1);B+delta];
 ds=[0;t*(1-2*dd);1-dd]; dR=[0;repmat((1-2*dd)/(2*n),n,1);dd];
 part=[1;2*ones(n,1);3];
else
 s=[0;L-delta]; R=[A;B+delta]; ds=[0;1-dd]; dR=[0;dd]; part=[1;3];
end
end
