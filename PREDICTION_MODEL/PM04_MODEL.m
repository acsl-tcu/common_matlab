function [dx,y,info]=PM04_MODEL(x,r,p,K,kind)
% M04の連続時間理想力学とHLC瞬時復元を明示的に区別する。
% kind='continuous': 微分方程式と整合する物理出力。
% kind='hlc_snapshot': HLC生成列による瞬時出力。時間微分は返さない。
switch kind
 case 'continuous'
  dx=M04_HIERARCHICAL(x,r,K); y=PM04_OUTPUT(x,r,p,K);
 case 'hlc_snapshot'
  dx=[]; y=PM04_HLC_OUTPUT(x,r,p,K);
 otherwise,error('M04:UnknownKind','モデル種別を明示してください');
end
[v,Ad]=PM04_HLC_VERTICAL(x,r,K); R=reshape(r,4,7);e=R(3,1:2)'-x(13:14);Ac=[0 1;-K.F1];
w=zeros(1,6);for j=1:6,w(j)=K.F1*e;e=Ac*e;end
info=struct('kind',kind,'continuousJet',w,'hlcSequence',v,'Ad',Ad,'jetDifference',v-w,'tension',y.Tension,'qz',y.q(3));
end
