function [dx,y]=SYSTEM_MODEL(mode,x,u,p,K)
% 共通入口。mode=0..6。KはM04/M05/M06のみ必要。
if nargin<5,K=[];end
x=x(:);p=p(:);n=[24 12 12 18 14 12 18];
assert(isscalar(mode)&&ismember(mode,0:6),'モデル番号不正');
assert(numel(x)==n(mode+1),'状態次元不正');
assert(p(1)>0&&p(20)>0&&p(21)>0,'正の質量・索長が必要');
switch mode
 case 0
  [dx,y]=MODEL_FULL_NONLINEAR(x,u,p);
 case 1
  [dx,y]=MODEL_UAV_ACCELERATION(x,u,p);
 case 2
  [dx,y]=MODEL_VIRTUAL_FORCE(x,u,p);
 case 3
  [dx,y]=MODEL_THRUST_DIRECTION_ACCELERATION(x,u,p);
 case 4
  [dx,y]=MODEL_HIERARCHICAL_LINEARIZED(x,u,p,K);
 case 5
  [dx,y]=MODEL_HLC_TANGENTIAL_FORCE(x,u.ref,p,K,u.Fperp);
 case 6
  [dx,y]=MODEL_HLC_REDUCED_NONLINEAR(x,u,p,K);
end
end
