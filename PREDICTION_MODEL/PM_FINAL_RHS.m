function [dx,y]=PM_FINAL_RHS(mode,x,u,p,K)
% 最終候補の共通入口。旧応答ゲイン・予測関数を使用しない。
% M00:実入力、M01:加速度、M02:推力、M03:[推力;方向加速度]
% M04/M06:参照28成分、M05:struct('ref',参照,'Fperp',接線推力)
x=x(:); n=[24 12 12 18 14 12 18];
assert(isscalar(mode)&&ismember(mode,0:6),'モデル番号が不正');
assert(numel(x)==n(mode+1),'状態次元が不正');
switch mode
 case 0
  [dx,y]=PM_FULL(x,u,p); y.F=PM_FORCE(x,u(1));
  y.Tension=p(20)*(y.q'*([0;0;-p(9)]-y.aL));
 case {1,2}
  [dx,y]=PM_DYNAMICS(mode,x,u,p);
 case 3
  [dx,y]=PM_MODEL_RHS_ACCEL(3,x,u,p,[],[]);
 case 4
  dx=M04_HIERARCHICAL(x,u,K); y=PM04_OUTPUT(x,u,p,K);
 case 5
  [dx,y]=PM05_FORCE_INPUT(x,u.ref,p,K,u.Fperp);
 case 6
  [dx,y]=PM06_HLC_FINAL(x,u,p,K);
end
end
