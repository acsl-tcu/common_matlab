function [u,sl,ok,info]=SAFETY_M01_QP(x,p,c,obs,u0,prev,wJ,H)
% STEP42保存版。観測済み包含球のみ入力。実HLC接続は別処理。
x=x(:);u0=u0(:);prev=prev(:);p=p(:).';L=p(21);g=[0;0;-p(9)];q=x(7:9);dq=x(10:12);
assert(numel(x)==12 && numel(u0)==3 && numel(prev)==3 && L>0 && H>0);
assert(any(wJ==[0 1]),'wJ must be 0 or 1');
if isempty(obs.Radius),A=zeros(0,3);b=zeros(0,1);else,[A,b]=SAFETY_AFFINE_SECOND_ORDER(1,x,p,c,obs,2);end
ss=SYSTEM_GEOMETRY_SPHERES(x(1:3),x(1:3)+L*q,c);
l=(ss.Center-x(1:3).')*q/L; rad=ss.Radius(:); P=eye(3)-q*q';margin=inf;
for i=1:numel(obs.Radius)
 for j=1:numel(rad)
  dr=ss.Center(j,:)'-obs.Center(i,:)';rho=norm(dr);
  if rho<=rad(j)+obs.Radius(i),u=u0;sl=[NaN;NaN];ok=false;info=struct('Status','sphere_overlap','ApproachMargin',NaN);return;end
  n=dr/rho;v=x(4:6)+l(j)*L*dq;dv=n'*v;d=rho-rad(j)-obs.Radius(i);
  margin=min(margin,dv+.5*d);B=eye(3)-l(j)*P;bias=l(j)*(P*g-L*(dq'*dq)*q);
  A(end+1,:)=n'*B;b(end+1,1)=-(v'*v-dv^2)/rho-n'*bias-2.5*dv-d;
 end
end
cfg=CONFIG_M01();cfg.BodyAngle.Enable=true;cfg.CableAngle.Enable=true;cfg.BodyAngle.MaxDeg=30;cfg.CableAngle.MaxDeg=40;
[B,v]=angleRows(x,p,cfg);cfg.BodyAngle.MaxDeg=60;cfg.CableAngle.MaxDeg=89;[Bh,vh]=angleRows(x,p,cfg);
A=[A;Bh];b=[b;-vh];method='approach05';if wJ==1,method='approach05j1';end
[u,sl,ok,reason]=softQP(A,b,B,-v,u0,prev,q,dq,g,L,H,method);
info=struct('Status',reason,'ApproachMargin',margin,'HardResidual',min(A*u-b),'HardA',A,'HardB',b);
end

function [u,ok,reason]=project3(A,b,u0)
% 公称入力が可行なら厳密な最適解。微小行を過剰に拡大しない。
u=u0;ok=false;reason='joint_qp_failed';tol=1e-7;
if any(~isfinite([A(:);b(:);u0(:)])),reason='invalid_qp_data';return;end
if all(A*u0>=b-tol),ok=true;return;end
sc=max([vecnorm(A,2,2),abs(b-A*u0),ones(size(b))],[],2);
opts=optimoptions('quadprog','Display','off','Algorithm','interior-point-convex','ConstraintTolerance',1e-10,'OptimalityTolerance',1e-10);
[d,~,ef]=quadprog(eye(3),zeros(3,1),-A./sc,(A*u0-b)./sc,[],[],[],[],[],opts);
if ~isempty(d),u=u0+d;end
ok=ef>0 && ~isempty(d) && all(A*u>=b-tol);
if ~ok
 % 3次元の独立な活性制約を列挙し、元の全制約で確認する。
 best=inf; An=A./sc; bn=(b-A*u0)./sc;
 for n=1:min(3,size(A,1))
  J=nchoosek(1:size(A,1),n);
  for j=1:size(J,1)
   M=An(J(j,:),:); [Q,R]=qr(M',0);
   if rcond(R)<1e-12,continue;end
   d=Q*(R'\bn(J(j,:))); candidate=u0+d;
   if all(A*candidate>=b-tol) && norm(d)<best,best=norm(d);u=candidate;ok=true;end
  end
 end
end
if ok,reason='ok';end
end

function [B,v]=angleRows(x,p,cfg)
v=SAFETY_ANGLE_ROWS(1,x,zeros(3,1),zeros(28,1),p,[],cfg);B=zeros(numel(v),3);
for j=1:3,e=zeros(3,1);e(j)=1;B(:,j)=SAFETY_ANGLE_ROWS(1,x,e,zeros(28,1),p,[],cfg)-v;end
end

function [u,sl,ok,reason]=softQP(A,b,B,d,u0,prev,q,dq,g,L,H,method)
% 正定値の変数変換。使用しない補助変数は生成しない。
S=[ones(8,1),zeros(8,1);0,1];
we=5*any(strcmp(method,{'energy','combined'}));
ws=0;if endsWith(method,'j01'),ws=.1;elseif endsWith(method,'j1'),ws=1;end
P=eye(3)-q*q';
W=(1+ws)*eye(3); f=ws*(u0-prev);
if strcmp(method,'angular')
 % 次周期索角速度の一次近似を評価（制約や予測器の追加なし）。
 D=-H*P/L; a=dq+H*(-(dq'*dq)*q+P*(g-u0)/L);
 W=W+100*(D'*D); f=f+100*D'*a;
elseif strcmp(method,'loadacc') || startsWith(method,'approach')
 D=q*q'; a=D*u0+P*g-L*(dq'*dq)*q;
 W=W+D'*D; f=f+D'*a;
end
M=[A,zeros(size(A,1),2);B,S];rhs=[b-A*u0;d-B*u0];
W=blkdiag(W,100*eye(2));f=[f;0;0];
if we>0
 M=[M,zeros(size(M,1),1);dq',0,0,1];rhs=[rhs;-dq'*u0];
 W=blkdiag(W,we);f=[f;0];
end
n=size(W,1); lb=[-inf(3,1);zeros(n-3,1)];
% 白色化してヘッセ行列を単位行列にする。
R=chol(W); M2=M/R; f2=R'\f;
% 非負制約も行に変換するため変数変換後も等価。
N=[M2;[zeros(n-3,3),eye(n-3)]/R]; r=[rhs;zeros(n-3,1)];
sc=max([vecnorm(N,2,2),abs(r),ones(size(r))],[],2);
u=u0;sl=[NaN;NaN];ok=false;reason='joint_qp_failed';tol=1e-7;
if norm(f)==0 && all(rhs<=tol),sl=[0;0];ok=true;reason='ok';return;end
opts=optimoptions('quadprog','Display','off','Algorithm','interior-point-convex','ConstraintTolerance',1e-10,'OptimalityTolerance',1e-9);
[y,~,ef]=quadprog(eye(n),f2,-N./sc,-r./sc,[],[],[],[],[],opts);
if ef>0 && ~isempty(y) && all(isfinite(y))
 z=R\y;u=u0+z(1:3);sl=max(0,[max(d(1:8)-B(1:8,:)*u);d(9)-B(9,:)*u]);
 ok=all(A*u>=b-tol)&&all(N*y>=r-tol);
end
if ok,reason='ok';return;end
% 数値失敗時のみハード制約を満たす入力を再計算する。
[u,ok]=project3(A,b,u0);
if ok
 sl=max(0,[max(d(1:8)-B(1:8,:)*u);d(9)-B(9,:)*u]);
 reason='hard_feasible_fallback';
else,reason='joint_qp_failed';end
end
