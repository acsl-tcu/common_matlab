function [u,info]=SAFETY_QP(A,b,u0,W,lb,ub,residual)
% 共通QP。A*u>=b、目的は公称入力からの重み付き偏差。
% 非線形残差関数は任意。失敗時は入力を返さず、適用を禁止する。
u0=u0(:);b=b(:);n=numel(u0);u=[];tol=1e-8;
if nargin<5||isempty(lb),lb=-inf(n,1);end
if nargin<6||isempty(ub),ub=inf(n,1);end
if nargin<7,residual=[];end
lb=lb(:);ub=ub(:);if isvector(W),W=diag(W);end
assert(isequal(size(A),[numel(b),n])&&isequal(size(W),[n,n]));
assert(numel(lb)==n&&numel(ub)==n&&all(lb<=ub));
assert(all(isfinite([A(:);b;u0;W(:)]))&&norm(W-W','fro')<1e-10);
[~,flag]=chol(W);assert(flag==0,'W must be positive definite');
info=struct('Accepted',false,'Status','not_solved','ExitFlag',NaN,'MinResidual',NaN,'Time',0,'Solved',false);t=tic;
info.ZeroAuthorityRows=find(vecnorm(A,2,2)<=1e-12 & b-A*u0>tol);
info.NominalMinResidual=min([inf;A*u0-b]);
if feasible(u0)
 candidate=u0;info.Status='nominal';
else
 if exist('quadprog','file')==0,info.Status='quadprog_missing';info.Time=toc(t);return;end
 % 行スケーリング。元の制約でも再評価する。
 s=max([sqrt(sum(A.^2,2)),abs(b-A*u0),ones(numel(b),1)],[],2);
 opts=optimoptions('quadprog','Display','off','Algorithm','interior-point-convex','ConstraintTolerance',1e-10,'OptimalityTolerance',1e-10);
 [d,~,ef]=quadprog(W,zeros(n,1),-A./s,(A*u0-b)./s,[],[],lb-u0,ub-u0,[],opts);
 info.Solved=true;info.ExitFlag=ef;
 if ef<=0||isempty(d),info.Status='qp_failed';info.Time=toc(t);return;end
 candidate=u0+d;info.Status='corrected';
end
if ~feasible(candidate),info.Status='linear_rejected';info.Time=toc(t);return;end
v=A*candidate-b;
if ~isempty(residual)
 try,v=residual(candidate);catch,info.Status='residual_error';info.Time=toc(t);return;end
 if numel(v)~=numel(b)||any(~isfinite(v(:)))||any(v(:)<-tol),info.Status='nonlinear_rejected';info.Time=toc(t);return;end
end
info.MinResidual=min([inf;v(:)]);u=candidate;info.Accepted=true;info.Time=toc(t);
 function ok=feasible(z)
 ok=all(isfinite(z))&&all(A*z-b>=-tol)&&all(z>=lb)&&all(z<=ub);
 end
end
