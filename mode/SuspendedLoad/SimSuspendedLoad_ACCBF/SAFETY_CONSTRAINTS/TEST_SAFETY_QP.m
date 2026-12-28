function TEST_SAFETY_QP(N)
% 解析解・三次元自由方向・複数制約・失敗検出。保存なし。
if nargin<1,N=100;end
old=rng;guard=onCleanup(@()rng(old));rng(49);E=zeros(N,3);
for k=1:N
 [Q,~]=qr(randn(3));a=.2+rand(3,1);A=[Q';-Q'];b=[a;-a-1];
 [u,s]=SAFETY_QP(A,b,zeros(3,1),eye(3));assert(s.Accepted&&s.Solved);
 E(k,1)=norm(u-Q*a,inf);E(k,2)=max([0;b-A*u]);E(k,3)=s.Time*1000;
end
[u,s]=SAFETY_QP(eye(3),-ones(3,1),zeros(3,1),eye(3));assert(s.Accepted&&~s.Solved&&all(u==0));
[u,s]=SAFETY_QP([1;-1],[1;1],0,1);assert(isempty(u)&&~s.Accepted);
[u,s]=SAFETY_QP(1,1,0,1,[],[],@(z)-1);assert(isempty(u)&&strcmp(s.Status,'nonlinear_rejected'));
[u,s]=SAFETY_QP(1,2,0,1,0,1);assert(isempty(u)&&~s.Accepted);
disp(array2table([max(E(:,1:2)),median(E(:,3)),max(E(:,3))],'VariableNames',{'SolutionError','Violation','MedianMs','MaxMs'}));assert(max(E(:,1))<1e-6&&max(E(:,2))<1e-8);
end
