function TEST_PM_REMAINING_SYMBOLIC(stage)
% 元のHLC水平生成式の厳密比較。保存なし。Symbolic Math Toolbox使用。
% stage=1: Vs, stage=2: V2_alpha2, 省略時は両方。
if nargin==0, stage=0; end
assert(ismember(stage,[0 1 2]));
A=sym('pmA',[3 1],'real'); S=sym('pmS',[2 1],'real');
Q=[1-A.'*A;2*A]/(1+A.'*A); q=[2*S;S.'*S-1]/(1+S.'*S);
I=sym(eye(3)); R=(Q(1)^2-Q(2:4).'*Q(2:4))*I+2*Q(2:4)*Q(2:4).'+2*Q(1)*hat(Q(2:4));
b=R(:,3); O=sym('pmO',[3 1],'real'); W=sym('pmW',[3 1],'real'); w=cross(W,q);
m=sym('pmM','real'); ml=sym('pmML','real'); L=sym('pmL','real'); g=sym('pmG','real'); J=sym('pmJ',[3 1],'real');
z=sym('pmZ',[1 5],'real'); vf=[z(1)-g,z(2:5),sym(0)];
h=[Q;O;sym(zeros(6,1));q;W]; r=sym(zeros(4,7)); pp=[m J.' g ml L 0 0];
v=R*cross(O,sym([0;0;1])); cb=R*(cross(-cross(O,J.*O)./J,sym([0;0;1]))+cross(O,cross(O,sym([0;0;1]))));
% Taylor係数。鉛直形式入力列は独立変数として扱う。
z=z./factorial(0:4); B=[b v cb/2]; C=sym(zeros(3,5)); C(:,1)=q; C(:,2)=w; F=sym(zeros(1,3)); al=sym(zeros(3,5)); Z=sym(zeros(1,5));
for n=0:4
 Z(n+1)=z(n+1); for j=1:n,Z(n+1)=Z(n+1)-C(3,j+1)*Z(n-j+1);end; Z(n+1)=Z(n+1)/q(3);
 for j=0:n,al(:,n+1)=al(:,n+1)+Z(j+1)*C(:,n-j+1);end
 if n>2,continue;end
 U=C(:,2:n+2).*(1:n+1); ss=sym(0);for j=0:n,ss=ss+U(:,j+1).'*U(:,n-j+1);end
 num=(m+ml)*Z(n+1)+m*L*ss;
 for j=1:n,den=sym(0);for k=0:j,den=den+C(:,k+1).'*B(:,j-k+1);end;num=num-den*F(n-j+1);end
 F(n+1)=num/(q.'*b); force=sym(zeros(3,1));for j=0:n,force=force+F(j+1)*B(:,n-j+1);end
 C(:,n+3)=((m+ml)*al(:,n+1)-force)/(m*L*(n+1)*(n+2));
end
if stage==0 || stage==1
 % Vsはゲインに線形。各基底を個別比較し巨大な展開を避ける。
 passed=false(2,6);
 for k=1:6
  K=zeros(1,6);K(k)=1; out=Vs_SuspendedLoadxyDst([],h,r(:).',vf,pp,K,K,[0 0]);
  expected=sym(zeros(2,1));if k>=3,expected=-al(1:2,k-2)*factorial(k-3);end
  for j=1:2,passed(j,k)=check(out(j)-expected(j),sprintf('Vs(%d,%d)',j,k));end
 end
 fprintf('Vs basis identities: %d / 12\n',nnz(passed));assert(all(passed(:)),'Vs not fully proved');
end
if stage==0 || stage==2
 % トルクゼロ時の水平六階形式微分と生成右辺を比較。
 out=V2_alpha2_SuspendedLoadxyDst([],h,r(:).',vf,sym(zeros(3,1)),pp);
 passed=false(2,1);for j=1:2,passed(j)=check(out(j)+24*al(j,5),sprintf('RhsXY(%d)',j));end
 fprintf('Rhs identities: %d / 2\n',nnz(passed));assert(all(passed),'Rhs not fully proved');
end
end
function ok=check(x,label)
fprintf('%s: ',label); drawnow; [n,~]=numden(simplifyFraction(x));ok=isequal(expand(n),sym(0));if ok,fprintf('EXACT ZERO\n');else,fprintf('NOT PROVED\n');end
end
function H=hat(v)
H=[0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];
end
