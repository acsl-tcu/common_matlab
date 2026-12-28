function TEST_PM_HLC_RHS_SPLIT(target,z0)
% M06逆力学一般証明：z0 の次数3以下を利用した分割証明。
% target=5(X),6(Y), z0=0,1,2,3。その他は全て独立記号。
% 保存なし。元のHLC生成関数を直接使用する。
if nargin<1, target=5; end
if nargin<2, z0=0; end
assert(isscalar(target)&&ismember(target,[5 6]));
assert(isscalar(z0)&&ismember(z0,0:3));
fullRef=true;
assert(~isempty(which('Vs_SuspendedLoadxyDst')),'Vs が検索パスにありません');
assert(~isempty(which('V2_alpha2_SuspendedLoadxyDst')),'V2_alpha2 が検索パスにありません');
A=sym('pmA',[3 1],'real'); S=sym('pmS',[2 1],'real');
O=sym('pmO',[3 1],'real'); U=sym('pmU',[2 1],'real');
m=sym('pmM','positive'); ml=sym('pmML','positive'); L=sym('pmL','positive');
J=sym('pmJ',[3 1],'positive'); z=sym('pmZ',[1 5],'real');
z(1)=sym(z0);
Q=[1-A.'*A;2*A]/(1+A.'*A); q=[2*S;S.'*S-1]/(1+S.'*S);
I=sym(eye(3)); R=(Q(1)^2-Q(2:4).'*Q(2:4))*I+2*Q(2:4)*Q(2:4).'+2*Q(1)*hat(Q(2:4));
b=R(:,3); W=[U;-(q(1:2).'*U)/q(3)]; w=cross(W,q);
if fullRef
 g=sym('pmG','positive'); r=sym('pmR',[4 7],'real');
else
 g=sym(0); r=sym(zeros(4,7));
end
vf=[z-[g,0,0,0,0]-r(3,3:7),sym(0)];
h=[Q;O;sym(zeros(6,1));q;W]; pp=[m J.' g ml L 0 0];
v=R*cross(O,sym([0;0;1])); cb=R*(cross(-cross(O,J.*O)./J,sym([0;0;1]))+cross(O,cross(O,sym([0;0;1]))));
fprintf('RHS %d, z0=%d: all other variables symbolic\n',target,z0);
tic;
z=z./factorial(0:4); B=[b v cb/2]; C=sym(zeros(3,5)); C(:,1)=q; C(:,2)=w; F=sym(zeros(1,3)); al=sym(zeros(3,5)); Z=sym(zeros(1,5));
nmax=4; if target>=1 && target<=2,nmax=2; elseif target>=3 && target<=4,nmax=3;end
for n=0:nmax
 Z(n+1)=z(n+1); for j=1:n,Z(n+1)=Z(n+1)-C(3,j+1)*Z(n-j+1);end; Z(n+1)=Z(n+1)/q(3);
 for j=0:n,al(:,n+1)=al(:,n+1)+Z(j+1)*C(:,n-j+1);end
 fprintf('Taylor order %d complete (%.1f s)\n',n,toc);
 if n>2 || n+2>nmax,continue;end
 U=C(:,2:n+2).*(1:n+1); ss=sym(0);for j=0:n,ss=ss+U(:,j+1).'*U(:,n-j+1);end
 num=(m+ml)*Z(n+1)+m*L*ss;
 for j=1:n,den=sym(0);for k=0:j,den=den+C(:,k+1).'*B(:,j-k+1);end;num=num-den*F(n-j+1);end
 F(n+1)=num/(q.'*b); force=sym(zeros(3,1));for j=0:n,force=force+F(j+1)*B(:,n-j+1);end
 C(:,n+3)=((m+ml)*al(:,n+1)-force)/(m*L*(n+1)*(n+2));
end

if target==0, ids=1:6; else, ids=target; end
passed=false(1,6);
for id=ids
 fprintf('Checking residual %d ...\n',id); t0=tic;
 if id<=4
  k=5+floor((id-1)/2); j=1+mod(id-1,2);
  K=zeros(1,6); K(k)=1;
  out=Vs_SuspendedLoadxyDst([],h,r(:).',vf,pp,K,K,[0 0]);
  delta=out(j)-r(j,k)+factorial(k-3)*al(j,k-2);
 else
  j=id-4;
  % V2,V3 は任意の水平仮想入力として独立に与える。
  vs=sym('pmVs',[3 1],'real');
  out=V2_alpha2_SuspendedLoadxyDst([],h,r(:).',vf,vs,pp);
  delta=out(j)-r(j,7)-vs(j)+24*al(j,5);
 end
 fprintf('  rational reduction...\n');
 reduced=simplifyFraction(delta);
 [num,~]=numden(reduced);
 if ~isequal(num,sym(0)), num=expand(num); end
 if ~isequal(num,sym(0)), num=simplify(num,'Steps',100); end
 passed(id)=isequal(num,sym(0));
 if passed(id), fprintf('Residual %d: EXACT ZERO (%.1f s)\n',id,toc(t0));
 else, fprintf('Residual %d: NOT PROVED (%.1f s)\n',id,toc(t0)); end
end
fprintf('RHS %d, z0=%d: exact identities %d / 1\n',target,z0,sum(passed(ids)));
% 全4点で厳密ゼロなら z0 に関する次数3以下の多項式恒等性が成立。
end
function H=hat(v)
H=[0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];
end
