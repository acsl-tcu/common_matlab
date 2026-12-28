function TEST_PM_HLC_EXACT_LIGHT
% 有理数による厳密比較。一般恒等式の証明ではない。保存なし。
% 索角速度の軸方向成分を除いた物理状態で比較する。
for caseID=1:3
 A=sym([caseID;2;-1])/10; S=sym([1;caseID])/8;
 Q=[1-A.'*A;2*A]/(1+A.'*A); q=[2*S;S.'*S-1]/(1+S.'*S);
 I=sym(eye(3)); R=(Q(1)^2-Q(2:4).'*Q(2:4))*I+2*Q(2:4)*Q(2:4).'+2*Q(1)*hat(Q(2:4));
 b=R(:,3); O=sym([2;-3;caseID])/10; W0=sym([3;caseID;2])/10;
 w=cross(W0,q); W=cross(q,w);
 m=sym(7+caseID)/10; ml=sym(caseID+1)/20; L=sym(3+caseID)/2; g=sym(981)/100; J=sym([2;3;4])/100;
 z=sym([10,caseID,-2,3,-1])/2; z(1)=z(1)+g;
 r=reshape(sym(1:28)/100,4,7); vf=[z-[g,0,0,0,0]-r(3,3:7),sym(0)];
 h=[Q;O;sym((1:6)')/20;q;W]; pp=[m J.' g ml L 0 0];
 v=R*cross(O,sym([0;0;1])); cb=R*(cross(-cross(O,J.*O)./J,sym([0;0;1]))+cross(O,cross(O,sym([0;0;1]))));
 assert(isequal(q.'*W,sym(0))); assert(~isequal(q.'*b,sym(0)));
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
 Jxy=[h(8:9),h(11:12),al(1:2,1:4).*factorial(0:3)];
 passed=0;
 for k=1:6
  K=zeros(1,6); K(k)=1;
  out=Vs_SuspendedLoadxyDst([],h,r(:).',vf,pp,K,K,[0 0]);
  expected=r(1:2,k)-Jxy(:,k);
  for j=1:2, passed=passed+isequal(simplify(out(j)-expected(j)),sym(0)); end
 end
 Kx=sym(1:6)/10; Ky=sym(6:-1:1)/7;
 vs=Vs_SuspendedLoadxyDst([],h,r(:).',vf,pp,Kx,Ky,[0 0]);
 out=V2_alpha2_SuspendedLoadxyDst([],h,r(:).',vf,vs.',pp);
 expected=r(1:2,7)+vs(1:2).'-24*al(1:2,5);
 rhs=0; for j=1:2, rhs=rhs+isequal(simplify(out(j)-expected(j)),sym(0)); end
 fprintf('Case %d: Vs %d/12, Rhs %d/2\n',caseID,passed,rhs);
 assert(passed==12 && rhs==2,'Exact rational comparison failed');
end
end
function H=hat(v)
H=[0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];
end
