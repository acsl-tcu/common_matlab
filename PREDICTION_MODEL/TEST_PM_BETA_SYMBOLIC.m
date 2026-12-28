function TEST_PM_BETA_SYMBOLIC
% 元のBeta2水平行の厳密な記号比較。結果保存なし。
% Symbolic Math Toolboxが必要。数値代入による証明ではない。
a = sym('a','real');
c = sym('c','real');
d = sym('d','real');
s = sym('s','real');
t = sym('t','real');
m = sym('m','real');
ml = sym('ml','real');
L = sym('L','real');
g = sym('g','real');
jx = sym('jx','real');
jy = sym('jy','real');
jz = sym('jz','real');
az = sym('az','real');
V = sym('V','real');
o1 = sym('o1','real');
o2 = sym('o2','real');
o3 = sym('o3','real');
% 単位四元数・単位索方向の有理座標（各球面の一点を除く）。
k=1+a^2+c^2+d^2;
Q=[1-a^2-c^2-d^2;2*a;2*c;2*d]/k;
q=[2*s;2*t;s^2+t^2-1]/(1+s^2+t^2);
R=(Q(1)^2-Q(2:4).'*Q(2:4))*sym(eye(3))+2*Q(2:4)*Q(2:4).'+2*Q(1)*hat(Q(2:4));
b=R(:,3); O=[o1;o2;o3]; w=cross(O,q);
h=[Q;sym(zeros(9,1));q;O]; r=sym(zeros(1,28));r(11)=az;
pp=[m jx jy jz g ml L 0 0]; vf=[V sym(zeros(1,5))];
B=Beta2_SuspendedLoadxyDst([],h,r,vf,pp);
alpha=(az+V+g)/q(3); f=((m+ml)*alpha+m*L*(w.'*w))/(q.'*b);
I=sym(eye(3)); D=-alpha*f/(m*L)*(I-q*[0 0 1]/q(3))*(I-b*q.'/(q.'*b))*(I-b*b.');
G=-R*hat(sym([0;0;1]))*diag(1./[jx jy jz]); C=D*G;
passed=false(2,3);
for i=1:2
 for j=1:3
  fprintf('BetaXY(%d,%d): ',i,j);
  z=simplifyFraction(B(i,j)-C(i,j)); [n,~]=numden(z); n=expand(n);
  if isequal(n,sym(0)), passed(i,j)=true; fprintf('EXACT ZERO\n'); else, fprintf('NOT PROVED\n'); end
 end
end
fprintf('Exact identities: %d / 6\n',nnz(passed));
assert(all(passed(:)),'Not all identities proved');
end
function S=hat(v)
S=[0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];
end
