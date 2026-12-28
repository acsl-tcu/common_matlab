function TEST_M01_FAST_ATTITUDE(action,varargin)
% M01専用診断。on/offで有効化。制御値は変更しない。保存なし。
persistent enabled reported
if nargin==0,action='on';end
switch action
 case 'on',enabled=true;reported=false;disp('M01 diagnostic enabled');return
 case 'off',enabled=false;return
 case 'observe'
  if isempty(enabled)||~enabled||reported,return;end
 otherwise,error('Unknown action');
end
[x,p,c,o,gamma,A,b]=deal(varargin{:});
% 公称入力はこの入口にないため、等速飛行の加速度ゼロを診断基準とする。
u0=zeros(3,1);[~,Q]=SAFETY_QP(A,b,u0,ones(3,1));
if Q.Accepted,return;end
reported=true;
fprintf('\n=== M01 FAST ATTITUDE DIAGNOSTIC ===\n');
fprintf('pQ=%s vQ=%s q=%s gamma=%g\n',mat2str(x(1:3)',8),mat2str(x(4:6)',8),mat2str(x(7:9)',8),gamma);
[~,y]=SYSTEM_MODEL(1,x,u0,p);s=SYSTEM_GEOMETRY_SPHERES(y.pQ,y.pL,c);
[~,~,~,pair]=SAFETY_GEOMETRY(y,c,o);J=pair(:,1);I=pair(:,2);
q=x(7:9);w=x(10:12);L=p(21);g=[0;0;-p(9)];P=eye(3)-q*q';
lam=(s.Center(J,:)-y.pQ(:).')*q/L;e=s.Center(J,:)-o.Center(I,:);
rr=s.Radius(J)+reshape(o.Radius(I),[],1);V=y.vQ(:).'+lam.*(L*w).';
h0=.5*(sum(e.^2,2)-rr.^2);dh0=sum(e.*V,2);
C0=e-lam.*(e*P);d0=sum(V.^2,2)+sum(e.*(lam.*(P*g-L*(w'*w)*q).'),2);
% 論文式(6)をz反転座標で独立評価。索角の特異点は診断対象外。
S=diag([1 1 -1]);n=S*q;nd=S*w;ax=asin(max(-1,min(1,n(2))));ay=atan2(n(1),n(3));
sx=sin(ax);cx=cos(ax);sy=sin(ay);cy=cos(ay);
if abs(cx)>1e-8 && n(3)>0
 Jx=[-sx*sy;cx;-sx*cy];Jy=[cx*cy;0;-cx*sy];
 rates=[Jx Jy]\nd;vx=rates(1);vy=rates(2);
 E=0;
 for u=[zeros(3,1),eye(3)]
  a=S*u; axdd=(sx*sy*a(1)-cx*a(2)+sx*cy*a(3)-p(9)*sx*cy)/L-vy^2*sx*cx;
  aydd=(-cy*a(1)+sy*a(3)-p(9)*sy)/(L*cx)+2*vx*vy*tan(ax);
  ndd=Jx*axdd+Jy*aydd-n*vx^2+2*[-sx*cy;0;sx*sy]*vx*vy+[-cx*sy;0;-cx*cy]*vy^2;
  E=max(E,norm(S*ndd-(-q*(w'*w)+P*(g-u)/L),inf));
 end
 fprintf('paper eq6 vs M01 qdd error=%.12g\n',E);
else,disp('paper angle chart unavailable');end
for k=unique([gamma 1 2])
 [AA,bb,h,dh,C,d]=SAFETY_AFFINE_SECOND_ORDER(1,x,p,c,o,k);
 W=h0./(1+dh0.^2);B=W.*C0;rhs=-W.*d0-(atan(dh0)+pi/2).*(dh0+k*h0);
 fprintf('gamma=%g errors h/dh/C/d/A/b=%s\n',k,mat2str([norm(h-h0,inf),norm(dh-dh0,inf),norm(C-C0,inf),norm(d-d0,inf),norm(AA-B,inf),norm(bb-rhs,inf)],5));
 [u,Q]=SAFETY_QP(AA,bb,u0,ones(3,1));fprintf('ideal instantaneous acceleration: %s exit=%g\n',Q.Status,Q.ExitFlag);
 if ~isempty(u),disp(u');end
 phase(AA,bb,'ideal 3D');
 % 比較用の鉛直推力方向固定モデル（実姿勢ではなく鉛直基準）。
 % M01の加速度自由度を鉛直1成分に限定した場合の差を表示。
 phase(AA(:,3),bb,'vertical-only acceleration');
 v=-bb;an=vecnorm(AA,2,2);[~,ord]=sort(v);rows=unique([ord(1:min(12,numel(ord)));find(an<=1e-12 & v< -1e-8)],'stable');
 disp(table(J(rows),I(rows),h(rows),dh(rows),an(rows),v(rows),AA(rows,1),AA(rows,2),AA(rows,3),bb(rows),'VariableNames',{'SystemSphere','LocalObstacleSphere','h','dh','Anorm','ZeroAccelResidual','Ax','Ay','Az','b'}));
end
fprintf('=== END M01 FAST ATTITUDE DIAGNOSTIC ===\n');
end
function phase(A,b,label)
s=max([vecnorm(A,2,2),abs(b),ones(size(b))],[],2);n=size(A,2);
[z,~,ef]=linprog([zeros(n,1);1],[-A./s,-ones(size(b))],-b./s,[],[],[-inf(n,1);0],[],optimoptions('linprog','Display','none'));
fprintf('%s Phase-I exit=%g',label,ef);if ~isempty(z),fprintf(' slack=%.12g residual=%.12g',z(end),min(A*z(1:n)-b));end;fprintf('\n');
end
