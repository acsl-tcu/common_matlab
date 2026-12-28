function TEST_PM_HLC_IDENTITIES
% 元の生成関数の水平行を直接比較する。保存なし。
parameter=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");parameter.set("loadmass",0.14);parameter.set("cableL",2);
p=parameter.get();agent.parameter=parameter;agent.plant=[];K=Controller_HL_Suspended_Load(0.025,agent);
rng(39); N=2000; E=zeros(N,7); C=zeros(N,2);
for i=1:N
 P=p(:);P([1 6 7 8 9 20 21])=P([1 6 7 8 9 20 21]).*(.8+.4*rand(7,1));G=K;G.dt=K.dt*(.8+.4*rand);G.F1=K.F1*(.8+.4*rand);G.F2=K.F2*(.8+.4*rand);G.F3=K.F3*(.8+.4*rand);
 q=[randn(2,1);-1];q=q/norm(q);w=.3*randn(3,1);w=w-q*(q'*w);
 e=[.5*randn(2,1);2*pi*rand-pi];c=cos(e/2);s=sin(e/2);Q=[c(1)*c(2)*c(3)+s(1)*s(2)*s(3);s(1)*c(2)*c(3)-c(1)*s(2)*s(3);c(1)*s(2)*c(3)+s(1)*c(2)*s(3);c(1)*c(2)*s(3)-s(1)*s(2)*c(3)];
 R=(Q(1)^2-Q(2:4)'*Q(2:4))*eye(3)+2*Q(2:4)*Q(2:4)'+2*Q(1)*hat(Q(2:4));b=R(:,3);om=.4*randn(3,1);v=R*cross(om,[0;0;1]);
 x=[randn(6,1);q;w;b;v];L=P(21);m=P(1);r=.05*randn(4,7);r(1:3,1)=x(1:3)+L*q+.01*randn(3,1);r(1:3,2)=x(4:6)+L*w+.01*randn(3,1);
 % 特異点近傍を除く比較試験。除外はモデルの追加制約ではない。
 if abs(q'*b)<.15 || abs(q(3))<.15 || abs(cos(e(2)))<.15,E(i,:)=NaN;C(i,:)=NaN;continue;end
 h=[Q;om;x(1:3)+L*q;x(4:6)+L*w;q;cross(q,w)]; pp=[P([1 6 7 8 9 20 21])',0,0]; rr=r(:)';
 vf=Vfd_SuspendedLoadxyDst([],G.dt,h,rr,G.F1);vs=Vs_SuspendedLoadxyDst([],h,rr,vf,pp,G.F2,G.F3,G.F4);uf=Uf_SuspendedLoadxyDst([],h,rr,vf,pp);B=Beta2_SuspendedLoadxyDst([],h,rr,vf,pp);a=V2_alpha2_SuspendedLoadxyDst([],h,rr,vf,vs',pp);
 [dx,y,I]=PM06_HLC_FINAL(x,r,P,G);f=I.f;alpha=(r(3,3)+vf(1)+P(9))/q(3);Pb=eye(3)-b*b';D=-alpha*f/(m*L)*(eye(3)-q*[0 0 1]/q(3))*(eye(3)-b*q'/(q'*b))*Pb;D=D(1:2,:);
 J=P(6:8);Gb=-R*hat([0;0;1])*diag(1./J);cb=R*(cross(-cross(om,J.*om)./J,[0;0;1])+cross(om,cross(om,[0;0;1])));
 % 既存生成式の係数・右辺を別々に照合。
 ar=D*(dx(16:18)-cb); tau=B\a;
 E(i,:)=[err(vf,PM04_HLC_VERTICAL([zeros(12,1);h(10);h(13)],rr,G)),err(uf(1),f),err(vs(1:2)',I.vs),err(B(1:2,:),D*Gb),err(a(1:2),ar),err(cb+Gb*tau,dx(16:18)),err(B(1:2,:)*tau,a(1:2))];C(i,:)=[rcond(B),y.Tension];
end
valid=all(isfinite(E),2);assert(any(valid));disp(array2table(max(E(valid,:),[],1),'VariableNames',{'Vertical','Thrust','VsXY','BetaXY','RhsXY','DirectionAcceleration','SolveResidual'}));fprintf('Compared %d / %d, min rcond %.6g, min tension %.6g\n',sum(valid),N,min(C(valid,1)),min(C(valid,2)));
end
function S=hat(v)
S=[0,-v(3),v(2);v(3),0,-v(1);-v(2),v(1),0];
end
function e=err(a,b)
e=max(abs(a(:)-b(:)))/(1+max(abs(a(:))));
end
