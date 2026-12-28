function TEST_PM_HLC_MODELS_MEX
% 試験専用のパラメータ取得。結果保存なし。
parameter=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");parameter.set("loadmass",0.14);parameter.set("cableL",2);
p=parameter.get();agent.parameter=parameter;agent.plant=[];K=Controller_HL_Suspended_Load(0.025,agent);
rng(37);N=1000;E=zeros(N,2);A=E;B=E;T=E;
for i=1:N
 P=p(:);P([1 20 21])=P([1 20 21]).*(0.8+0.4*rand(3,1));G=K;G.F1=K.F1*(0.8+0.4*rand);G.F2=K.F2*(0.8+0.4*rand);G.F3=K.F3*(0.8+0.4*rand);G.dt=K.dt*(0.8+0.4*rand);k=[G.F1(:);G.F2(:);G.F3(:)];
 q=[.3*randn(2,1);-1];q=q/norm(q);w=.2*randn(3,1);w=w-q*(q'*w);b=-q+.15*randn(3,1);b=b/norm(b);v=.2*randn(3,1);v=v-b*(b'*v);x6=[randn(6,1);q;w;b;v];r=.02*randn(4,7);r(1:3,1)=x6(1:3)+P(21)*q;r(1:3,2)=x6(4:6)+P(21)*w;x4=.1*randn(14,1);x4(13:14)=r(3,1:2)';
 for j=1:2
 if j==1,m=4;x=x4;else,m=6;x=x6;end
 [d,y]=local_model(m,x,r,P,G);[e,z]=PM_HLC_MODELS_MEX(m,x,r,P,k,G.dt);E(i,j)=max(abs([d-e;y-z]));T(i,j)=y(28);
 t=tic;for l=1:10,[d,y]=local_model(m,x,r,P,G);end;A(i,j)=toc(t)/10;
 t=tic;for l=1:10,[e,z]=PM_HLC_MODELS_MEX(m,x,r,P,k,G.dt);end;B(i,j)=toc(t)/10;
 end
end
disp(table([4;6],max(E)',min(T)',median(A)'*1e6,median(B)'*1e6,max(A)'*1e6,max(B)'*1e6,'VariableNames',{'Mode','MaxError','MinTension','MATLAB_us','MEX_us','MATLAB_Max_us','MEX_Max_us'}));
end
function [d,z]=local_model(m,x,r,p,K)
if m==4,d=M04_HIERARCHICAL(x,r,K);y=PM04_OUTPUT(x,r,p,K);else,[d,y]=PM06_HLC_FINAL(x,r,p,K);end
z=[y.pQ;y.vQ;y.aQ;y.pL;y.vL;y.aL;y.q;y.dq;y.F;y.Tension];
end
