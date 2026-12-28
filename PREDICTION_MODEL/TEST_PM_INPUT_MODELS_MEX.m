function TEST_PM_INPUT_MODELS_MEX(p,K)
% 同一出力形式で比較。結果保存なし。
rng(36); modes=[1 2 3 5]; N=1000; E=zeros(N,4); A=E; B=E; T=E;
for i=1:N
 P=p(:);P([1 20 21])=P([1 20 21]).*(0.8+0.4*rand(3,1));G=K;G.F1=K.F1*(0.8+0.4*rand);
 q=[.5*randn(2,1);-1];q=q/norm(q);w=randn(3,1);w=w-q*(q'*w);x=[randn(6,1);q;w];b=-q;v=randn(3,1);v=v-b*(b'*v);r=zeros(4,7);r(3,1)=x(3)+P(21)*q(3);r(3,2)=x(6)+P(21)*w(3);
 for j=1:4
 m=modes(j);xx=x;u=randn(3,1);if m==1,u(3)=0;elseif m==2,u=-q*P(1)*P(9);elseif m==3,xx=[x;b;v];u=[P(1)*P(9);u];elseif m==5,u=[r(:);u];end
 [d,y]=matlab_model(m,xx,u,P,G);[e,z]=PM_INPUT_MODELS_MEX(m,xx,u,P,G.F1);E(i,j)=max(abs([d-e;y-z]));T(i,j)=y(28);
 t=tic;for k=1:20,[d,y]=matlab_model(m,xx,u,P,G);end;A(i,j)=toc(t)/20;
 t=tic;for k=1:20,[e,z]=PM_INPUT_MODELS_MEX(m,xx,u,P,G.F1);end;B(i,j)=toc(t)/20;
 end
end
disp(table(modes',max(E)',min(T)',median(A)'*1e6,median(B)'*1e6,max(A)'*1e6,max(B)'*1e6,'VariableNames',{'Mode','MaxError','MinTension','MATLAB_us','MEX_us','MATLAB_Max_us','MEX_Max_us'}));
end
function [d,z]=matlab_model(m,x,u,p,K)
if m==5,[d,y]=PM05_FORCE_INPUT(x,u(1:28),p,K,u(29:31));elseif m==3,[d,y]=PM_MODEL_RHS_ACCEL(3,x,u,p,K,[]);else,[d,y]=PM_DYNAMICS(m,x,u,p);end
z=[y.pQ;y.vQ;y.aQ;y.pL;y.vL;y.aL;y.q;y.dq;y.F;y.Tension];
end
