function TEST_PM_FULL_MODEL_MEX
% 元の生成力学と同一出力で比較。結果保存なし。
parameter=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");parameter.set("loadmass",0.14);parameter.set("cableL",2);p=parameter.get();rng(38);N=2000;E=zeros(N,1);A=E;B=E;
for i=1:N
 P=p(:);idx=[1 6 7 8 9 20 21];P(idx)=P(idx).*(0.8+0.4*rand(numel(idx),1));
 x=randn(24,1);x(4:6)=[randn;1.2*(2*rand-1);randn];q=[randn(2,1);-1];q=q/norm(q);w=randn(3,1);w=w-q*(q'*w);x(19:21)=q;x(22:24)=w;x(13:15)=x(1:3)+P(21)*q;x(16:18)=x(7:9)+P(21)*cross(w,q);u=[(P(1)+P(20))*P(9);randn(3,1)];
 [d,y]=local_model(x,u,P);[e,z]=PM_FULL_MODEL_MEX(x,u,P);E(i)=max(abs([d-e;y-z]));
 t=tic;for j=1:20,[d,y]=local_model(x,u,P);end;A(i)=toc(t)/20;
 t=tic;for j=1:20,[e,z]=PM_FULL_MODEL_MEX(x,u,P);end;B(i)=toc(t)/20;
end
disp(table(0,max(E),median(A)*1e6,median(B)*1e6,max(A)*1e6,max(B)*1e6,'VariableNames',{'Mode','MaxError','MATLAB_us','MEX_us','MATLAB_Max_us','MEX_Max_us'}));
end
function [d,z]=local_model(x,u,p)
[d,y]=PM_FULL(x,u,p);z=[y.pQ;y.vQ;y.aQ;y.pL;y.vL;y.aL;y.q;y.dq];
end
