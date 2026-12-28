function TEST_PM_TRANSLATION_MEX(p)
% 実パラメータを呼び出し側から受け取る。結果保存なし。
p=p(:);assert(numel(p)==21);rng(35);N=2000;err=zeros(N,2);tm=err;tc=err;
for i=1:N
 q=randn(3,1);q=q/norm(q);w=randn(3,1);w=w-q*(q'*w);x=[randn(6,1);q;w];u=randn(3,1);
 for mode=1:2
 [a,y]=PM_DYNAMICS(mode,x,u,p);[b,z]=PM_TRANSLATION_MEX(mode,x,u,p);
 v=[y.pQ;y.vQ;y.aQ;y.pL;y.vL;y.aL;y.q;y.dq;y.F;y.Tension];err(i,mode)=max(abs([a-b;v-z]));
 t=tic;for k=1:20,[a,y]=PM_DYNAMICS(mode,x,u,p);end;tm(i,mode)=toc(t)/20;
 t=tic;for k=1:20,[b,z]=PM_TRANSLATION_MEX(mode,x,u,p);end;tc(i,mode)=toc(t)/20;
 end
end
 disp(table((1:2)',max(err)',median(tm)'*1e6,median(tc)'*1e6,max(tm)'*1e6,max(tc)'*1e6,'VariableNames',{'Mode','MaxError','MATLAB_us','MEX_us','MATLAB_Max_us','MEX_Max_us'}));
% 注意: MEXは数値ベクトル出力。構造体変換の時間は含まない。
end
