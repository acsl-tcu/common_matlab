function TEST_OBSTACLE_SENSOR()
% MATLAB と実 MEX の一致・時間比較（コンパイル後に実行）
rng(42); R=8;
for n=[100 1000 10000 100000 1000000]
 C=1000*rand(n,3); r=0.1+2*rand(n,1); P=1000*rand(100,3);
 id=OBSTACLE_SENSOR_MEX('init',C,r); cleanup=onCleanup(@() OBSTACLE_SENSOR_MEX('free',id));
 a=zeros(100,1); b=a;
 for j=1:100
 p=P(j,:); tic; q=find(sum((C-p).^2,2)<=(R+r).^2); a(j)=toc;
 tic; z=OBSTACLE_SENSOR_MEX('query',id,p,R); b(j)=toc; assert(isequal(q,z));
 end
 fprintf('%d 球 MATLAB %.4f ms / MEX %.4f ms\n',n,median(a)*1000,median(b)*1000); clear cleanup
end
end
