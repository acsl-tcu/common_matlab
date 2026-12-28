function y=PM04_HLC_OUTPUT(x,r,p,K)
% HLC生成式と同じ鉛直仮想入力列で平坦出力を復元する比較候補。
% 高階成分は実時間微分とは限らないため、物理的等価性は未保証。
X=reshape(x(1:12),2,6);R=reshape(r,4,7);v=PM04_HLC_VERTICAL(x,r,K);
pl=[X(:,1);x(13)];vl=[X(:,2);x(14)];al=[X(:,3);R(3,3)+v(1)];g=[0;0;-p(9)];
s=g-al;sd=-[X(:,4);R(3,4)+v(2)];sdd=-[X(:,5);R(3,5)+v(3)];n=norm(s);assert(n>0,'索方向特異点');
q=s/n;nd=q'*sd;w=(sd-q*nd)/n;ndd=w'*sd+q'*sdd;b=(sdd-q*ndd-2*w*nd)/n;
a=al-p(21)*b;T=p(20)*n;F=p(1)*(a-g)-T*q;
y=struct('pQ',pl-p(21)*q,'vQ',vl-p(21)*w,'aQ',a,'pL',pl,'vL',vl,'aL',al,'q',q,'dq',w,'F',F,'Tension',T);
end
