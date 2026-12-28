function y=SYSTEM_MODEL_HIERARCHICAL_OUTPUT(x,r,p,K)
% 平坦出力から機体・索・吊荷を復元。張力正の領域を対象とする。
X=reshape(x(1:12),2,6); R=reshape(r,4,7); e=R(3,1:2)'-x(13:14);
A=[0 1;-K.F1]; az=R(3,3)+K.F1*e; jz=R(3,4)+K.F1*A*e; sz=R(3,5)+K.F1*A*A*e;
pl=[X(:,1);x(13)];vl=[X(:,2);x(14)];al=[X(:,3);az]; g=[0;0;-p(9)];
s=g-al; sd=-[X(:,4);jz]; sdd=-[X(:,5);sz]; n=norm(s); assert(n>0,'索方向特異点');
q=s/n; nd=q'*sd; w=(sd-q*nd)/n; ndd=w'*sd+q'*sdd; b=(sdd-q*ndd-2*w*nd)/n;
a=al-p(21)*b; T=p(20)*n; F=p(1)*(a-g)-T*q;
y=struct('pQ',pl-p(21)*q,'vQ',vl-p(21)*w,'aQ',a,'pL',pl,'vL',vl,'aL',al,'q',q,'dq',w,'F',F,'Tension',T);
end
