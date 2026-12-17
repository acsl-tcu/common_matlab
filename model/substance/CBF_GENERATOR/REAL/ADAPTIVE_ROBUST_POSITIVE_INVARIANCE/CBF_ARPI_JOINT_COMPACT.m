function [K,maxOmitted]=CBF_ARPI_JOINT_COMPACT(t,M)
% Exact-arithmetic redundant row certificate. Keeps the coordinate rows.
% For any retained row s, |r*z| <= |alpha|+|r-alpha*s|*box.
% Only a retained earlier row can serve as anchor. No inner approximation.
nr=size(t.base,1);N=double(t.N);box=t.hs(1:16,1);anchor=zeros(nr,16);keep=false(size(M,1),1);maxOmitted=0;
assert(size(M,1)==nr*N&&size(M,2)==16&&all(box>0));
for j=1:N
 idx=(j-1)*nr+(1:nr);R=M(idx,:);r=R.*box';s=anchor.*box';
 alpha=max(-1,min(1,sum(r.*s,2)./max(sum(s.^2,2),1e-300)));
 ub=min(sum(abs(r),2),abs(alpha)+sum(abs(r-alpha.*s),2));
 k=ub>1-1e-8;if j==1,k(1:16)=true;end
 if any(~k),maxOmitted=max(maxOmitted,max(ub(~k)));end
 anchor(k,:)=R(k,:);keep(idx)=k;
end
K=M(keep,:);assert(maxOmitted<=1-1e-8&&size(K,1)>=16);
end
