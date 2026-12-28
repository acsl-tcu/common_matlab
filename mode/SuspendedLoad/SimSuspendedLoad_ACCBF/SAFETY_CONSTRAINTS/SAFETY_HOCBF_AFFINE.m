function [A,b,psi]=SAFETY_HOCBF_AFFINE(H,C,lambda)
% H: 各行 h～h^(r)、最終列はゼロ入力時の値。C: 最終微分の入力係数。
% A*u>=b。psi は下位条件（入力を含まない）。
r=size(H,2)-1;lambda=lambda(:);if isscalar(lambda),lambda=repmat(lambda,r,1);end
assert(r>=1 && numel(lambda)==r && all(isfinite(lambda)&lambda>0));
assert(size(C,1)==size(H,1)&&all(isfinite(H(:)))&&all(isfinite(C(:))));
w=1;psi=zeros(size(H,1),r);psi(:,1)=H(:,1);
for k=1:r
 w=conv(w,[lambda(k),1]);
 if k<r,psi(:,k+1)=H(:,1:k+1)*w(:);end
end
A=C;b=-H*w(:);
end
