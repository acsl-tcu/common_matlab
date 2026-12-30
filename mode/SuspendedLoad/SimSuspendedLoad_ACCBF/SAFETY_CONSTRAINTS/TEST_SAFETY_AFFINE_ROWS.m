function TEST_SAFETY_AFFINE_ROWS()
assert(exist('SAFETY_AFFINE_ROWS_MEX','file')==3,'Build MEX first');
rng(31);err=0;
for n=[0 1 15 100]
 for m=[3 4 21 28]
 h=randn(n,1);dh=randn(n,1);C=randn(n,m);d=randn(n,1);
 [A,b]=SAFETY_AFFINE_ROWS(h,dh,C,d,2,false);[B,c]=SAFETY_AFFINE_ROWS(h,dh,C,d,2,true);
 err=max([err;abs(A(:)-B(:));abs(b-c)]);
 end
end
fprintf('Affine row maximum error: %.3g\n',err);assert(err<1e-10);
end
