function TEST_SAFETY_PAIR_MEX()
% 結果は画面表示のみ。
rng(31);assert(exist('SAFETY_PAIR_MEX','file')==3,'Build MEX first');
err=zeros(1,3);
for k=1:100
 N=randi(8);M=randi(20);C=randn(N,3);V=randn(N,3);D=randn(N,3);R=rand(N,1);rd=randn(N,1);rdd=randn(N,1);O=randn(M,3);S=rand(M,1);
 [h,dh,ddh,pair]=SAFETY_PAIR_MEX(C,V,D,R,rd,rdd,O,S);
 [J,I]=ndgrid(1:N,1:M);J=J(:);I=I(:);e=C(J,:)-O(I,:);rr=R(J)+S(I);
 H=.5*(sum(e.^2,2)-rr.^2);Hd=sum(e.*V(J,:),2)-rr.*rd(J);Hdd=sum(V(J,:).^2+e.*D(J,:),2)-rd(J).^2-rr.*rdd(J);
 err=max(err,[max(abs(h-H)),max(abs(dh-Hd)),max(abs(ddh-Hdd))]);assert(isequal(pair,[J,I]));
end
disp(err);assert(all(err<1e-10));
end
