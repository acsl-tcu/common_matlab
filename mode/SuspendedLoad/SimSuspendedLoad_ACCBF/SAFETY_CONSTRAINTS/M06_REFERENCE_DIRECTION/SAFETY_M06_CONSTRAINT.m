function [A,b,h,dh,C,d]=SAFETY_M06_CONSTRAINT(x,r,p,K,c,o,gamma)
% A*delta_r>=b。鉛直目標加速度だけを変更する場合の厳密な2階制約。
[~,y]=SYSTEM_MODEL(6,x,r,p,K);[h,dh,d]=SAFETY_GEOMETRY(y,c,o,CONFIG_M06_MEX());
[A3,~,~,~,C3]=SAFETY_M03_CONSTRAINT(x,p,c,o,gamma);
q=x(7:9);B=x(13:15);s=(p(1)+p(20))/(q(3)*(q'*B));
C=zeros(numel(h),28);C(:,11)=C3(:,1)*s;A=zeros(size(C));A(:,11)=A3(:,1)*s;
b=-SAFETY_CBF_SECOND_ORDER(h,dh,d,gamma);
end
function v=CONFIG_M06_MEX()
c=CONFIG_M06();v=c.UseMex;
end
