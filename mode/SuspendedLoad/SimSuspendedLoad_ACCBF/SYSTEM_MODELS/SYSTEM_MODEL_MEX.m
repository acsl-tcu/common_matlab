function [dx,y]=SYSTEM_MODEL_MEX(mode,x,u,p,K)
% 共通構造体出力。
if nargin<5,K=[];end
[dx,z]=SYSTEM_MODEL_MEX_NUMERIC(mode,x,u,p,K);
y=struct('pQ',z(1:3),'vQ',z(4:6),'aQ',z(7:9),'pL',z(10:12),'vL',z(13:15),'aL',z(16:18),'q',z(19:21),'dq',z(22:24),'F',z(25:27),'Tension',z(28));
end
