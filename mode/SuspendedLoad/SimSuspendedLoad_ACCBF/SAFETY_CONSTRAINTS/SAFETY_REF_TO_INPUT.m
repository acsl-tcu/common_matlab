function [u,y]=SAFETY_REF_TO_INPUT(mode,z,r,p,K,rawHLC)
% rawHLC(z,r,p,K) は飽和前の既存HLC計算を返す関数ハンドル。
% 状態 z は M00 の24成分。M04/M06 は目標値を直接使用。
r=r(:); if ismember(mode,[4 6]),u=r;y=[];return;end
raw=rawHLC(z,r,p,K); [dx,y]=SYSTEM_MODEL(0,z,raw,p,K);
switch mode
 case 0,u=raw;
 case 1,u=y.aQ;
 case 2,u=y.F;
 case 3,[~,~,ddb]=SYSTEM_MODEL_BODY_DIRECTION(z,dx);u=[raw(1);ddb];
 case 5,u=struct('ref',r,'Fperp',y.F-y.q*(y.q'*y.F));
 otherwise,error('モデル番号不正');
end
end
