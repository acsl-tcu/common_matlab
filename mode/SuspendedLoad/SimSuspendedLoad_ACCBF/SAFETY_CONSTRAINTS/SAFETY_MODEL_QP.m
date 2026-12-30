function [u,info]=SAFETY_MODEL_QP(mode,x,u0,r,p,K,c,o,gamma,W,lb,ub)
% 全7方式の基礎2階制約を共通QPに接続。入力座標は方式ごとに異なる。
% M00/01/02/03:絶対入力、M05:[鉛直加速度補正;接平面力]。
% M04:xyz21参照補正、M06:28参照補正（2階では鉛直のみ有効）。
if nargin<11,lb=[];end
if nargin<12,ub=[];end
res=[];r=r(:);cfg=SAFETY_MODE_CONFIG(mode);gamma=cfg.Obstacle.Gamma;
A=zeros(0,numel(u0));b=zeros(0,1);
if cfg.Obstacle.Enable && ~isempty(o.Radius)
switch mode
 case 0,[A,b]=SAFETY_M00_CONSTRAINT(x,p,c,o,gamma);
 case 1,[A,b]=SAFETY_M01_CONSTRAINT(x,p,c,o,gamma);
 case 2,[A,b]=SAFETY_M02_CONSTRAINT(x,p,c,o,gamma);
 case 3,[A,b]=SAFETY_M03_CONSTRAINT(x,p,c,o,gamma);
 case 4
  [A,b,idx]=SAFETY_M04_CONSTRAINT(x,r,p,K,c,o,gamma);
  res=@(d)SAFETY_M04_RESIDUAL(x,apply(d),p,K,c,o,gamma);
 case 5,[A,b]=SAFETY_M05_CONSTRAINT(x,r,p,K,c,o,gamma);
 case 6,[A,b]=SAFETY_M06_CONSTRAINT(x,r,p,K,c,o,gamma);
 otherwise,error('Unknown mode');
end
end
nObs=size(A,1);
if cfg.BodyAngle.Enable || cfg.CableAngle.Enable
 v=SAFETY_ANGLE_ROWS(mode,x,u0,r,p,K,cfg);D=zeros(numel(v),numel(u0));
 for j=1:numel(u0)
  e=zeros(numel(u0),1);e(j)=1;
  if mode==4 || mode==6
   e=e*1e-5;D(:,j)=(SAFETY_ANGLE_ROWS(mode,x,u0+e,r,p,K,cfg)-SAFETY_ANGLE_ROWS(mode,x,u0-e,r,p,K,cfg))/(2e-5);
  else
   D(:,j)=SAFETY_ANGLE_ROWS(mode,x,u0+e,r,p,K,cfg)-v;
  end
 end
 A=[A;D];b=[b;D*u0-v];oldres=res;oldA=A(1:end-numel(v),:);oldb=b(1:end-numel(v));
 res=@combined;
end
[u,info]=SAFETY_QP(A,b,u0,W,lb,ub,res);
% 制約群ごとの公称・QP解の残差を記録する。
nBody=0;
if cfg.BodyAngle.Enable
 nBody=1;if ismember(mode,[1 2 4 5]),nBody=8;end
end
if cfg.Diagnostics.Enable
 info.ConstraintDiagnostics=SAFETY_CONSTRAINT_DIAGNOSTICS(A,b,u0,u,nObs,nBody,cfg,info.Status);
 D=info.ConstraintDiagnostics;D.Label=cell(size(A,1),1);
 [~,~,part]=SYSTEM_GEOMETRY_LAYOUT(p(21),c);
 [J,O]=ndgrid(1:numel(part),1:numel(o.Radius));
 parts={'UAV','Cable','Load'};
 for ii=1:nObs
  D.Label{ii}=sprintf('Obstacle sphere=%d part=%s vehicleSphere=%d',O(ii),parts{part(J(ii))},J(ii));
 end
 for ii=1:nBody
  if nBody==8,D.Label{nObs+ii}=sprintf('BodyAngle force-cone face=%d azimuth=%g deg',ii,(ii-1)*45);
  else,D.Label{nObs+ii}='BodyAngle state CBF';end
 end
 for ii=nObs+nBody+1:size(A,1),D.Label{ii}='CableAngle state CBF';end
 info.ConstraintDiagnostics=D;
end
 function v=combined(d)
 if isempty(oldres),v=oldA*d-oldb;else,v=oldres(d);end
 v=[v;SAFETY_ANGLE_ROWS(mode,x,d,r,p,K,cfg)];
 end
 function rt=apply(d)
 rt=r;rt(idx)=rt(idx)+d;
 end
end
