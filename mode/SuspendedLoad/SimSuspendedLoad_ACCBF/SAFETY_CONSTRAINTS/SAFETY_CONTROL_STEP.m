function [r,info]=SAFETY_CONTROL_STEP(mode,z,r0,p,K,c,o,gamma,W,rawHLC,x4,pH)
% 全方式の基礎2階CBFを実HLCへ接続する試験用入口。
% 失敗時は空参照を返す。呼出側の安全動作は未設計。
% M04の高階状態は呼出側から供給。推力jetは仮定しない。
diagnostic=nargin>=11; if ~diagnostic,pH=p;end
r=[];r0=r0(:);t=tic;cfg=SAFETY_MODE_CONFIG(mode);gamma=cfg.Obstacle.Gamma;
info=struct('Accepted',false,'Status','initial','MinResidual',NaN,'Time',0,'QP',[],'Inverse',[]);
try
 raw=rawHLC(z,r0,p,K);[dz,y]=SYSTEM_MODEL(0,z,raw,p,K);
 [h,~,~,pair]=SAFETY_GEOMETRY(y,c,o);
 if cfg.Diagnostics.Enable,info.GeometryH=h;info.GeometryPair=pair;end
 if cfg.Obstacle.Enable && any(h<0),info.Status='overlap';info.Time=toc(t);return;end
 q=z(19:21);x=[z(1:3);z(7:9);q;cross(z(22:24),q)];
 switch mode
 case 0,x=z;u0=raw;
 case {1,2},u0=SAFETY_REF_TO_INPUT(mode,z,r0,p,K,rawHLC);
 case {3,6}
  [B,dB,ddB]=SYSTEM_MODEL_BODY_DIRECTION(z,dz);x=[x;B;dB];
  if mode==3,u0=[raw(1);ddB];else,u0=zeros(28,1);end
 case 4,x=x4(:);assert(numel(x)==14);u0=zeros(21,1);
 case 5,u0=[0;y.F-q*(q'*y.F)];
 otherwise,error('Unknown mode');
 end
 if isempty(W),W=ones(numel(u0),1);end
 [u,I]=SAFETY_MODEL_QP(mode,x,u0,r0,p,K,c,o,gamma,W);info.QP=I;
 if ~I.Accepted,info.Status=['qp_' I.Status];info.Time=toc(t);return;end
 if diagnostic && strcmp(I.Status,'nominal')
  rt=r0;
 elseif diagnostic && ismember(mode,[1 2 5])
  [rt,J]=SAFETY_TRACK_FORCE_REF(mode,u,r0,z,p,pH,K,rawHLC);info.Inverse=J;
  if ~J.Success,info.Status='tracking_conversion_failed';info.Time=toc(t);return;end
 elseif mode==4
  idx=reshape(1:28,4,7);idx=reshape(idx(1:3,:),[],1);rt=r0;rt(idx)=rt(idx)+u;
 elseif mode==6,rt=r0+u;
 else
  [rt,J]=SAFETY_INPUT_TO_REF(mode,u,r0,z,pH,K,rawHLC);info.Inverse=J;
  if ~J.Success,info.Status='inverse_rejected';info.Time=toc(t);return;end
 end
 actual=rawHLC(z,rt,p,K);[~,ya]=SYSTEM_MODEL(0,z,actual,p,K);
 [ha,dh,ddh]=SAFETY_GEOMETRY(ya,c,o);g=SAFETY_CBF_SECOND_ORDER(ha,dh,ddh,gamma);
 if ~cfg.Obstacle.Enable,ha=[];g=[];end
 g=[g(:);SAFETY_ANGLE_ROWS(0,z,actual,r0,p,K,cfg)];
 info.MinResidual=min([inf;g(:)]);
 if cfg.Diagnostics.Enable,info.ActualRows=g(:);info.ActualObstacleCount=numel(ha);end
 info.ActualConstraintResidual=struct('Obstacle',NaN,'BodyAngle',NaN,'CableAngle',NaN);
 no=numel(ha);j=no;
 if no>0,info.ActualConstraintResidual.Obstacle=min(g(1:no));end
 if cfg.BodyAngle.Enable,j=j+1;info.ActualConstraintResidual.BodyAngle=g(j);end
 if cfg.CableAngle.Enable,j=j+1;info.ActualConstraintResidual.CableAngle=g(j);end
 if any(~isfinite(g))||any(~isfinite(rt)),info.Status='nonfinite';info.Time=toc(t);return;end
 if any(ha<0)||any(g< -1e-8)
  if diagnostic,r=rt;info.Accepted=true;info.Status='applied_unverified';else,info.Status='actual_residual_rejected';end
  info.Time=toc(t);return;
 end
 r=rt;info.Accepted=true;info.Status='accepted';
catch ME
 info.Status='exception';info.Message=ME.message;
end
info.Time=toc(t);
end
