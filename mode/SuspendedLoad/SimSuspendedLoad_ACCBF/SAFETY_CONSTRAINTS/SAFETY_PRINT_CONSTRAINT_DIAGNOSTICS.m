function SAFETY_PRINT_CONSTRAINT_DIAGNOSTICS(mode,I,ids,cfg)
if nargin<3,ids=[];end
if nargin<4,cfg=SAFETY_MODE_CONFIG(mode);end
detail=isfield(cfg.Diagnostics,'Detail')&&cfg.Diagnostics.Detail;
% 介入中・違反中・失敗時のみ毎周期表示。NaNは未評価。
if ~isfield(I,'QP')||isempty(I.QP)||~isfield(I.QP,'ConstraintDiagnostics')
 if ~I.Accepted,fprintf('[M%02d] %s (constraint rows unavailable)\n',mode,I.Status);end
 if detail && isfield(I,'GeometryH')
  for j=find(I.GeometryH(:)<0).'
   k=I.GeometryPair(j,2);if numel(ids)>=k,k=ids(k);end
   fprintf('  OVERLAP obstacleSphere=%d vehicleSphere=%d h=%+.9g\n',k,I.GeometryPair(j,1),I.GeometryH(j));
  end
 end
 return
end
D=I.QP.ConstraintDiagnostics;names={'Obstacle','BodyAngle','CableAngle'};
active=~I.Accepted||strcmp(I.Status,'applied_unverified');
for k=1:3
 g=D.(names{k});active=active||g.Violated>0||g.Binding>0;
end
if ~active,return;end
fprintf('[M%02d] QP=%s HLC=%s\n',mode,D.Status,I.Status);
for k=1:3
 name=names{k};g=D.(name);a=NaN;
 if isfield(I,'ActualConstraintResidual'),a=I.ActualConstraintResidual.(name);end
 fprintf('  %s ON=%d rows=%d nominal=%+.6g qp=%+.6g actual=%+.6g violated=%d binding=%d\n',name,g.Enabled,g.Rows,g.NominalMin,g.QPMin,a,g.Violated,g.Binding);
end
if ~detail,return;end
fprintf('  solver exitflag=%g (NaN: not solved)\n',I.QP.ExitFlag);
for j=1:numel(D.b)
 label=D.Label{j};a=NaN;h=NaN;
 if j<=D.Obstacle.Rows && isfield(I,'GeometryPair') && size(I.GeometryPair,1)>=j
  k=I.GeometryPair(j,2);if numel(ids)>=k,label=sprintf('%s globalSphere=%d',label,ids(k));end
  h=I.GeometryH(j);
 end
 if isfield(I,'ActualRows')
  if j<=D.Obstacle.Rows && I.ActualObstacleCount==D.Obstacle.Rows,a=I.ActualRows(j);
  elseif j>D.Obstacle.Rows+D.BodyAngle.Rows && cfg.CableAngle.Enable,a=I.ActualRows(end);
  elseif j>D.Obstacle.Rows && D.BodyAngle.Rows==1 && mode==0,a=I.ActualRows(I.ActualObstacleCount+1);end
 end
 fprintf('  row=%d %s h=%+.9g nominal=%+.9g qp=%+.9g actual=%+.9g normA=%.9g b=%+.9g A=[',j,label,h,D.Nominal(j),D.QP(j),a,D.RowNorm(j),D.b(j));
 fprintf(' %+.9g',D.A(j,:));fprintf(' ]\n');
end
if cfg.BodyAngle.Enable && isfield(I,'ActualRows') && mode~=0
 fprintf('  Actual body state CBF (not force-cone face residual)=%+.9g\n',I.ActualRows(I.ActualObstacleCount+1));
end

end
