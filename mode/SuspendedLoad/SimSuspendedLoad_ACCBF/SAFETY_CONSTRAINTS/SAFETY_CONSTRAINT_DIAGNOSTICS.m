function D=SAFETY_CONSTRAINT_DIAGNOSTICS(A,b,u0,u,nObs,nBody,cfg,status)
% 残差は A*u-b。異なる制約群の値は単位が異なるため直接比較しない。
n=size(A,1);groups={1:nObs,nObs+(1:nBody),(nObs+nBody+1):n};
names={'Obstacle','BodyAngle','CableAngle'};
D=struct();D.Status=status;D.HasSolution=~isempty(u);
D.A=A;D.b=b(:);D.Nominal=A*u0(:)-b(:);D.QP=nan(n,1);
if ~isempty(u),D.QP=A*u(:)-b(:);end
D.RowNorm=sqrt(sum(A.^2,2));D.Groups=groups;D.Tolerance=cfg.Diagnostics.Tolerance;
for k=1:3
 idx=groups{k};name=names{k};v=A(idx,:)*u0-b(idx);
 g=struct('Enabled',cfg.(name).Enable,'Rows',numel(idx),'NominalMin',NaN,'QPMin',NaN,'Violated',0,'Binding',0);
 if ~isempty(v),g.NominalMin=min(v);g.Violated=nnz(v < -cfg.Diagnostics.Tolerance);end
 if ~isempty(u)&&~isempty(idx)
  w=A(idx,:)*u-b(idx);g.QPMin=min(w);g.Binding=nnz(abs(w)<=cfg.Diagnostics.Tolerance);
 end
 D.(name)=g;
end
end
