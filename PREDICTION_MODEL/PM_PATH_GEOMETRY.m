function S=PM_PATH_GEOMETRY(Y,c)
% 既存の保護球定義を全予測点に適用する。
S=cell(1,numel(Y.t));
for i=1:numel(Y.t),S{i}=SYSTEM_GEOMETRY_SPHERES(Y.pQ(:,i),Y.pL(:,i),c);end
end
