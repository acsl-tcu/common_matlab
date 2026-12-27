function TEST_OBSTACLES()
% MATLAB上で全7形状、球体数、頂点包含、座標変換、保存を確認する。
O=OBSTACLE_LOAD('all_shapes'); assert(O.NumObjects==7);
for j=1:O.NumObjects
 o=O.Objects(j); idx=O.Spheres.ObjectID==j;
 assert(nnz(idx)==o.NumSpheres); assert(o.Approximation.Certified);
 assert(max(abs(O.Spheres.Center(idx,:)-(o.LocalSphereCenters*o.Rotation'+o.Position)),[],'all')<1e-9);
 if isfield(o.Approximation,'LocalParts')
  for k=1:numel(o.SphereRadii)
   P=o.Approximation.LocalParts{k}; assert(all(vecnorm(P-o.LocalSphereCenters(k,:),2,2)<=o.SphereRadii(k)));
  end
 end
end
E=OBSTACLE_LOAD('no_obstacles'); assert(E.NumSpheres==0);
f=[tempname '.mat']; save(f,'O'); S=load(f); assert(isequaln(S.O,O)); delete(f);
figure; ax=axes; OBSTACLE_DRAW(ax,O,'both'); axis(ax,'equal'); view(ax,3);
disp('障害物テスト完了');
end
