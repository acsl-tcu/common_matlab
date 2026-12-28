function TEST_SYSTEM_GEOMETRY()
% 設定を変更せず、包含・分割・微分を確認。保存なし。
c=SYSTEM_GEOMETRY_CONFIG();
for n=[1 2 5]
 c.CableNumSpheres=n;
 for L=unique([0 .01 .05 .1 .5 1 1.1 1.5 2 3 4 6 c.DroneRadius+c.LoadRadius+.1])
  p=[1 2 3]; q=[1 2 -3];q=q/norm(q);pL=p+L*q;
  s=SYSTEM_GEOMETRY_SPHERES(p,pL,c);delta=min(L,max(.05,.025*L));
  Le=L-c.DroneRadius-c.LoadRadius-2*delta;
  assert(norm(s.Center(end,:)-(pL-delta*q))<1e-12);
  assert(abs(s.Radius(end)-c.LoadRadius-delta)<1e-12);
  assert(norm(s.Center(end,:)-pL)+c.LoadRadius<=s.Radius(end)+1e-12);
  if Le>1e-12
   assert(sum(s.PartID==2)==n);assert(all(abs(s.Radius(s.PartID==2)-Le/(2*n))<1e-12));
  elseif Le< -1e-12, assert(~any(s.PartID==2)); end
  P=p+linspace(0,L,301)'*q; covered=false(size(P,1),1);
  for j=1:numel(s.Radius),covered=covered | sum((P-s.Center(j,:)).^2,2)<=s.Radius(j)^2+1e-12;end
  assert(all(covered),'索の包含漏れ');
  fprintf('L=%g N=%d delta=%g radius=%s\n',L,n,delta,mat2str(s.Radius',6));
 end
end
fprintf('包含試験成功。中心更新時間: %.3f ms\n',1000*timeit(@()SYSTEM_GEOMETRY_SPHERES([0 0 0],[0 0 -2],c)));
end
