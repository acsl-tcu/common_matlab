function TEST_SYSTEM_GEOMETRY()
c = SYSTEM_GEOMETRY_CONFIG();
for L = [0 0.1 0.3 1 2 3]
    p = [1 2 3]; pL = p+[0 0 L];
    s = SYSTEM_GEOMETRY_SPHERES(p,pL,c);
    z = linspace(0,L,301).';
    P = p+[zeros(numel(z),2),z];
    Le = max(0,L-(c.DroneRadius+c.LoadRadius));
    if Le > 0
        assert(sum(s.PartID==2)==c.CableNumSpheres);
        assert(all(abs(s.Radius(s.PartID==2)-Le/(2*c.CableNumSpheres))<1e-12));
    else
        assert(~any(s.PartID==2));
    end
    covered = false(size(P,1),1);
    for j=1:numel(s.Radius)
        covered = covered | sum((P-s.Center(j,:)).^2,2)<=s.Radius(j)^2+1e-12;
    end
    assert(all(covered),'索の包含漏れ');
end
fprintf('包含サンプル試験成功。中心更新時間: %.3f ms\n',1000*timeit(@() SYSTEM_GEOMETRY_SPHERES([0 0 0],[0 0 -2],c)));
end
