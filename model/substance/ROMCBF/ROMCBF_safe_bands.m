function bands=ROMCBF_safe_bands(theta,O,n,ceiling,V,margin)
% K0の候補: 全ての鉛直分離区間。上方向のみの固定回避ではない。
assert(n>=0&&n<=64&&isfinite(ceiling)&&V>0&&margin>=0);
floorZ=max(theta(15),theta(17))+margin;
blocked=zeros(n,2);
for i=1:n
    rz=norm(O(10:12,i));z=O(3,i);
    blocked(i,:)=[z-rz-theta(6)-max(theta(16),theta(17))-margin, ...
        z+rz+max(theta(15),theta(17))+margin];
end
blocked=sortrows(blocked,1);bands=zeros(3,0);
for i=1:n
    if blocked(i,2)<=floorZ,continue,end
    if blocked(i,1)>floorZ,bands(:,end+1)=[floorZ;min(ceiling,blocked(i,1));V];end %#ok<AGROW>
    floorZ=max(floorZ,blocked(i,2));
end
bands(:,end+1)=[floorZ;ceiling;V];
bands=bands(:,bands(2,:)>bands(1,:));
end
