function [C,R,info] = OBSTACLE_SPHERE_APPROX(o)
% 外接凸多面体を平面で分割し、各部分の全頂点を包含する。
% 保守性指標は支持関数差の方向サンプル最大値（最適化用、認証値ではない）。
% 包含性はサンプルではなく凸包と分割の性質で保証する。
if strcmpi(o.Type,'Sphere')
 C=[0 0 0]; R=o.Radius; info=struct('Certified',true,'SampledExcess',0,'ExcessUpperBound',0,'Method','exact sphere'); return
end
V=OBSTACLE_GEOMETRY(o,true); scale=max(1,max(abs(V(:)))); tol=1e-10*scale;
% 方向サンプル：球面上のほぼ均一な方向と座標軸。
k=(0:191)'; z=1-2*(k+.5)/192; t=k*pi*(3-sqrt(5)); D=[sqrt(1-z.^2).*cos(t),sqrt(1-z.^2).*sin(t),z;eye(3);-eye(3)];
h=support(o,D); parts={V}; [C,R]=ball(V,tol);
for step=2:o.NumSpheres
 best=inf; chosen=[];
 for j=1:numel(parts)
  P=parts{j}; [~,~,U]=svd(P-mean(P,1),0); dirs=[eye(3);U'];
  for a=1:size(dirs,1)
   d=dirs(a,:); v=P*d'; lo=min(v); hi=max(v);
   if hi-lo<=4*tol, continue; end
   for f=[.25 .4 .5 .6 .75]
    [A,B]=split(P,d,lo+f*(hi-lo),tol);
    if isempty(A)||isempty(B), continue; end
    [ca,ra]=ball(A,tol); [cb,rb]=ball(B,tol);
    cc=[C(1:j-1,:);ca;cb;C(j+1:end,:)]; rr=[R(1:j-1);ra;rb;R(j+1:end)];
    % 最大余剰を優先、同程度なら球体体積の総和を低減。
    score=max(max(D*cc'+rr',[],2)-h)+1e-6*sum(rr.^3)/scale^2;
    if score<best, best=score; chosen={j,A,B,cc,rr}; end
   end
  end
 end
 assert(~isempty(chosen),'指定球体数への分割ができません');
 j=chosen{1}; parts=[parts(1:j-1),chosen(2:3),parts(j+1:end)]; C=chosen{4}; R=chosen{5};
end
% 最終半径は各部分の全頂点から再計算（丸め余裕を加算）。
for j=1:numel(parts), R(j)=max(sqrt(sum((parts{j}-C(j,:)).^2,2)))+tol; end
sample=max(max(D*C'+R',[],2)-h);
% 任意の実形状上の点を使う三角不等式による安全側の余剰上界。
W=OBSTACLE_GEOMETRY(o,false); upper=0;
for j=1:numel(R), upper=max(upper,R(j)+min(sqrt(sum((W-C(j,:)).^2,2)))); end
info=struct('Certified',true,'SampledExcess',max(0,sample),'ExcessUpperBound',upper,'Method','outer convex partition','LocalParts',{parts});
end
function [c,r]=ball(P,tol)
% 中心候補を改善し、半径は必ず全頂点から決定する。
c=(min(P)+max(P))/2; r=max(sqrt(sum((P-c).^2,2)));
% 最遠点への反復移動。最小球の厳密最適性は要求しない。
q=mean(P,1); for k=1:40
 [~,i]=max(sum((P-q).^2,2)); q=q+(P(i,:)-q)/(k+1);
end
s=max(sqrt(sum((P-q).^2,2))); if s<r, c=q; r=s; end
r=r+tol;
end
function [A,B]=split(P,d,b,tol)
% 凸包の辺と切断平面の交点を追加。両側の和集合は元の凸包。
s=P*d'-b; A=P(s<=0,:); B=P(s>=0,:);
F=convhulln(P); E=unique(sort([F(:,[1 2]);F(:,[2 3]);F(:,[3 1])],2),'rows');
for k=1:size(E,1)
 i=E(k,1); j=E(k,2);
 if (s(i)<0 && s(j)>0)||(s(i)>0 && s(j)<0)
  q=P(i,:)+(P(j,:)-P(i,:))*(s(i)/(s(i)-s(j))); A(end+1,:)=q; B(end+1,:)=q;
 end
end
A=trim(A,tol); B=trim(B,tol);
end
function P=trim(P,tol)
P=unique(P,'rows'); if size(P,1)<4 || rank(P-P(1,:),tol)<3, P=[]; return; end
F=convhulln(P); P=P(unique(F(:)),:);
end
function h=support(o,D)
% 実形状の支持関数（ローカル座標）。
switch lower(o.Type)
 case 'cylinder', h=o.Radius*hypot(D(:,1),D(:,2))+o.Height/2*abs(D(:,3));
 case 'cone', h=max(o.Radius*hypot(D(:,1),D(:,2)),o.Height*D(:,3));
 case 'ellipsoid', h=sqrt(sum((D.*o.SemiAxes).^2,2));
 otherwise, V=OBSTACLE_GEOMETRY(o,false); h=max(D*V',[],2);
end
end
