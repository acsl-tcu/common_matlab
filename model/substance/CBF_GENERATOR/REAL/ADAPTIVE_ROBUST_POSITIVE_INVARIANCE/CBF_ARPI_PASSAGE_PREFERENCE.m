function [des,guideRow]=CBF_ARPI_PASSAGE_PREFERENCE(p,v,a,Y,D,c,Q)
%#codegen
% Geometry-based passage preference. No safety authority: every resulting
% schedule and applied input is independently certified by unchanged STEP.
% Local nominal direction, not a fixed horizontal/vertical detour direction.
ref=Y(1:3);vel=Y(5:7);acc=Y(9:11);jerk=Y(13:15);lambda=.65;
target=vel+lambda/3*(ref-p);guideRow=0;J=.98*D.Jmax;
if norm(vel)>.05
 e=vel/norm(vel);
else
 e=(ref-p)/max(norm(ref-p),1e-15);
end
bestRear=Inf;bestD=zeros(3,1);bestLat=0;bestFront=0;
if size(c,2)>0 && (norm(vel)>.05 || norm(ref-p)>=.1)
 [~,k]=min(abs(e));q=zeros(3,1);q(k)=1;
 d0=q-e*e(k);d0=d0/max(norm(d0),1e-15);
 d1=cross(e,d0);d1=d1/max(norm(d1),1e-15);
 dirs=zeros(3,16);
 for j=1:16,ang=(j-1)*pi/8;dirs(:,j)=cos(ang)*d0+sin(ang)*d1;end
 for i=1:size(c,2)
  A=Q(:,:,i);ci=c(:,i);front=-support(-e,ci,A,D)-e'*p;rear=support(e,ci,A,D)-e'*p;
  if rear<=0 || (e'*(ref-p)<0 && norm(vel)<.05),continue;end
  off=zeros(1,16);nomGap=-Inf;
  for j=1:16
   d=dirs(:,j);off(j)=support(d,ci,A,D);nomGap=max(nomGap,d'*ref-off(j));
  end
  if nomGap>=.05,continue;end
  bestCost=Inf;ld=zeros(3,1);lat=0;
  for j=1:16
   d=dirs(:,j);dist=max(0,off(j)+.12-d'*p);h=d'*v;
   % Rest-to-rest jerk-only transfer-time proxy; acceleration and all
   % geometry are checked by the retained stopping schedule, not this score.
   cost=(32*dist/J)^(1/3)+1.5*max(0,-h)+.3*dist+50*max(0,D.ground-(p(3)+dist*d(3)))+.2*abs(d'*(p-ref));
   if cost<bestCost,bestCost=cost;ld=d;lat=dist;end
  end
  if rear<bestRear,bestRear=rear;bestD=ld;bestLat=lat;bestFront=front;guideRow=3*(i-1)+1;end
 end
end
if guideRow>0
 if bestLat>1e-5,latvel=min(.75*(J*bestLat^2)^(1/3),lambda/3*bestLat+.05);else,latvel=0;end
 forward=max(0,e'*target);
 if bestLat>.02,forward=min(forward,max(0,bestFront)/(max(1,(32*bestLat/J)^(1/3))*.65));end
 target=forward*e+latvel*bestD;target=target*min(1,1.8/max(norm(target),1e-15));
 j=3*lambda^2*(target-v)-3*lambda*a;
else
 % Identical unblocked third-order recovery preference as verified baseline.
 target=target*min(1,1.8/max(norm(target),1e-15));
 if norm(vel)<1e-8&&norm(acc)<1e-8
  sp=.75*(.98*D.Jmax*norm(ref-p)^2)^(1/3);target=target*min(1,sp/max(norm(target),1e-15));
 end
 j=jerk+3*lambda^2*(target-v)+3*lambda*(acc-a);
end
des=a+D.H*j;des(3)=min(D.AZ,max(-D.AZ,des(3)));des=des*min(1,D.Amax/max(norm(des),1e-15));
end
function s=support(d,c,A,D)
dq=2*sin(D.theta_cable/2);r=-Inf;
for k=1:3
 si=D.parts(k,1);r=max(r,D.ep+si*dq+sqrt(D.parts(k,2)+D.parts(k,3)*min(1,abs(d(3))+dq)^2)+D.clear-si*d(3));
end
s=d'*c+sqrt(max(0,d'*A*d))+r;
end
