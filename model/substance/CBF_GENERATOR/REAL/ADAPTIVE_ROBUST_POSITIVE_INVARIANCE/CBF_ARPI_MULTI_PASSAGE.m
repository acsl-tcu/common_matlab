function [des,guideRow]=CBF_ARPI_MULTI_PASSAGE(p,v,a,Y,D,c,Q,N,b)
%#codegen
% Performance preference ONLY. All rows/stop plan/input verified by STEP.
[des,guideRow]=CBF_ARPI_PASSAGE_PREFERENCE(p,v,a,Y,D,c,Q);
if size(c,2)<2,return;end
ref=Y(1:3);vel=Y(5:7);lambda=.65;J=.98*D.Jmax;target=vel+lambda/3*(ref-p);
if norm(vel)>.05,e=vel/norm(vel);elseif norm(ref-p)>=.1,e=(ref-p)/norm(ref-p);else,return;end
[~,k]=min(abs(e));q=zeros(3,1);q(k)=1;d0=q-e*e(k);d0=d0/norm(d0);d1=cross(e,d0);d1=d1/norm(d1);
dirs=zeros(3,16);for j=1:16,t=(j-1)*pi/8;dirs(:,j)=cos(t)*d0+sin(t)*d1;end
% Evaluate one common passage lane against the entire relevant cluster.
% Other observed objects are still included in the plane penalty and safety gate.
offs=-inf(1,16);front=inf(1,16);row=0;
for i=1:size(c,2)
 ci=c(:,i);A=Q(:,:,i);fi=-support(-e,ci,A,D)-e'*p;rear=support(e,ci,A,D)-e'*p;
 if rear<=0,continue;end
 oi=zeros(1,16);for j=1:16,oi(j)=support(dirs(:,j),ci,A,D);end
 if max(ref'*dirs-oi)>=.05,continue;end
 if row==0,row=3*(i-1)+1;end
 offs=max(offs,oi);
 for j=1:16,if oi(j)+.12>dirs(:,j)'*p,front(j)=min(front(j),fi);end,end
end
if row==0,return;end
best=Inf;sel=1;lat=0;gaps=N*p-b;
for j=1:16
 d=dirs(:,j);dist=max(0,offs(j)+.12-d'*p);side=p+dist*d;
 violation=sum(max(0,b-N*side));near=sum(max(0,-N*d).*exp(-max(0,gaps)/.3));
 cost=(32*dist/J)^(1/3)+1.5*max(0,-d'*v)+.3*dist+.2*abs(d'*(p-ref))+50*max(0,D.ground-side(3))+20*violation+10*near;
 if cost<best,best=cost;sel=j;lat=dist;end
end
if lat>1e-5,lv=min(.75*(J*lat^2)^(1/3),lambda/3*lat+.05);else,lv=0;end
fw=max(0,e'*target);if lat>.02,fw=min(fw,max(0,front(sel))/(max(1,(32*lat/J)^(1/3))*.65));end
target=fw*e+lv*dirs(:,sel);target=target*min(1,1.8/max(norm(target),1e-15));
des=a+D.H*(3*lambda^2*(target-v)-3*lambda*a);des(3)=min(D.AZ,max(-D.AZ,des(3)));des=des*min(1,D.Amax/max(norm(des),1e-15));guideRow=row;
end
function s=support(d,c,A,D)
dq=2*sin(D.theta_cable/2);r=-Inf;
for k=1:3
 si=D.parts(k,1);r=max(r,D.ep+si*dq+sqrt(D.parts(k,2)+D.parts(k,3)*min(1,abs(d(3))+dq)^2)+D.clear-si*d(3));
end
s=d'*c+sqrt(max(0,d'*A*d))+r;
end
