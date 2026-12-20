function [R,u,diag]=CBF_ARPI_LOCAL_RESERVE(F,i,s,I,z,a,u0,p,v,an,n,e,N,b,O,tick,makeRows)
R=[];u=u0;diag=struct('targets',0,'geometryPass',0,'inputPass',0,'repairTrials',0);
B=F.banks{i};c=B.C{s};q=B.Q{s};L=max(B.physical(1),I(1)-B.rate*q.dt);U=min(B.physical(2),I(2)+B.rate*q.dt);
w=min(q.W,U-L); % mathematical width contract; observed interval independently checked at consumption
trim=[(c.m+mean(I))*norm(a+[0;0;c.g]);0;0;0];
lo=max(c.lo+c.DU-trim,-c.ct+c.DU);hi=min(c.hi-c.DU-trim,c.ct-c.DU);scale=(c.hi-c.lo)/2;
if any(~isfinite([z;trim;u0]))||any(lo>hi),return;end
h=-inf(numel(F.banks),1);
for j=1:numel(F.banks)
 T=F.banks{j};if isempty(F.pair{i}{s,j})||L<T.band(1)||U>T.band(2),continue;end
 le=L-T.band(1);ri=T.band(2)-U;
 if T.physical(1)>=T.band(1),le=Inf;end;if T.physical(2)<=T.band(2),ri=Inf;end
 h(j)=min(le,ri);
end
% Preserve current group whenever possible; alternate groups ranked by horizon.
[~,order]=sortrows([-double((1:numel(h))'==i),-h,(1:numel(h))'],[1 2 3]);
for k=1:numel(order)
 j=order(k);if h(j)==-Inf,continue;end
 T=F.banks{j};D=T.D;diag.targets=diag.targets+1;
 for attempt=1:2
  nn=n;ee=e;
  if attempt==2
   [good,nn,ee]=CBF_ARPI_STOP_PLAN_DIRECT(v,an,D);
   if ~good,[good,nn,ee]=CBF_ARPI_STOP_PLAN(v,an,D);end
   if ~good,continue;end
   if isequal(nn,n)&&isequal(ee,e),continue;end
  end
  if ~CBF_ARPI_LOCAL_COVER(T,L,U,w,sum(nn)),continue;end
  [sm,V,need]=CBF_ARPI_STOP_REGION(p,v,an,nn,ee,D);
  if ~isfinite(sm)||sm<1e-9,continue;end
  % Direct sufficient containment in the CURRENT sensed sphere.
  sensor=Inf;dq=2*sin(D.theta_cable/2);
  for m=1:size(D.parts,1)
   si=D.parts(m,1);r=sqrt(sum(D.parts(m,2:3)));d=V+[0;0;si]-O.sensorCenter(:);
   sensor=min(sensor,D.sensor_radius-max(sqrt(sum(d.^2,1)))-si*dq-r-D.ep-D.clear);
  end
  if sensor<1e-9,continue;end
  if j==i&&isequal(nn,n)&&isequal(ee,e),NN=N;bb=b;else
   % Recompute ALL target supports with target physical cover. The prior
   % normals are candidates only; makeRows validates/reselects every row.
   old=struct('ids',O.ids(:),'c',O.c,'Q',O.Q,'N',N,'tick',tick,'sensorCenter',O.sensorCenter(:));
   D.nativeStop3D=isfield(T,'inputBackend')&&strcmp(T.inputBackend,'mex');
   [good,NN,bb]=makeRows(V,O.ids(:),O.c,O.Q,old,D,[]);if ~good,continue;end
  end
  if ~isequal(size(NN),[3*numel(O.ids),3])||any(abs(sqrt(sum(NN.^2,2))-1)>1e-8)||any(~isfinite([NN(:);bb(:)])),continue;end
  plane=min([Inf;min(NN*V-bb,[],2)]);if plane<1e-9,continue;end
  diag.geometryPass=diag.geometryPass+1;
  pack=F.target{j};pair=F.pair{i}{s,j};
  % First try the existing A/D1 command unchanged. Only then use bounded
  % predecessor projection. This is a proposal; source and target checked.
  if isfield(B,'runtimeKernel')&&B.runtimeKernel
   [code,dv,nd]=CBF_ARPI_RUNTIME_KERNEL_MEX(6,pack.M,pair.beta,pack.block,pair.blockBeta,c.F*z,c.G,u0-trim,lo,hi,scale,12);
  else
   [code,dv,nd]=CBF_ARPI_LOCAL_BRIDGE_MATLAB(T.M,pair.beta,c.F*z,c.G,u0-trim,lo,hi,scale);
  end
  if code<=0,continue;end
  uc=dv+trim;if code==1&&isequal(dv,u0-trim),uc=u0;end
  if ~isequal(uc,u0),diag.repairTrials=diag.repairTrials+1;end
  sourceMargin=nan(3,1);
  if ~isequal(uc,u0)
   [pass,sourceMargin]=CBF_ARPI_CHECK_INPUT_CANDIDATE(c,B.gate{s},z,trim,uc);if ~pass,continue;end
  end
  % Independent full target check, including next measurement error twice.
  xx=c.F*z+c.G*(uc-trim);[pass,margin]=CBF_ARPI_LOCAL_GATE(T.M,pair.beta,pack.block,pair.blockBeta,xx,F.block);
  if ~pass,continue;end
  diag.inputPass=diag.inputPass+1;
  R=struct('source',i,'cell',s,'target',j,'tick',tick+1,'L',L,'U',U,'w',w,'p',p,'v',v,'a',an,'n',nn,'e',ee,'ids',O.ids(:),'c',O.c,'Q',O.Q,'N',NN,'b',bb,'center',O.sensorCenter(:),'stateMargin',margin,'stopMargin',sm,'planeMargin',plane,'sensorMargin',sensor,'nativeDiag',nd,'sourceMargin',sourceMargin,'need',need);
  u=uc;return;
 end
end
end
