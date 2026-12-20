function [B,info]=CBF_ARPI_FLIGHT_BANK(J,C,cfg,rate,I,z,minTicks)
% Offline/admission preparation; no truth, no obstacle/trajectory oracle.
% Select a shared tube by the observed interval, not a hard-coded cell.
% Conditional single-group certificate. Does NOT prove transitions to another group.
B=[];info=struct('found',false,'groups',0,'reason','no_admissible_group');
I=double(I(:));z=double(z(:));assert(numel(I)==2&&all(isfinite(I))&&I(1)<=I(2)&&numel(z)==16&&all(isfinite(z))&&isscalar(rate)&&isfinite(rate)&&rate>=0&&isscalar(minTicks)&&minTicks>=1&&minTicks==fix(minTicks));
[physical,~,~]=CBF_ARPI_MASS_PHYSICAL_LIMIT(cfg.m,cfg.g,cfg.hi(1),cfg.DU(1));
assert(I(1)>=physical(1)&&I(2)<=physical(2));
% Cheap necessary checks first. No safety claims until full audit.
proposal=cell(0,1);scores=[];
for k=1:numel(J)
 t=J(k);ids=double(t.ids(:));if ~all(arrayfun(@(i)CBF_ARPI_JOINT_PARAMETER_MATCH(C(i),cfg),ids)),continue;end
 q=cell(1,numel(ids));W=0;
 for j=1:numel(ids)
  c=C(ids(j));c.Amax=t.Amax;c.AZ=t.AZ;c.Jmax=t.Jmax;c.h=t.hold(:,j);c.ct=t.ct(:,j);
  q{j}=CBF_ARPI_MASS_CAPACITY_CONTRACT(c,rate,1);W=max(W,q{j}.W);
 end
 lo=zeros(1,numel(q));hi=lo;good=true;
 for j=1:numel(q),v=q{j};rad=W/2+rate*v.dt;lo(j)=v.interval(1)+rad+1e-7;hi(j)=v.interval(2)-rad-1e-7;good=good&&v.valid&&rad+1e-7<v.eps&&lo(j)<hi(j);end
 if ~good||any(lo(2:end)>hi(1:end-1)),continue;end
 % Forecast the full interval. Midpoint core coverage already accounts
 % for its width; a second W/2 erosion is redundant.
 band=[lo(1);hi(end)];H=C(ids(1)).H;
 b=struct('band',band,'rate',rate,'H',H,'physical',physical,'W',W,'Q',{q},'group',k,'ids',ids);
 if diff(I)>W||CBF_ARPI_FLIGHT_HORIZON(b,I)<minTicks||isempty(CBF_ARPI_FLIGHT_CELL(b,I)),continue;end
 proposal{end+1}=b;scores(end+1)=t.Amax*t.Jmax; %#ok<AGROW>
end
[~,order]=sort(scores,'descend');
for k=order
 b=proposal{k};t=J(b.group);ids=b.ids;info.groups=info.groups+1;
 for j=1:numel(ids),CBF_ARPI_CAPACITY_CELL_AUDIT(C(ids(j)));end
 [~,M,~,Ws]=CBF_ARPI_MASS_JOINT_TUBE_AUDIT(t,C,rate);M=CBF_ARPI_JOINT_COMPACT(t,M);E=C(ids(1)).E;
 if max(abs(M*z)+abs(M)*E)>1-1e-7,continue;end
 D=struct('H',b.H,'Amax',t.Amax,'AZ',t.AZ,'Jmax',t.Jmax,'L',C(ids(1)).L,'ep',max(sqrt(sum(t.hold(1:3,:).^2,1))),'theta_cable',C(ids(1)).cableLimit,'parts',C(ids(1)).parts,'clear',C(ids(1)).clearance,'sensor_radius',cfg.sensorRadius,'g',C(ids(1)).g,'m',C(ids(1)).m);
 D.ground=max(D.ep+sqrt(D.parts(:,2)+D.parts(:,3))+D.clear-D.parts(:,1)*cos(D.theta_cable));
 b.D=D;b.M=M;b.ME=abs(M)*E;b.E=E;b.C=cell(1,numel(ids));b.gate=cell(1,numel(ids));b.cfg=cfg;
 for j=1:numel(ids)
  c=C(ids(j));c.h=t.hold(:,j);c.ct=t.ct(:,j);c.Amax=t.Amax;c.AZ=t.AZ;c.Jmax=t.Jmax;b.C{j}=c;
  % Offline endpoint rows for general held command, not K*z only.
  % Ws first 16 columns are the feedback-estimation term, not applicable
  % to an independently specified actual command. DU and all remainders stay.
  L=M*c.F;U=M*c.G;w=zeros(size(M,1),1);Wj=Ws{j}(:,17:end);
  for i=1:2048:size(M,1),ix=i:min(i+2047,size(M,1));w(ix)=sum(abs(M(ix,:)*Wj),2);end
  qerr=zeros(16,1);for i=1:9,qerr=qerr+abs(c.Q(:,:,i)*c.A)*c.E+abs(c.Q(:,:,i)*c.B)*c.DU;end
  g=struct('L',L,'U',U,'b',abs(L)*c.E+w,'qerr',qerr,'derr',abs(c.A)*c.E+abs(c.B)*c.DU,'rem',sum(abs(c.Q),3)*t.r(:,j)+c.tail*sum(t.r(:,j)));
  % Data-bound block maxima are rebuilt for EACH mass cell.
  qn=ceil(numel(g.b)/256);g.screenL=zeros(qn,16);g.screenU=zeros(qn,4);g.screenB=zeros(qn,1);
  for ii=1:qn
   ix=(ii-1)*256+1:min(ii*256,numel(g.b));g.screenL(ii,:)=max(abs(g.L(ix,:)),[],1);g.screenU(ii,:)=max(abs(g.U(ix,:)),[],1);g.screenB(ii)=max(g.b(ix));
  end
  b.gate{j}=g;b.disturbance{j}=Wj;
 end
 B=b;info.found=true;info.reason='admitted';return;
end
end
