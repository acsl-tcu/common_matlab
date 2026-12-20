function [A,idx,detail]=CBF_ARPI_ADMIT_PREPARED(C,I,x,t,previous,strict)
% Same score ordering and state/stop checks. Detailed failure is saved only
% for a real admission, not for synthetic preflight or warmup.
if nargin<6,strict=true;end
A=[];idx=0;I=I(:);x=x(:);p=x(8:10);v=x(11:13);a=zeros(3,1);
scores=cellfun(@(b)b.D.Amax*b.D.Jmax,C.banks);
[~,order]=sortrows([-scores(:),(1:numel(scores))'],[1 2]);
empty=struct('index',0,'group',0,'band',[],'physical',[],'maxWidth',NaN, ...
 'cellIntervals',[],'cellWidths',[],'cellStartSlack',[],'cellRangeSlack',[], ...
 'cellRenewSlack',[],'cellFiniteOK',[],'horizon',NaN,'cell',[], ...
 'stateMargin',NaN,'chartValid',false,'stopPlanOK',false,'stopTicks',NaN, ...
 'stopMargin',NaN,'sensorNeed',NaN,'sensorRadius',NaN,'ground',NaN,'reason','not_tested');
detail=struct('time',t,'interval',I,'estimate',mean(I),'width',diff(I), ...
 'state',x,'previousInput',previous(:),'minTicks',C.minTicks,'massError',C.massError, ...
 'design',C.design,'settings',C.settings,'stateSource',C.stateSource, ...
 'groups',repmat(empty,numel(order),1),'admittedIndex',0);
for kk=1:numel(order)
 k=order(kk);B=C.banks{k};d=empty;d.index=k;d.group=B.group;d.band=B.band;d.physical=B.physical;d.maxWidth=B.W;
 d.sensorRadius=B.D.sensor_radius;d.ground=B.D.ground;
 d.cellIntervals=cell2mat(cellfun(@(q)q.interval(:),B.Q,'UniformOutput',false));
 d.cellWidths=cellfun(@(q)q.W,B.Q);
 if numel(I)==2&&all(isfinite(I))&&I(1)<=I(2)&&I(1)>=B.physical(1)&&I(2)<=B.physical(2)
  for j=1:numel(B.Q)
   q=B.Q{j};g=CBF_ARPI_MASS_HORIZON_GUARD(I,q,q.N);
   d.cellStartSlack(j)=g.startSlack;d.cellRangeSlack(j)=g.rangeSlack;
   d.cellRenewSlack(j)=g.renewSlack;d.cellFiniteOK(j)=g.finiteOK;
  end
 end
 d.horizon=CBF_ARPI_FLIGHT_HORIZON(B,I);d.cell=CBF_ARPI_FLIGHT_CELL(B,I);
 if isempty(d.cell),d.reason='mass_cell';detail.groups(k)=d;continue;end
 if d.horizon<C.minTicks,d.reason='mass_horizon';detail.groups(k)=d;continue;end
 D=B.D;D.center=mean(I);[z,~,valid]=CBF_ARPI_ERROR_STATE(x,p,v,a,D);
 d.chartValid=valid;d.stateMargin=1-1e-7-max(abs(B.M*z)+B.ME);
 if ~valid||~isfinite(d.stateMargin)||d.stateMargin<0,d.reason='state_containment';detail.groups(k)=d;continue;end
 [candidate,ok]=CBF_ARPI_GUI_SESSION('tryinit',B,C.design,I,p,v,a,t,previous,true);
 if ok
  A=candidate;idx=k;d.reason='admitted';detail.groups(k)=d;detail.admittedIndex=k;
  if isfield(C,'localFamily')&&~isempty(C.localFamily),A.family=C.localFamily;A.bankIndex=k;end
  return;
 end
 [d.stopPlanOK,nn,ee]=CBF_ARPI_STOP_PLAN(v,a,D);d.stopTicks=sum(nn);
 if d.stopPlanOK,[d.stopMargin,~,d.sensorNeed]=CBF_ARPI_STOP_REGION(p,v,a,nn,ee,D);end
 d.reason='initial_stop_region';detail.groups(k)=d;
end
if strict
 file=fullfile(pwd,'CBF_ARPI_ADMISSION_FAILURE.mat');
 try,save(file,'detail');catch ME,warning('CBFARPI:AdmissionLog','%s',ME.message);file='(save failed)';end
 fprintf(2,'[ARPI Admission] t=%.9g mass interval=[%.9g, %.9g] kg width=%.9g kg\n',t,I(1),I(2),diff(I));
 for k=1:numel(detail.groups)
  d=detail.groups(k);fprintf(2,' group=%d reason=%s horizon=%g stateMargin=%g stopMargin=%g\n',d.group,d.reason,d.horizon,d.stateMargin,d.stopMargin);
  fprintf(2,'  cell range slacks: %s; start slacks: %s\n',mat2str(d.cellRangeSlack,7),mat2str(d.cellStartSlack,7));
 end
 error('CBFARPI:Admission','No generated tube admits the measured mass interval and current state. Diagnostic: %s',file);
end
end
