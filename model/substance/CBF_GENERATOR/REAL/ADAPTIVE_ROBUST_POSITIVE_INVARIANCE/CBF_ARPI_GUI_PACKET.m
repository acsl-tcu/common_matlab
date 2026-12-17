function [O,next]=CBF_ARPI_GUI_PACKET(sensorResult,t,B,registry,staticScene)
% Bridge existing GUI CURRENT snapshot to adaptive core. No world0 or truth
% load mass access. Simulation centerTrue is from the existing sensor API.
% staticScene is a declared operating contract, not inferred from detections.
assert(isscalar(staticScene)&&isequal(staticScene,true),'CBF:RpiStatic','Only declared static scenes are supported');
assert(isstruct(sensorResult)&&all(isfield(sensorResult,{'cbfObservedWorld','cbfSensorReport','cbfSensorTime'})),'CBF:RpiSensor','Contract rejected: CBF:RpiSensor');
assert(isscalar(t)&&isfinite(t)&&isequal(size(sensorResult.cbfSensorTime),[1,1])&&isfinite(sensorResult.cbfSensorTime)&&abs(t-sensorResult.cbfSensorTime)<1e-8,'CBF:RpiClock','Contract rejected: CBF:RpiClock');
w=sensorResult.cbfObservedWorld;r=sensorResult.cbfSensorReport;
assert(isstruct(w)&&isfield(w,'parts')&&isstruct(w.parts)&&isstruct(r)&&all(isfield(r,{'radiusM','centerTrue','currentOnly','returnedPartCount','detectedObjectNames'})),'CBF:RpiSensor','Contract rejected: CBF:RpiSensor');
assert(r.currentOnly&&abs(r.radiusM-B.D.sensor_radius)<1e-12&&r.returnedPartCount==numel(w.parts)&&numel(r.centerTrue)==3&&all(isfinite(r.centerTrue(:))),'CBF:RpiSensor','Contract rejected: CBF:RpiSensor');
if isfield(w,'time')&&~isempty(w.time),assert(isscalar(w.time)&&abs(w.time-t)<1e-8,'CBF:RpiClock','Contract rejected: CBF:RpiClock');end
if isfield(w,'dynamicIndices'),assert(isempty(w.dynamicIndices),'CBF:RpiDynamic','Contract rejected: CBF:RpiDynamic');end
if isfield(w,'objects')&&~isempty(w.objects)&&isfield(w.objects,'isDynamic'),assert(~any([w.objects.isDynamic]),'CBF:RpiDynamic','Contract rejected: CBF:RpiDynamic');end
if isfield(w,'ground')&&~isempty(w.ground)
 g=w.ground;
 assert(strcmp(g.kind,'halfspace')&&isequal(g.normal(:),[0;0;1])&&g.point(3)==0&&strcmp(g.forbiddenSide,'negative')&&g.safetyMargin==0,'CBF:RpiGround','Contract rejected: CBF:RpiGround');
end
if isempty(registry),registry=struct('keys',{{}},'centers',zeros(3,0),'Q',zeros(3,3,0),'objectNames',{{}},'objectCounts',zeros(1,0));end
next=registry;
n=numel(w.parts);O=struct('ids',zeros(n,1),'c',zeros(3,n),'Q',zeros(3,3,n),'sensorCenter',r.centerTrue(:));
names=cell(1,n);
for i=1:n
 p=w.parts(i);nm=char(p.obstacleName);assert(~isempty(nm),'CBF:RpiPartID','Contract rejected: CBF:RpiPartID');names{i}=nm;
 % The original detector returns ALL parts of each object in original order.
 % Key by object name + occurrence index, not global visible array index.
 ordinal=nnz(strcmp(names(1:i),nm));key=sprintf('%d:%s:%d',numel(nm),nm,ordinal);
 c=p.center(:);R=p.R;assert(numel(c)==3&&all(isfinite(c))&&isequal(size(R),[3,3])&&all(isfinite(R(:)))&&norm(R'*R-eye(3),'fro')<1e-6&&det(R)>0,'CBF:RpiGeometry','Contract rejected: CBF:RpiGeometry');
 if strcmp(p.kind,'sphere')
  a=p.params.radius;assert(isscalar(a)&&isfinite(a)&&a>0,'CBF:RpiGeometry','Contract rejected: CBF:RpiGeometry');Q=a^2*eye(3);
 elseif strcmp(p.kind,'ellipsoid')
  a=p.params.axes(:);assert(numel(a)==3&&all(isfinite(a))&&all(a>0),'CBF:RpiGeometry','Contract rejected: CBF:RpiGeometry');Q=R*diag(a.^2)*R';Q=(Q+Q')/2;
 else,error('CBF:RpiGeometry','Unsupported cover');
 end
 id=find(strcmp(next.keys,key),1);
 if isempty(id)
  id=numel(next.keys)+1;next.keys{id}=key;next.centers(:,id)=c;next.Q(:,:,id)=Q;
 else
  assert(isequal(next.centers(:,id),c)&&isequal(next.Q(:,:,id),Q),'CBF:RpiStaticMutation','Static observed geometry changed');
 end
 O.ids(i)=id;O.c(:,i)=c;O.Q(:,:,i)=Q;
end
assert(isempty(setxor(unique(names),r.detectedObjectNames)),'CBF:RpiObjectSet','Contract rejected: CBF:RpiObjectSet');
seen=unique(names,'stable');
for i=1:numel(seen)
 nPart=nnz(strcmp(names,seen{i}));k=find(strcmp(next.objectNames,seen{i}),1);
 if isempty(k),next.objectNames{end+1}=seen{i};next.objectCounts(end+1)=nPart;
 else,assert(next.objectCounts(k)==nPart,'CBF:RpiObjectSet','Complete static object part count changed');end
end
% Sort stable numeric IDs so visibility changes do not reorder retained rows.
[O.ids,order]=sort(O.ids);O.c=O.c(:,order);O.Q=O.Q(:,:,order);
end
