function [O,keys]=CBF_RPI_OBSERVATION(world,report,keys,radius)
% Convert only current observed parts, never world.baseParts/sourceObjects.
assert(isstruct(world)&&isfield(world,'parts')&&isstruct(report)&&isfield(report,'currentOnly')&&report.currentOnly&&isfield(report,'radiusM')&&abs(report.radiusM-radius)<1e-10,'CBFRPI:ObservationContract','Current observation report or sensor radius is invalid.');
assert(isfield(report,'returnedPartCount')&&report.returnedPartCount==numel(world.parts),'CBFRPI:ObservationCount','Reported and actual observed part counts differ.');
assert(isfield(world,'ground')&&isstruct(world.ground)&&isequal(world.ground.point(:),[0;0;0])&&isequal(world.ground.normal(:),[0;0;1])&&strcmp(world.ground.forbiddenSide,'negative')&&world.ground.safetyMargin==0,'CBFRPI:GroundContract','Ground geometry differs from the audited z=0 contract.');
if isfield(world,'objects')&&~isempty(world.objects)&&isfield(world.objects,'isDynamic')
 assert(~any([world.objects.isDynamic]),'CBFRPI:MovingObstacleUnsupported','Moving obstacles are outside the RPI contract.');
end
n=numel(world.parts);assert(n<=32,'CBFRPI:ObservationCapacity','More than 32 observed parts; no truncation.');
assert(isfield(report,'centerTrue')&&numel(report.centerTrue)==3&&isreal(report.centerTrue)&&all(isfinite(report.centerTrue(:))),'CBFRPI:SensorCenter','The current simulated sensor center is missing or invalid.');
O=struct('ids',zeros(n,1),'c',zeros(3,n),'Q',zeros(3,3,n),'sensorCenter',double(report.centerTrue(:)));
for i=1:n
 p=world.parts(i);assert(ischar(p.obstacleName)||isstring(p.obstacleName));
 assert(isscalar(p.componentIndex)&&isfinite(p.componentIndex)&&p.componentIndex==floor(p.componentIndex),'CBFRPI:ComponentId','Obstacle component ID must be a finite integer.');
 key=sprintf('%d:%s:%d',strlength(string(p.obstacleName)),char(p.obstacleName),p.componentIndex);
 j=find(strcmp(keys,key),1);if isempty(j),keys{end+1}=key;j=numel(keys);end
 O.ids(i)=j;O.c(:,i)=p.center(:);
 assert(all(isfinite(O.c(:,i)))&&isequal(size(p.R),[3 3])&&norm(p.R'*p.R-eye(3),'fro')<=1e-6&&det(p.R)>0,'CBFRPI:ObstaclePose','Obstacle position or rotation matrix is invalid.');
 switch char(p.kind)
  case 'ellipsoid'
   a=p.params.axes(:);assert(numel(a)==3&&all(isfinite(a))&&all(a>0));
   Q=p.R*diag(a.^2)*p.R';
  case 'sphere'
   a=p.params.radius;assert(isscalar(a)&&isfinite(a)&&a>0);Q=a^2*eye(3);
  otherwise,error('CBFRPI:ObstacleGeometry','Only conservative ellipsoid/sphere covers supported.');
 end
 O.Q(:,:,i)=(Q+Q')/2;
end
assert(numel(unique(O.ids))==n,'CBFRPI:DuplicatePart','Observed obstacle part IDs must be unique.');
end
