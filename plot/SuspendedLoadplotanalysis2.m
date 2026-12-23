function T = SuspendedLoadplotanalysis(mat_file)
% Geometry from Dec 18 CBF_ARPI_DESIGN_SETTINGS.m (ID 9).
% Saved simulation log analysis. No changes to controller or original log.
if nargin==0
    root=fullfile('common_matlab','Data','Sim_data');
    if ~isfolder(root), root=fullfile('Data','Sim_data'); end
    if ~isfolder(root), root=pwd; end
    [f,p]=uigetfile(fullfile(root,'*.mat'),'Select simulation log');
    if isequal(f,0), T=[]; return; end
    mat_file=fullfile(p,f);
end
S=load(mat_file,'log'); L=S.log; D=L.Data;
a=D.agent; if iscell(a), a=a{1}; else, a=a(1); end
n=min([L.k-1,numel(D.t),numel(D.phase)]);
t=D.t(1:n); t=t(:); ph=D.phase(1:n);
if iscell(ph), ph=cellfun(@double,ph); end
ph=ph(:); ix=find(double(ph)==102 & isfinite(t));
assert(~isempty(ix),'No flight phase.');
% Longest contiguous, strictly increasing flight run; excludes initialization.
cuts=[0;find(diff(ix)~=1 | diff(t(ix))<=0);numel(ix)];
[~,j]=max(diff(cuts)); ix=ix(cuts(j)+1:cuts(j+1));
t=t(ix)-t(ix(1)); N=numel(ix); assert(N>1,'Insufficient flight samples.');
P=nan(N,3); PL=P; B=P; A=P; U=nan(N,4); UN=U;
cb=nan(N,1); tr=cb; trFull=cb; obs=cb; margin=cb; cert=cb; rec=cb; mass=cb; truth=cb; mode=cb; ok=cb;
PE=P; LE=P; VE=P; VL=P; Q=P; W=P; WL=P; PT=P; BV=P; AV=P;
UM=U; massLo=cb; massHi=cb; feasible=cb; violation=cb; gate=cb; ct=cb; stage=cb;
parts={}; keys={}; objects={}; objectKeys={};
oldPlane=cb; nextPlane=cb; refMargin=cb; screenMargin=cb;
for j=1:N
    k=ix(j);
    c=a.controller.result{k}; r=a.reference.result{k}; s=a.sensor.result{k};
    z=vec(s,'output',12); P(j,:)=z(1:3); PL(j,:)=z(7:9);
    try
        e=a.estimator.result{k}.state;
        PE(j,:)=statevec(e,'p'); LE(j,:)=statevec(e,'pL');
        VE(j,:)=statevec(e,'v'); VL(j,:)=statevec(e,'vL');
        Q(j,:)=statevec(e,'q'); W(j,:)=statevec(e,'w');
        WL(j,:)=statevec(e,'wL'); PT(j,:)=statevec(e,'pT');
    catch
    end
    ct(j)=1000*num(c,'controllertime_total');
    if isfield(s,'cbfObservedWorld')
        pp=s.cbfObservedWorld.parts;
        oo=s.cbfObservedWorld.objects;
        for h=1:numel(oo)
            if iscell(oo), o=oo{h}; else, o=oo(h); end
            if ~isstruct(o)||~isfield(o,'name'), continue; end
            key=char(o.name);
            if ~any(strcmp(objectKeys,key)), objectKeys{end+1}=key; objects{end+1}=o; end
        end
        for h=1:numel(pp)
            if iscell(pp), o=pp{h}; else, o=pp(h); end
            if ~isstruct(o)||~isfield(o,'kind')||~strcmp(o.kind,'ellipsoid'), continue; end
            key=sprintf('%s_%g',char(o.obstacleName),double(o.componentIndex));
            if ~any(strcmp(keys,key)), keys{end+1}=key; parts{end+1}=o; end
        end
    end
    if isfield(r,'cbfTraj')
        q=r.cbfTraj; B(j,:)=first3(q,'before28'); A(j,:)=first3(q,'after28');
        b=vec(q,'before28',28); aa=vec(q,'after28',28);
        % Velocity reference layout not assumed.
        if isfield(q,'trajectoryEvent'), gate(j)=num(q.trajectoryEvent,'returnGate'); end
        tr(j)=num(q,'trajectoryOnlyMs'); trFull(j)=num(q,'elapsedMs');
        if isfield(q,'mode'), m=find(strcmp(q.mode,{'NOMINAL','CARRY','RETURN'}),1,'first'); if ~isempty(m), mode(j)=m; end; end
    end
    if isfield(c,'cbf')
        q=c.cbf; UN(j,:)=vec(q,'nominal',4); cb(j)=num(q,'cbfOnlyMs');
        UM(j,:)=vec(q,'modified',4); mm=vec(q,'massInterval',2); massLo(j)=mm(1); massHi(j)=mm(2);
        feasible(j)=num(q,'nominalFeasible'); violation(j)=num(q,'maxViolation'); stage(j)=num(q,'stageValues');
        obs(j)=num(q,'observedParts'); margin(j)=num(q,'sensorMarginM');
        cert(j)=num(q,'appliedWithoutCertificate'); rec(j)=num(q,'recursiveFeasibilityCertified');
        if isfield(q,'stepReport') && isstruct(q.stepReport)
            sr=q.stepReport;
            oldPlane(j)=minfield(sr,'oldPlaneMarginByPart');
            nextPlane(j)=minfield(sr,'nextPlaneMarginByPart');
            refMargin(j)=num(sr,'referenceMargin');
            if isfield(sr,'inputTiming'), screenMargin(j)=num(sr.inputTiming,'screenMarginLowerBound'); end
        end
        ok(j)=num(q,'success'); truth(j)=num(q,'simTrueMassKg');
    end
    if iscell(a.input), z=a.input{k}; else, z=a.input(:,k); end
    if numel(z)==4, U(j,:)=z(:).'; end
    % Prefer full precision estimator state; missing class is reported below.
    try
        z=a.estimator.result{k}.state.mL;
        if isnumeric(z)&&isscalar(z), mass(j)=z; end
    catch
    end
    if isnan(mass(j)) && isfield(c,'cbf'), mass(j)=num(c.cbf,'massEstimatorKg'); end
end
if all(isnan(mass)), warning('Estimator mass unavailable: STATE_CLASS must be on MATLAB path.'); end
E=vecnorm(PL-B,2,2); Ec=vecnorm(PL-A,2,2); correction=vecnorm(A-B,2,2);
theta=atan2d(vecnorm(PL(:,1:2)-P(:,1:2),2,2),P(:,3)-PL(:,3));
total=cb+tr;
T=table(t,P,PL,B,A,U,UN,E,Ec,correction,theta,cb,tr,trFull,total,obs,margin,cert,rec,ok,mass,truth,mode);

% Use estimated position where available, otherwise explicitly label sensor.
if all(isfinite(LE(:))), LP=LE; label='Estimated'; else, LP=PL; label='Sensor'; end
if all(isfinite(PE(:))), DP=PE; else, DP=P; end
E=vecnorm(LP-B,2,2); Ec=vecnorm(LP-A,2,2);
T.E=E; T.Ec=Ec; T.PE=PE; T.LE=LE; T.VE=VE; T.VL=VL; T.UM=UM;
T.massLo=massLo; T.massHi=massHi; T.feasible=feasible; T.violation=violation;
T.stage=stage; T.gate=gate; T.controllerTotalMs=ct;
T.oldPlaneMargin=oldPlane; T.nextPlaneMargin=nextPlane;
T.referenceMargin=refMargin; T.screenMarginLowerBound=screenMargin;
% Clearance to all logged static physical cylinders, not CBF ellipsoids.
assert(numel(objects)==4,'Expected four logged obstacles; verify scene coverage.');
clearance=inf(N,3); cableGap=zeros(N,1);
assert(all(isfinite(P(:))) && all(isfinite(PL(:))),'Missing sensor position.');
M=(P+PL)/2; u=P-PL; u=u./vecnorm(u,2,2);
aa=1.015; bb=sqrt(.015*aa);
for h=1:numel(objects)
    o=objects{h};
    assert(strcmpi(o.type,'cylinder') && ~o.isDynamic,'Only static cylinders supported.');
    assert(norm(o.R-eye(3),'fro')<1e-10,'Expected vertical cylinders.');
    c=double(o.position(:)).'; r=double(o.params.radius); H=double(o.params.height);
    Y=cylproj(M,c,r,H);
    for iter=1:40
        X=ellproj(Y,M,u,aa,bb); Y=cylproj(X,c,r,H);
    end
    X=ellproj(Y,M,u,aa,bb); v=Y-X; upper=vecnorm(v,2,2);
    n=v./max(upper,1e-30); q=sum(n.*u,2);
    lower=sum((c-M).*n,2)-r*vecnorm(n(:,1:2),2,2)-H/2*abs(n(:,3))-sqrt(bb^2+(aa^2-bb^2)*q.^2);
    lower(upper<1e-12)=NaN; % overlap/contact: distance not certified by this direction
    cableGap=max(cableGap,upper-lower);
    bad=isnan(clearance(:,2)) | isnan(lower);
    clearance=min(clearance,[cylinder_sdf(P,o)-.3,lower,cylinder_sdf(PL,o)-.5]);
    clearance(bad,2)=NaN;
end
T.obstacleClearance=clearance; T.cableDistanceErrorBound=cableGap;
draw(t,clearance,'Minimum clearance [m]',{'UAV sphere','Cable ellipsoid (lower bound)','Suspended load sphere'},'Minimum Distance to Obstacles',3);
yline(.05,'k--','Required clearance'); yline(0,'k:','Contact boundary');
fprintf('Minimum obstacle distances [m]: %.6f %.6f %.6f\\n',min(clearance,[],1));
fprintf('Cable distance upper-lower gap [m]: %.6f\\n',max(cableGap));

% Environment and original reference only (observed objects accumulated).
figure('Name','Original environment and reference','Color','w'); hold on;
colors=lines(max(1,numel(objects)));
for h=1:numel(objects)
    o=objects{h}; col=colors(h,:);
    if strcmpi(o.type,'cylinder')
        [xx,yy,zz]=cylinder(double(o.params.radius),48);
        zz=(zz-.5)*double(o.params.height);
        surface_local(xx,yy,zz,o.R,o.position,col,.65,[char(o.name) ' cylinder']);
        for side=1:2
            xyz=double(o.R)*[xx(side,:);yy(side,:);zz(side,:)]+double(o.position(:));
            patch(xyz(1,:),xyz(2,:),xyz(3,:),col,'FaceAlpha',.65,'EdgeColor','none','HandleVisibility','off');
        end
    else
        warning('Original object type %s not drawn',char(o.type));
    end
end
[xx,yy,zz]=sphere(40);
for h=1:numel(parts)
    o=parts{h}; rr=double(o.params.axes(:));
    idx=find(strcmp(objectKeys,char(o.obstacleName)),1);
    if isempty(idx), col=[.5 .5 .5]; else, col=colors(idx,:); end
    surface_local(xx*rr(1),yy*rr(2),zz*rr(3),o.R,o.center,col,.22,[char(o.obstacleName) ' CBF ellipsoid']);
end
plot3(B(:,1),B(:,2),B(:,3),'r--','LineWidth',2,'DisplayName','Original reference (logged)');
axis equal; grid on; view(-40,25); xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
legend('Location','best','NumColumns',2);
draw(t,B,'Original load reference [m]',{'X','Y','Z'},'Original reference',3);
draw(t,[oldPlane nextPlane],'Plane margin (logged)',{'Old plane minimum','Next plane minimum'},'Separation plane constraints',2); limits(0,0);
draw(t,[stage refMargin],'Logged certificate margin',{'Stage value','Reference margin'},'Certificate constraint margin',2); limits(0,0);
draw(t,screenMargin,'Logged screening lower bound',{'Screen margin lower bound'},'Input screening margin',1); limits(0,0);
draw(t,violation,'Logged maximum violation',{'Max violation'},'Constraint violation',1); limits(0,0);
reportmargin('Old plane',oldPlane); reportmargin('Next plane',nextPlane);
reportmargin('Stage',stage); reportmargin('Reference',refMargin);
fprintf('Logged maxViolation: maximum %.9g, positive %d/%d\\n',max(violation,[],'omitnan'),nnz(violation>0),nnz(isfinite(violation)));
% Original-style independent figures; no subplots.
figure('Name','3D flight','Color','w'); hold on;
[x,y,z]=sphere(32);
for h=1:numel(parts)
    o=parts{h}; rr=double(o.params.axes(:)); R=double(o.R);
    xyz=R*(rr.*[x(:)';y(:)';z(:)'])+double(o.center(:));
    surf(reshape(xyz(1,:),size(x)),reshape(xyz(2,:),size(x)),reshape(xyz(3,:),size(x)), ...
        'FaceColor',[1 .5 0],'FaceAlpha',.22,'EdgeColor','none','HandleVisibility','off');
end
plot3(B(:,1),B(:,2),B(:,3),'r--','LineWidth',1.8,'DisplayName','Original reference');
plot3(A(:,1),A(:,2),A(:,3),'k:','LineWidth',1.5,'DisplayName','Corrected reference');
plot3(LP(:,1),LP(:,2),LP(:,3),'b-','LineWidth',2,'DisplayName','Load');
plot3(DP(:,1),DP(:,2),DP(:,3),'g-','LineWidth',1.5,'DisplayName','Drone');
axis equal; grid on; view(3); xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]'); legend('Location','best');
xyzNames={'X','Y','Z'};
draw(t,[LP B A],'Load position [m]',[strcat(label,{' X',' Y',' Z'}),strcat('Original ',xyzNames),strcat('Corrected ',xyzNames)],'Load position',3);
draw(t,DP,'Drone position [m]',xyzNames,'Drone position',3);
draw(t,VE,'Drone velocity [m/s]',xyzNames,'Drone velocity',3);
draw(t,VL,'Load velocity [m/s]',xyzNames,'Load velocity',3);
draw(t,PT,'Cable direction',xyzNames,'Cable direction',3);
draw(t,[atan2d(PL(:,1)-P(:,1),abs(P(:,3)-PL(:,3))) atan2d(PL(:,2)-P(:,2),abs(P(:,3)-PL(:,3))) theta],'Cable angle [deg]',{'X','Y','Total'},'Cable angle (sensor geometry)',3);
draw(t,rad2deg(Q),'Attitude [deg]',{'Roll','Pitch','Yaw'},'Attitude',3);
draw(t,rad2deg(W),'Body angular velocity [deg/s]',xyzNames,'Body angular velocity',3);
draw(t,rad2deg(WL),'Cable angular velocity [deg/s]',xyzNames,'Cable angular velocity',3);
draw(t,[mass truth massLo massHi],'Mass [kg]',{'Estimate','True','Lower bound','Upper bound'},'Mass',2);
draw(t,[UN(:,1) UM(:,1) U(:,1)],'Thrust [N]',{'Nominal','CBF modified','Applied'},'Thrust',3); limits(0,20);
draw(t,[U(:,2:4) UN(:,2:4) UM(:,2:4)],'Torque [N m]',[strcat('Applied ',xyzNames),strcat('Nominal ',xyzNames),strcat('CBF ',xyzNames)],'Torque',3); limits(-1,1);
draw(t,U(:,1)-UN(:,1),'Thrust intervention [N]',{'Applied - nominal'},'Thrust intervention',1); limits(0,0);
draw(t,U(:,2:4)-UN(:,2:4),'Torque intervention [N m]',xyzNames,'Torque intervention',3); limits(0,0);
draw(t,[E Ec correction],'Position error / correction [m]',{'Original error','Corrected error','Reference correction'},'Tracking error',3);
draw(t,[cb tr total cb+trFull],'Computation time [ms]',{'CBF','Trajectory only','Narrow sum','Full trajectory + CBF'},'Timing',4); limits(7,7);
draw(t,ct,'Controller total [ms]',{'Controller total'},'Controller timing',1);
draw(t,[obs mode],'Count / mode',{'Observed parts','Mode (1=NOMINAL, 2=CARRY, 3=RETURN)'},'Obstacle and mode',2);
draw(t,margin,'Sensor margin [m]',{'Sensor margin (not obstacle clearance)'},'Sensor margin',1); limits(0,0);
draw(t,[stage violation],'Logged diagnostic value',{'Stage value','Max violation'},'CBF diagnostic (not clearance)',2);
draw(t,[ok feasible cert rec gate],'Flag',{'Success','Nominal feasible','Applied without certificate','Recursive certified','Return gate'},'Certification and return',5);
fprintf('Flight %.3f s, %d samples\n',t(end),N);
fprintf('Max original error %.4f m; full timing max %.3f ms; >7 ms %d/%d\n',max(E,[],'omitnan'),max(cb+trFull,[],'omitnan'),nnz(cb+trFull>7),nnz(isfinite(cb+trFull)));
fprintf('Observed parts drawn: %d (first observed geometry per component)\n',numel(parts));
end
function draw(t,Y,yl,names,name,group)
figure('Name',name,'Color','w'); hold on;
C=[.85 .33 .10;.47 .67 .19;0 .45 .74;.49 .18 .56;.30 .75 .93;.64 .08 .18];
styles={'-','--',':'};
for i=1:size(Y,2)
    if all(~isfinite(Y(:,i))), warning('%s: missing %s',name,names{i}); continue; end
    plot(t,Y(:,i),'Color',C(mod(i-1,group)+1,:),'LineStyle',styles{min(3,1+floor((i-1)/group))},'LineWidth',1.8,'DisplayName',names{i});
end
grid on; xlabel('Flight time [s]','FontSize',12); ylabel(yl,'FontSize',12);
set(gca,'FontSize',11); xlim([t(1) t(end)]); legend('Location','best','NumColumns',2,'FontSize',12);
end
function limits(a,b)
yline(a,'k--','HandleVisibility','off'); if b~=a, yline(b,'k--','HandleVisibility','off'); end
end
function v=statevec(s,k)
v=nan(1,3); try, z=s.(k); if isnumeric(z)&&numel(z)==3, v=reshape(double(z),1,3); end; catch, end
end
function v=num(s,k)
v=nan; if isstruct(s)&&isfield(s,k)&&(isnumeric(s.(k))||islogical(s.(k)))&&isscalar(s.(k)), v=double(s.(k)); end
end
function v=vec(s,k,n)
v=nan(1,n); if isstruct(s)&&isfield(s,k)&&isnumeric(s.(k))&&numel(s.(k))==n, v=reshape(double(s.(k)),1,n); end
end
function v=first3(s,k)
v=nan(1,3); if isstruct(s)&&isfield(s,k)&&isnumeric(s.(k))&&numel(s.(k))>=3, z=s.(k); v=reshape(z(1:3),1,3); end
end

function surface_local(x,y,z,R,c,col,alphaValue,label)
xyz=double(R)*[x(:)';y(:)';z(:)']+double(c(:));
surf(reshape(xyz(1,:),size(x)),reshape(xyz(2,:),size(x)),reshape(xyz(3,:),size(x)), ...
    'FaceColor',col,'FaceAlpha',alphaValue,'EdgeColor','none','DisplayName',label);
end
function v=minfield(s,k)
v=nan;
if isfield(s,k)&&isnumeric(s.(k))
    z=double(s.(k)); z=z(isfinite(z)); if ~isempty(z), v=min(z(:)); end
end
end
function reportmargin(label,v)
fprintf('%s: minimum %.9g, negative %d/%d finite samples\\n',label,min(v,[],'omitnan'),nnz(v<0),nnz(isfinite(v)));
end

function d=cylinder_sdf(X,o)
Y=(double(X)-double(o.position(:)).')*double(o.R);
A=[hypot(Y(:,1),Y(:,2))-double(o.params.radius),abs(Y(:,3))-double(o.params.height)/2];
d=vecnorm(max(A,0),2,2)+min(max(A,[],2),0);
end

function Y=cylproj(X,c,r,H)
Y=X-c; Y(:,1:2)=Y(:,1:2).*min(1,r./max(vecnorm(Y(:,1:2),2,2),1e-30));
Y(:,3)=max(-H/2,min(H/2,Y(:,3))); Y=Y+c;
end
function X=ellproj(Y,M,u,a,b)
v=Y-M; z=sum(v.*u,2); w=v-z.*u; w2=sum(w.^2,2);
inside=z.^2/a^2+w2/b^2<=1;
lo=zeros(size(z)); hi=a*vecnorm(v,2,2);
for k=1:32
    l=(lo+hi)/2;
    f=a^2*z.^2./(a^2+l).^2+b^2*w2./(b^2+l).^2;
    lo(f>1)=l(f>1); hi(f<=1)=l(f<=1);
end
l=hi; l(inside)=0;
X=M+(a^2*z./(a^2+l)).*u+(b^2./(b^2+l)).*w;
end
