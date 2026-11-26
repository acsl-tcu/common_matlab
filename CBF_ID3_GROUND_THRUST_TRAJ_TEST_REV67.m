function zipPath=CBF_ID3_GROUND_THRUST_TRAJ_TEST_REV67()
% Read-only offline snapshot test, REV64 + REV38. No production writes.
% MATLAB Optimization Toolbox required. No controller/reference .do calls.
folder=fileparts(mfilename('fullpath'));
zipPath=fullfile(folder,'CBF_ID3_GROUND_THRUST_TRAJ_REV67_RESULTS.zip');
tmp=[tempname(folder),'.zip']; cleanup=onCleanup(@()delete_if_exists(tmp));
fos=java.io.FileOutputStream(tmp); zos=java.util.zip.ZipOutputStream(fos); zc=onCleanup(@()close_zip(zos));
summary="REV67 GROUND / THRUST / REFERENCE SNAPSHOT DIAGNOSTICS"+newline;
try
    assert(evalin('base','exist(''app'',''var'')')~=0,'REV67:App','Stopped GUI app required');
    app=evalin('base','app');assert(isa(app,'SimExp')&&isvalid(app),'REV67:App','Invalid app');
    assert((isempty(app.cha)||strcmp(string(app.cha),"s"))&&isempty(app.update_timer)&&startsWith(string(app.StartButton.Text),"Start")&&strcmp(string(app.cha0),"s"),'REV67:App','Stop normally, do not Reload');
    hlc=app.agent(1).controller.hlc_suspended;cfg=hlc.cbfConfig;assert(cfg.cbfId==3,'REV67:ID','ID3 required');
    assert(exist('quadprog','file')>0&&exist('linprog','file')>0,'REV67:Optimization','Optimization Toolbox required');
    names={'CBF_REAL_D2T_ALL_EVAL','CBF_REAL_D2T_INPUT_KERNEL','CBF_COMMON_GEOMETRY','CBF_TRAJ_PHYSICAL_HOLD_DIFF','CBF_TRAJ_CORRECTION_STEP','CBF_REAL_SCHEME_03_PAPER_EXTENSION'};
    for j=1:numel(names),p=which(names{j});assert(~isempty(p),'REV67:Dependency','Missing %s',names{j});summary=summary+sprintf('%s=%s\n',names{j},p);end
    assert(contains(fileread(which('CBF_REAL_D2T_ALL_EVAL')),'GROUND_CABLE'),'REV67:GroundVersion','REV64 generated evaluator required');
    H=double(hlc.param.dt);P0=double(hlc.self.parameter.get(["mass","jx","jy","jz","gravity","loadmass","cableL"]));P0=P0(:);
    assert(numel(P0)==7&&all(isfinite(P0))&&all(P0>0)&&H>0,'REV67:Parameters','Invalid parameters');
    summary=summary+sprintf('dt=%.17g P=%s plane=%s ground=%d body=%d cable=%d droneSphere=%d loadSphere=%d tension=%d\n',H,mat2str(P0.',17),cfg.paperPlaneMethod,cfg.paperGroundEnabled,cfg.paperBodyTiltEnabled,cfg.paperCableTiltEnabled,cfg.paperDroneSphereEnabled,cfg.paperLoadSphereEnabled,cfg.paperTensionEnabled);
    summary=summary+sprintf('thrust=%s torque=%s scale=%s groundLambda=%s obsLambda=%s\n',mat2str(cfg.paperThrustBounds),mat2str(cfg.paperTorqueBounds),mat2str(cfg.paperControlScale),mat2str(cfg.paperGroundLambda),mat2str(cfg.paperLambda));
    summary=summary+"Recorded state/hold replay only; counterfactual QP and reference jets at same x,T,q. NOT a closed-loop flight or sampled-data certificate. LP margin numerical, negative lower stages not repaired by last-stage QP. Ground geometry fixed. No hard row slack. Ground OFF only diagnostic. Gain and weight multipliers are test factors, NOT proposed final tuning. Historical fixed parameters from live agent; mL per record. No flight/model mutation."+newline;
    [S,scan]=scan67(app.logger,hlc,cfg,P0,H);put_entry(zos,'SCAN.csv',strjoin(scan,newline));
    valid=find(~cellfun(@isempty,S));assert(~isempty(valid),'REV67:Snapshots','No valid flight records');
    idx=select67(S,valid);summary=summary+sprintf('valid_records=%d selected_qp_records=%d\n',numel(valid),numel(idx));
    fprintf('[REV67] %d valid, %d selected QP records\n',numel(valid),numel(idx));
    [rows,details,replay]=qp_tests67(S,idx,cfg,H);put_entry(zos,'QP.csv',strjoin(rows,newline));put_entry(zos,'ROWS.csv',strjoin(details,newline));put_entry(zos,'REPLAY.csv',strjoin(replay,newline));
    fprintf('[REV67] QP tests done; replaying original-reference comparator\n');
    [comp,traj,attrib]=trajectory67(S,valid,idx,hlc,cfg,H);put_entry(zos,'COMPARISON.csv',strjoin(comp,newline));put_entry(zos,'TRAJECTORY.csv',strjoin(traj,newline));put_entry(zos,'ATTRIBUTION.csv',strjoin(attrib,newline));
    put_entry(zos,'THRUST_UNIT.csv',strjoin(thrust_unit67(cfg,H),newline));
    summary=summary+sprintf('qp_rows=%d row_coefficients=%d replay_rows=%d comparison_rows=%d trajectory_rows=%d attribution_rows=%d\n',numel(rows)-1,numel(details)-1,numel(replay)-1,numel(comp)-1,numel(traj)-1,numel(attrib)-1);
    summary=summary+"STATUS=COMPLETE_DIAGNOSTIC (inspect per-row status; errors/invalid branches are not passes)"+newline;
catch ME
    summary=summary+"STATUS=FAILED_OR_PARTIAL"+newline+string(getReport(ME,'extended','hyperlinks','off'))+newline;
end
put_entry(zos,'SUMMARY.txt',char(summary));zos.close();clear zc
[ok,msg]=movefile(tmp,zipPath,'f');assert(ok,'REV67:ZIP','%s',msg);clear cleanup
fprintf('[REV67] %s\n%s\n',zipPath,char(summary));
end

function [S,rows]=scan67(logger,hlc,cfg,P0,H)
D=logger.Data;L=D.agent(1);n=min([logger.k,numel(D.t),numel(D.phase),numel(L.controller.result),numel(L.estimator.result),numel(L.sensor.result),numel(L.reference.result)]);
S=cell(n,1);rows={'k,t,status,raw_scaled_error,ground_logged,success,modified,parts,hold_cert'};
for k=1:n
    if ~strcmp(char(D.phase(k)),'f'),continue;end
    t=double(D.t(k));a=nan(6,1);tag='OK';
    try
        c=L.controller.result{k};r=L.reference.result{k}.cbfTraj;sr=L.sensor.result{k};h=c.cbf.paperHold;
        assert(isfield(r,'physicalPrevious')&&isfield(r,'correctionRevision')&&r.correctionRevision==38,'REV67:TrajVersion','REV38 reference record required');
        assert(h.active&&abs(h.dt-H)<=1e-10,'REV67:Hold','Inactive or wrong hold');
        P=P0;P(6)=double(L.estimator.result{k}.state.mL);
        x=double(c.x(:));raw=double(c.tmp(:));u=double(c.input(:));xd=double(c.xd(:));base=double(r.before28(:));
        assert(numel(x)==19&&numel(xd)==28&&numel(base)==28&&numel(raw)==4&&numel(u)==4&&all(isfinite([x;raw;u;xd;base;P]))&&all(P>0),'REV67:Snapshot','Invalid dimensions or finite values');
        mask=[1:3,5:28];sent=double(r.after28(:));assert(all(abs(sent(mask)-xd(mask))<=1e-9*(1+abs(xd(mask)))),'REV67:Reference','Reference mismatch');
        assert(isfield(sr,'cbfObservedWorld')&&isfield(sr,'cbfSensorTime')&&abs(double(sr.cbfSensorTime)-t)<=1.5*H,'REV67:Sensor','Missing/stale sensor');
        obs=sr.cbfObservedWorld;assert(~isfield(obs,'dynamicIndices')||isempty(obs.dynamicIndices),'REV67:Dynamic','Static obstacles only');
        v=nominal_hlc(hlc,x,xd,P,false);err=max(abs(v-raw)./(1+abs(raw)));a(1)=err;assert(err<=1e-7,'REV67:RawReplay','HLC raw mismatch');
        assert(isfield(c.cbf,'paperPlaneMethod')&&strcmp(char(c.cbf.paperPlaneMethod),char(cfg.paperPlaneMethod)),'REV67:Plane','Logged plane/config mismatch');
        assert(isfield(c.cbf,'groundActive'),'REV67:Ground','Ground active flag missing');
        hold=[h.T0;h.q0;h.nu;h.Tend;h.qEnd];assert(all(isfinite(hold))&&abs(u(1)-hold(1))<=1e-8&&abs(hold(4)-(hold(1)+H*hold(2)+.5*H^2*hold(3)))<=1e-8&&abs(hold(5)-(hold(2)+H*hold(3)))<=1e-8,'REV67:Hold','Hold inconsistency');
        cert=CBF_REAL_D2T_INPUT_KERNEL(hold(1),hold(2),H,cfg.paperThrustBounds,hold(3));
        a(2:6)=[c.cbf.groundActive;c.cbf.success;c.cbf.modified;numel(obs.parts);cert];
        assert(cert,'REV67:Actuator','Logged hold not certified by active kernel');
        S{k}=struct('k',k,'t',t,'x',x,'raw',raw,'u',u,'xd',xd,'base',base,'P',P,'h',hold,'c',c,'r',r,'obs',obs,'ground',logical(c.cbf.groundActive),'rawErr',err);
    catch ME,tag=ME.identifier;end
    rows{end+1}=line67({k,t,tag,a(:).'}); %#ok<AGROW>
end
end

function idx=select67(S,valid)
% Uniform sampling plus dense first intervention/failure neighborhoods and worst h.
idx=valid(1:30:end);bad=[];mod=[];hv=nan(size(valid));
for j=1:numel(valid),s=S{valid(j)};c=s.c.cbf;if ~c.success,bad(end+1)=s.k;end;if s.r.physicalPrevious.active,mod(end+1)=s.k;end;if ~isempty(c.paperCurrentH),hv(j)=min(c.paperCurrentH);end;end %#ok<AGROW>
if ~isempty(mod),idx=[idx(:);(mod(1)-4:mod(1)+20).'];end
if ~isempty(bad),idx=[idx(:);(bad(1)-8:bad(1)+20).';bad(1:15:end).'];end
[~,ix]=sort(hv,'ascend','MissingPlacement','last');worst=valid(ix(1:min(12,numel(ix))));idx=[idx(:);worst(:)];idx=intersect(valid,unique(idx));
end

function [P,G,o,y]=setup67(s,cfg,ground)
p=s.P;P=struct('m',p(1),'J',p(2:4),'gravity',p(5),'mL',p(6),'cableL',p(7),'dstx',0,'dsty',0);
c=CBF_COMMON_GEOMETRY(P,struct());G=struct('collisionMode','cable_ellipsoid','cableAxisShort',cfg.paperCableRadiusM,'cableAxisLong',max(P.cableL/2+cfg.paperCableAxialMarginM,cfg.paperCableRadiusM),'cableCenterFromLoad',.5,'droneSafetyRadius',c.droneSafetyRadius,'loadSafetyRadius',c.loadSafetyRadius);
o=struct('mode',cfg.paperPlaneMethod,'droneSphereEnabled',cfg.paperDroneSphereEnabled,'loadSphereEnabled',cfg.paperLoadSphereEnabled,'extras',true,'bodyEnabled',cfg.paperBodyTiltEnabled,'cableEnabled',cfg.paperCableTiltEnabled,'groundEnabled',ground,'tensionEnabled',cfg.paperTensionEnabled,'obsLambda',cfg.paperLambda,'bodyLambda',cfg.paperBodyTiltLambda,'cableLambda',cfg.paperCableTiltLambda,'groundLambda',cfg.paperGroundLambda,'tensionLambda',cfg.paperTensionLambda,'bodyDeg',cfg.paperBodyTiltMaxDeg,'cableDeg',cfg.paperCableTiltMaxDeg,'groundZ',cfg.paperGroundZ,'tensionMin',cfg.paperTensionMinN);
x=s.x;assert(max(abs([norm(x(1:4))-1;norm(x(14:16))-1]))<=cfg.paperStateProjectionLimit,'REV67:Manifold','Projection limit');x=project_state(x);y=[x;s.h(1:2)];
end

function [rows,details,replay]=qp_tests67(S,idx,cfg,H)
rows={'k,t,gain_case,lambda1,lambda2,lambda3,lambda4,objective,rho,weight,status,lp_exit,lp_margin,qp_exit,actuator_cert,raw_residual,min_h,min_lower,ground_h,ground_lower,ground_residual,obs_residual,nu,tauX,tauY,Tend,qEnd,Tref,nu_nom,eval_ms,solve_ms,endpoint_status,end_h,end_lower,end_ground_h,end_ground_lower,end_tension'};
details={'k,t,gain_case,name,degree,h,psi1,psi2,psi3,psi4,A_nu,A_tauX,A_tauY,b,applied_residual'};
replay={'k,t,status,logged_success,replayed_success,raw_scaled_error,stage_scaled_error,A_scaled_error,hold_error,applied_error'};
for k=idx(:).'
    s=S{k};c=s.c.cbf;tag='OK';er=nan(7,1);
    try
        [P,G,o,y]=setup67(s,cfg,s.ground);tb=cfg.paperTorqueBounds;tz=min(tb(3,2),max(tb(3,1),s.raw(4)));z=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),tz,P,G,s.obs.parts,o);
        assert(isequal(z.names(:),c.constraintNames(:)),'REV67:Rows','Logged row names differ');
        assert(isequal(size(z.A),size(c.paperControlEffect)),'REV67:Rows','Logged coefficients differ');
        ae=max([0;abs(z.A(:)-c.paperControlEffect(:))./(1+abs(c.paperControlEffect(:)))]);
        se=0;for j=1:numel(z.stages),a=z.stages{j}(1:end-1);b=c.paperAllStages{j}(1:end-1);se=max([se;abs(a(:)-b(:))./(1+abs(b(:)))]);end
        cc=cfg;cc.paperGroundEnabled=s.ground;cc.paperThrustState=struct('initialized',true,'T',s.h(1),'q',s.h(2));ag=struct('sensor',struct('result',struct('cbfObservedWorld',s.obs)));
        [u,inf]=CBF_REAL_SCHEME_03_PAPER_EXTENSION(ag,cc,s.x,s.raw,[s.P;0;0],H,[],'f');
        he=NaN;ue=NaN;if inf.success&&c.success,h=inf.paperHold;he=max(abs([h.T0;h.q0;h.nu;h.Tend;h.qEnd]-s.h));ue=max(abs(u(:)-s.u));end
        er=[c.success;inf.success;s.rawErr;se;ae;he;ue];
        assert(se<=1e-7&&ae<=1e-7&&logical(inf.success)==logical(c.success)&&(~c.success||(he<=1e-5&&ue<=1e-6)),'REV67:Replay','Logged CT QP differs');
        K=CBF_REAL_D2T_INPUT_KERNEL(y(20),y(21),H,cfg.paperThrustBounds);assert(K.ok,'REV67:Kernel','No certified box');lo=[K.nu(1);tb(1:2,1)];hi=[K.nu(2);tb(1:2,2)];
        g0=cfg.paperGroundLambda(:);factors=[ones(4,1),.5*ones(4,1),2*ones(4,1),[.5;1;1;1],[1;.5;1;1],[1;1;.5;1],[1;1;1;.5],[2;1;1;1],[1;2;1;1],[1;1;2;1],[1;1;1;2]];
        gl={'ON_BASE','ON_HALF','ON_DOUBLE','ON_L1_HALF','ON_L2_HALF','ON_L3_HALF','ON_L4_HALF','ON_L1_DOUBLE','ON_L2_DOUBLE','ON_L3_DOUBLE','ON_L4_DOUBLE','OFF_DIAGNOSTIC'};
        for ig=1:numel(gl)
            o.groundEnabled=ig<=size(factors,2);o.groundLambda=g0;if o.groundEnabled,o.groundLambda=g0.*factors(:,ig);end
            tick=tic;z=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),tz,P,G,s.obs.parts,o);evalms=1000*toc(tick);
            [lm,lf]=margin67(z,lo,hi,cfg.paperControlScale(:));
            for j=1:numel(z.names)
                st=z.stages{j};pad=nan(1,5);pad(1:numel(st))=st;details{end+1}=line67({k,s.t,gl{ig},z.names{j},numel(st)-1,pad,z.A(j,:),z.b(j),z.b(j)+z.A(j,:)*[s.h(3);s.u(2:3)]}); %#ok<AGROW>
            end
            % Full objective comparison only for base/half/double and OFF; other gains isolate gain effect.
            cases={'LEGACY',0,1;'CLIP_TARGET',0,1;'SOFT_R025',.25,1;'SOFT_R1',1,1;'SOFT_R4',4,1;'SOFT_R1_W01',1,.1;'SOFT_R1_W10',1,10;'LEGACY_W01',0,.1;'LEGACY_W10',0,10};
            if ~ismember(ig,[1,2,3,numel(gl)]),cases=cases(1,:);end
            for j=1:size(cases,1)
                q=solve67(z,y,s.raw,cfg,H,lo,hi,cases(j,:));gi=startsWith(z.names,'GROUND_');oi=startsWith(z.names,'CABLE_')&~strcmp(z.names,'CABLE_TILT')|startsWith(z.names,'DRONE_SPHERE')|startsWith(z.names,'LOAD_SPHERE');
                [etag,ev]=endpoint67(s,y,q,tz,P,G,o,H);
                rows{end+1}=line67({k,s.t,gl{ig},o.groundLambda(:).',cases{j,1},cases{j,2},cases{j,3},q.status,lf,lm,q.exit,q.cert,q.res,minfinite(z.h),minfinite(z.lower),minfinite(z.h(gi)),lower67(z,gi),minfinite(q.residual(gi)),minfinite(q.residual(oi)),q.w(:).',q.te,q.qe,q.ref,q.nom,evalms,q.ms,etag,ev}); %#ok<AGROW>
            end
        end
    catch ME,tag=ME.identifier;end
    replay{end+1}=line67({k,s.t,tag,er.'}); %#ok<AGROW>
end
end

function [tag,v]=endpoint67(s,y,q,tz,P,G,o,H)
tag='NOT_SOLVED';v=nan(1,5);
if ~q.cert||~ismember(q.status,{'CT_FEASIBLE_UNCERTIFIED','RECOVERY_LOWER_NEGATIVE'}),return;end
try
    % Fresh plane at next state, same static observed parts; numerical RK4 only.
    u=[y(20);q.w(2:3);tz];profile=[y(20),y(21),q.w(1)];x=project_state(propagate(y(1:19),u,profile,s.P,H,4));
    z=CBF_REAL_D2T_ALL_EVAL([x;q.te;q.qe],zeros(3,1),tz,P,G,s.obs.parts,o);gi=startsWith(z.names,'GROUND_');
    v=[minfinite(z.h),minfinite(z.lower),minfinite(z.h(gi)),lower67(z,gi),z.tensionN];tag='RK4_ENDPOINT_ONLY';if z.tensionN<=0,tag='NONPOSITIVE_TENSION';end
catch ME,tag=ME.identifier;end
end

function [m,flag]=margin67(z,lo,hi,S)
% Independent max-min LP. Normalize each row but do not change its sign.
if isempty(z.b),m=Inf;flag=1;return;end
A=z.A.*S.';sc=max([abs(z.b),max(abs(A),[],2),1e-9*ones(size(z.b))],[],2);
persistent opt;if isempty(opt),opt=optimoptions('linprog','Display','none');end;[v,~,flag]=linprog([0;0;0;-1],[-A./sc,ones(size(sc))],z.b./sc,[],[],[lo./S;-Inf],[hi./S;Inf],opt);m=NaN;if flag>0&&numel(v)==4,m=v(4);end
end

function q=solve67(z,y,raw,cfg,H,lo,hi,setting)
start=tic;q=struct('status','NOT_RUN','exit',NaN,'cert',0,'res',NaN,'residual',nan(size(z.b)),'w',nan(3,1),'te',NaN,'qe',NaN,'ref',NaN,'nom',NaN,'ms',NaN);
try
    [wn,W,Tref]=objective67(y(20),y(21),raw,cfg,H,setting);q.ref=Tref;q.nom=wn(1);S=cfg.paperControlScale(:);zc=wn./S;
    A=z.A.*S.';sc=max([abs(z.b),max(abs(A),[],2),1e-9*ones(size(z.b))],[],2);az=-A./sc;bz=z.b./sc;
    box=min(hi./S,max(lo./S,zc));
    if all(z.b+z.A*(S.*box)>=0),v=box;ef=1;else
        persistent opt;if isempty(opt),opt=optimoptions('quadprog','Display','off');end;[v,~,ef]=quadprog(diag(W),-W.*zc,az,bz,[],[],lo./S,hi./S,[],opt);
    end
    q.exit=ef;if ef<=0||isempty(v)||any(~isfinite(v)),q.status='QP_NO_SOLUTION';q.ms=1000*toc(start);return;end
    w=min(hi,max(lo,S.*v(:)));q.w=w;q.residual=z.b+z.A*w;q.res=minfinite(q.residual);
    q.cert=CBF_REAL_D2T_INPUT_KERNEL(y(20),y(21),H,cfg.paperThrustBounds,w(1));q.te=y(20)+H*y(21)+.5*H^2*w(1);q.qe=y(21)+H*w(1);
    if ~q.cert,q.status='ACTUATOR_FAIL';elseif any(q.residual < -1e-7),q.status='RESIDUAL_FAIL';elseif any(z.lower<0),q.status='RECOVERY_LOWER_NEGATIVE';else,q.status='CT_FEASIBLE_UNCERTIFIED';end
catch ME,q.status=ME.identifier;end
q.ms=1000*toc(start);
end
function [wn,W,Tref]=objective67(T,q,raw,cfg,H,setting)
label=setting{1};rho=setting{2};weight=setting{3};Tref=raw(1);
if ~startsWith(label,'LEGACY'),Tref=min(cfg.paperThrustBounds(2),max(cfg.paperThrustBounds(1),Tref));end
% normalized original objective with additional terminal thrust-rate penalty
nu=(2*(Tref-T-H*q)-4*rho*H*q)/((1+4*rho)*H^2);
wn=[nu;raw(2:3)];W=[weight*(1+4*rho);1;1];
end
function v=lower67(z,mask)
v=[];for j=find(mask(:)).',a=z.stages{j};v=[v;reshape(a(1:end-1),[],1)];end;v=minfinite(v);
end
function m=minfinite(v)
if isempty(v),m=NaN;else,m=min(v(:));end
end

function [comp,traj,attrib]=trajectory67(S,valid,idx,hlc,cfg,H)
comp={'k,t,mode,logged_valid,logged_status,capped_status,uncapped_status,capped_valid,uncapped_valid,deltaPx,deltaPy,deltaPz,deltaVx,deltaVy,deltaVz,deltaAx,deltaAy,deltaAz,uncapped_vs_logged_pv,actual_tension_end,nominal_tension_end'};
traj={'k,t,source,variant,status,dx,dy,dz,dvx,dvy,dvz,dax,day,daz,rawT,rawTauX,rawTauY,rawTauZ,epZ,evZ,raw_outside,qp_legacy,qp_soft,legacy_Tend,soft_Tend,legacy_qEnd,soft_qEnd'};
attrib={'k,t_start,t_end,status,actual_dz,base_dz,local_delta_z,actual_vz_end,base_vz_end,local_delta_vz,actual_az_start,actual_az_end,base_az_end,actual_Tend,base_Tend,actual_Tmean,base_Tmean,observed_dz,model_endpoint_z_error,actual_tension_end,base_tension_end'};
cap=[];unc=[];begun=false;capAlive=false;uncAlive=false;
for k=valid(:).'
    s=S{k};if k<2||isempty(S{k-1}),if begun,capAlive=false;uncAlive=false;end;continue;end
    p=S{k-1};if abs(s.t-p.t-H)>1e-8,if begun,capAlive=false;uncAlive=false;end;continue;end
    old=s.r.physicalPrevious;align=abs(s.r.sourceIntervalStart-p.t)<=1e-8&&abs(s.r.sourceIntervalEnd-s.t)<=1e-8;
    if ~align,if begun,capAlive=false;uncAlive=false;end;continue;end
    % Local actual-vs-bounded-current-HLC comparison, independent of accumulated episode.
    try
        [~,d]=CBF_TRAJ_PHYSICAL_HOLD_DIFF(p.c,p.P,H,3,hlc,[],true,false,p.r);
        assert(d.valid,'REV67:LocalCompare','%s',d.status);
        pa=p.h(1:3).';pb=[p.h(1),p.h(2),d.TddotBaseline];
        a0=rhs(p.x,at(p.u,pa,0),p.P);xa=project_state(propagate(p.x,p.u,pa,p.P,H,2));xb=project_state(propagate(p.x,d.baseline,pb,p.P,H,2));
        [aa,ra]=rhs(xa,at(p.u,pa,H),p.P);[ab,rb]=rhs(xb,at(d.baseline,pb,H),p.P);
        vals=[xa(10)-p.x(10);xb(10)-p.x(10);xa(10)-xb(10);xa(13);xb(13);xa(13)-xb(13);a0(13);aa(13);ab(13);p.h(4);d.TendBaseline;p.h(1)+H*p.h(2)/2+H^2*p.h(3)/6;pb(1)+H*pb(2)/2+H^2*pb(3)/6;s.x(10)-p.x(10);xa(10)-s.x(10);-p.P(6)*ra;-p.P(6)*rb];
        attrib{end+1}=line67({k,p.t,s.t,'OK',vals.'});
    catch ME,attrib{end+1}=line67({k,p.t,s.t,ME.identifier,nan(1,17)});end %#ok<AGROW>
    % One uninterrupted original-reference episode. No reseeding after invalidity.
    if ~begun&&old.comparisonStarted,begun=true;capAlive=true;uncAlive=true;end
    dc=CBF_TRAJ_PHYSICAL_DIAG('NOT_STARTED_OR_STOPPED');du=dc;dc.comparisonStatus=dc.status;du.comparisonStatus=du.status;
    if capAlive
        try,[~,dc,cap]=CBF_TRAJ_PHYSICAL_HOLD_DIFF(p.c,p.P,H,3,hlc,cap,true,true,p.r);capAlive=dc.valid&&dc.comparisonValid;if ~dc.valid,dc.comparisonStatus=dc.status;end;
        catch ME,dc.comparisonStatus=ME.identifier;capAlive=false;end
    end
    if uncAlive
        try,[~,du,unc]=local_uncapped67(p.c,p.P,H,3,hlc,unc,true,true,p.r);uncAlive=du.valid&&du.comparisonValid;if ~du.valid,du.comparisonStatus=du.status;end;
        catch ME,du.comparisonStatus=ME.identifier;uncAlive=false;end
    end
    pv=nan(6,1);da=nan(3,1);e=NaN;tn=nan(2,1);
    if du.comparisonValid
        pv=du.modelOffsetPV(:);
        try,[da,tn]=delta_acc67(du,p);assert(all(isfinite([da;tn]))&&all(tn>0),'REV67:EndpointTension','Invalid endpoint tension');catch ME,du.comparisonValid=false;du.comparisonStatus=ME.identifier;uncAlive=false;end
        if old.comparisonValid,e=max(abs(pv-old.modelOffsetPV(:)));end
    end
    comp{end+1}=line67({k,s.t,s.r.mode,old.comparisonValid,old.comparisonStatus,dc.comparisonStatus,du.comparisonStatus,dc.comparisonValid,du.comparisonValid,pv.',da.',e,tn.'}); %#ok<AGROW>
    % Test local C6 correction jets on the same recorded current x. No feedback roll-out.
    if du.comparisonValid,source='UNCAPPED';d=du;
    elseif old.comparisonValid,source='LOGGED';d=old;pv=d.modelOffsetPV(:);
        try,[da,tn]=delta_acc67(d,p);assert(all(tn>0),'REV67:Tension','Nonpositive tension');catch,da=nan(3,1);end
    else,continue;end
    % P-only comparison is evaluated on all valid snapshots, as are other jets.
    % QP comparison on the selected subset, ground ON, fixed current plane.
    variants={'P','PV_ALL','PVA_ALL','PV_Z','PVA_Z','PV_XY','PVA_XY'};
    for j=1:numel(variants)
        c=zeros(3,7);c(:,1)=pv(1:3);v=pv(4:6);
        switch variants{j}
            case 'PV_ALL',c(:,2)=v;
            case 'PVA_ALL',c(:,2)=v;c(:,3)=da;
            case 'PV_Z',c(3,2)=v(3);
            case 'PVA_Z',c(3,2)=v(3);c(3,3)=da(3);
            case 'PV_XY',c(1:2,2)=v(1:2);
            case 'PVA_XY',c(1:2,2)=v(1:2);c(1:2,3)=da(1:2);
        end
        raw=nan(4,1);ep=NaN;ev=NaN;outside=NaN;tag='OK';qa='NOT_SELECTED';qb=qa;out=nan(1,4);
        try
            assert(all(isfinite(c(:))),'REV67:Jet','Invalid correction jet');xd=s.base+reshape([c;zeros(1,7)],28,1);
            raw=nominal_hlc(hlc,s.x,xd,s.P,true);ep=s.x(10)-xd(3);ev=s.x(13)-xd(7);
            tb=cfg.paperTorqueBounds;outside=any(raw<[cfg.paperThrustBounds(1);tb(:,1)]|raw>[cfg.paperThrustBounds(2);tb(:,2)]);
            if ismember(k,idx)
                [P,G,o,y]=setup67(s,cfg,true);tz=min(tb(3,2),max(tb(3,1),raw(4)));z=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),tz,P,G,s.obs.parts,o);
                K=CBF_REAL_D2T_INPUT_KERNEL(y(20),y(21),H,cfg.paperThrustBounds);assert(K.ok,'REV67:Kernel','No certified box');lo=[K.nu(1);tb(1:2,1)];hi=[K.nu(2);tb(1:2,2)];
                a=solve67(z,y,raw,cfg,H,lo,hi,{'LEGACY',0,1});b=solve67(z,y,raw,cfg,H,lo,hi,{'SOFT_R1',1,1});qa=a.status;qb=b.status;out=[a.te,b.te,a.qe,b.qe];
            end
        catch ME,tag=ME.identifier;end
        traj{end+1}=line67({k,s.t,source,variants{j},tag,reshape(c(:,1:3),1,9),raw.',ep,ev,outside,qa,qb,out}); %#ok<AGROW>
    end
end
end

function [da,tn]=delta_acc67(d,p)
% Actual and independent ORIGINAL-reference model end accelerations, no finite differences.
% actual end torques are logged; nominal end torques are original raw, within box by comparator gate.
[a,ra]=rhs(d.modelActual,[p.h(4);p.u(2:4)],p.P);
[b,rb]=rhs(d.modelNominal,[d.comparisonThrustEnd(1);d.comparisonRaw(2:4)],p.P);
da=a(11:13)-b(11:13);tn=-p.P(6)*[ra;rb];
end

function rows=thrust_unit67(cfg,H)
rows={'case,step,ref,T,q,nu,Tend,qEnd,actuator_cert,closed_loop_eig_max'};
B=cfg.paperThrustBounds(:);s=(B(2)-B(1));cases={'LEGACY',0,1;'CLIP_TARGET',0,1;'SOFT_R025',.25,1;'SOFT_R1',1,1;'SOFT_R4',4,1};
for j=1:size(cases,1)
    r=cases{j,2};Kp=2/((1+4*r)*H^2);Kd=(2+4*r)/((1+4*r)*H);A=[1-.5*H^2*Kp,H-.5*H^2*Kd;-H*Kp,1-H*Kd];rad=max(abs(eig(A)));
    T=B(1)+.4*s;q=0;
    for k=1:160
        % test step up and down, plus a raw target outside hard range (diagnostic only)
        ref=B(1)+.55*s;if k>=61,ref=B(1)+.3*s;end;if k>=121,ref=B(1)-.1*s;end
        K=CBF_REAL_D2T_INPUT_KERNEL(T,q,H,B);if ~K.ok,rows{end+1}=line67({cases{j,1},k,ref,T,q,nan(1,3),0,rad});break;end
        wn=objective67(T,q,[ref;0;0;0],cfg,H,cases(j,:));nu=min(K.nu(2),max(K.nu(1),wn(1)));cert=CBF_REAL_D2T_INPUT_KERNEL(T,q,H,B,nu);te=T+H*q+.5*H^2*nu;qe=q+H*nu;
        rows{end+1}=line67({cases{j,1},k,ref,T,q,nu,te,qe,cert,rad});if ~cert,break;end;T=te;q=qe;
    end
end
end
function s=line67(c)
p={};for i=1:numel(c),v=c{i};if ischar(v)||isstring(v),p{end+1}=['"',strrep(char(v),'"','""'),'"'];else,for a=double(v(:)).',p{end+1}=sprintf('%.17g',a);end,end,end;s=strjoin(p,',');
end

% Local REV38 comparator: only fixed offset caps removed. Other checks intact.
function [deltaPV,diag,nextComparison]=local_uncapped67(controllerResult,P,dt,cbfId,hlc,comparison,trackComparison,allowComparison,previousReference)
% REV30: original-reference closed-loop comparison (REV28B branch B).
% Actual uses recorded applied input; nominal uses previous original jet.
% Pure HLC on its own state; no do/CBF/live state mutation.
% Only the previous completed interval is evaluated. No future plant input.
nSub=2;
deltaPV=zeros(6,1);nextComparison=[];
diag=CBF_TRAJ_PHYSICAL_DIAG('NOT_EVALUATED');
start=tic;
if ~isnumeric(P) || ~isreal(P) || ~isvector(P) || numel(P)~=7 || any(~isfinite(P(:)))
    diag.status='INVALID_PREVIOUS_PARAMETERS';return
end
validateattributes(dt,{'numeric'},{'scalar','finite','positive'});
validateattributes(nSub,{'numeric'},{'scalar','integer','>=',1,'<=',16});
if ~isstruct(controllerResult) || ~isfield(controllerResult,'x') || ...
        ~isfield(controllerResult,'tmp') || ~isfield(controllerResult,'input')
    diag.status='CONTROLLER_SNAPSHOT_MISSING';return
end
x=double(controllerResult.x(:));raw=double(controllerResult.tmp(:));
u=double(controllerResult.input(:));P=double(P(:));
if numel(x)~=19 || numel(raw)~=4 || numel(u)~=4 || ...
        ~isreal([x;raw;u]) || any(~isfinite([x;raw;u])) || any(P<=0)
    diag.status='INVALID_PHYSICAL_SNAPSHOT';return
end
if abs(norm(x(1:4))-1)>0.01 || abs(norm(x(14:16))-1)>0.01
    diag.status='STATE_OUTSIDE_UNIT_MANIFOLD';return
end
if any(u<[0;-1;-1;-1]-1e-8) || any(u>[20;1;1;1]+1e-8)
    diag.status='APPLIED_INPUT_OUTSIDE_BOX';return
end
uBase=min(max(raw,[0;-1;-1;-1]),[20;1;1;1]);
if cbfId==3
    if ~isfield(controllerResult,'cbf') || ~isstruct(controllerResult.cbf)
        diag.status='ID3_INFO_MISSING';return
    end
    c=controllerResult.cbf;
    if isfield(c,'paperActuatorFallbackRateReset') && ...
            ~isempty(c.paperActuatorFallbackRateReset) && ...
            logical(c.paperActuatorFallbackRateReset)
        diag.status='ID3_FALLBACK_RATE_RESET_NOT_COMPARABLE';return
    end
    if ~isfield(c,'paperHold') || ~isstruct(c.paperHold)
        diag.status='ID3_HOLD_MISSING';return
    end
    h=c.paperHold;
    req={'active','T0','q0','nu','Tend','qEnd','dt'};
    if ~all(isfield(h,req)) || ~isscalar(h.active) || ~logical(h.active)
        diag.status='ID3_HOLD_INVALID';return
    end
    if ~isfield(c,'paperNominalNuRaw') || ...
            ~isfield(c,'paperAdmissibleNuAfterViability') || ...
            numel(c.paperAdmissibleNuAfterViability)~=2
        diag.status='ID3_BASELINE_ENVELOPE_UNKNOWN';return
    end
    vals=[h.T0;h.q0;h.nu;h.Tend;h.qEnd;h.dt; ...
          c.paperNominalNuRaw;c.paperAdmissibleNuAfterViability(:)];
    if any(~isfinite(vals)) || abs(h.dt-dt)>1e-10 || ...
            abs(u(1)-h.T0)>1e-8 || ...
            abs(h.Tend-(h.T0+dt*h.q0+0.5*dt^2*h.nu))>1e-8 || ...
            abs(h.qEnd-(h.q0+dt*h.nu))>1e-8
        diag.status='ID3_HOLD_INCONSISTENT';return
    end
    bounds=double(c.paperAdmissibleNuAfterViability(:));
    if bounds(1)>bounds(2)
        diag.status='ID3_EMPTY_BASELINE_ENVELOPE';return
    end
    nuBase=min(max(double(c.paperNominalNuRaw),bounds(1)),bounds(2));
    applied=[h.T0;u(2:4)];
    uBase=[h.T0;uBase(2:4)];
    diag.T0=h.T0;diag.Tdot0=h.q0;diag.TddotApplied=h.nu;
    diag.TddotBaseline=nuBase;
    diag.TendApplied=h.Tend;
    diag.TendBaseline=h.T0+dt*h.q0+0.5*dt^2*nuBase;
    diag.TdotEndApplied=h.qEnd;
    diag.TdotEndBaseline=h.q0+dt*nuBase;
    diffPhysical=[diag.TendApplied-diag.TendBaseline;u(2:4)-uBase(2:4)];
    policyA=[h.T0,h.q0,h.nu];policyB=[h.T0,h.q0,nuBase];
else
    applied=u;
    diffPhysical=applied-uBase;
    policyA=[u(1),0,0];policyB=[uBase(1),0,0];
end
diag.baseline=uBase;diag.applied=applied;diag.deltaControl=diffPhysical;
diag.active=any(abs(diffPhysical)>1e-8);
[diag.returnGate,diag.returnGateReason]=CBF_TRAJ_RETURN_GATE(controllerResult,diag,cbfId);
if ~diag.active && ~trackComparison
    diag.valid=true;diag.status='EQUIVALENT_BOUNDED_ACTUATION';
    diag.elapsedMs=1000*toc(start);return
end
try
    xA=project_state(propagate(x,applied,policyA,P,dt,nSub));
    if all(diffPhysical==0),xB=xA;else,xB=project_state(propagate(x,uBase,policyB,P,dt,nSub));end
    deltaPV=xA(8:13)-xB(8:13);
    if any(~isfinite(deltaPV)),error('CBFTraj:NonfiniteLocal','NonfiniteLocal');end
catch ME
    diag.status=['LOCAL_INVALID:' ME.identifier];diag.returnGate=false;
    diag.elapsedMs=1000*toc(start);return
end
diag.valid=true;diag.status='OK';
if ~diag.active,diag.status='EQUIVALENT_BOUNDED_ACTUATION';end
if ~allowComparison
    diag.comparisonStatus='LATCHED_OFF';diag.elapsedMs=1000*toc(start);return
end
try
    if ~isfield(controllerResult,'xd') || numel(controllerResult.xd)~=28
        error('CBFTraj:ComparisonReferenceMissing','ComparisonReferenceMissing');
    end
    xd=double(controllerResult.xd(:));
    if any(~isfinite(xd)) || ~isreal(xd),error('CBFTraj:ComparisonReferenceInvalid','ComparisonReferenceInvalid');end
    % Both references must belong to the completed interval. The live HLC
    % may wrap only yaw; all other 27 values must match the recorded output.
    if ~isstruct(previousReference) || ~all(isfield(previousReference,{'before28','after28'}))
        error('CBFTraj:PreviousReferenceMissing','PreviousReferenceMissing');
    end
    baseXd=double(previousReference.before28(:));sentXd=double(previousReference.after28(:));
    if numel(baseXd)~=28 || numel(sentXd)~=28 || ...
            ~isreal([baseXd;sentXd]) || any(~isfinite([baseXd;sentXd]))
        error('CBFTraj:PreviousReferenceInvalid','PreviousReferenceInvalid');
    end
    mask=[1:3,5:28];
    if any(abs(sentXd(mask)-xd(mask))>1e-9*(1+abs(xd(mask))))
        error('CBFTraj:PreviousReferenceAlignment','PreviousReferenceAlignment');
    end
    diag.comparisonReference28=baseXd;
    if isempty(comparison)
        % Verify the generated pure HLC matches the recorded live request.
        check=nominal_hlc(hlc,x,xd,P,false);
        diag.replayRawError=max(abs(check-raw));
        if any(abs(check-raw)>1e-7*(1+abs(raw)))
            error('CBFTraj:HLCReplayMismatch','Recorded raw input does not match pure HLC');
        end
        xb=x;tb=policyA(1:2).';
    else
        xb=project_state(rebase_state(x,comparison.actual,comparison.nominal));
        tb=comparison.thrust;
    end
    % Same original-reference branch as REV28B offline test B.
    rawB=nominal_hlc(hlc,xb,baseXd,P,true);
    diag.comparisonRaw=rawB;
    if any(rawB<[0;-1;-1;-1]-1e-8 | rawB>[20;1;1;1]+1e-8)
        error('CBFTraj:ComparisonRawOutsideBox','ComparisonRawOutsideBox');
    end
    if isempty(comparison) && all(abs(rawB-raw)<=1e-12*(1+abs(raw)))
        % Same initial state and request: reuse the recorded envelope.
        yb=xB;tbEnd=[diag.TendBaseline;diag.TdotEndBaseline];
        if cbfId~=3,tbEnd=[uBase(1);0];end
    else
        [yb,tbEnd]=baseline_step(xb,tb,rawB,P,dt,nSub,cbfId,hlc.cbfConfig);
    end
    diag.comparisonStarted=isempty(comparison);
    % Reject a comparison outside its configured diagnostic domain;
    % never clip its output and never retain a divergent velocity.
    diag.comparisonRaw=rawB;
    if any(~isfinite(rawB)) || any(rawB<[0;-1;-1;-1]-1e-8 | rawB>[20;1;1;1]+1e-8)
        error('CBFTraj:ComparisonRawOutsideBox','ComparisonRawOutsideBox');
    end
    [~,ra0]=rhs(x,at(applied,policyA,0),P);
    [~,ra1]=rhs(xA,at(applied,policyA,dt),P);
    [~,rb0]=rhs(x,at(uBase,policyB,0),P);
    [~,rb1]=rhs(xB,at(uBase,policyB,dt),P);
    if any(~isfinite([ra0,ra1,rb0,rb1])) || max([ra0,ra1,rb0,rb1])>=0
        error('CBFTraj:ComparisonCableSlack','ComparisonCableSlack');
    end
    pv=xA(8:13)-yb(8:13);
    diag.modelActual=xA;diag.modelNominal=yb;diag.modelOffsetPV=pv;
    diag.comparisonThrustEnd=tbEnd;
    if any(~isfinite([pv;tbEnd]))
        error('CBFTraj:ComparisonDomain','ComparisonDomain');
    end
    nextComparison=struct('actual',xA,'nominal',yb,'thrust',tbEnd);
    diag.comparisonValid=true;diag.comparisonStatus='OK';
catch ME
    diag.comparisonStatus=ME.identifier;nextComparison=[];
end
diag.elapsedMs=1000*toc(start);
end

function raw=nominal_hlc(hlc,x,xd,P,adjustYaw)
% Verbatim generated pure-function sequence of HLC_SUSPENDED_LOAD_CBF_REAL.do.
% The methods take all numerical inputs explicitly; no live controller do().
if adjustYaw
    q=x(1:4);yaw=atan2(2*(q(1)*q(4)+q(2)*q(3)),1-2*(q(3)^2+q(4)^2));
    xd(4)=yaw-atan2(sin(yaw-xd(4)),cos(yaw-xd(4)));
end
P=[P(:).',0,0];a=hlc.param;
vf=hlc.Vfd_SuspendedLoadxyDst(a.dt,x,xd.',a.F1);
vs=hlc.Vs_SuspendedLoadxyDst(x,xd.',vf,P,a.F2,a.F3,a.F4);
uf=hlc.Uf_SuspendedLoadxyDst(x,xd.',vf,P);
beta=hlc.Beta2_SuspendedLoadxyDst(x,xd.',vf,P);
b=hlc.V2_alpha2_SuspendedLoadxyDst(x,xd.',vf,vs.',P);
if any(~isfinite(beta(:))) || rcond(beta)<1e-12,error('CBFTraj:ComparisonHLCIllConditioned','ComparisonHLCIllConditioned');end
raw=[uf(1);beta\b];
if ~isreal(raw) || any(~isfinite(raw)),error('CBFTraj:ComparisonHLCNonfinite','ComparisonHLCNonfinite');end
end

function y=propagate(x,u,thrust,P,dt,nSub)
h=dt/nSub;y=x;
for k=1:nSub
    t=(k-1)*h;
    k1=rhs(y,at(u,thrust,t),P);
    k2=rhs(y+h*k1/2,at(u,thrust,t+h/2),P);
    k3=rhs(y+h*k2/2,at(u,thrust,t+h/2),P);
    k4=rhs(y+h*k3,at(u,thrust,t+h),P);
    y=y+h*(k1+2*k2+2*k3+k4)/6;
end
end

function uk=at(u,profile,s)
uk=u;
uk(1)=profile(1)+profile(2)*s+0.5*profile(3)*s^2;
end

function [out,radial]=rhs(x,u,p)
% Same 19-state suspended-load ideal dynamics used in V81 research.
% x=[quaternion(4); bodyOmega(3); loadP(3); loadV(3);
%    cableDirection(3); cableOmega(3)].
m=p(1);J=p(2:4);g=p(5);ml=p(6);L=p(7);
q=x(1:4);omega=x(5:7);dir=x(14:16);omegaL=x(17:19);
b3=[2*(q(2)*q(4)+q(1)*q(3)); ...
    2*(q(3)*q(4)-q(1)*q(2)); ...
    q(1)^2-q(2)^2-q(3)^2+q(4)^2];
qd=0.5*[-q(2:4)'*omega; q(1)*omega+cross(q(2:4),omega)];
wd=(u(2:4)-cross(omega,J.*omega))./J;
crossLD=cross(omegaL,dir);
radial=(u(1)*dot(dir,b3)-m*L*dot(crossLD,crossLD))/(m+ml);
out=[qd;wd;x(11:13);-g*[0;0;1]+radial*dir; ...
    crossLD;-(u(1)/(m*L))*cross(dir,b3)];
end


function [y,tEnd]=baseline_step(x,t,raw,P,dt,nSub,cbfId,ac)
u=min(max(raw,[0;-1;-1;-1]),[20;1;1;1]);
if cbfId==3
    % Exact same actuator-only feasibility routine as ID3 itself, but on
    % the independent comparison actuator state. No live config mutation.
    ac.paperThrustState=struct('initialized',true,'T',t(1),'q',t(2));
    [u,fb]=CBF_REAL_SCHEME_03_PAPER_EXTENSION('fallback',ac,raw,dt);
    if fb.rateReset || abs(u(1)-t(1))>1e-8
        error('CBFTraj:ComparisonRateReset','Comparison actuator reset rejected');
    end
    h=fb.paperHold;policy=[h.T0,h.q0,h.nu];tEnd=[h.Tend;h.qEnd];
else
    policy=[u(1),0,0];tEnd=[u(1);0];
end
% Taut-cable model validity check at integration endpoints (not a proof
% over the whole interval). pT points from the drone towards the load.
[~,r0]=rhs(x,at(u,policy,0),P);
y=project_state(propagate(x,u,policy,P,dt,nSub));
[~,r1]=rhs(y,at(u,policy,dt),P);
if ~all(isfinite([r0,r1])) || max([r0,r1])>=0
    error('CBFTraj:ComparisonCableSlack','Nonpositive model cable tension');
end
end

function y=project_state(y)
if any(~isfinite(y)) || abs(norm(y(1:4))-1)>0.01 || ...
        abs(norm(y(14:16))-1)>0.01
    error('CBFTraj:ComparisonManifold','Invalid integrated manifold state');
end
y(1:4)=y(1:4)/norm(y(1:4));y(14:16)=y(14:16)/norm(y(14:16));
end
function b=align_quat(a,b)
if dot(a(1:4),b(1:4))<0,b(1:4)=-b(1:4);end
end
function b=rebase_state(x,a,bOld)
a=project_state(a);bOld=project_state(align_quat(a,bOld));
b=x+(bOld-a);
% Preserve relative rotation in SO(3) and shortest rotation on S^2.
qRel=qmul(bOld(1:4),[a(1);-a(2:4)]);
b(1:4)=qmul(qRel,x(1:4)/norm(x(1:4)));
v=a(14:16);w=bOld(14:16);c=dot(v,w);
if c<=-1+1e-8,error('CBFTraj:ComparisonAntipodal','Cable rotation ambiguous');end
k=cross(v,w);z=x(14:16)/norm(x(14:16));
b(14:16)=z+cross(k,z)+cross(k,cross(k,z))/(1+c);
end
function q=qmul(a,b)
q=[a(1)*b(1)-dot(a(2:4),b(2:4)); ...
    a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];
end

function put_entry(z,name,s)
e=java.util.zip.ZipEntry(name);z.putNextEntry(e);
b=unicode2native(s,'UTF-8');b=typecast(uint8(b(:)),'int8');
z.write(b,0,numel(b));z.closeEntry();
end

function close_zip(z)
try,z.close();catch,end
end

function delete_if_exists(p)
if exist(p,'file'),delete(p);end
end


