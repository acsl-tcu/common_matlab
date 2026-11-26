function zipPath=CBF_ID3_LOAD_DEGREE_TEST_REV73()
% Read-only REV69 GUI snapshots. No production edits or new control application.
% Exact analytic time-series through order 6, independent numerical LP/RK4.
folder=fileparts(mfilename('fullpath'));zipPath=fullfile(folder,'CBF_ID3_LOAD_DEGREE_REV73_RESULTS.zip');
tmp=[tempname(folder),'.zip']; cleanup=onCleanup(@()delete_if_exists(tmp));
fos=java.io.FileOutputStream(tmp);zos=java.util.zip.ZipOutputStream(fos);zc=onCleanup(@()close_zip(zos));
summary="REV73 LOAD RELATIVE DEGREE / RADIAL ACCELERATION REPARAMETERIZATION"+newline;
try
    assert(evalin('base','exist(''app'',''var'')')~=0,'REV73:App','Stopped GUI app required');
    app=evalin('base','app');assert(isa(app,'SimExp')&&isvalid(app),'REV73:App','Invalid app');
    assert((isempty(app.cha)||strcmp(string(app.cha),"s"))&&isempty(app.update_timer)&&startsWith(string(app.StartButton.Text),"Start")&&strcmp(string(app.cha0),"s"),'REV73:App','Stop normally; do not Reload');
    hlc=app.agent(1).controller.hlc_suspended;cfg=hlc.cbfConfig;assert(cfg.cbfId==3,'REV73:ID','ID3 required');
    assert(exist('linprog','file')>0,'REV73:LP','Optimization Toolbox required');
    H=double(hlc.param.dt);P0=double(hlc.self.parameter.get(["mass","jx","jy","jz","gravity","loadmass","cableL"]));P0=P0(:);
    assert(numel(P0)==7&&all(isfinite(P0))&&all(P0>0)&&H>0,'REV73:Parameters');
    assert(contains(fileread(which('CBF_REAL_D2T_ALL_EVAL')),'GROUND_CABLE'),'REV73:Version','REV64 ground evaluator required');
    rho=1;if isfield(cfg,'paperThrustRateRho'),rho=cfg.paperThrustRateRho;end
    summary=summary+sprintf('dt=%.17g P=%s plane=%s rho=%.17g ground=%d thrust=%s torque=%s scale=%s\n',H,mat2str(P0.',17),cfg.paperPlaneMethod,rho,cfg.paperGroundEnabled,mat2str(cfg.paperThrustBounds),mat2str(cfg.paperTorqueBounds),mat2str(cfg.paperControlScale));
    summary=summary+"Formal derivative probes are NOT applied inputs; NU/TX/TY central differences are secants at held profiles, not global affine claims at order 6. SIGMA4 is a coordinate/input redesign, NOT a tested controller. Numerical LP and RK4 not certificates; no new closed-loop flight. Fixed eta and fixed normal when appropriate; moving CENTER/SHAPE/PW normal differentiated."+newline;
    [S,scan]=scan73(app.logger,hlc,cfg,P0,H);put_entry(zos,'SCAN.csv',strjoin(scan,newline));valid=find(~cellfun(@isempty,S));assert(~isempty(valid),'REV73:Snapshots');
    mod=[];bad=[];for k=valid(:).',s=S{k};if ~s.c.cbf.nominalFeasible,mod(end+1)=k;end;if ~s.c.cbf.success,bad(end+1)=k;end;end
    idx=valid(1:50:end);if ~isempty(mod),idx=[idx(:);(mod(1)-5:mod(1)+40).'];end
    if ~isempty(bad),idx=[idx(:);(bad(1)-4:bad(1)+8).';bad(:)];end
    idx=intersect(valid,unique(idx));
    [unit,us]=unit73(P0);put_entry(zos,'UNIT.csv',strjoin(unit,newline));summary=summary+us;
    [rows,deg,lp,hold,replay]=run73(S,idx,cfg,H,rho);
    put_entry(zos,'ROWS.csv',strjoin(rows,newline));put_entry(zos,'DEGREE.csv',strjoin(deg,newline));put_entry(zos,'LP.csv',strjoin(lp,newline));put_entry(zos,'HOLD.csv',strjoin(hold,newline));put_entry(zos,'REPLAY.csv',strjoin(replay,newline));
    summary=summary+sprintf('valid=%d selected=%d row_records=%d degree_records=%d lp_records=%d hold_records=%d\n',numel(valid),numel(idx),numel(rows)-1,numel(deg)-1,numel(lp)-1,numel(hold)-1);
    summary=summary+"STATUS=COMPLETE_DIAGNOSTIC (inspect UNIT/REPLAY and individual statuses; no safety guarantee)"+newline;
catch ME,summary=summary+"STATUS=FAILED_OR_PARTIAL"+newline+string(getReport(ME,'extended','hyperlinks','off'))+newline;end
put_entry(zos,'SUMMARY.txt',char(summary));zos.close();clear zc
[ok,msg]=movefile(tmp,zipPath,'f');assert(ok,'REV73:ZIP','%s',msg);clear cleanup
fprintf('[REV73] %s\n%s\n',zipPath,char(summary));
end

function [rows,degree,lp,hold,replay]=run73(S,idx,cfg,H,rho)
rows={'k,t,name,h,psi1,psi2,psi3,psi4,A_nu,A_tx,A_ty,b,applied_residual,nominal_residual,row_box_max,row_box_min'};
degree={'k,t,name,probe,order,dx,dy,dz,dh,scaled_h4_replay,scaled_position4_identity,scaled_h6_identity'};
lp={'k,t,case,exit,margin,nu_lo,nu_hi'};
hold={'k,t,case,nu,tx,ty,cert,ct_min_residual,dpX,dpY,dpZ,deltaX_vs_nom,deltaY_vs_nom,deltaZ_vs_nom,load_h_end,all_h_end,all_lower_end,min_tension_grid,rk4_refine_error,status'};
replay={'k,t,status,scaled_A_error,scaled_lower_error,scaled_position_jet4_error,sigma_reconstruct_jet6_error,sigma_lower_input_error,sigma_affine_error,sigma_h_lower_error,sigma_h_affine_error'};
for k=idx(:).'
    s=S{k};tag='OK';e=nan(1,8);
    try
        [P,G,o,y]=setup73(s,cfg,s.ground);tb=cfg.paperTorqueBounds;tz=min(tb(3,2),max(tb(3,1),s.raw(4)));w=[s.h(3);s.u(2:3)];
        z=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),tz,P,G,s.obs.parts,o);c=s.c.cbf;
        assert(isequal(z.names(:),c.constraintNames(:)),'REV73:Rows');
        e(1)=max([0;abs(z.A(:)-c.paperControlEffect(:))./(1+abs(c.paperControlEffect(:)))]);
        e(2)=0;for j=1:numel(z.names),a=z.stages{j}(1:end-1);b=c.paperAllStages{j}(1:end-1);e(2)=max([e(2);abs(a(:)-b(:))./(1+abs(b(:)))]);end
        assert(max(e(1:2))<=1e-7,'REV73:Replay');
        K=CBF_REAL_D2T_INPUT_KERNEL(y(20),y(21),H,cfg.paperThrustBounds);assert(K.ok,'REV73:Kernel');lo=[K.nu(1);tb(1:2,1)];hi=[K.nu(2);tb(1:2,2)];
        Tref=s.raw(1);if rho>0,Tref=min(cfg.paperThrustBounds(2),max(cfg.paperThrustBounds(1),Tref));end
        wn=[(2*(Tref-y(20)-H*y(21))-4*rho*H*y(21))/((1+4*rho)*H^2);s.raw(2:3)];wc=min(hi,max(lo,wn));
        for j=1:numel(z.names),st=z.stages{j};a=z.A(j,:);v=nan(1,5);v(1:numel(st))=st;v(numel(st))=z.b(j)+a*w;
            rows{end+1}=line67({k,s.t,z.names{j},v,a,z.b(j),z.b(j)+a*w,z.b(j)+a*wc,z.b(j)+max(a,0)*hi+min(a,0)*lo,z.b(j)+max(a,0)*lo+min(a,0)*hi});end %#ok<AGROW>
        for j=1:3,l=lo;u=hi;cases={'ALL','FIX_NOMINAL_NU','FIX_APPLIED_NU'};if j==2,l(1)=wc(1);u(1)=wc(1);elseif j==3,l(1)=w(1);u(1)=w(1);end
            [m,f]=margin67(z,l,u,cfg.paperControlScale(:));lp{end+1}=line67({k,s.t,cases{j},f,m,l(1),u(1)});end
        Tc=[y(20),y(21),w(1)/2,0,0,0];ta=zeros(3,6);ta(:,1)=[w(2:3);tz];X=jet73(y(1:19),Tc,ta,P);J=CBF_REAL_D2T_JET(y(1:19),y(20),y(21),w(1),ta(:,1),P);
        e(3)=scaled73(X(:,1:5),J.stateTaylor);assert(e(3)<=1e-10,'REV73:JetReplay');
        [DL,~]=coeff73(y,P);sig=sigma73(X,Tc,P,5);[Y,Tsig]=sigmajet73(y(1:19),sig,ta,P);e(4)=scaled73(Y,X); % same formal trajectory, reconstructed thrust
        e(5)=0;e(6)=0;e(7)=0;e(8)=0;
        li=find(startsWith(z.names,'LOAD_SPHERE_'));np=numel(s.obs.parts);za=CBF_REAL_D2T_ALL_EVAL(y,w,tz,P,G,s.obs.parts,o,z.plan);
        for j=1:9
            % T4, tauXdot, tauYdot, tauXddot, tauYddot, T3, all unit physical derivatives.
            t1=Tc;t2=Tc;a1=ta;a2=ta;labels={'T4','TX_DOT','TY_DOT','TX_DDOT','TY_DDOT','T3','NU','TX','TY'};
            switch j
                case 1,t1(5)=t1(5)+1/24;t2(5)=t2(5)-1/24;
                case {2,3},a1(j-1,2)=1;a2(j-1,2)=-1;
                case {4,5},a1(j-3,3)=.5;a2(j-3,3)=-.5;
                case 6,t1(4)=1/6;t2(4)=-1/6;
                case 7,t1(3)=t1(3)+.5;t2(3)=t2(3)-.5;
                case {8,9},a1(j-7,1)=a1(j-7,1)+.1;a2(j-7,1)=a2(j-7,1)-.1;
            end
            U=jet73(y(1:19),t1,a1,P);V=jet73(y(1:19),t2,a2,P);amp=1;if j>=8,amp=.1;end;dp=(U(8:10,:)-V(8:10,:))/(2*amp).*factorial(0:6);
            ix=nan;if j==1,ix=1;elseif j==4,ix=2;elseif j==5,ix=3;end
            pe=nan;if isfinite(ix),pe=scaled73(dp(:,7),DL(:,ix));end
            for r=li(:).'
                part=s.obs.parts(mod(r-1,np)+1);h0=loadgap73(X,part,G.loadSafetyRadius,z.plan,r);hp=loadgap73(U,part,G.loadSafetyRadius,z.plan,r);hm=loadgap73(V,part,G.loadSafetyRadius,z.plan,r);dh=(hp-hm)/(2*amp).*factorial(0:6);
                hr=scaled73(h0(1:5),za.hTaylor{r});assert(hr<1e-8,'REV73:GapReplay');
                
                he=nan;if isfinite(ix),he=scaled73(dh(7),z.A(r,ix));end
                for d=4:6,degree{end+1}=line67({k,s.t,z.names{r},labels{j},d,dp(:,d+1).',dh(d+1),hr,pe,he});end
            end
        end
        % Exact radial-acceleration extension: sigma and its first 3 derivatives states;
        % independent sigma4 and original torques. Check lower stages and affine sixth.
        C=cell(1,4);C{1}=Y;for j=1:3,ss=sig;aa=ta;if j==1,ss(5)=ss(5)+1/24;else,aa(j-1,1)=aa(j-1,1)+.1;end;C{j+1}=sigmajet73(y(1:19),ss,aa,P);end
        ss=sig;ss(5)=ss(5)+.7/24;aa=ta;aa(1,1)=aa(1,1)-.12;aa(2,1)=aa(2,1)+.08;D=sigmajet73(y(1:19),ss,aa,P);pred=Y+.7*(C{2}-Y)-1.2*(C{3}-Y)+.8*(C{4}-Y);
        for j=2:4,e(5)=max(e(5),scaled73(C{j}(8:10,1:6),Y(8:10,1:6)));end
        e(6)=scaled73(D(8:10,7),pred(8:10,7));
        for r=li(:).'
            part=s.obs.parts(mod(r-1,np)+1);hh=loadgap73(Y,part,G.loadSafetyRadius,z.plan,r);hp=loadgap73(D,part,G.loadSafetyRadius,z.plan,r);hc=zeros(3,7);
            for j=1:3,hc(j,:)=loadgap73(C{j+1},part,G.loadSafetyRadius,z.plan,r)-hh;e(7)=max(e(7),scaled73(hh(1:6)+hc(j,1:6),hh(1:6)));end
            e(8)=max(e(8),scaled73(hp(7),hh(7)+[.7,-1.2,.8]*hc(:,7)));
            for j=1:3,dd=(C{j+1}(8:10,7)-Y(8:10,7))*720/(1-.9*(j>1));degree{end+1}=line67({k,s.t,z.names{r},sprintf('SIGMA4_OR_TAU_%d',j),6,dd.',hc(j,7)*720/(1-.9*(j>1)),nan,nan,nan});end
        end
        assert(max(e(4:8))<=1e-7,'REV73:SigmaIdentity');
        % One-period, fixed decision and physical thrust profile, independent RK4.
        base=project_state(propagate(y(1:19),[y(20);wc(2:3);tz],[y(20),y(21),wc(1)],s.P,H,16));
        W=[wc,w,[wc(1);lo(2);wc(3)],[wc(1);hi(2);wc(3)],[wc(1);wc(2);lo(3)],[wc(1);wc(2);hi(3)]];
        labels={'CLIPPED_NOMINAL','APPLIED','TX_MIN','TX_MAX','TY_MIN','TY_MAX'};
        for j=1:size(W,2)
            v=W(:,j);profile=[y(20),y(21),v(1)];u=[y(20);v(2:3);tz];x1=project_state(propagate(y(1:19),u,profile,s.P,H,8));x2=project_state(propagate(y(1:19),u,profile,s.P,H,16));
            te=y(20)+H*y(21)+.5*H^2*v(1);qe=y(21)+H*v(1);zz=CBF_REAL_D2T_ALL_EVAL([x2;te;qe],zeros(3,1),tz,P,G,s.obs.parts,o,z.plan);
            tn=Inf;for t=linspace(0,H,5),xx=project_state(propagate(y(1:19),u,profile,s.P,t,8));[~,rad]=rhs(xx,at(u,profile,t),s.P);tn=min(tn,-s.P(6)*rad);end
            cert=CBF_REAL_D2T_INPUT_KERNEL(y(20),y(21),H,cfg.paperThrustBounds,v(1));lh=nan;if ~isempty(li),lh=min(zz.h(li));end
            hold{end+1}=line67({k,s.t,labels{j},v.',cert,min(z.b+z.A*v),x2(8:10).'-y(8:10).',x2(8:10).'-base(8:10).',lh,min(zz.h),min(zz.lower),tn,max(abs(x1-x2)),'RK4_GRID_ONLY'});
        end
    catch ME,tag=ME.identifier;if isempty(tag),tag='UNKNOWN_ERROR';end;fprintf('[REV73] k=%d %s %s\n',k,tag,ME.message);end
    replay{end+1}=line67({k,s.t,tag,e});
end
end

function [DL,Db]=coeff73(y,P)
q=y(1:4);a=q(1);b=q(2);c=q(3);d=q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];p=y(14:16);Db=[-R(:,2)/P.J(1),R(:,1)/P.J(2)];DL=p/(P.m+P.mL)*[p.'*R(:,3),y(20)*p.'*Db];
end
function X=jet73(x,Tc,ta,P)
X=zeros(19,7);X(:,1)=x;for k=0:5,X(:,k+2)=rhs_taylor(X(:,1:k+1),Tc,ta,P,k)/(k+1);end
end
function sig=sigma73(X,Tc,P,N)
sig=zeros(1,N+1);b=zeros(3,N+1);v=b;p=X(14:16,:);for k=0:N,b(:,k+1)=body_axis(X(1:4,:),k);v(:,k+1)=cross_at(X(17:19,:),p,k);end
for k=0:N,for j=0:k,sig(k+1)=sig(k+1)+Tc(j+1)*dot_at(p,b,k-j);end;sig(k+1)=(sig(k+1)-P.m*P.cableL*dot_at(v,v,k))/(P.m+P.mL);end
end
function [X,Tc]=sigmajet73(x,sig,ta,P)
X=zeros(19,7);X(:,1)=x;Tc=zeros(1,6);b=zeros(3,6);v=b;den=zeros(1,6);
for k=0:5
    p=X(14:16,1:k+1);b(:,k+1)=body_axis(X(1:4,:),k);v(:,k+1)=cross_at(X(17:19,:),p,k);den(k+1)=dot_at(p,b,k);
    assert(abs(den(1))>1e-10,'REV73:SigmaSingularity','p dot b3 singular; numerical guard only');
    n=(P.m+P.mL)*sig(k+1)+P.m*P.cableL*dot_at(v,v,k);for j=1:k,n=n-den(j+1)*Tc(k-j+1);end
    Tc(k+1)=n/den(1);X(:,k+2)=rhs_taylor(X(:,1:k+1),Tc,ta,P,k)/(k+1);
end
end
function h=loadgap73(X,part,r,plan,j)
D=X(8:10,:);D(:,1)=D(:,1)-part.center(:);R=eye(3);if isfield(part,'R'),R=part.R;end
kind='ellipsoid';if isfield(part,'kind'),kind=char(part.kind);end
if strcmp(kind,'sphere'),if isfield(part,'params'),a=part.params.radius;else,a=part.radius;end;a=repmat(a,3,1);R=eye(3);else,if isfield(part,'params'),a=part.params.axes;else,a=part.axes;end;end
Q=R*diag(a(:).^2)*R.';mode=char(plan.mode);
if strcmp(mode,'FIXED_SHAPE'),N=zeros(3,7);N(:,1)=plan.normal(:,j);else
    if strcmp(mode,'CENTER'),V=D;else,eta=plan.eta(j);V=((1-eta)*r^2*eye(3)+eta*Q)\D;end
    vnorm=sqrt73(dotseries73(V,V));N=zeros(3,7);for k=0:6,t=V(:,k+1);for l=1:k,t=t-vnorm(l+1)*N(:,k-l+1);end;N(:,k+1)=t/vnorm(1);end
end
h=dotseries73(N,D)-sqrt73(dotseries73(N,Q*N));h(1)=h(1)-r;
end
function a=dotseries73(U,V)
a=zeros(1,7);for k=0:6,a(k+1)=dot_at(U,V,k);end
end
function a=sqrt73(b)
a=zeros(1,7);assert(b(1)>0,'REV73:Sqrt');a(1)=sqrt(b(1));for k=1:6,t=b(k+1);for j=1:k-1,t=t-a(j+1)*a(k-j+1);end;a(k+1)=t/(2*a(1));end
end
function e=scaled73(a,b),e=max([0;abs(a(:)-b(:))./(1+abs(b(:)))]);end
function [rows,summary]=unit73(p)
P=struct('m',p(1),'J',p(2:4),'gravity',p(5),'mL',p(6),'cableL',p(7));rows={'case,probe,order,dx,dy,dz,identity_error'};err=0;
for j=1:3
    x=zeros(19,1);x(1)=1;x(10)=1;x(16)=-1;T=(P.m+P.mL)*P.gravity;
    if j==2,x(14:16)=[sin(.3);0;-cos(.3)];elseif j==3,x(1:4)=[cos(.15);sin(.15);0;0];x(14:16)=[0;sin(.2);-cos(.2)];x(5:7)=[.2;-.3;.1];x(17:19)=[.1;.2;0];x(17:19)=x(17:19)-x(14:16)*dot(x(14:16),x(17:19));end
    Tc=[T,0,0,0,0,0];ta=zeros(3,6);[DL,Db]=coeff73([x;T;0],P);
    for a=1:3
        t1=Tc;t2=Tc;a1=ta;a2=ta;if a==1,t1(3)=.5;t2(3)=-.5;else,a1(a-1,1)=1;a2(a-1,1)=-1;end
        U=jet73(x,t1,a1,P);V=jet73(x,t2,a2,P);dp=(U(8:10,:)-V(8:10,:))/2.*factorial(0:6);e=scaled73(dp(:,5),DL(:,a));err=max(err,e);
        if j==1&&a>1,e=max(e,scaled73(dp(:,7),P.gravity*T/(P.m*P.cableL)*Db(:,a-1)));err=max(err,e);end
        for d=2:6,rows{end+1}=line67({j,a,d,dp(:,d+1).',e});end
    end
end
assert(err<1e-8,'REV73:Unit','Analytic unit identity failed');summary=sprintf('unit_max_scaled_error=%.17g\n',err);
end

function [S,rows]=scan73(logger,hlc,cfg,P0,H)
D=logger.Data;L=D.agent(1);n=min([logger.k,numel(D.t),numel(D.phase),numel(L.controller.result),numel(L.estimator.result),numel(L.sensor.result),numel(L.reference.result)]);
S=cell(n,1);rows={'k,t,status,raw_scaled_error,ground_logged,success,modified,parts,hold_cert'};
for k=1:n
    if ~strcmp(char(D.phase(k)),'f'),continue;end
    t=double(D.t(k));a=nan(6,1);tag='OK';
    try
        c=L.controller.result{k};r=L.reference.result{k}.cbfTraj;sr=L.sensor.result{k};h=c.cbf.paperHold;
        assert(isfield(r,'physicalPrevious')&&isfield(r,'correctionRevision')&&r.correctionRevision==69,'REV73:TrajVersion','REV69 reference record required');
        assert(h.active&&abs(h.dt-H)<=1e-10,'REV73:Hold','Inactive or wrong hold');
        P=P0;P(6)=double(L.estimator.result{k}.state.mL);
        x=double(c.x(:));raw=double(c.tmp(:));u=double(c.input(:));xd=double(c.xd(:));base=double(r.before28(:));
        assert(numel(x)==19&&numel(xd)==28&&numel(base)==28&&numel(raw)==4&&numel(u)==4&&all(isfinite([x;raw;u;xd;base;P]))&&all(P>0),'REV73:Snapshot','Invalid dimensions or finite values');
        mask=[1:3,5:28];sent=double(r.after28(:));assert(all(abs(sent(mask)-xd(mask))<=1e-9*(1+abs(xd(mask)))),'REV73:Reference','Reference mismatch');
        assert(isfield(sr,'cbfObservedWorld')&&isfield(sr,'cbfSensorTime')&&abs(double(sr.cbfSensorTime)-t)<=1.5*H,'REV73:Sensor','Missing/stale sensor');
        obs=sr.cbfObservedWorld;assert(~isfield(obs,'dynamicIndices')||isempty(obs.dynamicIndices),'REV73:Dynamic','Static obstacles only');
        v=nominal_hlc(hlc,x,xd,P,false);err=max(abs(v-raw)./(1+abs(raw)));a(1)=err;assert(err<=1e-7,'REV73:RawReplay','HLC raw mismatch');
        assert(isfield(c.cbf,'paperPlaneMethod')&&strcmp(char(c.cbf.paperPlaneMethod),char(cfg.paperPlaneMethod)),'REV73:Plane','Logged plane/config mismatch');
        assert(isfield(c.cbf,'groundActive'),'REV73:Ground','Ground active flag missing');
        hold=[h.T0;h.q0;h.nu;h.Tend;h.qEnd];assert(all(isfinite(hold))&&abs(u(1)-hold(1))<=1e-8&&abs(hold(4)-(hold(1)+H*hold(2)+.5*H^2*hold(3)))<=1e-8&&abs(hold(5)-(hold(2)+H*hold(3)))<=1e-8,'REV73:Hold','Hold inconsistency');
        cert=CBF_REAL_D2T_INPUT_KERNEL(hold(1),hold(2),H,cfg.paperThrustBounds,hold(3));
        a(2:6)=[c.cbf.groundActive;c.cbf.success;c.cbf.modified;numel(obs.parts);cert];
        assert(cert,'REV73:Actuator','Logged hold not certified by active kernel');
        S{k}=struct('k',k,'t',t,'x',x,'raw',raw,'u',u,'xd',xd,'base',base,'P',P,'h',hold,'c',c,'r',r,'obs',obs,'ground',logical(c.cbf.groundActive),'rawErr',err);
    catch ME,tag=ME.identifier;end
    rows{end+1}=line67({k,t,tag,a(:).'}); %#ok<AGROW>
end
end

function [P,G,o,y]=setup73(s,cfg,ground)
p=s.P;P=struct('m',p(1),'J',p(2:4),'gravity',p(5),'mL',p(6),'cableL',p(7),'dstx',0,'dsty',0);
c=CBF_COMMON_GEOMETRY(P,struct());G=struct('collisionMode','cable_ellipsoid','cableAxisShort',cfg.paperCableRadiusM,'cableAxisLong',max(P.cableL/2+cfg.paperCableAxialMarginM,cfg.paperCableRadiusM),'cableCenterFromLoad',.5,'droneSafetyRadius',c.droneSafetyRadius,'loadSafetyRadius',c.loadSafetyRadius);
o=struct('mode',cfg.paperPlaneMethod,'droneSphereEnabled',cfg.paperDroneSphereEnabled,'loadSphereEnabled',cfg.paperLoadSphereEnabled,'extras',true,'bodyEnabled',cfg.paperBodyTiltEnabled,'cableEnabled',cfg.paperCableTiltEnabled,'groundEnabled',ground,'tensionEnabled',cfg.paperTensionEnabled,'obsLambda',cfg.paperLambda,'bodyLambda',cfg.paperBodyTiltLambda,'cableLambda',cfg.paperCableTiltLambda,'groundLambda',cfg.paperGroundLambda,'tensionLambda',cfg.paperTensionLambda,'bodyDeg',cfg.paperBodyTiltMaxDeg,'cableDeg',cfg.paperCableTiltMaxDeg,'groundZ',cfg.paperGroundZ,'tensionMin',cfg.paperTensionMinN);
x=s.x;assert(max(abs([norm(x(1:4))-1;norm(x(14:16))-1]))<=cfg.paperStateProjectionLimit,'REV67:Manifold','Projection limit');x=project_state(x);y=[x;s.h(1:2)];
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


function y=project_state(y)
if any(~isfinite(y)) || abs(norm(y(1:4))-1)>0.01 || ...
        abs(norm(y(14:16))-1)>0.01
    error('CBFTraj:ComparisonManifold','Invalid integrated manifold state');
end
y(1:4)=y(1:4)/norm(y(1:4));y(14:16)=y(14:16)/norm(y(14:16));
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


function s=line67(c)
p={};for i=1:numel(c),v=c{i};if ischar(v)||isstring(v),p{end+1}=['"',strrep(char(v),'"','""'),'"'];else,for a=double(v(:)).',p{end+1}=sprintf('%.17g',a);end,end,end;s=strjoin(p,',');
end

function [m,flag]=margin67(z,lo,hi,S)
% Independent max-min LP. Normalize each row but do not change its sign.
if isempty(z.b),m=Inf;flag=1;return;end
A=z.A.*S.';sc=max([abs(z.b),max(abs(A),[],2),1e-9*ones(size(z.b))],[],2);
persistent opt;if isempty(opt),opt=optimoptions('linprog','Display','none');end;[v,~,flag]=linprog([0;0;0;-1],[-A./sc,ones(size(sc))],z.b./sc,[],[],[lo./S;-Inf],[hi./S;Inf],opt);m=NaN;if flag>0&&numel(v)==4,m=v(4);end
end

function f=rhs_taylor(X,Tc,tau,P,k)
q=X(1:4,:);w=X(5:7,:);vL=X(11:13,:);
pT=X(14:16,:);wL=X(17:19,:);
m=P.m;M=P.m+P.mL;L=P.cableL;J=P.J(:);
f=zeros(19,1);
f(1)=-0.5*(conv_at(q(2,:),w(1,:),k)+conv_at(q(3,:),w(2,:),k)+conv_at(q(4,:),w(3,:),k));
f(2)= 0.5*(conv_at(q(1,:),w(1,:),k)+conv_at(q(3,:),w(3,:),k)-conv_at(q(4,:),w(2,:),k));
f(3)= 0.5*(conv_at(q(1,:),w(2,:),k)+conv_at(q(4,:),w(1,:),k)-conv_at(q(2,:),w(3,:),k));
f(4)= 0.5*(conv_at(q(1,:),w(3,:),k)+conv_at(q(2,:),w(2,:),k)-conv_at(q(3,:),w(1,:),k));
Jw=J.*w;
f(5:7)=-cross_at(w,Jw,k)./J;
f(5:7)=f(5:7)+tau(:,k+1)./J;
f(8:10)=vL(:,k+1);
b3=zeros(3,k+1);vT=zeros(3,k+1);
for j=0:k
    b3(:,j+1)=body_axis(q,j);
    vT(:,j+1)=cross_at(wL,pT,j);
end
s=zeros(1,k+1);
for j=0:k
    for l=0:j,s(j+1)=s(j+1)+Tc(l+1)*dot_at(pT,b3,j-l);end
    s(j+1)=s(j+1)-m*L*dot_at(vT,vT,j);
end
for j=0:k
    f(11:13)=f(11:13)+s(j+1)*pT(:,k-j+1)/M;
end
if k==0
    f(13)=f(13)-P.gravity;
    if isfield(P,'dstx'),f(11)=f(11)+P.dstx;end
    if isfield(P,'dsty'),f(12)=f(12)+P.dsty;end
end
f(14:16)=vT(:,k+1);
for j=0:k
    f(17:19)=f(17:19)-Tc(j+1)*cross_at(pT,b3,k-j)/(m*L);
end
end

function b=body_axis(q,k)
b=[2*(conv_at(q(2,:),q(4,:),k)+conv_at(q(1,:),q(3,:),k)); ...
   2*(conv_at(q(3,:),q(4,:),k)-conv_at(q(1,:),q(2,:),k)); ...
   conv_at(q(1,:),q(1,:),k)-conv_at(q(2,:),q(2,:),k)- ...
   conv_at(q(3,:),q(3,:),k)+conv_at(q(4,:),q(4,:),k)];
end
function v=conv_at(a,b,k)
v=0;for j=0:k,v=v+a(j+1)*b(k-j+1);end
end
function v=dot_at(a,b,k)
v=0;for j=0:k,v=v+a(:,j+1).'*b(:,k-j+1);end
end
function v=cross_at(a,b,k)
v=zeros(3,1);for j=0:k,v=v+cross(a(:,j+1),b(:,k-j+1));end
end
