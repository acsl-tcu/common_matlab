function zipPath=CBF_ID3_ORIGINAL_MODEL_TEST_REV80()
% Original generated MATLAB model audit. Read-only. No new controller or flight.
% Polynomial evaluators q80/e80/uf80 are mechanically translated from the
% original scalar assignment expressions; exact normalized source hash gate.
folder=fileparts(mfilename('fullpath'));zipPath=fullfile(folder,'CBF_ID3_ORIGINAL_MODEL_REV80_RESULTS.zip');
tmp=[tempname(folder),'.zip']; cleanup=onCleanup(@()delete_if_exists(tmp));
fos=java.io.FileOutputStream(tmp);zos=java.util.zip.ZipOutputStream(fos);zc=onCleanup(@()close_zip(zos));
summary="REV80 ORIGINAL MODEL / DIRECT T4 + TORQUE / HLC INPUT TRANSFORM"+newline;
try
    assert(evalin('base','exist(''app'',''var'')')~=0,'REV80:App','Stopped GUI app required');
    app=evalin('base','app');assert(isa(app,'SimExp')&&isvalid(app),'REV80:App','Invalid app');
    assert((isempty(app.cha)||strcmp(string(app.cha),"s"))&&isempty(app.update_timer)&&startsWith(string(app.StartButton.Text),"Start")&&strcmp(string(app.cha0),"s"),'REV80:App','Stop normally; do not Reload');
    hlc=app.agent(1).controller.hlc_suspended;cfg=hlc.cbfConfig;assert(cfg.cbfId==3,'REV80:ID');
    H=double(hlc.param.dt);P0=double(hlc.self.parameter.get(["mass","jx","jy","jz","gravity","loadmass","cableL"]));P0=P0(:);
    assert(numel(P0)==7&&all(isfinite(P0))&&all(P0>0)&&H>0,'REV80:Parameters');
    files={which('with_load_model'),which('with_load_model_euler_for_HL'),which([class(hlc),'/Uf_SuspendedLoadxyDst'])};
    if isempty(files{3}),files{3}=fullfile(fileparts(which(class(hlc))),'Uf_SuspendedLoadxyDst.m');end
    expected={'5de3b0d0b24f45f5d7fa151576d6d63083ec39d58ddd0bea4eda04ecdcc376c8','344717c9aff11306849012a1de1b7fb4b5e4670f0a86a3f3d31be145fcc85bc5','1c83ba8d7e6e0965f5c0bc3666c8b4efb2c4e2d0d28dfb38ca8e80ce1f7aa68a'};
    src={'name,path,hash,expected,match'};pass=true;
    for j=1:3
        assert(~isempty(files{j})&&isfile(files{j}),'REV80:Source','Original function not found');s=fileread(files{j});a=hash80(s);ok=strcmp(a,expected{j});pass=pass&&ok;
        src{end+1}=line67({j,files{j},a,expected{j},ok});put_entry(zos,sprintf('SOURCE_%d.txt',j),s);
    end
    put_entry(zos,'SOURCE.csv',strjoin(src,newline));assert(pass,'REV80:SourceChanged','Source hash mismatch: do not evaluate compiled expressions on a different model. Send ZIP.');
    summary=summary+sprintf('dt=%.17g P=%s plane=%s drone=%d load=%d ground=%d thrust=%s torque=%s\n',H,mat2str(P0.',17),cfg.paperPlaneMethod,cfg.paperDroneSphereEnabled,cfg.paperLoadSphereEnabled,cfg.paperGroundEnabled,mat2str(cfg.paperThrustBounds),mat2str(cfg.paperTorqueBounds));
    summary=summary+"All probes are formal derivative experiments, NOT applied flight inputs. DEGREE/ROWS are central secants with +/-1 in respective physical derivative units; midpoint defect is absolute and detects single-axis non-affinity only. Scope 1 logged flags/plan; scope 2 both spheres enabled with newly selected plan. T4 seed uses recorded T,Tdot,Tddot and T3=0 within the completed D2T hold, not a validated causal T4 controller initialization. HLC experiment prescribes a_z jet via ORIGINAL Uf, not a closed-loop flight. No safety certificate. Timing is offline test cost."+newline;
    [S,scan]=scan73(app.logger,hlc,cfg,P0,H);put_entry(zos,'SCAN.csv',strjoin(scan,newline));valid=find(~cellfun(@isempty,S));assert(~isempty(valid),'REV80:Snapshots');
    mod=[];bad=[];for k=valid(:).',s=S{k};if ~s.c.cbf.nominalFeasible,mod(end+1)=k;end;if ~s.c.cbf.success,bad(end+1)=k;end;end
    idx=valid(1:80:end);if ~isempty(mod),idx=[idx(:);(mod(1)-3:mod(1)+24).'];end
    if ~isempty(bad),idx=[idx(:);(bad(1)-3:bad(1)+5).';bad(1:10:end).'];end
    idx=intersect(valid,unique(idx));
    R=struct('check',{{'k,t,case,status,numeric_q_error,numeric_e_error,qe_position_jet_error,cbf_state_jet_error,logged_A_error,logged_lower_error,all_hjet4_error,all_stage_error,hlc_Uf_error,hlc_zjet_error,hlc_beta_torque_error,ms'}},'deg',{{'k,t,case,model,probe,order,dx,dy,dz'}},'row',{{'k,t,case,scope,name,order,baseline,delta_T4,delta_tauX,delta_tauY,delta_tauXdot,delta_tauYdot,delta_tauXddot,delta_tauYddot,affine_midpoint_error'}},'box',{{'k,t,case,thrust_lo,thrust_hi,T0,Tdot,Tddot,T3,T4_Bernstein_lo,T4_Bernstein_hi,feasible,seed_min,seed_max,seed_end_T,seed_end_Tdot,seed_end_Tddot,seed_end_T3'}},'boundary',{{'k,t,next_t,case,name,order,current,previous_end_old_input,at_next_old_plane_old_input,at_next_old_plane_new_input,at_next_new_plane_new_input,state_delta,hold_switch_delta,plane_delta,status'}});
    % Synthetic reference states, including changed live physical parameters.
    for j=1:4
        p=P0;if j==4,p(6)=1.5*p(6);p(7)=.75*p(7);end
        x=zeros(19,1);x(1)=1;x(10)=1;x(16)=-1;
        if j>=2,x(14:16)=[sind(20);0;-cosd(20)];end
        if j>=3,x(1:4)=[cos(.15);sin(.15);0;0];x(5:7)=[.2;-.3;.1];x(17:19)=[.1;.2;0];end
        T=(p(1)+p(6))*p(5);s=struct('k',-j,'t',NaN,'x',x,'P',p,'h',[T;0;0;T;0],'u',[T;0;0;0],'xd',zeros(28,1));
        R=one80(R,s,cfg,hlc,H,['UNIT_',num2str(j)],false);
    end
    for k=idx(:).',R=one80(R,S{k},cfg,hlc,H,'FLIGHT',true);end
    % Separate same-geometry next-state audit for recorded pairs at selected ticks.
    for k=idx(:).'
        if k<numel(S)&&~isempty(S{k+1}),R=boundary80(R,S{k},S{k+1},cfg,H);end
    end
    names={'check','deg','row','box','boundary'};dest={'CHECK.csv','DEGREE.csv','ROWS.csv','T4_BOX.csv','BOUNDARY.csv'};
    for j=1:numel(names),put_entry(zos,dest{j},strjoin(R.(names{j}),newline));end
    summary=summary+sprintf('valid=%d selected=%d CHECK=%d DEGREE=%d ROWS=%d T4_BOX=%d BOUNDARY=%d\n',numel(valid),numel(idx),numel(R.check)-1,numel(R.deg)-1,numel(R.row)-1,numel(R.box)-1,numel(R.boundary)-1);
    summary=summary+"STATUS=COMPLETE_DIAGNOSTIC; inspect each CHECK status, not a controller pass."+newline;
catch ME,summary=summary+"STATUS=FAILED_OR_PARTIAL"+newline+string(getReport(ME,'extended','hyperlinks','off'))+newline;end
put_entry(zos,'SUMMARY.txt',char(summary));zos.close();clear zc
[ok,msg]=movefile(tmp,zipPath,'f');assert(ok,'REV80:ZIP','%s',msg);clear cleanup
fprintf('[REV80] %s\n%s\n',zipPath,char(summary));
end
function h=hash80(s)
s=regexprep(s,'%[^\n]*','');s=regexprep(s,'\s+','');m=java.security.MessageDigest.getInstance('SHA-256');m.update(typecast(uint8(unicode2native(s,'UTF-8')),'int8'));h=lower(reshape(dec2hex(typecast(m.digest(),'uint8'),2).',1,[]));
end
function R=one80(R,s,cfg,hlc,H,tag,live)
t0=tic;err=nan(1,11);status='OK';
try
    x=project_state(s.x);p=s.P;pp=param80(p);y=[x;s.h(1:2)];T=[s.h(1),s.h(2),s.h(3)/2,0,0,0,0];ta=zeros(3,7);ta(:,1)=s.u(2:4);U=[T;ta];E=toEuler80(x,p(7));
    X=jet80(x,U,pp,false);Y=jet80(E,U,pp,true);
    f=q80(constmat80(x),constmat80(U(:,1)),constmat80(pp.'));g=e80(constmat80(E),constmat80(U(:,1)),constmat80(pp.'));
    err(1)=scale80(f(:,1),with_load_model(x,U(:,1),pp));err(2)=scale80(g(:,1),with_load_model_euler_for_HL(E,U(:,1),pp));
    err(3)=scale80(Y([10:12,13:24],:),X(5:19,:));
    assert(max(err(1:3))<1e-8,'REV80:OriginalMismatch');
    if live
        [P,G,o,y]=setup73(s,cfg,s.ground);w=[s.h(3);ta(1:2,1)];z=CBF_REAL_D2T_ALL_EVAL(y,w,ta(3,1),P,G,s.obs.parts,o,s.c.cbf.paperPlanePlan);z0=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),ta(3,1),P,G,s.obs.parts,o,z.plan);
        J=CBF_REAL_D2T_JET(x,T(1),T(2),s.h(3),ta(:,1),P);err(4)=scale80(X(:,1:5),J.stateTaylor);
        assert(isequal(z.names(:),s.c.cbf.constraintNames(:)),'REV80:Rows','Active flags changed after flight');err(5)=scale80(z.A,s.c.cbf.paperControlEffect);err(6)=0;err(7)=0;err(8)=0;
        hh=geometry80(X,U,P,G,o,s.obs.parts,z.plan,z.names);for j=1:numel(z.names)
            st=stages80(hh{j},gains80(z.names{j},o));err(6)=max(err(6),scale80(z0.stages{j}(1:end-1),s.c.cbf.paperAllStages{j}(1:end-1)));err(7)=max(err(7),scale80(hh{j}(1:5),reshape(z.hTaylor{j},1,[])));err(8)=max(err(8),scale80(st,z.stages{j}));
        end
        assert(max(err(4:8))<1e-7,'REV80:CBFReplay');
    end
    % Direct source jets: all physical input derivatives, no artificial cancellation.
    probes={'T','Tdot','Tddot','T3','T4','tauX','tauY','tauXdot','tauYdot','tauXddot','tauYddot'};ind=[1,1,1,1,1,2,3,2,3,2,3;1,2,3,4,5,1,1,2,2,3,3];
    Q=cell(1,numel(probes));Qm=Q;for a=1:numel(probes)
        up=U;um=U;i=ind(1,a);j=ind(2,a);up(i,j)=up(i,j)+1/factorial(j-1);um(i,j)=um(i,j)-1/factorial(j-1);
        Q{a}=jet80(x,up,pp,false);Qm{a}=jet80(x,um,pp,false);ep=jet80(E,up,pp,true);em=jet80(E,um,pp,true);
        d=(Q{a}(8:10,:)-Qm{a}(8:10,:))/2.*factorial(0:6);de=(ep(13:15,:)-em(13:15,:))/2.*factorial(0:6);
        for n=2:6,R.deg{end+1}=line67({s.k,s.t,tag,'ORIGINAL_QUAT',probes{a},n,d(:,n+1)});R.deg{end+1}=line67({s.k,s.t,tag,'ORIGINAL_EULER',probes{a},n,de(:,n+1)});end
    end
    % HLC original thrust inversion under prescribed vertical acceleration jet.
    try
    xd=s.xd(:).';hp=[p(:).',0,0];vf=hlc.Vfd_SuspendedLoadxyDst(H,x,xd,hlc.param.F1);uf=hlc.Uf_SuspendedLoadxyDst(x,xd,vf,hp);az=zeros(1,7);az(1)=vf(1)+xd(11);az(2:5)=(vf(2:5)+xd(15:4:27))./factorial(1:4); % derivatives of desired z acceleration
    [HX,HU]=hlcjet80(x,ta,pp,hp,az);err(9)=scale80(HU(1,1),uf(1));dz=HX(10,3:7).*factorial(2:6);err(10)=scale80(dz,az(1:5).*factorial(0:4));
    beta=hlc.Beta2_SuspendedLoadxyDst(x,xd,vf,hp);A=zeros(2,2);
    for j=1:2,tp=ta;tm=ta;tp(j,1)=tp(j,1)+1;tm(j,1)=tm(j,1)-1;xp=hlcjet80(x,tp,pp,hp,az);xm=hlcjet80(x,tm,pp,hp,az);dd=(xp(8:10,:)-xm(8:10,:))/2.*factorial(0:6);A(:,j)=dd(1:2,7);for n=2:6,R.deg{end+1}=line67({s.k,s.t,tag,'ORIGINAL_HLC_UF',probes{5+j},n,dd(:,n+1)});end,end
    err(11)=scale80(A,beta(1:2,1:2)); % diagnostic: compare actual generated beta ordering; not a gating assumption
    assert(max(err(9:10))<1e-7,'REV80:HLCTransform');
    catch ME,status=['HLC_DIAGNOSTIC: ',ME.identifier,' ',ME.message];end
    % Bernstein certificate for quartic hold (sufficient, not necessary), seed is diagnostic only.
    b=cfg.paperThrustBounds(:);tcoef=T(1:5).*H.^(0:4);bn=zeros(1,5);for j=0:4,for i=0:j,bn(j+1)=bn(j+1)+nchoosek(j,i)/nchoosek(4,i)*tcoef(i+1);end,end
    lo=24*(b(1)-bn(5))/H^4;hi=24*(b(2)-bn(5))/H^4;ok=all(bn(1:4)>=b(1)&bn(1:4)<=b(2))&&lo<=hi;
    ex=extrema80(T,H);R.box{end+1}=line67({s.k,s.t,tag,b,T(1),T(2),2*T(3),6*T(4),lo,hi,ok,ex,sum(tcoef),sum((1:4).*T(2:5).*H.^(0:3)),2*T(3)+6*T(4)*H+12*T(5)*H^2,6*T(4)+24*T(5)*H});
    if live
        % Counterfactual all shapes (including disabled load sphere), same physical state.
        for scope=1:2
            oo=o;if scope==2,oo.loadSphereEnabled=true;oo.droneSphereEnabled=true;end
            if scope==1,zz=z;else,zz=CBF_REAL_D2T_ALL_EVAL(y,w,ta(3,1),P,G,s.obs.parts,oo);end
            hb=geometry80(X,U,P,G,oo,s.obs.parts,zz.plan,zz.names);sel=[5:11];hpj=cell(1,7);hmj=hpj;
            for i=1:7,a=sel(i);up=U;um=U;j=ind(2,a);up(ind(1,a),j)=up(ind(1,a),j)+1/factorial(j-1);um(ind(1,a),j)=um(ind(1,a),j)-1/factorial(j-1);hpj{i}=geometry80(Q{a},up,P,G,oo,s.obs.parts,zz.plan,zz.names);hmj{i}=geometry80(Qm{a},um,P,G,oo,s.obs.parts,zz.plan,zz.names);end
            for j=1:numel(zz.names),d=hb{j}.*factorial(0:6);D=zeros(7,7);non=zeros(7,1);for i=1:7,D(:,i)=((hpj{i}{j}-hmj{i}{j})/2.*factorial(0:6)).';non=max(non,abs(((hpj{i}{j}+hmj{i}{j})/2-hb{j}).*factorial(0:6)).');end
                for n=0:6,R.row{end+1}=line67({s.k,s.t,tag,scope,zz.names{j},n,d(n+1),D(n+1,:),non(n+1)});end
            end
        end
    end
catch ME,status=[ME.identifier,' ',ME.message];end
R.check{end+1}=line67({s.k,s.t,tag,status,err,1000*toc(t0)});
end
function pp=param80(p)
pp=zeros(1,21);pp([1,6:9,20:21])=p(:).';
end
function E=toEuler80(x,L)
q=x(1:4);a=q(1);b=q(2);c=q(3);d=q(4);ang=[atan2(2*(a*b+c*d),1-2*(b*b+c*c));asin(max(-1,min(1,2*(a*c-d*b))));atan2(2*(a*d+b*c),1-2*(c*c+d*d))];
E=[x(8:10)-L*x(14:16);ang;x(11:13)-L*cross(x(17:19),x(14:16));x(5:7);x(8:19)];
assert(abs(cos(ang(2)))>1e-5,'REV80:EulerSingularity');
end
function X=jet80(x,U,pp,euler)
X=constmat80(x);P=constmat80(pp(:));
for k=1:6
    if euler,F=e80(X,U,P);else,F=q80(X,U,P);end
    X(:,k+1)=F(:,k)/k;
end
end
function [X,U]=hlcjet80(x,ta,pp,hp,az)
% Original Uf with V1 = a_z, desired acceleration = 0; equivalence tested against actual live Uf at t=0.
X=constmat80(x);P=constmat80(pp(:));P9=constmat80(hp(:));V=zeros(6,7);V(1,:)=az;D=zeros(28,7);U=[zeros(1,7);ta];
for k=1:6
    T=uf80(X,D,V,P9);U(1,k)=T(1,k);F=q80(X,U,P);X(:,k+1)=F(:,k)/k;
end
T=uf80(X,D,V,P9);U(1,7)=T(1,7);
end
function C=constmat80(x),C=[x(:),zeros(numel(x),6)];end
function y=const80(x),y=[x,zeros(1,6)];end
function y=mul80(a,b)
y=zeros(1,7);for k=1:7,y(k)=sum(a(1:k).*b(k:-1:1));end
end
function y=div80(a,b)
assert(isfinite(b(1))&&b(1)~=0,'REV80:SeriesDivision');y=zeros(1,7);for k=1:7,y(k)=(a(k)-sum(y(1:k-1).*b(k:-1:2)))/b(1);end
end
function [s,c]=trig80(a)
s=const80(sin(a(1)));c=const80(cos(a(1)));for k=1:6,v=(1:k).*a(2:k+1);s(k+1)=sum(v.*c(k:-1:1))/k;c(k+1)=-sum(v.*s(k:-1:1))/k;end
end
function s=sin80(a),[s,~]=trig80(a);end
function c=cos80(a),[~,c]=trig80(a);end
function s=sqrt80(a)
assert(a(1)>0&&isfinite(a(1)),'REV80:Sqrt');s=const80(sqrt(a(1)));for k=2:7,s(k)=(a(k)-sum(s(2:k-1).*s(k-1:-1:2)))/(2*s(1));end
end
function z=dot80(a,b)
z=zeros(1,7);for j=1:size(a,1),z=z+mul80(a(j,:),b(j,:));end
end
function z=scale80(a,b)
assert(isequal(size(a),size(b)),'REV80:Size');z=max([0;abs(a(:)-b(:))./(1+abs(b(:)))]);assert(isfinite(z),'REV80:Finite');
end
function out=extrema80(T,H)
c=T(1:5).*H.^(0:4);d=(1:4).*c(2:5);r=roots(fliplr(d));r=real(r(abs(imag(r))<=1e-10&real(r)>0&real(r)<1));v=polyval(fliplr(c),[0;1;r(:)]);out=[min(v),max(v)];
end
function h=geometry80(X,U,P,G,o,parts,plan,names)
p=X(14:16,:);l=X(8:10,:);q=X(1:4,:);h=cell(size(names));
for j=1:numel(names)
    name=char(names{j});
    if strcmp(name,'BODY_TILT')
        a=mul80(q(1,:),q(1,:))-mul80(q(2,:),q(2,:))-mul80(q(3,:),q(3,:))+mul80(q(4,:),q(4,:));a(1)=a(1)-cosd(o.bodyDeg);
    elseif strcmp(name,'CABLE_TILT'),a=-p(3,:);a(1)=a(1)-cosd(o.cableDeg);
    elseif strcmp(name,'GROUND_LOAD'),a=l(3,:);a(1)=a(1)-G.loadSafetyRadius-o.groundZ;
    elseif strcmp(name,'GROUND_BODY'),a=l(3,:)-P.cableL*p(3,:);a(1)=a(1)-G.droneSafetyRadius-o.groundZ;
    elseif strcmp(name,'GROUND_CABLE')
        a=l(3,:)-G.cableCenterFromLoad*P.cableL*p(3,:)-sqrt80(const80(G.cableAxisShort^2)+(G.cableAxisLong^2-G.cableAxisShort^2)*mul80(p(3,:),p(3,:)));a(1)=a(1)-o.groundZ;
    elseif strcmp(name,'TENSION_MIN')
        pp=param80([P.m;P.J(:);P.gravity;P.mL;P.cableL]);F=q80(X,U,constmat80(pp(:)));v=F(11:13,:);v(3,1)=v(3,1)+P.gravity;a=-P.mL*dot80(p,v);a(1)=a(1)-o.tensionMin;
    else
        m=regexp(name,'^(CABLE|DRONE_SPHERE|LOAD_SPHERE)_(\d+)_','tokens','once');assert(~isempty(m),'REV80:GeometryRow',name);n=str2double(m{2});part=parts(n);
        switch m{1},case 'CABLE',f=G.cableCenterFromLoad;as=G.cableAxisShort;al=G.cableAxisLong;case 'DRONE_SPHERE',f=1;as=G.droneSafetyRadius;al=as;otherwise,f=0;as=G.loadSafetyRadius;al=as;end
        D=l-f*P.cableL*p;D(:,1)=D(:,1)-part.center(:);delta=al^2-as^2;Qo=obstacle80(part);Qs=zeros(3,3,7);Qs(:,:,1)=as^2*eye(3);for i=1:3,for k=1:3,Qs(i,k,:)=reshape(reshape(Qs(i,k,:),1,7)+delta*mul80(p(i,:),p(k,:)),1,1,7);end,end
        eta=plan.eta(j);mode=char(plan.mode);N=zeros(3,7);
        if strcmp(mode,'FIXED_SHAPE'),N(:,1)=plan.normal(:,j);else
            if strcmp(mode,'CENTER'),V=D;else,M=(1-eta)*Qs;M(:,:,1)=M(:,:,1)+eta*Qo;V=zeros(3,7);for k=1:7,v=D(:,k);for i=2:k,v=v-M(:,:,i)*V(:,k-i+1);end;V(:,k)=M(:,:,1)\v;end,end
            vn=sqrt80(dot80(V,V));for k=1:3,N(k,:)=div80(V(k,:),vn);end
        end
        a=dot80(N,D)-sqrt80(as^2*dot80(N,N)+delta*mul80(dot80(N,p),dot80(N,p)))-sqrt80(dot80(N,Qo*N));
    end
    h{j}=a;
end
end
function Q=obstacle80(p)
R=eye(3);if isfield(p,'R'),R=p.R;end;kind='ellipsoid';if isfield(p,'kind'),kind=char(p.kind);end
if strcmp(kind,'sphere'),if isfield(p,'params'),a=p.params.radius;else,a=p.radius;end;a=repmat(a,3,1);R=eye(3);else,if isfield(p,'params'),a=p.params.axes;else,a=p.axes;end,end
Q=R*diag(a(:).^2)*R.';
end
function l=gains80(n,o)
if strcmp(n,'BODY_TILT'),l=o.bodyLambda;elseif strcmp(n,'CABLE_TILT'),l=o.cableLambda;elseif startsWith(n,'GROUND_'),l=o.groundLambda;elseif strcmp(n,'TENSION_MIN'),l=o.tensionLambda;else,l=o.obsLambda;end
end
function s=stages80(h,l)
d=h(:).*factorial((0:6).');s=zeros(numel(l)+1,1);s(1)=d(1);pol=1;for j=1:numel(l),pol=conv(pol,[l(j),1]);s(j+1)=pol*d(1:j+1);end
end
function R=boundary80(R,s,n,cfg,H)
% Same old obstacle geometry & parameters; separate integration, measured state,
% hold change and reselected plane. No claim of observed truth or certificate.
try
    assert(abs(n.t-s.t-H)<1e-7,'REV80:TimeAlignment');[P,G,o,y]=setup73(s,cfg,s.ground);p=s.P;pp=param80(p);w=[s.h(3);s.u(2:3)];z=CBF_REAL_D2T_ALL_EVAL(y,w,s.u(4),P,G,s.obs.parts,o,s.c.cbf.paperPlanePlan);
    assert(isequal(z.names(:),s.c.cbf.constraintNames(:)),'REV80:Rows');
    U=zeros(4,7);U(:,1)=[s.h(1);s.u(2:4)];U(1,2:3)=[s.h(2),s.h(3)/2];UE=U;UE(1,1:2)=s.h(4:5).';
    UN=zeros(4,7);UN(:,1)=[n.h(1);n.u(2:4)];UN(1,2:3)=[n.h(2),n.h(3)/2];x0=y(1:19);xe=prop80(x0,U,pp,H,8);xn=project_state(n.x);
    H0=geometry80(jet80(x0,U,pp,false),U,P,G,o,s.obs.parts,z.plan,z.names);HE=geometry80(jet80(xe,UE,pp,false),UE,P,G,o,s.obs.parts,z.plan,z.names);HN=geometry80(jet80(xn,UE,pp,false),UE,P,G,o,s.obs.parts,z.plan,z.names);HS=geometry80(jet80(xn,UN,pp,false),UN,P,G,o,s.obs.parts,z.plan,z.names);
    zz=CBF_REAL_D2T_ALL_EVAL([xn;n.h(1:2)],[n.h(3);n.u(2:3)],n.u(4),P,G,s.obs.parts,o);HP=geometry80(jet80(xn,UN,pp,false),UN,P,G,o,s.obs.parts,zz.plan,zz.names);
    for j=1:numel(z.names)
        l=gains80(z.names{j},o);a=stages80(H0{j},l);b=stages80(HE{j},l);c=stages80(HN{j},l);d=stages80(HS{j},l);e=stages80(HP{j},l);
        for k=1:numel(a),R.boundary{end+1}=line67({s.k,s.t,n.t,'D2T_SAME_GEOMETRY',z.names{j},k-1,a(k),b(k),c(k),d(k),e(k),c(k)-b(k),d(k)-c(k),e(k)-d(k),'OK'});end
    end
catch ME,R.boundary{end+1}=line67({s.k,s.t,n.t,'D2T_SAME_GEOMETRY','',NaN,nan(1,8),[ME.identifier,' ',ME.message]});end
end
function y=prop80(x,U,pp,H,N)
% Direct runtime original function, no CBF RHS. RK4 numerical diagnostic only.
y=x;h=H/N;for k=0:N-1,t=k*h;f=@(v,s)with_load_model(v,U*(s.^(0:6)).',pp);a=f(y,t);b=f(y+h*a/2,t+h/2);c=f(y+h*b/2,t+h/2);d=f(y+h*c,t+h);y=y+h*(a+2*b+2*c+d)/6;end;y=project_state(y);
end

function [S,rows]=scan73(logger,hlc,cfg,P0,H)
D=logger.Data;L=D.agent(1);n=min([logger.k,numel(D.t),numel(D.phase),numel(L.controller.result),numel(L.estimator.result),numel(L.sensor.result),numel(L.reference.result)]);
S=cell(n,1);rows={'k,t,status,raw_scaled_error,ground_logged,success,modified,parts,hold_cert'};
for k=1:n
    if ~strcmp(char(D.phase(k)),'f'),continue;end
    t=double(D.t(k));a=nan(6,1);tag='OK';
    try
        c=L.controller.result{k};r=L.reference.result{k}.cbfTraj;sr=L.sensor.result{k};h=c.cbf.paperHold;
        assert(isfield(r,'physicalPrevious')&&isfield(r,'correctionRevision')&&r.correctionRevision==69,'REV80:TrajVersion','REV69 reference record required');
        assert(h.active&&abs(h.dt-H)<=1e-10,'REV80:Hold','Inactive or wrong hold');
        P=P0;P(6)=double(L.estimator.result{k}.state.mL);
        x=double(c.x(:));raw=double(c.tmp(:));u=double(c.input(:));xd=double(c.xd(:));base=double(r.before28(:));
        assert(numel(x)==19&&numel(xd)==28&&numel(base)==28&&numel(raw)==4&&numel(u)==4&&all(isfinite([x;raw;u;xd;base;P]))&&all(P>0),'REV80:Snapshot','Invalid dimensions or finite values');
        mask=[1:3,5:28];sent=double(r.after28(:));assert(all(abs(sent(mask)-xd(mask))<=1e-9*(1+abs(xd(mask)))),'REV80:Reference','Reference mismatch');
        assert(isfield(sr,'cbfObservedWorld')&&isfield(sr,'cbfSensorTime')&&abs(double(sr.cbfSensorTime)-t)<=1.5*H,'REV80:Sensor','Missing/stale sensor');
        obs=sr.cbfObservedWorld;assert(~isfield(obs,'dynamicIndices')||isempty(obs.dynamicIndices),'REV80:Dynamic','Static obstacles only');
        v=nominal_hlc(hlc,x,xd,P,false);err=max(abs(v-raw)./(1+abs(raw)));a(1)=err;assert(err<=1e-7,'REV80:RawReplay','HLC raw mismatch');
        assert(isfield(c.cbf,'paperPlaneMethod')&&strcmp(char(c.cbf.paperPlaneMethod),char(cfg.paperPlaneMethod)),'REV80:Plane','Logged plane/config mismatch');
        assert(isfield(c.cbf,'groundActive'),'REV80:Ground','Ground active flag missing');
        hold=[h.T0;h.q0;h.nu;h.Tend;h.qEnd];assert(all(isfinite(hold))&&abs(u(1)-hold(1))<=1e-8&&abs(hold(4)-(hold(1)+H*hold(2)+.5*H^2*hold(3)))<=1e-8&&abs(hold(5)-(hold(2)+H*hold(3)))<=1e-8,'REV80:Hold','Hold inconsistency');
        cert=CBF_REAL_D2T_INPUT_KERNEL(hold(1),hold(2),H,cfg.paperThrustBounds,hold(3));
        a(2:6)=[c.cbf.groundActive;c.cbf.success;c.cbf.modified;numel(obs.parts);cert];
        assert(cert,'REV80:Actuator','Logged hold not certified by active kernel');
        S{k}=struct('k',k,'t',t,'x',x,'raw',raw,'u',u,'xd',xd,'base',base,'P',P,'h',hold,'c',c,'r',r,'obs',obs,'ground',logical(c.cbf.groundActive),'rawErr',err);
    catch ME,tag=ME.identifier;end
    rows{end+1}=line67({k,t,tag,a(:).'}); %#ok<AGROW>
end
end

function [P,G,o,y]=setup73(s,cfg,ground)
p=s.P;P=struct('m',p(1),'J',p(2:4),'gravity',p(5),'mL',p(6),'cableL',p(7),'dstx',0,'dsty',0);
c=CBF_COMMON_GEOMETRY(P,struct());G=struct('collisionMode','cable_ellipsoid','cableAxisShort',cfg.paperCableRadiusM,'cableAxisLong',max(P.cableL/2+cfg.paperCableAxialMarginM,cfg.paperCableRadiusM),'cableCenterFromLoad',.5,'droneSafetyRadius',c.droneSafetyRadius,'loadSafetyRadius',c.loadSafetyRadius);
o=struct('mode',cfg.paperPlaneMethod,'droneSphereEnabled',cfg.paperDroneSphereEnabled,'loadSphereEnabled',cfg.paperLoadSphereEnabled,'extras',true,'bodyEnabled',cfg.paperBodyTiltEnabled,'cableEnabled',cfg.paperCableTiltEnabled,'groundEnabled',ground,'tensionEnabled',cfg.paperTensionEnabled,'obsLambda',cfg.paperLambda,'bodyLambda',cfg.paperBodyTiltLambda,'cableLambda',cfg.paperCableTiltLambda,'groundLambda',cfg.paperGroundLambda,'tensionLambda',cfg.paperTensionLambda,'bodyDeg',cfg.paperBodyTiltMaxDeg,'cableDeg',cfg.paperCableTiltMaxDeg,'groundZ',cfg.paperGroundZ,'tensionMin',cfg.paperTensionMinN);
x=s.x;assert(max(abs([norm(x(1:4))-1;norm(x(14:16))-1]))<=cfg.paperStateProjectionLimit,'REV80:Manifold','Projection limit');x=project_state(x);y=[x;s.h(1:2)];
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


function out=q80(in1,in2,in3)
cableL=in3(21,:);
dpl1=in1(11,:);
dpl2=in1(12,:);
dpl3=in1(13,:);
gravity=in3(9,:);
jx=in3(6,:);
jy=in3(7,:);
jz=in3(8,:);
m=in3(1,:);
mL=in3(20,:);
o1=in1(5,:);
o2=in1(6,:);
o3=in1(7,:);
ol1=in1(17,:);
ol2=in1(18,:);
ol3=in1(19,:);
pT1=in1(14,:);
pT2=in1(15,:);
pT3=in1(16,:);
q0=in1(1,:);
q1=in1(2,:);
q2=in1(3,:);
q3=in1(4,:);
u1=in2(1,:);
u2=in2(2,:);
u3=in2(3,:);
u4=in2(4,:);
t2=(m+mL);
t3=mul80(ol1,pT2);
t4=mul80(ol2,pT1);
t5=mul80(ol1,pT3);
t6=mul80(ol3,pT1);
t7=mul80(ol2,pT3);
t8=mul80(ol3,pT2);
t9=mul80(q0,q0);
t10=mul80(q1,q1);
t11=mul80(q2,q2);
t12=mul80(q3,q3);
t13=mul80(mul80(q0,q1),const80(2.0));
t14=mul80(mul80(q0,q2),const80(2.0));
t15=mul80(mul80(q1,q3),const80(2.0));
t16=mul80(mul80(q2,q3),const80(2.0));
t17=div80(const80(1.0),cableL);
t18=div80(const80(1.0),jx);
t19=div80(const80(1.0),jy);
t20=div80(const80(1.0),jz);
t21=div80(const80(1.0),m);
t22=(-t4);
t23=(-t6);
t24=(-t8);
t25=(-t16);
t26=(-t10);
t27=(-t11);
t28=div80(const80(1.0),t2);
t32=(t14+t15);
t29=(t3+t22);
t30=(t5+t23);
t31=(t7+t24);
t33=(t13+t25);
t37=mul80(mul80(pT1,t32),u1);
t40=(((t9+t12)+t26)+t27);
t34=mul80(t29,t29);
t35=mul80(t30,t30);
t36=mul80(t31,t31);
t38=mul80(mul80(pT2,t33),u1);
t41=mul80(mul80(pT3,t40),u1);
t39=(-t38);
t42=((t34+t35)+t36);
t43=mul80(mul80(cableL,m),t42);
t44=(-t43);
t45=(((t37+t39)+t41)+t44);
mt1=[((mul80(mul80(o1,q1),div80((-const80(1.0)),const80(2.0)))-div80(mul80(o2,q2),const80(2.0)))-div80(mul80(o3,q3),const80(2.0)));((div80(mul80(o1,q0),const80(2.0))-div80(mul80(o2,q3),const80(2.0)))+div80(mul80(o3,q2),const80(2.0)));((div80(mul80(o2,q0),const80(2.0))+div80(mul80(o1,q3),const80(2.0)))-div80(mul80(o3,q1),const80(2.0)));((mul80(mul80(o1,q2),div80((-const80(1.0)),const80(2.0)))+div80(mul80(o2,q1),const80(2.0)))+div80(mul80(o3,q0),const80(2.0)));(mul80(t18,u2)+mul80(t18,(mul80(mul80(jy,o2),o3)-mul80(mul80(jz,o2),o3))));(mul80(t19,u3)-mul80(t19,(mul80(mul80(jx,o1),o3)-mul80(mul80(jz,o1),o3))));(mul80(t20,u4)+mul80(t20,(mul80(mul80(jx,o1),o2)-mul80(mul80(jy,o1),o2))));dpl1;dpl2;dpl3;mul80(mul80(pT1,t28),t45);mul80(mul80(pT2,t28),t45);((-gravity)+mul80(mul80(pT3,t28),t45));t31;((-t5)+t6);t29;mul80(mul80((-t17),t21),(mul80(mul80(pT3,t33),u1)+mul80(mul80(pT2,t40),u1)));mul80(mul80((-t17),t21),(mul80(mul80(pT3,t32),u1)-mul80(mul80(pT1,t40),u1)))];
mt2=[mul80(mul80(t17,t21),(mul80(mul80(pT1,t33),u1)+mul80(mul80(pT2,t32),u1)))];
dx=[mt1;mt2];
out=dx;
end

function out=e80(in1,in2,in3)
cableL=in3(21,:);
dp1=in1(7,:);
dp2=in1(8,:);
dp3=in1(9,:);
dpl1=in1(16,:);
dpl2=in1(17,:);
dpl3=in1(18,:);
gravity=in3(9,:);
jx=in3(6,:);
jy=in3(7,:);
jz=in3(8,:);
m=in3(1,:);
mL=in3(20,:);
o1=in1(10,:);
o2=in1(11,:);
o3=in1(12,:);
ol1=in1(22,:);
ol2=in1(23,:);
ol3=in1(24,:);
pT1=in1(19,:);
pT2=in1(20,:);
pT3=in1(21,:);
pitch=in1(5,:);
roll=in1(4,:);
u1=in2(1,:);
u2=in2(2,:);
u3=in2(3,:);
u4=in2(4,:);
yaw=in1(6,:);
t2=cos80(pitch);
t3=cos80(roll);
t4=sin80(pitch);
t5=sin80(roll);
t6=(m+mL);
t7=mul80(ol1,pT2);
t8=mul80(ol2,pT1);
t9=mul80(ol1,pT3);
t10=mul80(ol3,pT1);
t11=mul80(ol2,pT3);
t12=mul80(ol3,pT2);
t13=div80(const80(1.0),cableL);
t14=(-gravity);
t15=div80(const80(1.0),jx);
t16=div80(const80(1.0),jy);
t17=div80(const80(1.0),jz);
t18=div80(const80(1.0),m);
t23=div80(pitch,const80(2.0));
t24=div80(roll,const80(2.0));
t25=div80(yaw,const80(2.0));
t19=div80(const80(1.0),t2);
t20=(-t8);
t21=(-t10);
t22=(-t12);
t26=cos80(t23);
t27=cos80(t24);
t28=cos80(t25);
t29=sin80(t23);
t30=sin80(t24);
t31=sin80(t25);
t32=div80(const80(1.0),t6);
t33=(t7+t20);
t34=(t9+t21);
t35=(t11+t22);
t39=mul80(mul80(t26,t27),t28);
t40=mul80(mul80(t26,t27),t31);
t41=mul80(mul80(t26,t28),t30);
t42=mul80(mul80(t27,t28),t29);
t43=mul80(mul80(t26,t30),t31);
t44=mul80(mul80(t27,t29),t31);
t45=mul80(mul80(t28,t29),t30);
t46=mul80(mul80(t29,t30),t31);
t36=mul80(t33,t33);
t37=mul80(t34,t34);
t38=mul80(t35,t35);
t47=(-t44);
t48=(-t45);
t52=(t39+t46);
t53=(t42+t43);
t49=((t36+t37)+t38);
t54=(t40+t48);
t55=(t41+t47);
t56=mul80(t52,t52);
t57=mul80(t53,t53);
t62=mul80(mul80(t52,t53),const80(2.0));
t50=mul80(mul80(cableL,m),t49);
t58=mul80(t54,t54);
t59=mul80(t55,t55);
t60=(-t57);
t63=mul80(mul80(t52,t55),const80(2.0));
t64=mul80(mul80(t53,t54),const80(2.0));
t66=mul80(mul80(t54,t55),const80(2.0));
t61=(-t59);
t65=(-t64);
t67=(t62+t66);
t68=(t63+t65);
t69=mul80(mul80(pT1,t67),u1);
t70=mul80(mul80(pT2,t67),u1);
t71=mul80(mul80(pT3,t67),u1);
t77=(((t56+t58)+t60)+t61);
t72=mul80(mul80(pT1,t68),u1);
t73=mul80(mul80(pT2,t68),u1);
t74=mul80(mul80(pT3,t68),u1);
t78=mul80(mul80(pT1,t77),u1);
t79=mul80(mul80(pT2,t77),u1);
t80=mul80(mul80(pT3,t77),u1);
t81=(t70+t72);
t82=(t74+t79);
t85=mul80(mul80((-pT1),t32),(((t50-t69)+t73)-t80));
t86=mul80(mul80((-pT2),t32),(((t50-t69)+t73)-t80));
t87=mul80(mul80((-pT3),t32),(((t50-t69)+t73)-t80));
mt1=[dp1;dp2;dp3;mul80(t19,((mul80(o1,t2)+mul80(mul80(o3,t3),t4))+mul80(mul80(o2,t4),t5)));(mul80(o2,t3)-mul80(o3,t5));mul80(t19,(mul80(o3,t3)+mul80(o2,t5)));(t85-mul80(cableL,(((mul80(ol2,t33)+mul80(ol3,t34))-mul80(mul80(mul80(pT2,t13),t18),t81))-mul80(mul80(mul80(pT3,t13),t18),(t71-t78)))));(t86-mul80(cableL,(((mul80((-ol1),t33)+mul80(ol3,t35))+mul80(mul80(mul80(pT1,t13),t18),t81))+mul80(mul80(mul80(pT3,t13),t18),t82))));((t14+t87)+mul80(cableL,(((mul80(ol1,t34)+mul80(ol2,t35))+mul80(mul80(mul80(pT2,t13),t18),t82))-mul80(mul80(mul80(pT1,t13),t18),(t71-t78)))));(mul80(t15,u2)+mul80(t15,(mul80(mul80(jy,o2),o3)-mul80(mul80(jz,o2),o3))));(mul80(t16,u3)-mul80(t16,(mul80(mul80(jx,o1),o3)-mul80(mul80(jz,o1),o3))));(mul80(t17,u4)+mul80(t17,(mul80(mul80(jx,o1),o2)-mul80(mul80(jy,o1),o2))));dpl1;dpl2;dpl3;t85;t86;(t14+t87);t35;((-t9)+t10);t33;mul80(mul80((-t13),t18),t82)];
mt2=[mul80(mul80((-t13),t18),(t71-t78));mul80(mul80(t13,t18),t81)];
dx=[mt1;mt2];
out=dx;
end

function out=uf80(in2,in3,in4,in5)
V1=in4(1,:);
cableL=in5(7,:);
d2Xd3=in3(11,:);
gravity=in5(5,:);
m=in5(1,:);
mL=in5(6,:);
ol1=in2(17,:);
ol2=in2(18,:);
ol3=in2(19,:);
pT1=in2(14,:);
pT2=in2(15,:);
pT3=in2(16,:);
q0=in2(1,:);
q1=in2(2,:);
q2=in2(3,:);
q3=in2(4,:);
t2=(m+mL);
U1=[div80(mul80(t2,(((V1+d2Xd3)+gravity)+div80(mul80(mul80(mul80(cableL,m),pT3),((mul80((mul80(ol1,pT2)-mul80(ol2,pT1)),(mul80(ol1,pT2)-mul80(ol2,pT1)))+mul80((mul80(ol1,pT3)-mul80(ol3,pT1)),(mul80(ol1,pT3)-mul80(ol3,pT1))))+mul80((mul80(ol2,pT3)-mul80(ol3,pT2)),(mul80(ol2,pT3)-mul80(ol3,pT2))))),t2))),mul80(pT3,(((((((mul80(pT3,mul80(q0,q0))-mul80(pT3,mul80(q1,q1)))-mul80(pT3,mul80(q2,q2)))+mul80(pT3,mul80(q3,q3)))+mul80(mul80(mul80(pT1,q0),q2),const80(2.0)))-mul80(mul80(mul80(pT2,q0),q1),const80(2.0)))+mul80(mul80(mul80(pT1,q1),q3),const80(2.0)))+mul80(mul80(mul80(pT2,q2),q3),const80(2.0)))));const80(0.0);const80(0.0);const80(0.0)];
out=U1;
end
