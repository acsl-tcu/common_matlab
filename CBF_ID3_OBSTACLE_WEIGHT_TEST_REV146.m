function report=CBF_ID3_OBSTACLE_WEIGHT_TEST_REV146(vertical,horizontal)
% Independent objective comparison: identical BASE rows, original body point certificate.
% No production edits. Offline replay, not a new online controller.
if nargin<1||isempty(vertical),vertical='tate_Log(30-Nov-2026_13_04_50).mat';end
if nargin<2||isempty(horizontal),horizontal='yoko_Log(30-Nov-2026_13_00_45).mat';end
root=fileparts(mfilename('fullpath'));work=tempname;mkdir(work);cleanup=onCleanup(@()rmdir(work,'s')); %#ok<NASGU>
output=fullfile(root,'CBF_ID3_OBSTACLE_WEIGHT_REV146_RESULTS.zip');
P0=struct('m',.762,'J',[.02237568;.02985236;.0480374],'gravity',9.81,'mL',.14,'cableL',2,'dstx',0,'dsty',0);
G=struct('collisionMode','cable_ellipsoid','cableAxisShort',.20,'cableAxisLong',1.02,'cableCenterFromLoad',.5,'droneSafetyRadius',.35,'loadSafetyRadius',.55);
o=struct('mode','CENTER','droneSphereEnabled',false,'loadSphereEnabled',false,'extras',true,'cableObstacleEnabled',true,'offset',0,'bodyEnabled',true,'cableEnabled',true,'groundEnabled',true,'tensionEnabled',false,'obsLambda',[2;4;8;16],'bodyLambda',[2;2],'cableLambda',[1;2;8;16],'groundLambda',[2;4;8;16],'tensionLambda',[2;2],'bodyDeg',40,'cableDeg',60,'groundZ',0,'tensionMin',0,'angleSDRevision',125);
methods={'CURRENT','FORCE_FIXED','CENTER_FIXED','FORCE_STATE','CENTER_STATE','CABLE_MEAN_STATE'};scopes={'ALL','GROUND_ONLY','OBSTACLE_ONLY'};
D={};R={};E={};F={};J={};N={};L={};Gd={}; I={}; fatal='';completed=0;wall=tic;
try
 opt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-12,'OptimalityTolerance',1e-10);
 lpopt=optimoptions('linprog','Display','none');
 preflight146(P0,opt);
 paths={findlog146(vertical,root),findlog146(horizontal,root)};labels={'VERTICAL25','HORIZONTAL25'};
 fid=fopen(fullfile(work,'INPUT_PATHS.txt'),'w');fprintf(fid,'%s\n',paths{:});fclose(fid);
 for flight=1:2
  v=load(paths{flight},'log');data=v.log.Data;clear v;ag=data.agent(1);rr=ag.controller.result;
  fprintf('[REV146] %s %s\n',labels{flight},paths{flight});count=0;
  for k=1:numel(rr)
   if double(at146(data.phase,k))~=102,continue;end
   t=double(at146(data.t,k));count=count+1;
   try
    cr=at146(rr,k);cb=cr.cbf;se=at146(ag.sensor.result,k);parts=se.cbfObservedWorld.parts;assert(isempty(se.cbfObservedWorld.dynamicIndices),'REV146:MovingObstacle');
    [a,massSource]=snapshot146(cr,cb,ag,k,P0,o,G);
    % Reconstruct every original row and compare against saved exact snapshot.
    tt=tic;r=CBF_REAL_D2T_ALL_EVAL(a.y,zeros(3,1),a.tz,a.P,G,parts,a.o);evalms=1000*toc(tt);
    [ae,be,he,le]=replay146(r,cb,a);
    R(end+1,:)={labels{flight},k,t,a.H,a.P.mL,massSource,numel(parts),ae,be,he,le,evalms,logical(cb.success),char(cb.paperAngleSDStatus)}; %#ok<AGROW>
    assert(max([ae,be,he,le])<=2e-7,'REV146:ReplayMismatch','Saved row replay mismatch: A=%g b=%g h=%g lower=%g',ae,be,he,le);
    % Actual CURRENT production decision (separate diagnostic, not timed with comparisons).
    [wp,okp,qpp,np,~,dp]=CBF_REAL_ANGLE_SD('solve',r,a);
    logged=[double(cb.paperNu);reshape(double(cb.input(2:3)),2,1)];inputerr=NaN;if okp&&cb.success,inputerr=max(abs((wp-logged)./a.S));end
    N(end+1,:)={labels{flight},k,t,logical(cb.success),okp,char(cb.paperAngleSDStatus),dp.status,inputerr,dp.ms,qpp,dp.iter,np}; %#ok<AGROW>
    % Common BASE rows. Do NOT force the full-box body interval envelope.
    % The original body point proof is checked on each candidate, independently.
    tt=tic;[AA,bb,group,initial,bodyA,bodyB]=common146(r,a);buildms=1000*toc(tt);
    tt=tic;[W,Bf,Bc,BD,Bload,metricEach,metricCommon]=metrics146(a,P0);metricms=1000*toc(tt);
    % Verify physical 4th-derivative input map directly against original jet.
    if mod(count-1,100)==0 || t==0
     [ef,ec,ed,el]=effect146(a,Bf,Bc,BD,Bload);
     J(end+1,:)={labels{flight},k,t,ef,ec,ed,el}; %#ok<AGROW>
     assert(max([ef,ec,ed,el])<1e-8,'REV146:EffectMismatch');
    end
    ga=gradient146(a,G,parts,r,Bf,Bc);for gg=1:size(ga,1),Gd(end+1,:)=[{labels{flight},k,t},ga(gg,:)];end %#ok<AGROW>
    for ss=1:3
     mask=group==1;if ss==1,mask=mask|group==2|group==3;elseif ss==2,mask=mask|group==3;else,mask=mask|group==2;end
     % OBSTACLE_ONLY without observed obstacle is still angles-only, labeled separately.
     A=AA(mask,:);b=bb(mask);gs=group(mask);
     % Scope-filtered original diagnostic rows for the unchanged final check.
     isAngle=ismember(r.names,{'BODY_TILT','CABLE_TILT'});isGround=startsWith(r.names,'GROUND_');
     rm=isAngle;if ss==1,rm=true(size(r.names));elseif ss==2,rm=rm|isGround;else,rm=rm|(~isGround&~isAngle);end
     rscope=r;rscope.A=r.A(rm,:);rscope.b=r.b(rm);
     lowerOK=initial(1)&&(ss==3||initial(3))&&(ss==2||initial(2));
     % Same affine polytope for all metrics. A single QP at most; body
     % certificate failure is NOT repaired with another solve. Production
     % replay above is separate (and retains its exact existing logic).
     outcome=cell(1,6);sel=mod((0:5)+k+ss,6)+1;
     jb=find(strcmp(r.names,'BODY_TILT'));cc=CBF_REAL_D2T_ANGLE_ROWS('config');
     for m=sel
      outcome{m}=solve146(A,b,a,W{m},opt,initial(1));
      vt=tic;u=outcome{m};u.baseOK=u.ok;u.bodyOK=false;u.bodyValue=NaN;u.bodySlope=NaN;
      if u.ok
       ww=u.w;LL=r.cableHold;
       % Same original point proof (not a full-box body interval).
       [u.bodyOK,u.bodyValue,u.bodySlope]=body_point(r,a,cc,ww,jb);
       if ~candidate_ok(ww,rscope,a,LL)
        u.ok=false;u.status='PHYSICAL_RESIDUAL_REJECT';
       elseif ~u.bodyOK
        u.ok=false;u.status='BODY_POINT_REJECT';
       end
       if ~u.ok,u.kind='FAIL';u.w=nan(3,1);end
      end
      u.certMs=1000*toc(vt);u.ms=u.ms+u.certMs;outcome{m}=u;
     end
     good=cellfun(@(u)u.ok,outcome);lpMargin=NaN;lpFlag=NaN;
     if initial(1)&&(~all(good)||any(cellfun(@(u)u.calls>0,outcome)))
      [lpMargin,lpFlag]=margin146(A,b,a,lpopt);
     end
     if ~all(good)
      F(end+1,:)={labels{flight},k,t,scopes{ss},initial(1),lowerOK,lpMargin,lpFlag,nnz(good),size(A,1),nnz(cellfun(@(u)u.baseOK,outcome)),nnz(cellfun(@(u)u.bodyOK,outcome))}; %#ok<AGROW>
     end
     for m=1:6
      u=outcome{m};w=u.w;dw=w-a.wn;f=Bf*dw;c=Bc*dw;d=BD*dw;ell=Bload*dw;te=a.y(20)+a.H*a.y(21)+.5*a.H^2*w(1);qe=a.y(21)+a.H*w(1);
      [obmin,grmin,bmin,cmin]=rowmins146(A,b,gs,w,bodyA,bodyB);
      % Exact affine effect on fourth derivatives, not position displacement.
      D(end+1,:)=[{labels{flight},k,t,scopes{ss},methods{m},a.H,numel(parts),initial(1),lowerOK,u.ok,u.kind,u.status,u.calls,u.flag,u.ms,u.qpMs,evalms,buildms,metricms,metricEach(m),metricCommon,size(A,1),lpMargin,lpFlag,u.res,u.kkt,u.cond},num2cell([a.wn;w;u.candidate;dw;te;qe;f;c;d;ell;norm(f);norm(c);norm(d);norm(ell);obmin;grmin;bmin;cmin;u.cost].'),{u.baseOK,u.bodyOK,u.bodyValue,u.bodySlope,u.certMs,all(good),evalms+buildms+metricEach(m)+u.ms,evalms+buildms+metricCommon+metricEach(m)+u.ms}]; %#ok<AGROW>
      % Paired deterministic held-input numerical audit, not a certificate.
      % In ALL scope, sample certified states and every 40th
      % common repair; additionally cover the known near-center event.
      audit=(mod(count-1,100)==0 || (any(cellfun(@(v)v.calls>0,outcome))&&mod(count-1,40)==0) || abs(t-33.2)<1e-9);
      if ss==1 && u.ok && audit
       try,[v,ii]=dense146(a,G,parts,w,r);L(end+1,:)=[{labels{flight},k,t,methods{m}},num2cell(v)];for jj=1:size(ii,1),I(end+1,:)=[{labels{flight},k,t,methods{m}},ii(jj,:)];end;catch ME2,E(end+1,:)={labels{flight},k,t,['DENSE_' ME2.identifier],ME2.message};end %#ok<AGROW>
      end
      % Saved applied input audit includes failed production decisions;
      % never count it as a certified comparison input.
      if ss==1 && m==1 && (mod(count-1,100)==0 || (~cb.success&&mod(count-1,20)==0) || abs(t-33.2)<1e-9) && all(isfinite(logged))
       try,[v,ii]=dense146(a,G,parts,logged,r);L(end+1,:)=[{labels{flight},k,t,'LOGGED_APPLIED'},num2cell(v)];for jj=1:size(ii,1),I(end+1,:)=[{labels{flight},k,t,'LOGGED_APPLIED'},ii(jj,:)];end;catch ME2,E(end+1,:)={labels{flight},k,t,['DENSE_LOG_' ME2.identifier],ME2.message};end %#ok<AGROW>
      end
     end
    end
   catch ME
    E(end+1,:)={labels{flight},k,t,ME.identifier,ME.message}; %#ok<AGROW>
   end
   if mod(count,500)==0,fprintf('[REV146] %s %d, errors %d\n',labels{flight},count,size(E,1));end
  end
  completed=completed+1;saveout146(work,D,R,E,F,J,N,L,Gd,I);
 end
catch ME
 fatal=getReport(ME,'extended','hyperlinks','off');
end
try,saveout146(work,D,R,E,F,J,N,L,Gd,I);catch ME,save(fullfile(work,'CHECKPOINT.mat'),'D','R','E','F','J','N','L','Gd','I','fatal','-v7');fatal=sprintf('%s\n%s',fatal,getReport(ME,'extended','hyperlinks','off'));end
fid=fopen(fullfile(work,'REPORT.txt'),'w');fprintf(fid,'REV146 objective-only comparison. Completed logs %d/2, replay rows %d (expected 7545), decision rows %d (expected 135810), errors %d, wall s %.3f\n%s\n',completed,size(R,1),size(D,1),size(E,1),toc(wall),fatal);fclose(fid);
fid=fopen(fullfile(work,'SCOPE.txt'),'w');fprintf(fid,['Replay of exact saved controller states with archived current geometry, cable and body formulas. Identical base affine rows including original body FQ, full cable hold and original obstacle/ground CT rows. Every candidate is checked with unchanged body_point certificate. No full-box body envelope forced on comparison. Production CURRENT replay separately, retaining its existing shortcuts and interval branch. Base feasibility is not sampled-data body feasibility; compare paired jointly certified candidates. Comparison solver timings are not production timings. Original obstacle/ground CT rows, lower stages reported not enforced for recovery; no sampled-data obstacle guarantee. No constraints, nominal, actuator bounds or gains changed across weights. No online method switching. Logged box used, input kernel time excluded. Eval+common build+metric+decision time are separate; diagnostic LP, production replay and dense integration excluded. Dense audit is numerical only; 33 output points, frozen parameters and held w over one H. LOGGED_APPLIED integrates logged w as held for one H; it includes unproven inputs and is not a replay of the actual simulated intersample trajectory. No closed-loop claim. Mass recovered from logged tension and crosschecked against saved rows. GEOMETRY_GRADIENT tests exact CENTER translation gradient, not full forward invariance. DENSE and STAGE_INTEGRAL use numerical Simpson quadrature at 17 and 33 points (not proof). Geometry gradients include center proximity and raw h derivatives. State-dependent metrics include 1e-6 current-metric ridge for positive definiteness.\n']);fclose(fid);
q=dir(work);names={q.name};names=names(~ismember(names,{'.','..'}));z=[tempname,'.zip'];zip(z,names,work);movefile(z,output,'f');
report=struct('output',output,'completedLogs',completed,'records',size(D,1),'errors',size(E,1),'fatal',fatal);disp(report);
end

function [a,src]=snapshot146(cr,cb,ag,k,P,o,G)
x=double(cr.x(:));assert(numel(x)==19&&all(isfinite(x)));assert(abs(norm(x(1:4))-1)<.01&&abs(norm(x(14:16))-1)<.01);x(1:4)=x(1:4)/norm(x(1:4));x(14:16)=x(14:16)/norm(x(14:16));
% Tension-based mass reconstruction uses a DIFFERENT logged quantity than A,b,h.
% For taut model tension=(mL/(m+mL))*(m*L*|qdot|^2-q'*T*b3).
% Estimator object may be inaccessible on load; always validate both mass and rows.
q=x(14:16);v=cross(x(17:19),q);R=rot119(x(1:4));den=P.m*P.cableL*dot(v,v)-dot(q,double(cb.paperThrust0)*R(:,3));
assert(isfinite(den)&&abs(den)>1e-10,'REV146:MassUnidentifiable');ratio=double(cb.paperCurrentTensionN)/den;assert(isfinite(ratio)&&ratio>=0&&ratio<1,'REV146:MassRatio');
mi=P.m*ratio/(1-ratio);P.mL=mi;src='TENSION_INFERRED';
try,es=at146(ag.estimator.result,k);mEst=double(es.state.mL);if isscalar(mEst)&&isfinite(mEst)&&mEst>=0&&abs(mEst-mi)<1e-10*max(1,mi),P.mL=mEst;src='ESTIMATOR_TENSION_MATCH';end;catch,end
assert(strcmp(char(cb.paperPlaneMethod),'CENTER')&&strcmp(char(cb.paperCableAngleMethod),'BERNSTEIN_HOLD_TERMINAL'),'REV146:Configuration');
H=.025;if isstruct(cb.paperHold)&&isfield(cb.paperHold,'dt'),H=double(cb.paperHold.dt);end;assert(abs(H-.025)<1e-12,'REV146:Period');
raw=double(cb.nominalRaw(:));a=struct('y',[x;double(cb.paperThrust0);double(cb.paperRate0)],'P',P,'H',H,'tz',min(1,max(-1,raw(4))),'S',double(cb.paperControlScale(:)),'W',double(cb.paperObjectiveWeight(:)),'wn',[double(cb.paperNominalNuRaw);raw(2:3)],'lo',double(cb.paperInputLower(:)),'hi',double(cb.paperInputUpper(:)),'o',o,'G',G);
assert(isequal(a.S,[100;1;1])&&isequal(a.W,ones(3,1))&&cb.paperThrustRateRho==0,'REV146:ObjectiveChanged');assert(all(isfinite([a.y;a.wn;a.lo;a.hi]))&&all(a.lo<=a.hi));
a.o.groundEnabled=logical(cb.groundActive);a.o.angleSDPeriod=H;a.o.angleInput=struct('lo',a.lo,'hi',a.hi,'wn',a.wn);
end
function [ae,be,he,le]=replay146(r,cb,a)
names=cellstr(string(cb.constraintNames(:)));assert(isequal(names(:),r.names(:)),'REV146:Names');A=double(cb.paperControlEffect);b=double(cb.nominalBarrierResiduals(:))-A*a.wn;
ae=rel146(r.A,A);be=rel146(r.b,b);he=rel146(r.h(:),double(cb.paperCurrentH(:)));le=rel146(r.lower(:),double(cb.paperAllLowerStages(:)));
end
function e=rel146(a,b),assert(isequal(size(a),size(b)));e=max([0;abs(a(:)-b(:))./max(1,abs(b(:)))]);end

function [A,b,g,initial,ba,bb]=common146(r,a) %#ok<INUSD>
% EXACT common base constraints. No change to production body formula.
j=find(strcmp(r.names,'BODY_TILT'));k=find(strcmp(r.names,'CABLE_TILT'));assert(numel(j)==1&&numel(k)==1);
L=r.cableHold;keep=true(numel(r.b),1);keep(k)=false;ix=find(keep);A=r.A(keep,:);b=r.b(keep);g=2*ones(numel(b),1);g(startsWith(r.names(keep),'GROUND_'))=3;g(ix==j)=1;
assert(~any(strcmp(r.names,'TENSION_MIN')));initial=[r.stages{j}(1)>=0&&L.B0>=0&&L.psi0>=0,true,true];
for i=1:numel(r.names),if startsWith(r.names{i},'GROUND_'),initial(3)=initial(3)&&all(r.stages{i}(1:end-1)>=0);elseif i~=j&&i~=k,initial(2)=initial(2)&&all(r.stages{i}(1:end-1)>=0);end,end
ba=r.A(j,:);bb=r.b(j); % FQ at current tick, not body interval proof
A=[A;L.A];b=[b;L.b-L.pad];g=[g;ones(numel(L.b),1)];
end

function [W,Bf,Bc,BD,BL,each,shared]=metrics146(a,P0)
mt=tic;P=a.P;T=a.y(20);R=rot119(a.y(1:4));q=a.y(14:16);Q=q*q.';U=eye(3)-Q;M=P.m+P.mL;
Bf=R*[0 0 T/P.J(2);0 -T/P.J(1) 0;1 0 0];BL=Q/M*Bf;BD=(Q/M+U/P.m)*Bf;Bc=(Q/M+U/(2*P.m))*Bf;
Tr=(P0.m+P0.mL)*P0.gravity;SA=[100;100*P0.J(1:2)/Tr];SB=[100;200*P0.m*P0.J(1:2)/((P0.m+P0.mL)*Tr)];
W0=diag(a.W./a.S.^2);shared=1000*toc(mt);W=cell(1,6);each=zeros(1,6);
for i=1:6
 mt=tic;
 switch i
 case 1,W{i}=W0;
 case 2,W{i}=diag(1./SA.^2);
 case 3,W{i}=diag(1./SB.^2);
 case 4,W{i}=Bf.'*Bf/1e4+1e-6*W0;
 case 5,W{i}=(P0.m+P0.mL)^2*(Bc.'*Bc)/1e4+1e-6*W0;
 case 6,W{i}=(P0.m+P0.mL)^2*(Bf.'*(Q/M^2+U/(3*P.m^2))*Bf)/1e4+1e-6*W0;
 end
 W{i}=(W{i}+W{i}.')/2;[~,p]=chol(W{i});assert(p==0,'REV146:NonSPD');each(i)=1000*toc(mt);
end
end
function [ef,ec,ed,el]=effect146(a,Bf,Bc,BD,BL)
% Difference of exact fourth-order original-model Taylor jets at identical x.
P=a.P;y=a.y;v=[0;0;0];z=CBF_REAL_D2T_JET(y(1:19),y(20),y(21),0,[0;0;a.tz],P);X=z.stateTaylor;ef=0;ec=0;ed=0;el=0;
% F'' input effect is obtained independently by exact rigid-body angular acceleration.
R=rot119(y(1:4));om=y(5:7);e=[0;0;1];qdot=cross(om,e);
for i=1:3
 d=zeros(3,1);d(i)=a.S(i);j=CBF_REAL_D2T_JET(y(1:19),y(20),y(21),d(1),[d(2:3);a.tz],P);dd=24*(j.stateTaylor(:,5)-X(:,5));
 f0=R*(2*y(21)*qdot+y(20)*(cross(om,qdot)+cross(([0;0;a.tz]-cross(om,P.J.*om))./P.J,e)));
 f1=R*(d(1)*e+2*y(21)*qdot+y(20)*(cross(om,qdot)+cross(([d(2:3);a.tz]-cross(om,P.J.*om))./P.J,e)));
 ef=max(ef,rel146(f1-f0,Bf*d));ec=max(ec,rel146(dd(8:10)-P.cableL/2*dd(14:16),Bc*d));ed=max(ed,rel146(dd(8:10)-P.cableL*dd(14:16),BD*d));el=max(el,rel146(dd(8:10),BL*d));
end
end


function d=gradient146(a,G,parts,r,Bf,Bc)
% CENTER support gap, translated load/cable center; orientation held fixed.
p=a.y(14:16);C=a.y(8:10)-.5*a.P.cableL*p;de=G.cableAxisLong^2-G.cableAxisShort^2;Qc=G.cableAxisShort^2*eye(3)+de*p*p.';Dp=-(eye(3)-p*p.')*Bf/(a.P.m*a.P.cableL);d={};ez=[0;0;1];epsz=1e-5;
for j=1:numel(parts)
 [oc,Qo,~]=obstacle_shape(parts(j),j);v=C-oc;n=v/norm(v);sc=sqrt(n.'*Qc*n);so=sqrt(n.'*Qo*n);gN=v-Qc*n/sc-Qo*n/so;gd=n+(eye(3)-n*n.')*gN/norm(v);gp=-de*(p.'*n)*n/sc;ar=gd.'*Bc+gp.'*Dp;fd=(gap146(v+epsz*ez,Qc,Qo)-gap146(v-epsz*ez,Qc,Qo))/(2*epsz);st=r.stages{j};
 d(end+1,:)=[{r.names{j}},num2cell([r.h(j),gd.',fd,abs(fd-gd(3)),ar,rel146(ar,r.A(j,:)),st(2:4).',r.b(j),norm(v),sc,so,norm(gd),norm(gN),r.hTaylor{j}(2:5).*factorial(1:4)])]; %#ok<AGROW>
end
j=find(strcmp(r.names,'GROUND_CABLE'));if ~isempty(j),sc=sqrt(Qc(3,3));ar=Bc(3,:)-de*p(3)/sc*Dp(3,:);st=r.stages{j};d(end+1,:)=[{r.names{j}},num2cell([r.h(j),0,0,1,1,0,ar,rel146(ar,r.A(j,:)),st(2:4).',r.b(j),NaN,sc,0,1,NaN,r.hTaylor{j}(2:5).*factorial(1:4)])];end
end
function h=gap146(v,Qc,Qo),n=v/norm(v);h=norm(v)-sqrt(n.'*Qc*n)-sqrt(n.'*Qo*n);end

function u=solve146(A,b,a,W,opt,init)
tt=tic;u=struct('ok',false,'kind','FAIL','status','INITIAL_ANGLE_INVALID','calls',0,'flag',NaN,'w',nan(3,1),'candidate',nan(3,1),'ms',0,'qpMs',0,'res',NaN,'kkt',NaN,'cond',NaN,'cost',NaN);
if ~init,u.ms=1000*toc(tt);return;end
lo=a.lo;hi=a.hi;wn=a.wn;anchor=min(hi,max(lo,wn));D=max(anchor-lo,hi-anchor);D(D==0)=1;xl=(lo-anchor)./D;xh=(hi-anchor)./D;
C=A.*D.';d=b+A*anchor;sc=max([sum(abs(C),2),abs(d),1e-12*ones(size(d))],[],2);C=C./sc;d=d./sc;
if any(d+sum(max(C.*xl.',C.*xh.'),2)<-1e-10),u.status='ROW_BOX_INFEASIBLE';u.ms=1000*toc(tt);return;end
H=(D.*W).*D.';f=D.*(W*(anchor-wn));os=max([abs(H(:));abs(f);realmin]);H=H/os;f=f/os;
% Restore exact symmetry after scaling; preserve the quadratic form.
H=(H+H.')/2;u.cond=cond(H);
if all(d>=0)&&(isequal(anchor,wn)||isequal(W,diag(diag(W))))
 w=anchor;flag=1;u.kind='NO_MOD';if ~isequal(anchor,wn),u.kind='BOX_ONLY';end;u.kkt=0;
else
 % Remove only rows valid over complete box, independently of objective.
 mn=d+sum(min(C.*xl.',C.*xh.'),2);keep=mn<1e-10;ticq=tic;u.calls=1;
 [z,~,flag,~,lam]=quadprog(H,f,-C(keep,:),d(keep),[],[],xl,xh,[],opt);u.qpMs=1000*toc(ticq);u.flag=flag;
 if numel(z)~=3||any(~isfinite(z)),u.status='QP_NO_FINITE';u.ms=1000*toc(tt);return;end
 if isstruct(lam)&&isfield(lam,'ineqlin')&&numel(lam.ineqlin)==nnz(keep),u.kkt=norm(H*z+f-C(keep,:).'*lam.ineqlin-lam.lower+lam.upper,inf);end
 w=anchor+D.*z;wc=min(hi,max(lo,w));if max(abs((wc-w)./a.S))>1e-8,u.status='BOX_NUMERIC_REJECT';u.ms=1000*toc(tt);return;end;w=wc;u.kind='QP';
end
u.flag=flag;u.candidate=w;u.res=min([Inf;(b+A*w)./sc]);u.cost=(w-wn).'*W*(w-wn);
% Conservative row check: full padded rows, no alternate input or retry.
if flag<=0,u.status='SOLVER_NONPOSITIVE';elseif u.res < -1e-10||any(w<lo|w>hi),u.status='RESIDUAL_REJECT';else,u.ok=true;u.status='OK';u.w=w;end
if ~u.ok,u.kind='FAIL';end;u.ms=1000*toc(tt);
end
function [v,flag]=margin146(A,b,a,opt)
C=a.lo+(a.hi-a.lo)/2;D=(a.hi-a.lo)/2;B=A.*D.';d=b+A*C;sc=max([sum(abs(B),2),abs(d),1e-12*ones(size(d))],[],2);B=B./sc;d=d./sc;
[x,~,flag]=linprog([0;0;0;-1],[-B,ones(size(d))],d,[],[],[-ones(3,1);-Inf],[ones(3,1);Inf],opt);v=NaN;if flag>0&&numel(x)==4,v=x(4);end
end
function [o,g,b,c]=rowmins146(A,B,group,w,ba,bb)
v=B+A*w;o=min([Inf;v(group==2)]);g=min([Inf;v(group==3)]);b=min([Inf;bb+ba*w]);c=min([Inf;v(group==1)]);if any(~isfinite(w)),o=NaN;g=NaN;b=NaN;c=NaN;end
end
function [v,details]=dense146(a,G,parts,w,r) %#ok<INUSD>
% Independent original RHS, one held-input interval, frozen snapshot.
% Output points are for diagnostics ONLY, not input updates or proof.
o=a.o;o.extras=true;o.bodyEnabled=false;o.cableEnabled=false;o.angleSDRevision=0;o.tensionEnabled=false;
[~,Y]=ode45(@(s,y)rhs146(y,w,a.tz,a.P),linspace(0,a.H,33),a.y,odeset('RelTol',1e-10,'AbsTol',1e-11));
ob=Inf;gr=Inf;ol=Inf;gl=Inf;ten=Inf;maxQ=0;maxL=0;stagesAll=[];details={};
for i=1:size(Y,1)
 y=Y(i,:).';y(1:4)=y(1:4)/norm(y(1:4));y(14:16)=y(14:16)/norm(y(14:16));z=CBF_REAL_D2T_ALL_EVAL(y,w,a.tz,a.P,G,parts,o);g=startsWith(z.names,'GROUND_');
 if ~isempty(z.stages),stagesAll(:,:,i)=reshape([z.stages{:}],5,[]);end
 ob=min([ob;z.h(~g(:))]);gr=min([gr;z.h(g(:))]);ol=min([ol;z.last(~g(:))]);gl=min([gl;z.last(g(:))]);ten=min(ten,z.tensionN);R=rot119(y(1:4));maxQ=max(maxQ,acosd(max(-1,min(1,R(3,3)))));maxL=max(maxL,acosd(max(-1,min(1,-y(16)))));
end
integerr=0;coarseerr=0;quadDiff=0;
if ~isempty(stagesAll)
 rates=stagesAll(2:5,:,:)-reshape([2;4;8;16],4,1,1).*stagesAll(1:4,:,:);delta=stagesAll(1:4,:,end)-stagesAll(1:4,:,1);
 sw=ones(1,33);sw(2:2:32)=4;sw(3:2:31)=2;sw=sw*a.H/96;
 cw=ones(1,17);cw(2:2:16)=4;cw(3:2:15)=2;cw=cw*a.H/48;
 fine=sum(rates.*reshape(sw,1,1,33),3);coarse=sum(rates(:,:,1:2:33).*reshape(cw,1,1,17),3);
 err=abs(delta-fine)./max(1,abs(delta));errC=abs(delta-coarse)./max(1,abs(delta));diff=abs(fine-coarse)./max(1,abs(delta));
 integerr=max(err(:));coarseerr=max(errC(:));quadDiff=max(diff(:));
 for j=1:numel(z.names)
  for n=1:4
   details(end+1,:)=[{z.names{j},n-1},num2cell([stagesAll(n,j,1),stagesAll(n,j,end),min(stagesAll(n,j,:)),min(stagesAll(n+1,j,:)),delta(n,j),fine(n,j),coarse(n,j),err(n,j),errC(n,j),diff(n,j)])]; %#ok<AGROW>
  end
 end
end
v=[ob,gr,ol,gl,ten,maxQ,maxL,Y(end,20),Y(end,21),integerr,coarseerr,quadDiff];
end
function dy=rhs146(y,w,tz,P)
q=y(1:4);om=y(5:7);p=y(14:16);wl=y(17:19);R=rot119(q);f=y(20)*R(:,3);v=cross(wl,p);dy=zeros(21,1);
dy(1:4)=.5*[-dot(q(2:4),om);q(1)*om+cross(q(2:4),om)];dy(5:7)=([w(2:3);tz]-cross(om,P.J.*om))./P.J;dy(8:10)=y(11:13);dy(11:13)=(dot(p,f)-P.m*P.cableL*dot(v,v))*p/(P.m+P.mL)+[P.dstx;P.dsty;-P.gravity];dy(14:16)=v;dy(17:19)=-cross(p,f)/(P.m*P.cableL);dy(20:21)=[y(21);w(1)];
end
function preflight146(P,opt)
a=struct('P',P,'y',[1;0;0;0;zeros(3,1);0;0;2;zeros(3,1);0;0;-1;zeros(3,1);(P.m+P.mL)*P.gravity;0],'H',.025,'tz',0,'S',[100;1;1],'W',ones(3,1),'wn',[0;0;0],'lo',[-1000;-1;-1],'hi',[1000;1;1]);
[W,Bf,Bc,BD,BL]=metrics146(a,P);[ef,ec,ed,el]=effect146(a,Bf,Bc,BD,BL);assert(max([ef ec ed el])<1e-8);assert(abs(norm(Bf*[100;0;0])-norm(Bf*[0;100*P.J(1)/a.y(20);0]))<1e-10);
for i=1:6,u=solve146([.01,1,1],-1,a,W{i},opt,true);assert(u.ok&&u.calls==1&&u.res>=-1e-10,'REV146:QPPreflight');end
% Nonaligned state to check cross terms and the original jet independently.
a.y(1:4)=[cos(.13);0;sin(.13);0];a.y(14:16)=[sin(.31);0;-cos(.31)];a.y(5:7)=[.2;-.3;.1];a.y(17:19)=[0;.4;0];a.y(21)=17;a.tz=.2;[~,Bf,Bc,BD,BL]=metrics146(a,P);[ef,ec,ed,el]=effect146(a,Bf,Bc,BD,BL);assert(max([ef ec ed el])<1e-8);

% Nonaligned state, unequal input scaling: exercise cross-term Hessians.
[WW,~,~,~,~]=metrics146(a,P);DD=[1323.756;1.04;1.15];
for mi=5:6
 HH=(DD.*WW{mi}).*DD.';HH=HH/max(abs(HH(:)));HH=(HH+HH.')/2;
 [~,pf]=chol(HH);assert(isequal(HH,HH.')&&pf==0,'REV146:HessianPreflight');
end
G=struct('collisionMode','cable_ellipsoid','cableAxisShort',.2,'cableAxisLong',1.02,'cableCenterFromLoad',.5,'droneSafetyRadius',.35,'loadSafetyRadius',.55);
a.G=G;a.o=struct('mode','CENTER','droneSphereEnabled',false,'loadSphereEnabled',false,'extras',true,'cableObstacleEnabled',true,'offset',0,'bodyEnabled',true,'cableEnabled',true,'groundEnabled',true,'tensionEnabled',false,'obsLambda',[2;4;8;16],'bodyLambda',[2;2],'cableLambda',[1;2;8;16],'groundLambda',[2;4;8;16],'tensionLambda',[2;2],'bodyDeg',40,'cableDeg',60,'groundZ',0,'tensionMin',0,'angleSDRevision',125,'angleSDPeriod',a.H,'angleInput',struct('lo',a.lo,'hi',a.hi,'wn',a.wn));
parts=struct('kind','ellipsoid','center',[3;1;2],'R',eye(3),'params',struct('axes',[1;1;2]),'obstacleName','B');
r=CBF_REAL_D2T_ALL_EVAL(a.y,zeros(3,1),a.tz,P,G,parts,a.o);[A,b,group,init,ba,bb]=common146(r,a);assert(size(A,2)==3&&size(A,1)==numel(b)&&numel(b)==numel(group)&&numel(init)==3&&size(ba,1)==numel(bb));
d=gradient146(a,G,parts,r,Bf,Bc);assert(size(d,1)==2&&size(d,2)==24&&max(cell2mat(d(:,11)))<1e-8,'REV146:GradientPreflight');

[v,ii]=dense146(a,G,parts,zeros(3,1),r);assert(numel(v)==12&&size(ii,1)==8&&all(isfinite(v(10:12))),'REV146:DenseObstaclePreflight');
% Reject recurrence of the REV144 all-state full-box envelope regression.
a.y=[1;0;0;0;zeros(3,1);0;0;2;zeros(3,1);0;0;-1;zeros(3,1);(P.m+P.mL)*P.gravity;0];a.tz=0;a.wn=zeros(3,1);a.o.angleInput.wn=a.wn;
r=CBF_REAL_D2T_ALL_EVAL(a.y,zeros(3,1),a.tz,P,G,parts([]),a.o);
[A,b,~,init]=common146(r,a);[W,~,~,~,~]=metrics146(a,P);j=find(strcmp(r.names,'BODY_TILT'));
for i=1:6
 u=solve146(A,b,a,W{i},opt,init(1));assert(u.ok&&u.calls==0,'REV146:HoverBase');[ok,~,~]=body_point(r,a,CBF_REAL_D2T_ANGLE_ROWS('config'),u.w,j);assert(ok,'REV146:HoverBody');
end
[v,ii]=dense146(a,G,parts([]),a.wn,r);assert(numel(v)==12&&size(ii,1)==4&&v(10)<1e-6,'REV146:DensePreflight');
end
function saveout146(work,D,R,E,F,J,N,L,Gd,I)
write146(work,'DETAIL',D,{'Flight','Index','Time','Scope','Method','H','Observed','AngleInitial','AllLowerValid','Success','Kind','Status','Calls','Flag','DecisionMs','QPMs','EvalMs','CommonRowsMs','AllMetricsMs','MetricSpecificMs','MetricSharedMapMs','Rows','LPMargin','LPFlag','Residual','KKT','HessianCond','NomNu','NomTx','NomTy','Nu','Tx','Ty','CandidateNu','CandidateTx','CandidateTy','DeltaNu','DeltaTx','DeltaTy','Tend','RateEnd','Fx','Fy','Fz','Cx','Cy','Cz','DroneX','DroneY','DroneZ','LoadX','LoadY','LoadZ','ForceNorm','CenterNorm','DroneNorm','LoadNorm','ObstacleMin','GroundMin','BodyFQ','AngleRowMin','Cost','BaseSuccess','BodyPointPass','BodyPointValue','BodyPointSlope','CertMs','AllMethodsCertified','SharedEvalPlusDecisionMs','SharedEvalPlusMapDecisionMs'});
write146(work,'REPLAY',R,{'Flight','Index','Time','H','Mass','MassSource','Observed','AError','BiasError','HError','LowerError','EvalMs','LoggedSuccess','LoggedStatus'});
write146(work,'ERRORS',E,{'Flight','Index','Time','Identifier','Message'});write146(work,'FAILURES',F,{'Flight','Index','Time','Scope','AngleInitial','AllLowerValid','LPMargin','LPFlag','SuccessCount','Rows','BaseSuccessCount','BodyPointPassCount'});
write146(work,'EFFECT_CHECK',J,{'Flight','Index','Time','ForceError','CenterError','DroneError','LoadError'});write146(work,'PRODUCTION_REPLAY',N,{'Flight','Index','Time','LoggedSuccess','ReplaySuccess','LoggedStatus','ReplayStatus','InputScaledError','ProofMs','QPMs','Calls','NominalFeasible'});
write146(work,'GEOMETRY_GRADIENT',Gd,{'Flight','Index','Time','Constraint','H','dHdx','dHdy','dHdz','FDdHdz','GradientError','ANu','ATx','ATy','AError','Psi1','Psi2','Psi3','BiasPsi4','CenterDistance','CableSupport','ObstacleSupport','GradientNorm','NormalDerivativeNumeratorNorm','Hdot','Hddot','H3','H4AtZeroInput'});
write146(work,'DENSE',L,{'Flight','Index','Time','Method','MinObstacleH','MinGroundH','MinObstaclePsi4','MinGroundPsi4','MinTension','MaxBodyDeg','MaxCableDeg','Tend','RateEnd','StageIntegralNumericError','StageIntegralCoarseError','StageQuadratureDifference'});
write146(work,'STAGE_INTEGRAL',I,{'Flight','Index','Time','Method','Constraint','StageIndex','Start','End','MinStage','MinNextStage','Delta','Integral33','Integral17','Error33','Error17','QuadratureDifference'});
if isempty(D),return;end
T=readtable(fullfile(work,'DETAIL.csv'),'TextType','string');keys=unique(T(:,{'Flight','Scope','Method','Kind'}),'rows');S={};
for i=1:height(keys)
 q=T.Flight==keys.Flight(i)&T.Scope==keys.Scope(i)&T.Method==keys.Method(i)&T.Kind==keys.Kind(i);v=T.DecisionMs(q);z=T.QPMs(q);S(end+1,:)={char(keys.Flight(i)),char(keys.Scope(i)),char(keys.Method(i)),char(keys.Kind(i)),nnz(q),nnz(T.Success(q)),mean(v),median(v),pct146(v,.95),max(v),nnz(v>1),nnz(v>3),median(z),pct146(z,.95),med146(abs(T.RateEnd(q))),med146(T.ForceNorm(q)),med146(T.CenterNorm(q)),med146(T.DroneNorm(q)),med146(T.LoadNorm(q))}; %#ok<AGROW>
end
write146(work,'SUMMARY',S,{'Flight','Scope','Method','Kind','Count','SuccessCount','MeanMs','MedianMs','P95Ms','MaxMs','Over1ms','Over3ms','QPMedianMs','QPP95Ms','MedianAbsRateEnd','MedianForceNorm','MedianCenterNorm','MedianDroneNorm','MedianLoadNorm'});
% Jointly certified paired subset, no mixing of different state populations.
P={};K={};keys=unique(T(:,{'Flight','Scope','Method'}),'rows');
for i=1:height(keys)
 q=T.Flight==keys.Flight(i)&T.Scope==keys.Scope(i)&T.Method==keys.Method(i);
 % Common repair subset = CURRENT diagnostic QP, paired by exact snapshot.
 base=T(q,:);ref=T(T.Flight==keys.Flight(i)&T.Scope==keys.Scope(i)&T.Method=="CURRENT",:);
 assert(isequal(base.Index,ref.Index),'REV146:PairOrder');
 paired=logical(base.AllMethodsCertified);repair=ref.Kind=="QP";box=ref.Kind=="BOX_ONLY";
 for j=1:4
  if j==1,mask=paired;label='ALL_CERTIFIED';elseif j==2,mask=paired&repair;label='CURRENT_QP';elseif j==3,mask=paired&~repair&~box;label='CURRENT_NO_MOD';else,mask=paired&box;label='CURRENT_BOX_ONLY';end
  if ~any(mask),continue;end
  x=base(mask,:);P(end+1,:)={char(keys.Flight(i)),char(keys.Scope(i)),char(keys.Method(i)),label,height(x),nnz(x.Calls>0),med146(x.DecisionMs),pct146(x.DecisionMs,.95),med146(x.QPMs),pct146(x.QPMs,.95),med146(x.SharedEvalPlusDecisionMs),pct146(x.SharedEvalPlusDecisionMs,.95),med146(abs(x.DeltaNu)),med146(abs(x.DeltaTx)),med146(abs(x.DeltaTy)),med146(abs(x.RateEnd)),med146(abs(x.Cx)),med146(abs(x.Cy)),med146(abs(x.Cz)),med146(x.CenterNorm),med146(x.ForceNorm),med146(x.DroneNorm),med146(x.LoadNorm)}; %#ok<AGROW>
 end
 K(end+1,:)={char(keys.Flight(i)),char(keys.Scope(i)),char(keys.Method(i)),height(base),nnz(base.BaseSuccess),nnz(base.BodyPointPass),nnz(base.Success),nnz(base.Status=="BODY_POINT_REJECT"),nnz(base.AllMethodsCertified),nnz(base.AllLowerValid),nnz(base.Calls>0)}; %#ok<AGROW>
end
write146(work,'PAIRED_SUMMARY',P,{'Flight','Scope','Method','Subset','Count','QPCount','DecisionMedianMs','DecisionP95Ms','QPMedianMs','QPP95Ms','WithSharedEvalMedianMs','WithSharedEvalP95Ms','MedianAbsDeltaNu','MedianAbsDeltaTx','MedianAbsDeltaTy','MedianAbsRateEnd','MedianAbsCenterX','MedianAbsCenterY','MedianAbsCenterZ','MedianCenterNorm','MedianForceNorm','MedianDroneNorm','MedianLoadNorm'});
write146(work,'CERT_SUMMARY',K,{'Flight','Scope','Method','Count','BaseSuccess','BodyPointPass','FinalSuccess','BodyPointReject','AllMethodsCertified','AllLowerValid','QPCount'});
% Report actual no-obstacle regression coverage and production exact replay.
Q={};for f=unique(T.Flight).'
 q=T.Flight==f&T.Method=="CURRENT"&T.Scope=="OBSTACLE_ONLY"&T.Observed==0;
 Q(end+1,:)={char(f),'NO_OBSTACLE_ANGLE_ONLY',nnz(q),nnz(T.Success(q)),nnz(T.BaseSuccess(q)),nnz(T.BodyPointPass(q))}; %#ok<AGROW>
end
write146(work,'REGRESSION',Q,{'Flight','Test','Count','Success','BaseSuccess','BodyPointPass'});


end
function v=med146(x),x=x(isfinite(x));v=NaN;if ~isempty(x),v=median(x);end,end
function v=pct146(x,p),x=sort(x(isfinite(x)));v=NaN;if ~isempty(x),j=1+(numel(x)-1)*p;v=x(floor(j))+(j-floor(j))*(x(ceil(j))-x(floor(j)));end,end
function write146(work,name,d,n),if isempty(d),d=cell(0,numel(n));end;assert(size(d,2)==numel(n)&&numel(unique(n))==numel(n)&&~any(ismember(n,{'Row','Variables'})));writetable(cell2table(d,'VariableNames',n),fullfile(work,[name,'.csv']));end
function x=at146(a,k),if iscell(a),x=a{k};else,x=a(k);end,end
function path=findlog146(req,root)
req=char(req);if isfile(req),path=req;return;end
[folder,~,~]=fileparts(req);assert(isempty(folder),'REV146:MissingExplicitPath');roots={fullfile(root,'Data'),fullfile(pwd,'Data'),root,pwd};p=root;for i=1:4,p=fileparts(p);roots{end+1}=fullfile(p,'Data');end
for i=1:numel(roots),if ~isfolder(roots{i}),continue;end;q=dir(fullfile(roots{i},'**',req));if numel(q)==1,path=fullfile(q.folder,q.name);return;elseif numel(q)>1,error('REV146:AmbiguousLog','Use explicit path: %s',req);end,end
error('REV146:LogMissing','Exact log not found: %s',req);
end

% Archived production source: CBF_REAL_D2T_ALL_EVAL_SOURCE
function out=CBF_REAL_D2T_ALL_EVAL(y,w,tauZ,P,G,parts,opt,plan)
% REV60: parameterized CT HOCBF evaluator; REV58 mathematical core.
% plan is selected once at the control tick. PW eta and FIXED normal are
% held parameters on the interval. SHAPE and PW normals vary with state.
% All stages are CT HOCBF jets of that particular parameterized function.
% A*w+b is the last stage (direct input sensitivities); no SD certificate.
% Required opts: mode, spheres, extras, groundEnabled, tensionEnabled,
% obsLambda, bodyLambda, cableLambda, groundLambda, tensionLambda,
% bodyDeg, cableDeg, groundZ, tensionMin. G sphere radii supplied by caller.
if nargin<8,plan=[];end
y=double(y(:));w=double(w(:));
validateattributes(y,{'double'},{'numel',21,'finite','real'});
validateattributes(w,{'double'},{'numel',3,'finite','real'});
validateattributes(opt.obsLambda,{'numeric'},{'numel',4,'positive','finite'});
mode=char(opt.mode);assert(ismember(mode,{'CENTER','SHAPE','PW','FIXED_SHAPE','SELECTIVE'}),'REV55:Mode');
J=CBF_REAL_D2T_JET(y(1:19),y(20),y(21),w(1),[w(2:3);tauZ],P);X=J.extendedTaylor;
p=X(14:16,:);q=y(1:4);a=q(1);b=q(2);c=q(3);d=q(4);
R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
e=R(:,3);Db=[zeros(3,1),-R(:,2)/P.J(1),R(:,1)/P.J(2)];
Dp=zeros(3,3);DL=Dp;for j=1:3
    Dp(:,j)=cross(-(double(j==1)*cross(p(:,1),e)+y(20)*cross(p(:,1),Db(:,j)))/(P.m*P.cableL),p(:,1));
    DL(:,j)=p(:,1)*(double(j==1)*dot(p(:,1),e)+y(20)*dot(p(:,1),Db(:,j)))/(P.m+P.mL);
end
linked=isfield(opt,'cableObstacleEnabled') && isfield(opt,'offset');
if ~isfield(opt,'cableObstacleEnabled'),opt.cableObstacleEnabled=true;end
if ~isfield(opt,'offset'),opt.offset=0;end
sh=shapes85(P,G,opt);
shGround=sh;
if ~linked
    og=opt;og.cableObstacleEnabled=true;og.droneSphereEnabled=true;og.loadSphereEnabled=true;og.offset=0;
    shGround=shapes85(P,G,og);shGround=shGround([3 2 1]); % original legacy ground order
end
fractions=[sh.fraction];short=[sh.short];long=[sh.long];types={sh.type};
nr=numel(parts)*numel(types);fresh=isempty(plan);
if fresh,plan=struct('mode',mode,'eta',nan(nr,1),'normal',nan(3,nr));else,assert(strcmp(plan.mode,mode)&&numel(plan.eta)==nr&&isequal(size(plan.normal),[3,nr]),'REV55:Plan');end
st={};names={};A=zeros(0,3);normals=zeros(3,nr);hT={};k=0;
for m=1:numel(types)
    C=X(8:10,:)-fractions(m)*P.cableL*p;DC=DL-fractions(m)*P.cableL*Dp;
    delta=long(m)^2-short(m)^2;Q=zeros(3,3,5);Q(:,:,1)=short(m)^2*eye(3);
    for i=0:4,for j=0:i,Q(:,:,i+1)=Q(:,:,i+1)+delta*p(:,j+1)*p(:,i-j+1).';end,end
    for j=1:numel(parts)
        k=k+1;[oc,Qo,label]=obstacle_shape(parts(j),j);D=C;D(:,1)=D(:,1)-oc;D0=D(:,1);
        if D0.'*D0<1e-12,error('REV55:Coincident','Centres too close for legacy normal domain');end
        if fresh
            switch mode
            case 'CENTER',plan.eta(k)=0;
            case {'SHAPE','FIXED_SHAPE','SELECTIVE'},plan.eta(k)=.5;
            case 'PW'
                % Scalar search only; positivity of actual gap is tested separately.
                f=@(eta)-eta*(1-eta)*(D0.'*(((1-eta)*Q(:,:,1)+eta*Qo)\D0));
                plan.eta(k)=fminbnd(f,0,1,optimset('Display','off','TolX',1e-8));
            end
        end
        eta=plan.eta(k);
        if fresh&&strcmp(mode,'FIXED_SHAPE')
            v0=((1-eta)*Q(:,:,1)+eta*Qo)\D0;plan.normal(:,k)=v0/norm(v0);
        end
        [h,aa,n,ss]=plane_row58(D,Q,Qo,p,delta,DC,Dp,mode,eta,plan.normal(:,k),opt.obsLambda);
        if fresh&&strcmp(mode,'SELECTIVE')&&any(ss(1:end-1)<0)
            f=@(et)-et*(1-et)*(D0.'*(((1-et)*Q(:,:,1)+et*Qo)\D0));
            ep=fminbnd(f,0,1,optimset('Display','off','TolX',1e-8));
            [hp,ap,np,sp]=plane_row58(D,Q,Qo,p,delta,DC,Dp,mode,ep,plan.normal(:,k),opt.obsLambda);
            if all(sp(1:end-1)>=0),eta=ep;h=hp;aa=ap;n=np;ss=sp;end
        end
        if fresh,plan.eta(k)=eta;plan.normal(:,k)=n;end
        A(end+1,:)=aa;st{end+1}=ss;hT{end+1}=h;names{end+1}=sprintf('%s_%d_%s',types{m},j,label);normals(:,k)=n;
    end
end
if opt.extras
    qb=zeros(1,5);sg=[1,-1,-1,1];for j=1:4,qb=qb+sg(j)*mul_series49(X(j,:),X(j,:));end
    qb(1)=qb(1)-cosd(opt.bodyDeg);hc=-p(3,:);hc(1)=hc(1)-cosd(opt.cableDeg);
    if isfield(opt,'angleSDRevision') && opt.angleSDRevision==125
        aa=struct('y',y,'P',P,'o',opt,'tz',tauZ,'H',opt.angleSDPeriod);
        cableHold=[];
        if opt.bodyEnabled
            ar=CBF_REAL_D2T_ANGLE_ROWS('rows',aa,w);
            assert(abs(ar.h-qb(1))<1e-9,'CBF_REAL_ANGLE_SD:GeometryMismatch');
            st=[st,ar.stages];hT=[hT,{qb}];names=[names,ar.names];A=[A;ar.A];
        end
        if opt.cableEnabled
            % Exact same physical box and objective center as the input QP.
            aa.lo=opt.angleInput.lo;aa.hi=opt.angleInput.hi;
            aa.wn=opt.angleInput.wn;
            cableClock=tic;
            cableHold=CBF_REAL_D2T_CABLE_ANGLE_ROWS(aa);
            cableHold.scale=max([abs(cableHold.b),sum(abs(cableHold.A).*max(abs([aa.lo,aa.hi]),[],2).',2),1e-12*ones(size(cableHold.b))],[],2);
            cableHold.pad=1e-7*cableHold.scale;
            cableHold.buildMs=1000*toc(cableClock);
            % Keep a single CABLE_TILT diagnostic entry in the existing log.
            % It is a REAL affine row, selected at the bounded nominal input;
            % the solver imposes EVERY cableHold row, not just this entry.
            wnBox=min(aa.hi,max(aa.lo,aa.wn));
            [~,ii]=min((cableHold.b+cableHold.A*wnBox-cableHold.pad)./cableHold.scale);
            cableHold.logRow=ii;
            st=[st,{[cableHold.B0;cableHold.psi0;cableHold.b(ii)+cableHold.A(ii,:)*w]}];
            hT=[hT,{hc}];names=[names,{'CABLE_TILT'}];A=[A;cableHold.A(ii,:)];
        end
    else
    if opt.bodyEnabled
        st=[st,{stages(qb,opt.bodyLambda)}];hT=[hT,{qb}];names=[names,{'BODY_TILT'}];A=[A;Db(3,:)];
    end
    if opt.cableEnabled
        st=[st,{stages(hc,opt.cableLambda)}];hT=[hT,{hc}];names=[names,{'CABLE_TILT'}];A=[A;-Dp(3,:)];
    end
    end
    if opt.groundEnabled
        % Same shape descriptors for obstacle, ground, and rendering.
        for j=1:numel(shGround)
            f=shGround(j).fraction; de=shGround(j).long^2-shGround(j).short^2;
            zg=X(10,:)-f*P.cableL*p(3,:);zg(1)=zg(1)-opt.groundZ;
            zz=de*mul_series49(p(3,:),p(3,:));zz(1)=zz(1)+shGround(j).short^2;
            sup=jetsqrt(zz);hground=zg-sup;
            aa=DL(3,:)-(f*P.cableL+de*p(3,1)/sup(1))*Dp(3,:);
            st=[st,{stages(hground,opt.groundLambda)}];hT=[hT,{hground}];
            names=[names,{shGround(j).ground}];A=[A;aa];
        end
    end
    if opt.tensionEnabled
        [hh,BB]=extra_point51(X,P,struct('groundEnabled',false,'tensionEnabled',true,'tensionMin',opt.tensionMin),DL,Dp,Db);
        st=[st,{stages(hh{1},opt.tensionLambda)}];hT=[hT,hh];names=[names,{'TENSION_MIN'}];A=[A;BB];
    end
end
last=zeros(numel(st),1);low=[];hs=last;for i=1:numel(st),last(i)=st{i}(end);hs(i)=hT{i}(1);low=[low;st{i}(1:end-1)];end
[tension,~]=extra_point51(X,P,struct('groundEnabled',false,'tensionEnabled',true,'tensionMin',0),DL,Dp,Db);
out=struct('tensionN',tension{1}(1),'A',A,'b',last-A*w,'last',last,'lower',low,'h',hs,'stages',{st},'hTaylor',{hT},'names',{names},'plan',plan,'normal',normals,'certifiedSampledData',false);
assert(all(isfinite([A(:);out.b;low(:);normals(:)])),'REV55:Nonfinite');
% Compact replay geometry: exact evaluated center and Q, never reconstruct from current settings.
geo=struct('type',{},'center',{},'Q',{},'groundActive',{},'groundZ',{});
for j=1:numel(sh)
    c0=X(8:10,1)-sh(j).fraction*P.cableL*p(:,1);
    Q0=sh(j).short^2*eye(3)+(sh(j).long^2-sh(j).short^2)*(p(:,1)*p(:,1).');
    geo(end+1)=struct('type',sh(j).type,'center',c0,'Q',Q0, ...
        'groundActive',logical(opt.extras&&opt.groundEnabled&&any(strcmp(names,sh(j).ground))), ...
        'groundZ',opt.groundZ); %#ok<AGROW>
end
out.geometry=geo;
if isfield(opt,'angleSDRevision') && opt.angleSDRevision==125 && opt.extras
    out.angleSDRevision=125;
    out.cableAngleMethod='BERNSTEIN_HOLD_TERMINAL';
    out.cableHold=cableHold;
end
end
function [h,aa,n,ss]=plane_row58(D,Q,Qo,p,delta,DC,Dp,mode,eta,fixedNormal,lambda)
D0=D(:,1);
        M=Q.*(1-eta);M(:,:,1)=M(:,:,1)+eta*Qo;
        if strcmp(mode,'CENTER'),M=zeros(3,3,5);M(:,:,1)=eye(3);end
        if strcmp(mode,'FIXED_SHAPE')
            N=zeros(3,5);N(:,1)=fixedNormal;
        else
            if strcmp(mode,'CENTER'),V=D;else
                V=zeros(3,5);
                for i=0:4
                    t=D(:,i+1);for l=1:i,t=t-M(:,:,l+1)*V(:,i-l+1);end
                    V(:,i+1)=M(:,:,1)\t;
                end
            end
            vn=norm(V(:,1));assert(vn>0&&isfinite(vn),'REV55:Normal');
            N=jetvector(V,jetinverse(jetsqrt(jetdot(V,V))));
        end
        n=N(:,1);QoS=zeros(3,3,5);QoS(:,:,1)=Qo;
        sc=jetsqrt(jetquad(N,Q));so=jetsqrt(jetquad(N,QoS));
        h=jetdot(N,D)-sc-so;
        % Differential of the exact support gap, including moving normal.
        pn=p(:,1).'*n;gD=n;gp=-delta*pn*n/sc(1);
        if ~strcmp(mode,'FIXED_SHAPE')
            gN=D0-Q(:,:,1)*n/sc(1)-Qo*n/so(1);
            av=M(:,:,1).'\((eye(3)-n*n.')*gN/vn);
            gD=gD+av;
            if ~strcmp(mode,'CENTER'),gp=gp-(1-eta)*delta*((p(:,1).'*V(:,1))*av+(av.'*p(:,1))*V(:,1));end
        end
        aa=gD.'*DC+gp.'*Dp;ss=stages(h,lambda);
end

function s=stages(h,l)
l=l(:);assert(ismember(numel(l),[2,4])&&all(isfinite(l))&&all(l>0),'REV55:Gains');d=h(:).*factorial((0:4)');s=zeros(numel(l)+1,1);s(1)=d(1);pol=1;for i=1:numel(l),pol=conv(pol,[l(i),1]);s(i+1)=pol*d(1:i+1);end
end
function [c,Q,label]=obstacle_shape(part,j)
if ~isfield(part,'center'),error('CBFD2T:ObstacleCentre','centre missing');end
c=double(part.center(:));
validateattributes(c,{'double'},{'vector','numel',3,'finite','real'});
kind='ellipsoid';if isfield(part,'kind'),kind=char(part.kind);end
switch kind
    case 'sphere'
        if isfield(part,'params'),a=part.params.radius;else,a=part.radius;end
        a=repmat(a,3,1);R=eye(3);
    case 'ellipsoid'
        if isfield(part,'params'),a=part.params.axes;else,a=part.axes;end
        if isfield(part,'R'),R=double(part.R);else,R=eye(3);end
    otherwise
        error('CBFD2T:ObstacleType','Unknown obstacle kind %s',kind);
end
a=double(a(:));
validateattributes(a,{'double'},{'vector','numel',3,'positive','finite'});
if ~isequal(size(R),[3,3]) || any(~isfinite(R(:))) || ...
        norm(R.'*R-eye(3),'fro')>1e-5 || det(R)<0
    error('CBFD2T:ObstacleRotation','Invalid obstacle rotation');
end
Q=R*diag(a.^2)*R.';
label=sprintf('obstacle%d',j);
if isfield(part,'obstacleName'),label=char(part.obstacleName);
elseif isfield(part,'name'),label=char(part.name);end
end
function s=jetdot(A,B)
s=zeros(1,5);
for k=0:4
    for j=0:k,s(k+1)=s(k+1)+A(:,j+1).'*B(:,k-j+1);end
end
end
function V=jetvector(A,b)
V=zeros(3,5);
for k=0:4
    for j=0:k,V(:,k+1)=V(:,k+1)+A(:,j+1)*b(k-j+1);end
end
end
function s=jetquad(n,Q)
V=zeros(3,5);
for k=0:4
    for j=0:k,V(:,k+1)=V(:,k+1)+Q(:,:,j+1)*n(:,k-j+1);end
end
s=jetdot(n,V);
end
function r=jetsqrt(s)
if s(1)<=0 || ~isfinite(s(1)),error('CBFD2T:Support','Invalid square root');end
r=zeros(1,5);r(1)=sqrt(s(1));
for k=1:4
    crossTerms=0;
    for j=1:k-1,crossTerms=crossTerms+r(j+1)*r(k-j+1);end
    r(k+1)=(s(k+1)-crossTerms)/(2*r(1));
end
end
function b=jetinverse(a)
if abs(a(1))<1e-12,error('CBFD2T:Inverse','Inverse singular');end
b=zeros(1,5);b(1)=1/a(1);
for k=1:4
    acc=0;
    for j=1:k,acc=acc+a(j+1)*b(k-j+1);end
    b(k+1)=-acc/a(1);
end
end
function c=mul_series49(a,b)
c=zeros(size(a));for k=1:size(a,2),c(:,k)=sum(a(:,1:k).*b(:,k:-1:1),2);end
end
function [h,B]=extra_point51(X,P,o,DL,Dp,Db)
% Ordinary Taylor coefficients. Ground positions z_L and z_Q=z_L-L*p_z.
% Tension N=-mL*radial. Relative degree 4/4/2 in the extended system.
h={};B=zeros(0,3);if ~o.groundEnabled&&~o.tensionEnabled,return;end;N=size(X,2);p=X(14:16,:);T=X(20,:);
if o.groundEnabled
    a=X(10,:);a(1)=a(1)-o.groundZ;c=a-P.cableL*p(3,:);h=[h,{a,c}];
    if nargin>=6,B=[DL(3,:);DL(3,:)-P.cableL*Dp(3,:)];end
end
if o.tensionEnabled
    q=X(1:4,:);a=q(1,:);b=q(2,:);c=q(3,:);d=q(4,:);
    e=[2*(mul_series49(b,d)+mul_series49(a,c));2*(mul_series49(c,d)-mul_series49(a,b));mul_series49(a,a)-mul_series49(b,b)-mul_series49(c,c)+mul_series49(d,d)];
    wl=X(17:19,:);v=zeros(3,N);for i=1:3,j=mod(i,3)+1;k=mod(i+1,3)+1;v(i,:)=mul_series49(wl(j,:),p(k,:))-mul_series49(wl(k,:),p(j,:));end
    pe=zeros(1,N);vv=pe;for i=1:3,pe=pe+mul_series49(p(i,:),e(i,:));vv=vv+mul_series49(v(i,:),v(i,:));end
    f=-P.mL/(P.m+P.mL)*(mul_series49(T,pe)-P.m*P.cableL*vv);f(1)=f(1)-o.tensionMin;h=[h,{f}];
    if nargin>=6,B=[B;-P.mL/(P.m+P.mL)*[dot(p(:,1),e(:,1)),T(1)*p(:,1).'*Db(:,2:3)]];end
end
end



function sh=shapes85(P,G,o)
 % Order matches obstacle rows. Shape OFF => its ground row OFF.
 sh=struct('type',{},'fraction',{},'short',{},'long',{},'ground',{});
 if o.cableObstacleEnabled,sh(end+1)=mk85('CABLE',G.cableCenterFromLoad,G.cableAxisShort,G.cableAxisLong,'GROUND_CABLE');end
 if o.droneSphereEnabled,sh(end+1)=mk85('DRONE_SPHERE',1,G.droneSafetyRadius,G.droneSafetyRadius,'GROUND_BODY');end
 if o.loadSphereEnabled
  validateattributes(o.offset,{'numeric'},{'scalar','real','finite','>=',0,'<',P.cableL});r=G.loadSafetyRadius+o.offset;name='LOAD_SPHERE';if o.offset>0,name='LOAD_PROTECT_SPHERE';end
  sh(end+1)=mk85(name,o.offset/P.cableL,r,r,'GROUND_LOAD');
 end
end
function s=mk85(t,f,b,a,g),s=struct('type',t,'fraction',f,'short',b,'long',a,'ground',g);end


% Archived production source: CBF_REAL_D2T_ANGLE_ROWS_SOURCE
function r=CBF_REAL_D2T_ANGLE_ROWS(action,varargin)
% Existing body-angle barrier BQ/FQ. Cable-angle rows are generated by
% CBF_REAL_D2T_CABLE_ANGLE_ROWS, not by the former backstepping barrier.
switch char(action)
 case 'config'
  r=struct('cQ',.0105,'kQ',4,'guard',32);
 case 'rows'
  a=varargin{1};w=varargin{2};c=CBF_REAL_D2T_ANGLE_ROWS('config');
  validateattributes(a.o.bodyDeg,{'numeric'},{'scalar','real','finite','>',0,'<',90});
  validateattributes(a.H,{'numeric'},{'scalar','real','finite','positive'});
  y=a.y;J=a.P.J;R=rotation_matrix_body_source145(y(1:4));om=y(5:7);e=R(:,3);
  omd=([w(2:3);a.tz]-cross(om,J.*om))./J;
  ed=R*cross(om,[0;0;1]);
  h=e(3)-cosd(a.o.bodyDeg);
  B=h-c.cQ*(om(1:2).'*om(1:2));
  dB=ed(3)-2*c.cQ*(om(1:2).'*omd(1:2));
  A=-2*c.cQ*om(1:2).'*[zeros(2,1),diag(1./J(1:2))];
  F=dB+c.kQ*B;
  r=struct('names',{{'BODY_TILT'}},'stages',{{[B;F]}},'A',A,'b',F-A*w,'h',h,'lower',B,'last',F);
  assert(all(isfinite([r.A(:);r.b;r.lower])),'CBF_REAL_ANGLE_SD:Nonfinite');
 otherwise,error('CBF_REAL_ANGLE_SD:Action','Unknown angle evaluator action.');
end
end

function R=rotation_matrix_body_source145(Q)
 a=Q(1);b=Q(2);c=Q(3);d=Q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
end



% Archived production source: CBF_REAL_D2T_CABLE_ANGLE_ROWS_SOURCE
function L=CBF_REAL_D2T_CABLE_ANGLE_ROWS(a)
% Fixed one-interval sampled-data cable angle constraint.
% E=h-cL*||qdot||^2, Psi=Edot+8*E, terminal Psi decay time .1s.
% All returned rows A*w+b >= 0; valid over the given physical input box.
% No state prediction, time subdivision, local search, or solver.
% Conditional ideal taut-cable model certificate; not recursive feasibility.
c=struct('cL',.762*2/(2*(.762+.14)*9.81),'lambda',8,'reserve',.1);
assert(isequal(size(a.y),[21,1])&&isequal(size(a.lo),[3,1])&&isequal(size(a.hi),[3,1])&&isequal(size(a.wn),[3,1]),'CBFD2TCable:Dimensions');
assert(all(isfinite([a.y;a.lo;a.hi;a.wn;a.H;a.tz]))&&all(a.lo<=a.hi)&&a.H>0,'CBFD2TCable:Inputs');
validateattributes(a.o.cableDeg,{'numeric'},{'scalar','real','finite','>',0,'<',90});
% E=h-cL||qdot||^2. Exact original derivatives to third order.
% Uniform fourth derivative bound using full physical actuator box, no local radius.
y=a.y;P=a.P;H=a.H;q=y(14:16);ol=y(17:19);om=y(5:7);R=rotation_matrix(y(1:4));ez=[0;0;1];J=P.J;mL=P.m*P.cableL;T=y(20);Td=y(21);b=R(:,3);
f=T*b;bd=R*cross3(om,ez);fd=Td*b+T*bd;
od=([0;0;a.tz]-cross3(om,J.*om))./J;bdd=R*(cross3(om,cross3(om,ez))+cross3(od,ez));fdd=2*Td*bd+T*bdd;fA=[b,-T*R(:,2)/J(1),T*R(:,1)/J(2)];
v=cross3(ol,q);l1=-cross3(q,f)/mL;ac=cross3(l1,q)+cross3(ol,v);l2=-(cross3(v,f)+cross3(q,fd))/mL;qjerk=cross3(l2,q)+2*cross3(l1,v)+cross3(ol,ac);l3=-(cross3(ac,f)+2*cross3(v,fd)+cross3(q,fdd))/mL;snap=cross3(l3,q)+3*cross3(l2,v)+3*cross3(l1,ac)+cross3(ol,qjerk);snapA=-(eye(3)-q*q.')*fA/mL;
E=-q(3)-cosd(a.o.cableDeg)-c.cL*dot(v,v);E1=-v(3)-2*c.cL*dot(v,ac);E2=-ac(3)-2*c.cL*(dot(ac,ac)+dot(v,qjerk));E3=-qjerk(3)-2*c.cL*(3*dot(ac,qjerk)+dot(v,snap));EA=-2*c.cL*v.'*snapA;
[O,Od,Odd]=body_norm_bounds(a);[tl,th,dl,dh]=thrust_hold_bounds(T,Td,H,a.lo(1),a.hi(1));F0=max(abs([tl,th]));TdM=max(abs([dl,dh]));Nu=max(abs([a.lo(1),a.hi(1)]));
b1=O;b2=O^2+Od;b3=O^3+3*O*Od+Odd;F1=TdM+F0*b1;
% F2 and F3 are affine upper bounds in abs(nu), not the maximum nu.
F2c=2*TdM*b1+F0*b2;F3c=3*TdM*b2+F0*b3;
% Alignment-aware bound on the entire physical box. d = q cross b.
d0=cross3(q,b);d10=cross3(v,b)+cross3(q,bd);
% Global majorants are valid seeds; refine only by minima.
L1=F0/mL;L0=norm(ol)+H*L1;L1=min(L1,(norm(cross3(q,f))+H*(L0*F0+F1))/mL);L0=min(L0,norm(ol)+H*L1);
Q1=L0;Q2=L1+L0*Q1;L2=(Q1*F0+F1)/mL;Q3=L2+2*L1*Q1+L0*Q2;
% Refine derivative norm bounds using exact initial derivatives and the
% global bounds, in a fixed acyclic sequence (not adaptive search).
Q4g=(Q2*F0+2*Q1*F1+F2c+Nu)/mL+3*L2*Q1+3*L1*Q2+L0*Q3;
Q3=min(Q3,norm(qjerk)+H*Q4g);Q2=min(Q2,norm(ac)+H*Q3);Q1=min(Q1,norm(v)+H*Q2);
L2=(Q1*F0+F1)/mL;Q3=min(Q3,L2+2*L1*Q1+L0*Q2);
% Fixed acyclic refinements: all right-hand bounds already valid.
for it=1:2
 D2=Q2+2*Q1*b1+b2;
 D=min(1,norm(d0)+H*norm(d10)+H^2/2*D2);
 D1=min(Q1+b1,norm(d10)+H*D2);
 L1=min(L1,F0*D/mL);L0=min(L0,norm(ol)+H*L1);
 Q1=min(Q1,L0);Q2=min(Q2,L1+L0*Q1);
 L2=(TdM*D+F0*D1)/mL;
 Q3=min(Q3,L2+2*L1*Q1+L0*Q2);
 Q4g=(Nu*D+2*TdM*D1+F0*D2)/mL+3*L2*Q1+3*L1*Q2+L0*Q3;
 Q3=min(Q3,norm(qjerk)+H*Q4g);Q2=min(Q2,norm(ac)+H*Q3);Q1=min(Q1,norm(v)+H*Q2);
end
D2=Q2+2*Q1*b1+b2;
D=min(1,norm(d0)+H*norm(d10)+H^2/2*D2);
D1=min(Q1+b1,norm(d10)+H*D2);
L2=(TdM*D+F0*D1)/mL;Q3=min(Q3,L2+2*L1*Q1+L0*Q2);
% Exact cable angular acceleration -T*d/mL, differentiated twice.
% q'''' = ol''' cross q + 3 ol'' cross q' + 3 ol' cross q'' + ol cross q'''.
Q4c=F0*D2/mL+3*F0*D1*Q1/mL+3*L1*Q2+L0*Q3;
Q4r=(2*D1+3*D*Q1)/mL;Q4n=D/mL;
F1c=F0*b1;F2c0=F0*b2;F3c0=F0*b3;
kf=2*c.cL/mL;G=min(1+kf*F0,norm(kf*f-ez)+kf*(max(abs([tl-T,th-T]))+F0*H*O));
M0=G*Q4c+kf*(3*Q3*F1c+3*Q2*F2c0+Q1*F3c0);
Mr=G*Q4r+kf*(3*Q3+6*Q2*b1+3*Q1*b2);
Mnu=G*Q4n+kf*(3*Q2+3*Q1*b1);
% Exact coefficient of nu in E4 (all other terms retained in M0,Mr).
% Cn = (d x q)_z/mL - 4*kf*T*||d||^2/mL
%      + 3*kf*((ol x v)'*b + v'*bd).
% Cn is independent of the instantaneous torque. Bound its variation via
% exact initial values and global derivative norm majorants, then intersect
% the resulting interval with the symmetric absolute majorant.
dz=cross3(d0,q);Cn0=(dz(3)-4*kf*T*dot(d0,d0))/mL+3*kf*(dot(cross3(ol,v),b)+dot(v,bd));
dT=max(abs([tl-T,th-T]));
DeltaCn=H*(D1+D*Q1)/mL+4*kf/mL*(dT*D^2+abs(T)*(D+norm(d0))*H*D1)+3*kf*H*(L1*Q1+L0*Q2+L0*Q1*b1+Q2*b1+Q1*b2);
pg=512*eps(max([1,abs(Cn0),DeltaCn,Mnu]));
clo=max(-Mnu,Cn0-DeltaCn)-pg;chi=min(Mnu,Cn0+DeltaCn)+pg;
assert(isfinite(clo)&&isfinite(chi)&&clo<=chi,'CBFD2TCable:SignedInterval');
Cn=clo+(chi-clo)/2;Mnu=max(Cn-clo,chi-Cn);
% E4 >= Cn*nu - M0 - Mr*abs(Tdot(s)) - Mnu*abs(nu).
M0=M0+128*eps(max(1,M0));Mr=Mr+128*eps(max(1,Mr));Mnu=Mnu+128*eps(max(1,Mnu));M4=M0+Mr*TdM+(abs(Cn)+Mnu)*Nu;
% Exact |Tdot(s)| convex chord. Integrate its affine-in-time bound in
% the Taylor integral remainder for E and Eprime separately.
% E lower: cubic Taylor plus Cn*nu*s^4/24 minus (M0+Mr*r0+Mnu*n)*s^4/24
%          minus Mr*(r1-r0)*s^5/(120*H).
r0=abs(Td);pe=[E;H*E1;H^2/2*E2;H^3/6*E3;-H^4/24*(M0+Mr*r0);H^4/120*Mr*r0];
ge=[0;0;0;H^3/6;0;0];re=[0;0;0;0;H^4/24*Mnu;0];rt=[0;0;0;0;0;H^4/120*Mr];
p=c.lambda*pe+[pe(2:6).*(1:5)'/H;0];g=c.lambda*ge+[ge(2:6).*(1:5)'/H;0];pr=c.lambda*re+[re(2:6).*(1:5)'/H;0];prate=c.lambda*rt+[rt(2:6).*(1:5)'/H;0];
gne=[0;0;0;0;H^4/24*Cn;0];gn=c.lambda*gne+[gne(2:6).*(1:5)'/H;0];pa=g*EA+gn*[1,0,0];psi0=E1+c.lambda*E;
% Degree-five Bernstein on the ONE actual control interval, omitting
% the initial coefficient (checked separately). Nonnegative coefficients of remainder absolute-value terms.
C=bernstein_one_interval();
bb0=C*p;gamma=C*g;AA0=C*pa;rr=C*pr;rrt=C*prate;nPsi=numel(bb0);
% Terminal condition is now discrete: Psi(H)-exp(-H/ell)*Psi(0)>=0.
% Unlike an endpoint derivative reserve, this is a sampled decay
% condition, NOT an equivalent transformation or a recursive feasibility proof.
% The continuous-time Psi>=0 certificate above remains mandatory.
% E4 at the initial state is affine in the held input, since T third derivative = 0
% and body angular acceleration and its time derivative are affine in torque.
G0=kf*f-ez;odd0=-(cross3(od,J.*om)+cross3(om,J.*od))./J;
bddd0=R*(cross3(om,cross3(om,cross3(om,ez)))+cross3(od,cross3(om,ez))+2*cross3(om,cross3(od,ez))+cross3(odd0,ez));
f3=3*Td*bdd+T*bddd0;f3A=zeros(3,3);f3A(:,1)=3*bd;
for ii=1:2
 odA=zeros(3,1);odA(ii)=1/J(ii);oddA=-(cross3(odA,J.*om)+cross3(om,J.*odA))./J;
 bddA=R*cross3(odA,ez);bdddA=R*(cross3(odA,cross3(om,ez))+2*cross3(om,cross3(odA,ez))+cross3(oddA,ez));
 f3A(:,ii+1)=3*Td*bddA+T*bdddA;
end
assert(isequal(size(qjerk),[3,1])&&isequal(size(fd),[3,1])&&isequal(size(snap),[3,1])&&isequal(size(f3),[3,1]),'CBFD2TCable:DerivativeShape');
E40=dot(snap,G0)+kf*(3*dot(qjerk,fd)+3*dot(ac,fdd)+dot(v,f3));
E4A=G0.'*snapA+kf*(3*ac.'*fA+v.'*f3A);
% Terminal bound. Keep Q3 and Q4 dependence on signed rate magnitude
% rather than substituting the full-box TdM into every product.
gJ=(J([2 3 1])-J([3 1 2]))./J;Oddd=2*norm(gJ)*(Od^2+O*Odd);
b4=O^4+6*O^2*Od+3*Od^2+4*O*Odd+Oddd;
Q3c=F0*D1/mL+2*L1*Q1+L0*Q2;Q3r=D/mL;
Q4cc=F0*D2/mL+3*F0*D1*Q1/mL+3*L1*Q2+L0*Q3c;
Q4rr=Q4r+L0*Q3r;Q4nn=Q4n;
D3c=Q3c+3*Q2*b1+3*Q1*b2+b3;
Q5c=(F0*D3c+4*F0*D2*Q1+6*F0*D1*Q2)/mL+4*L1*Q3c+L0*Q4cc;
Q5r=(3*D2+8*D1*Q1+6*D*Q2+F0*Q3r)/mL+4*L1*Q3r+L0*Q4rr;
Q5n=(3*D1+4*D*Q1)/mL+L0*Q4nn;
% E5 = q5'*G + 4*q4'*G1 + 6*q3'*G2 + 4*q2'*G3 + q1'*G4.
% The remaining constant, rate and nu coefficients are bounded absolutely.
% The ONLY rate^2 and rate*nu coefficients are treated separately below.
M5c=G*Q5c+kf*(4*Q4cc*F0*b1+6*Q3c*F0*b2+4*Q2*F0*b3+Q1*F0*b4);
M5r=G*Q5r+kf*(4*(Q4cc+Q4rr*F0*b1)+6*(2*Q3c*b1+Q3r*F0*b2)+12*Q2*b2+4*Q1*b3);
M5n=G*Q5n+kf*(4*Q4nn*F0*b1+6*Q3c+12*Q2*b1+6*Q1*b2);
% At a fixed angular state, coefficients of rate in q3,q4 are
% -(d x q)/mL and -(2*d1 x q + 3*d x v)/mL + ol x q3_rate;
% nu in q4 is -(d x q)/mL.
% Scalar triple product identities give EXACT E5 coefficients:
% rate^2: kf*(-20*d'*d1+4*(q'*b)*(v'*b))/mL;
% rate*nu: -10*kf*||d||^2/mL.
CrrAbs=kf*(4*Q4rr+12*Q3r*b1);
CrrSigned=20*kf/mL*(dot(d0,d10)+H*(D1^2+D*D2))-4*kf/mL*(dot(q,b)*dot(v,b)-H*((Q1+b1)*Q1+Q2+Q1*b1));
Crr=max(0,min(CrrAbs,CrrSigned));
% d'*d1 has derivative ||d1||^2+d'*d2, bounded above by D1^2+D*D2.
% Norm enclosure for d(s), intersection with the existing alignment bound.
dlo=max(0,norm(d0)-H*D1);dlo=max(0,dlo-128*eps(max(1,dlo)));
dhi=D+128*eps(max(1,D));cl=10*kf/mL*dlo^2;ch=10*kf/mL*dhi^2;
cl=max(0,cl-128*eps(max(1,cl)));ch=ch+128*eps(max(1,ch));
assert(cl<=ch,'CBFD2TCable:AlignmentInterval');cm=cl+(ch-cl)/2;cd=max(cm-cl,ch-cm);
M5c=M5c+128*eps(max(1,M5c));M5r=M5r+128*eps(max(1,M5r));M5n=M5n+128*eps(max(1,M5n));
Crr=Crr+128*eps(max(1,Crr));cd=cd+128*eps(max(1,cd));
% E5 >= -M5c-M5r*|r|-M5n*|nu|-Crr*r^2-cm*r*nu-cd*|r*nu|.
% For Psi(H)=lambda*E(H)+Eprime(H), the nonnegative kernel is
% K(s)=lambda*(H-s)^4/24+(H-s)^3/6. Its moments integrate (s/H)^j.
ell=c.reserve;lam=c.lambda;assert(ell>0,'CBFD2TCable:TerminalTimeConstant');
psiTarget=exp(-H/ell)*psi0;
k0=lam*H^5/120+H^4/24;
k1=lam*H^5/720+H^4/120;
k2=lam*H^5/2520+H^4/360;
g3=lam*H^3/6+H^2/2;
g4=lam*H^4/24+H^3/6;
% Exact signed products and absolute-value bounds.
reserveP=lam*(E+H*E1+H^2/2*E2+H^3/6*E3+H^4/24*E40)+(E1+H*E2+H^2/2*E3+H^3/6*E40)-psiTarget-k0*M5c-(k0-k1)*M5r*r0-k0*Crr*Td^2;
reserveA=g3*EA+g4*E4A-[2*H*k1*Crr*Td+cm*k0*Td,0,0];
reserveNu=k0*M5n+cd*k0*r0;reserveRate=k1*M5r;reserveQuad=Crr*H^2*k2+(cm+cd)*H*k1;
% This convex scalar penalty is upper bounded by a full-domain secant
% envelope. All segments are imposed simultaneously, no local trust region.
[termA,termB]=terminal_secant_rows(reserveP,reserveA,reserveNu,reserveRate,reserveQuad,Td,H,a.lo(1),a.hi(1),a.wn(1));
assert(all(isfinite([E40,E4A,M5c,M5r,M5n,Crr,cm,cd,reserveP,reserveA,reserveNu,reserveRate,reserveQuad]))&&all([M5c,M5r,M5n,Crr,cm,cd,reserveNu,reserveRate,reserveQuad]>=0),'CBFD2TCable:TerminalBound');
assert(all(rr>=0)&&all(rrt>=0),'CBFD2TCable:RemainderSigns');
% abs(nu) and abs(Td+H*nu): exact simultaneous sign expansion. A sign
% can be removed only when its argument has that sign throughout box.
sn=[-1,1];if a.lo(1)>=0,sn=1;elseif a.hi(1)<=0,sn=-1;end
sr=[-1,1];if Td+H*a.lo(1)>64*eps(max([1,abs(Td),abs(H*a.lo(1))])),sr=1;elseif Td+H*a.hi(1)<-64*eps(max([1,abs(Td),abs(H*a.hi(1))])),sr=-1;end
AA=zeros(numel(bb0)*numel(sn)*numel(sr),3);bb=zeros(size(AA,1),1);ix=0;
for signNu=sn,for signRate=sr,idx=ix+(1:numel(bb0));AA(idx,:)=AA0-(signNu*rr+signRate*H*rrt)*[1,0,0];bb(idx)=bb0-signRate*Td*rrt;ix=ix+numel(bb0);end,end
% Interval rows use gamma/EA; terminal rows have their own common direction.
np=numel(bb);gamma=repmat(gamma,numel(sn)*numel(sr),1);
AA=[AA;termA];bb=[bb;termB];gamma=[gamma;zeros(size(termB))];
psiMask=(1:numel(bb))'<=np;
bb=bb-128*eps(max(1,abs(bb)));
L=struct('B0',E,'b',bb,'A',AA,'p',p,'pa',pa,'pr',pr,'prate',prate,'M4',M4,'M0',M0,'Mr',Mr,'Mnu',Mnu,'Cn',Cn,'Dmax',D,'D1max',D1,'CnLo',clo,'CnHi',chi,'E1',E1,'E2',E2,'E3',E3,'EA',EA,'psi0',psi0,'gamma',gamma,'psiMask',psiMask,'reserveP',reserveP,'reserveA',reserveA,'reserveNu',reserveNu,'reserveRate',reserveRate,'reserve0',psi0-psiTarget,'psiTarget',psiTarget,'E40',E40,'E4A',E4A,'M5c',M5c,'M5r',M5r,'M5n',M5n,'M5rr',Crr,'M5rnMid',cm,'M5rnRad',cd,'reserveQuad',reserveQuad);
assert(all(isfinite([bb;AA(:);M4;psi0;M0;Mr;Mnu])),'CBFD2TCable:CableBound');
end

function z=cross3(x,y)
% Both operands are known 3x1 vectors. Identical component formula.
z=[x(2)*y(3)-x(3)*y(2);x(3)*y(1)-x(1)*y(3);x(1)*y(2)-x(2)*y(1)];
end

function [A,b]=terminal_secant_rows(p,ra,cn,cr,c2,Td,H,lo,hi,nom)
% phi(nu)=cn*|nu|+cr*|Td+H*nu|+c2*nu^2 is convex. On each segment,
% the quadratic secant is (x+y)*nu-x*y. The absolute values are affine
% between their knots. The maximum of all segment affine upper bounds
% dominates phi on the WHOLE physical interval (not a restricted search).
assert(H>0&&lo<=hi&&all([cn,cr,c2]>=0)&&all(isfinite([p,ra,cn,cr,c2,Td,H,lo,hi,nom])),'CBFD2TCable:TerminalInput');
N=max(abs([lo,hi]));knots=unique(min(hi,max(lo,[lo;hi;0;-Td/H;N*[-.5;-.1;-.01;.01;.1;.5];nom])));
if numel(knots)==1
 A=ra;b=p-cn*abs(lo)-cr*abs(Td+H*lo)-c2*lo^2;return;
end
x=knots(1:end-1);z=knots(2:end);mid=x+(z-x)/2;
sn=sign(mid);sr=sign(Td+H*mid);rx=Td+H*x;rz=Td+H*z;
sl=cn*sn+cr*H*sr+c2*(x+z);
% Protect the absolute-value segments even when a floating-point knot
% is infinitesimally off a sign change: convex gap max at endpoints.
gapN=max(0,max(abs(x)-sn.*x,abs(z)-sn.*z));
gapR=max(0,max(abs(rx)-sr.*rx,abs(rz)-sr.*rz));
inter=cr*sr*Td-c2*x.*z+cn*gapN+cr*gapR;
mag=abs(p)+sum(abs(ra))*max(1,N)+cn*N+cr*(abs(Td)+H*N)+c2*N^2;
inter=inter+512*eps(max(1,mag));
A=ra-sl*[1,0,0];b=p-inter;
assert(all(isfinite([A(:);b])),'CBFD2TCable:TerminalRows');
end

function C=bernstein_one_interval()
% b_i = sum_{j=0}^i p_j * choose(i,j)/choose(5,j), i=1,...,5.
% Exactly the N=1 power-to-Bernstein transform, no time subdivision.
persistent M
if isempty(M)
 M=zeros(5,6);
 for i=1:5
  for j=0:i,M(i,j+1)=nchoosek(i,j)/nchoosek(5,j);end
 end
end
C=M;
end

function [O,Od,Odd]=body_norm_bounds(a)
J=a.P.J;om=a.y(5:7);tm=[max(abs([a.lo(2:3),a.hi(2:3)]),[],2);abs(a.tz)];g=(J([2 3 1])-J([3 1 2]))./J;
O=(sqrt(sum(J.*om.^2))+a.H*sqrt(sum(tm.^2./J)))/sqrt(min(J));Od=norm(tm./J)+norm(g)*O^2/2;Odd=2*norm(g)*O*Od;
end

function [l,h,dl,dh]=thrust_hold_bounds(T,Td,H,ul,uh)
% For s>=0, T(s,u) monotonically increases with u. Exact real-arithmetic
% extrema of two endpoint quadratics, including the stationary time.
vl=[T,T+H*Td+.5*H^2*ul];vh=[T,T+H*Td+.5*H^2*uh];
if ul~=0,s=-Td/ul;if s>0&&s<H,vl(end+1)=T+s*Td+.5*s^2*ul;end,end
if uh~=0,s=-Td/uh;if s>0&&s<H,vh(end+1)=T+s*Td+.5*s^2*uh;end,end
p=64*eps(max([1,abs(T),abs(H*Td),abs(H^2*ul),abs(H^2*uh)]));
l=min(vl)-p;h=max(vh)+p;pd=64*eps(max([1,abs(Td),abs(H*ul),abs(H*uh)]));
dl=min(Td,Td+H*ul)-pd;dh=max(Td,Td+H*uh)+pd;
end

function R=rotation_matrix(Q)
 a=Q(1);b=Q(2);c=Q(3);d=Q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
end



% Archived production source: CBF_REAL_ANGLE_SD
function varargout=CBF_REAL_ANGLE_SD(action,varargin)
% ID3 shared input decision: existing body BQ/FQ + one-interval cable
% Bernstein/terminal rows + unchanged original non-angle inequalities.
% No retry, no local box, at most one optimizer call. The original body
% point certificate is retained for an already optimal base candidate.
assert(strcmp(char(action),'solve'),'CBF_REAL_ANGLE_SD:Action');
r=varargin{1};a=varargin{2};c=CBF_REAL_D2T_ANGLE_ROWS('config');
assert(isfield(r,'cableAngleMethod')&&strcmp(r.cableAngleMethod,'BERNSTEIN_HOLD_TERMINAL'),'CBF_REAL_ANGLE_SD:Regenerate');
persistent opt
if isempty(opt),opt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-12,'OptimalityTolerance',1e-10);end
[w,ok,qp,nom,res,d]=decide(r,a,c,opt);
varargout={w,ok,qp,nom,res,d};
end

function [w,ok,qp,nom,res,d]=decide(r,a,c,opt)
tm=tic;qp=0;w=nan(3,1);ok=false;nom=false;res=NaN;
d=struct('status','INITIAL_ANGLE_SET','ms',0,'iter',0,'v',nan(1,6),'fastPoint',false,'boundCalls',0,'intervalCalls',0,'angleInitialOK',false,'cableRows',0,'cableRowsKept',0,'cablePsiLB',NaN,'cableTerminalLB',NaN,'cableELB',NaN,'pruneMs',0,'solverFlag',NaN);
j=find(strcmp(r.names,'BODY_TILT'));k=find(strcmp(r.names,'CABLE_TILT'));assert(numel(j)<=1&&numel(k)<=1,'CBF_REAL_ANGLE_SD:AngleCount');
L=r.cableHold;nc=0;
if ~isempty(k),assert(isstruct(L)&&L.logRow>=1,'CBF_REAL_ANGLE_SD:CableRows');nc=numel(L.b);d.cableRows=nc;d.cableRowsKept=nc;end
if (~isempty(j)&&r.stages{j}(1)<0)||(~isempty(k)&&(L.B0<0||L.psi0<0))
 d.ms=1000*toc(tm);return;
end
d.angleInitialOK=true;S=a.S(:);lo=a.lo./S;hi=a.hi./S;z0=a.wn./S;wb=min(a.hi,max(a.lo,a.wn));zb=wb./S;
% Non-cable rows keep original scaling and residual semantics. Cable rows
% use exactly the physical-box scaling and padding of the verified test.
keepBase=true(numel(r.b),1);keepBase(k)=false;R=r.A(keepBase,:);B=r.b(keepBase);jbase=[];if ~isempty(j),jbase=find(find(keepBase)==j,1);end
sr=max([abs(B),max(abs(R.*S.'),[],2),1e-12*ones(size(B))],[],2);
A=(R.*S.')./sr;b=B./sr;
if nc>0,A=[(L.A.*S.')./L.scale;A];b=[(L.b-L.pad)./L.scale;b];end
% Fast path: exact box projection is optimal if all rows pass. Retain
% original exact KKT one/two-row candidate shortcut, not a second QP.
if all(A*zb+b>=0),wp=wb;ord=1;
else
 [zp,ord]=project122(A,b,lo,hi,z0,a.W);
 if ord>0,wp=min(a.hi,max(a.lo,S.*zp));else,wp=nan(3,1);end
end
if ord>0&&all(A*(wp./S)+b>=-1e-10)&&candidate_ok(wp,r,a,L)
 if isempty(j),yes=true;val=NaN;sl=NaN;else,[yes,val,sl]=body_point(r,a,c,wp,j);end
 if yes
  w=wp;ok=true;d.fastPoint=true;d.status='CERT_BASE_OPTIMUM';d.v(2)=val;d.v(4)=sl;
 end
end
if ~ok
 % Original body hold rows, with the same interval formula, over the
 % FULL physical input box. Former coupled local search is removed.
 H=a.H;C=a.lo+(a.hi-a.lo)/2;D=max(C-a.lo,a.hi-C);bodyA=zeros(0,3);bodyB=zeros(0,1);bodySc=zeros(0,1);
 if ~isempty(j)
  LL=body_interval(a,c,C,D);d.boundCalls=1;d.intervalCalls=1;ix=D>0;
  for m=1:size(LL,3)
   slope=zeros(1,3);slope(ix)=LL(1,find(ix)+1,m)./D(ix).';
   ar=r.A(j,:)+H*slope;br=r.b(j)+H*(LL(1,1,m)-slope*C);
   se=max([abs(br),abs(ar.*S.'),1e-12]);bodyA(end+1,:)=ar;bodyB(end+1,1)=br;bodySc(end+1,1)=se; %#ok<AGROW>
  end
  b(nc+jbase)=b(nc+jbase)-5e-8;
  A=[A;(bodyA.*S.')./bodySc];b=[b;(bodyB-5e-8*bodySc)./bodySc];
 end
 const=all(A==0,2);
 if any(b(const)<0)||any(b+sum(max(A.*lo.',A.*hi.'),2)<-1e-10)
  d.status='ROW_BOX_INFEASIBLE';d.ms=1000*toc(tm);return;
 end
 use=~const;
 if nc>0
  pt=tic;[use,~]=prune_cable_rows(A,b,L.gamma,L.scale,nc,const,L.psiMask,lo,hi);d.pruneMs=1000*toc(pt);d.cableRowsKept=nnz(use(1:nc));
 end
 % One centered, scaled QP. Its objective equals the original weighted
 % squared distance to the unchanged nominal input up to constant/scale.
 if all(A*zb+b>=0),z=zb;flag=1;else
  tt=tic;d.iter=1;[z,flag]=centered_qp(A(use,:),b(use),lo,hi,z0,a.W,zb,opt);qp=1000*toc(tt);
 end
 d.solverFlag=flag;
 if numel(z)~=3||any(~isfinite(z)),d.status='QP_NO_FINITE_CANDIDATE';d.ms=1000*toc(tm)-qp;return;end
 ww=S.*z;clip=min(a.hi,max(a.lo,ww));
 if max(abs((clip-ww)./S))>1e-8,d.status='BOX_NUMERIC_REJECT';d.ms=1000*toc(tm)-qp;return;end
 if ~candidate_ok(clip,r,a,L),d.status='FINAL_REJECT';d.ms=1000*toc(tm)-qp;return;end
 if ~isempty(j)
  % Recheck the original normalized-coordinate body proof as well as the
  % converted affine rows (round-off protection for the coordinate change).
  xi=zeros(3,1);ix=D>0;xi(ix)=(clip(ix)-C(ix))./D(ix);
  f=r.b(j)+r.A(j,:)*clip;
  slopeMin=min(reshape(LL(1,1,:),[],1)+reshape(LL(1,2:4,:),3,[]).'*xi);
  v=min([f;f+H*slopeMin;bodyB+bodyA*clip]);
  if any(abs(xi)>1)||any(clip(~ix)~=C(~ix))||~isfinite(v)||v<0
   d.status='BODY_HOLD_REJECT';d.ms=1000*toc(tm)-qp;return;
  end
  d.v(2)=v;d.v(4)=slopeMin;
 end
 % All rows are checked after pruning and clipping. A nonoptimal feasible
 % candidate is recorded explicitly; no retry or alternate input.
 w=clip;ok=true;d.status='CERT_QP';if flag<=0,d.status='CERT_FEASIBLE_NONOPTIMAL';end
end
if ok
 if nc>0
  rr=L.b+L.A*w;d.cablePsiLB=min([L.psi0;rr(L.psiMask)]);d.cableTerminalLB=min(rr(~L.psiMask));
  d.cableELB=L.B0*exp(-8*a.H);d.v(1)=d.cablePsiLB;
 end
 res=inf;if ~isempty(B),res=min((B+R*w)./sr);end
 if nc>0,res=min(res,min((L.b+L.A*w-L.pad)./L.scale));end
 nom=all(r.lower>=-1e-10)&&isequal(w,a.wn); % exact raw nominal preservation
 d.v(5)=a.hi(1)-a.lo(1);vv=d.v(1:2);vv=vv(isfinite(vv));if ~isempty(vv),d.v(6)=min(vv);end
end
d.ms=max(0,1000*toc(tm)-qp);
end

function ok=candidate_ok(w,r,a,L)
ok=all(isfinite(w))&&all(w>=a.lo&w<=a.hi);if ~ok,return;end
sc=max([abs(r.b),max(abs(r.A.*a.S.'),[],2),1e-12*ones(size(r.b))],[],2);
rr=r.b+r.A*w;ok=all(rr>=-1e-8*sc)&&all(rr>=-1e-7);
if ok&&~isempty(L),ok=all(L.b+L.A*w>=5e-8*L.scale);end
end

function [ok,val,sl]=body_point(r,a,c,w,j)
% Original SIGNED_ONEPASS body point proof, independent of cable dynamics.
y=a.y;P=a.P;H=a.H;J=P.J;om0=y(5:7);tau=[w(2:3);a.tz];
O=(sqrt(sum(J.*om0.^2))+H*sqrt(sum(tau.^2./J)))/sqrt(min(J));
O=O+128*eps(max(1,O));g=([J(2)-J(3);J(3)-J(1);J(1)-J(2)])./J;
Od=norm(tau./J)+norm(g)*O^2/2;Od=Od+128*eps(max(1,Od));
Odd=2*norm(g)*O*Od;Ot=min(O,norm(om0(1:2))+H*Od);
B1=Ot;B2=O*Ot+Od;
MQ=B2+2*c.cQ*(Od^2+Ot*Odd)+c.kQ*(B1+2*c.cQ*Ot*Od);
M=MQ+256*eps(max(1,MQ));
if all(om0(1:2)==0)&&all(w(2:3)==0),M=0;end
f=r.b(j)+r.A(j,:)*w;sl=-M;val=min(f,f+H*sl);
sc=max([abs(r.b(j)),max(abs(r.A(j,:).*a.S.'),[],2),1e-12]);margin=5e-8*sc;
if M==0,margin=0;end
if val<margin
 L=bodytaylor123(a,c,w,zeros(3,1));st=min(reshape(L(1,1,:),[],1));v=min(f,f+H*st);
 if v>val,val=v;sl=st;end
end
ok=isfinite(val)&&val>=margin&&all(w>=a.lo&w<=a.hi);
end

function L=body_interval(a,c,C,D)
% Body-only algebra of existing slopelower121 with guard=27.
% Full physical box; no artificial exploration radius. Angular tube and
% FQdot formula unchanged. One enclosure contraction, NOT a time step.
P=a.P;H=a.H;y=a.y;J=iv121(P.J);ji=recip121(J);gyro=mul121(ji,sub121(J([2 3 1],:,:),J([3 1 2],:,:)));
ta=[abs(C(2:3))+D(2:3);abs(a.tz)];
O=(sqrt(sum(P.J.*y(5:7).^2))+H*sqrt(sum(ta.^2./P.J)))/sqrt(min(P.J));
O=O+64*eps(max(1,O));
R0=rot119(y(1:4));om0=y(5:7);si=range121(0,H);
U=aff121(C,D);tau=cat(1,U(2:3,:,:),affconst121(iv121(a.tz)));ur=rangeaff121(U);
 odmax=ta./P.J+abs([P.J(3)-P.J(2);P.J(1)-P.J(3);P.J(2)-P.J(1)])./P.J*O^2/2;odmax=odmax+64*eps(max(1,odmax));
 om=inter121(add121(iv121(om0),mul121(si,range121(-odmax,odmax))),range121(-O*ones(3,1),O*ones(3,1)));
 % Enclose initial floating point rotation (mathematical exact unit state assumed).
 R0i=range121(R0(:)-16*eps,R0(:)+16*eps);Rspan=H*O*ones(9,1);
 R=inter121(add121(R0i,range121(-Rspan,Rspan)),range121(-ones(9,1),ones(9,1)));
  od=gyro121(om,urTau121(ur,a.tz),ji,gyro);
  rd=cat(1,mat121(R,cross121(om,iv121([1;0;0]))),mat121(R,cross121(om,iv121([0;1;0]))),mat121(R,cross121(om,iv121([0;0;1]))));
  om=inter121(om,add121(iv121(om0),mul121(si,od)));R=inter121(R,add121(R0i,mul121(si,rd)));
 e3=iv121([0;0;1]);od=gyro121(om,tau,ji,gyro);
 odd=mul121(gyro,add121(mul121(od([2 3 1],:,:),om([3 1 2],:,:)),mul121(om([2 3 1],:,:),od([3 1 2],:,:))));
 t1=cross121(om,e3);t2=add121(cross121(om,t1),cross121(od,e3));
 bd=mat121(R,t1);bdd=mat121(R,t2);
 cq2=iv121(2*c.cQ);omxy=om(1:2,:,:);odxy=od(1:2,:,:);
 BQd=sub121(bd(3,:,:),mul121(cq2,dot121(omxy,odxy)));
 nq=negsq121(odxy);
 BQdd=add121(sub121(bdd(3,:,:),mul121(cq2,dot121(omxy,odd(1:2,:,:)))),mul121(cq2,nq));
 FQd=add121(BQdd,mul121(iv121(c.kQ),BQd));
 if any(D>0),L=signrows121(FQd);else,L=robust121(FQd);end
 assert(all(isfinite(L(:))),'CBF_REAL_ANGLE_SD:BoundNonfinite');
end

function L=bodytaylor123(a,c,C,D)
% For ALL held inputs w=C+D.*xi, |xi|<=1, construct an affine-envelope
% lower bound on Fdot(0) - H*M2/2, M2>=sup |Fddot| on the entire hold.
% F(s)>=F(0)+s*(Fdot(0)-H*M2/2) by the Taylor integral remainder.
% NOT a pointwise bound on Fdot(s). No state integration.
y=a.y;J=a.P.J;H=a.H;o=y(5:7);R=rot119(y(1:4));ez=[0;0;1];
t=[C(2:3);a.tz];tm=abs(t)+[D(2:3);0];
g=(J([2 3 1])-J([3 1 2]))./J;
if all(o(1:2)==0)&&all(tm(1:2)==0),L=zeros(1,4,8);return;end
O=(sqrt(sum(J.*o.^2))+H*sqrt(sum(tm.^2./J)))/sqrt(min(J));O=O+128*eps(max(1,O));
Od=norm(tm./J)+norm(g)*O^2/2;Od=Od+128*eps(max(1,Od));
Odd=2*norm(g)*O*Od;Ot=min(O,norm(o(1:2))+H*Od);Ot=Ot+128*eps(max(1,Ot));
Oddd=2*norm(g)*(O*Odd+Od^2);
B1=Ot;B2=O*Ot+Od;B3=O*B2+2*Od*Ot+O*Od+Odd;
M2=B3+2*c.cQ*(3*Od*Odd+Ot*Oddd)+c.kQ*(B2+2*c.cQ*(Od^2+Ot*Odd));
M2=M2+512*eps(max(1,M2));
% Initial angular acceleration affine in xi. Initial angular jerk also
% affine, because omega is fixed and torque held. Only square term is odxy.
od=t./J+g.*o([2 3 1]).*o([3 1 2]);K=zeros(3,3);K(1,2)=D(2)/J(1);K(2,3)=D(3)/J(2);
odd=g.*(od([2 3 1]).*o([3 1 2])+o([2 3 1]).*od([3 1 2]));
Kodd=g.*(K([2 3 1],:).*o([3 1 2])+o([2 3 1]).*K([3 1 2],:));
bd=R*cross(o,ez);bdd=R*(cross(o,cross(o,ez))+cross(od,ez));
Kb=R*[K(2,:);-K(1,:);zeros(1,3)];
cq2=2*c.cQ;
f0=bdd(3)-cq2*(dot(od(1:2),od(1:2))+dot(o(1:2),odd(1:2)))+c.kQ*(bd(3)-cq2*dot(o(1:2),od(1:2)));
lin=Kb(3,:)-cq2*(2*od(1:2).'*K(1:2,:)+o(1:2).'*Kodd(1:2,:)+c.kQ*o(1:2).'*K(1:2,:));
% K has orthogonal columns: negative squares bounded by -q_j*abs(xi_j).
pen=cq2*sum(K(1:2,:).^2,1);b=f0-H*M2/2;
% Padding for practical floating evaluation; not formal directed rounding.
pad=512*eps(max([1,abs(b),abs(f0),sum(abs(lin)),sum(pen),M2]));b=b-pad;
persistent signs;if isempty(signs),signs=2*(dec2bin(0:7,3)-'0')-1;end
L=zeros(1,4,8);for k=1:8,L(1,:,k)=[b,lin+signs(k,:).*pen];end
end

function R=rot119(Q)
 a=Q(1);b=Q(2);c=Q(3);d=Q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
end

function [z,ord]=project122(A,b,lo,hi,z0,W)
% Exact real-arithmetic KKT candidate for weighted Euclidean projection.
% Box faces included as halfspaces. A,b already row-scaled. No optimizer
% call. At most four two-row candidates; return failure for normal QP.
z=nan(3,1);ord=0;W=W(:);sw=sqrt(W);zb=min(hi,max(lo,z0));
if all(A*zb+b>=-1e-10),z=zb;ord=1;return;end
G=[A;eye(3);-eye(3)];d=[b;-lo;hi];
G=G./sw.';d=d+[A;eye(3);-eye(3)]*z0;
n=sqrt(sum(G.^2,2));valid=n>0;
if any(~valid&d< -1e-10),return;end
G=G(valid,:)./n(valid);d=d(valid)./n(valid);
[v,j]=max(-d);if isempty(v)||v<=0,return;end
p=v*G(j,:).';[yes,zz]=projectcheck122(p,z0,sw,A,b,lo,hi);
if yes,z=zz;ord=2;return;end
% Any pair with positive multipliers and feasible full solution satisfies KKT.
viol=-(G*p+d);viol(j)=-inf;[~,ix]=sort(viol,'descend');
for k=1:min(4,numel(ix))
 i=ix(k);if viol(i)<=0,break;end
 B=G([j,i],:);Gram=B*B.';if rcond(Gram)<1e-12,continue;end
 lam=Gram\(-d([j,i]));if any(lam<0),continue;end
 p=B.'*lam;[yes,zz]=projectcheck122(p,z0,sw,A,b,lo,hi);
 if yes,z=zz;ord=3;return;end
end
end

function [yes,z]=projectcheck122(p,z0,sw,A,b,lo,hi)
z=z0+p./sw;tol=32*eps(max(1,max(abs([lo;hi;z]))));
yes=all(isfinite(z))&&all(z>=lo-tol&z<=hi+tol);
if yes,z=min(hi,max(lo,z));yes=all(A*z+b>=-1e-10);end
end

function r=urTau121(u,tz),r=cat(1,u(2:3,:,:),iv121(tz));end

function a=iv121(x),x=x(:);a=cat(3,x,x);end

function a=range121(l,h),a=out121(l(:),h(:));end

function a=out121(l,h)
 % Same binary64 outward padding as REV120. Hot operations checked at
 % tube intersection and final rows; not a directed-rounding proof.
 a=cat(3,l-eps(max(abs(l),realmin)),h+eps(max(abs(h),realmin)));
end

function a=aff121(C,D),x=[C(:),diag(D(:))];a=cat(3,x,x);end

function a=affconst121(a),a=cat(2,a,zeros(size(a,1),3,2));end

function a=expand121(a,b),if size(a,2)==1&&size(b,2)==4,a=affconst121(a);end,end

function c=add121(a,b)
 a=expand121(a,b);b=expand121(b,a);c=out121(a(:,:,1)+b(:,:,1),a(:,:,2)+b(:,:,2));
end

function b=neg121(a),b=-a(:,:,[2,1]);end

function c=sub121(a,b),c=add121(a,neg121(b));end

function c=mul121(a,b)
 assert(size(a,2)==1||size(b,2)==1,'CBF_REAL_ANGLE_SD:NonAffineProduct');
 p=a(:,:,1).*b(:,:,1);q=a(:,:,1).*b(:,:,2);r=a(:,:,2).*b(:,:,1);t=a(:,:,2).*b(:,:,2);
 c=out121(min(min(p,q),min(r,t)),max(max(p,q),max(r,t)));
end

function b=recip121(a),assert(all(a(:)>0));b=out121(1./a(:,:,2),1./a(:,:,1));end

function c=inter121(a,b)
 l=max(a(:,:,1),b(:,:,1));h=min(a(:,:,2),b(:,:,2));assert(all(l(:)<=h(:)),'CBF_REAL_ANGLE_SD:EmptyTube');c=cat(3,l,h);
end

function c=cross121(a,b)
 p=mul121(a([2 3 1 3 1 2],:,:),b([3 1 2 2 3 1],:,:));c=sub121(p(1:3,:,:),p(4:6,:,:));
end

function s=sum121(a)
 % Only one, two or three vector components; preserve outward rounding.
 s=a(1,:,:);for i=2:size(a,1),s=add121(s,a(i,:,:));end
end

function c=dot121(a,b),c=sum121(mul121(a,b));end

function c=mat121(R,v)
 p=mul121(R,v([1 1 1 2 2 2 3 3 3],:,:));c=add121(p(1:3,:,:),add121(p(4:6,:,:),p(7:9,:,:)));
end

function b=rangeaff121(a)
 a=affconstif121(a);r=iv121(zeros(size(a,1),1));for j=2:4,r=add121(r,range121(zeros(size(a,1),1),max(abs(a(:,j,1)),abs(a(:,j,2)))));end
 b=add121(a(:,1,:),cat(3,-r(:,:,2),r(:,:,2)));
end

function a=affconstif121(a),if size(a,2)==1,a=affconst121(a);end,end

function b=negsq121(a)
 % For every component l<=a(z)<=h: -a^2 >= -(l+h)*a+lh.
 r=rangeaff121(a);l=iv121(r(:,:,1));h=iv121(r(:,:,2));b=sum121(sub121(mul121(l,h),mul121(add121(l,h),a)));
end

function v=robust121(a)
 % For affine interval coefficients, pick slope midpoint and subtract
 % each coefficient radius, valid for all normalized input coordinates.
 a=affconstif121(a);lo=a(1,2:4,1);hi=a(1,2:4,2);m=lo+(hi-lo)/2;
 rad=max(m-lo,hi-m);b=a(1,1,1);for j=1:3,b=b-rad(j);b=b-eps(max(abs(b),realmin));end
 v=[b,m];
end

function L=signrows121(a)
 % Exact lower envelope of uncertain affine coefficients on [-1,1]^3.
 % For every z, min of all 8 corner slopes is a valid lower bound.
 a=affconstif121(a);l=a(1,2:4,1);h=a(1,2:4,2);
 persistent bits;if isempty(bits),bits=dec2bin(0:7,3)-'0';end
 L=zeros(1,4,8);for j=1:8,L(1,:,j)=[a(1,1,1),l.*(1-bits(j,:))+h.*bits(j,:)];end
end

function od=gyro121(om,tau,ji,g)
 % Euler equations with moment differences factored BEFORE interval evaluation.
 od=add121(mul121(ji,tau),mul121(g,mul121(om([2 3 1],:,:),om([3 1 2],:,:))));
end

function [keep,minWitness]=prune_cable_rows(A,b,gamma,sc,nc,const,psiMask,lo,hi)
% All operations use the actual normalized and padded QP rows.
% An always-positive cable row is implied by the physical box alone.
keep=~const;minWitness=NaN;ii=(1:nc).';
mag=abs(b(ii))+sum(abs(A(ii,:)).*max(abs(lo),abs(hi)).',2);
mn=b(ii)+sum(min(A(ii,:).*lo.',A(ii,:).*hi.'),2);
guard=4096*eps(max(1,mag));drop=~const(ii)&isfinite(mn)&mn>guard;
keep(ii(drop))=false;if any(drop),minWitness=min(mn(drop)-guard(drop));end
% Separately prune Psi rows and terminal rows using the same existing
% convex-combination witness. No cross-group dominance assumption.
for group=1:2
 if group==1,jj=find(psiMask & keep(ii) & gamma>0);g=gamma(jj)./sc(jj);
 else,jj=find(~psiMask & keep(ii));g=1./sc(jj);end
 if numel(jj)<2,continue;end
 [kk,m]=prune_affine_envelope(A(jj,:),b(jj),g,numel(jj),false(numel(jj),1),lo,hi);
 keep(jj(~kk))=false;
 if isfinite(m),if isnan(minWitness),minWitness=m;else,minWitness=min(minWitness,m);end,end
end
end

function [keep,minWitness]=prune_affine_envelope(A,b,g,nc,const,lo,hi)
% A*z+b >= 0 are the actual padded, normalized QP rows.
% Positive gamma permits division by g=gamma/scale. Every deletion is
% independently certified by a convex combination of ALWAYS-KEPT rows.
% Hull proposals alone are never a deletion certificate.
keep=~const;minWitness=NaN;ix=find(~const(1:nc)&isfinite(g)&g>0);
if numel(ix)<2,return;end
U=A(ix,:)./g(ix);V=b(ix)./g(ix);
if any(~isfinite([U(:);V])),return;end
sl=-U(:,1)*(hi(1)-lo(1));in=-U(:,1)*lo(1)-V;
if any(~isfinite([sl;in])),return;end
% Increasing slopes, max intercept first for exact duplicate slopes.
[~,ord]=sortrows([sl,-in],[1,2]);so=sl(ord);ord=ord([true;diff(so)>0]);
% Upper hull on the entire real line (outside-box lines can remain).
h=zeros(numel(ord),1);start=zeros(numel(ord),1);n=0;
for jj=1:numel(ord)
 i=ord(jj);x=-inf;
 while n>0
  j=h(n);x=(in(j)-in(i))/(sl(i)-sl(j));
  if ~isfinite(x),return;end
  if x>start(n),break;end
  n=n-1;
 end
 if n==0,x=-inf;end;n=n+1;h(n)=i;start(n)=x;
end
h=h(1:n);start=start(1:n);finish=[start(2:end);inf];
% Keep lines active on [0,1]. Guard boundary roundoff by retaining ties.
h=h(start<=1+1e-10 & finish>=-1e-10);if isempty(h),return;end
candidate=setdiff((1:numel(ix)).',h,'stable');if isempty(candidate),return;end
% Interpolate neighboring retained slopes; at edges use nearest single row.
sh=sl(h);k=sum(sl(candidate)>=sh.',2);l=h(max(1,min(numel(h),k)));r=h(max(1,min(numel(h),k+1)));
t=zeros(size(candidate));nz=r~=l;t(nz)=(sl(candidate(nz))-sl(l(nz)))./(sl(r(nz))-sl(l(nz)));t=max(0,min(1,t));
% Actual scaled 3D row arithmetic, NOT the assumed common torque direction.
% d(z) = row_i(z) - [(1-t)row_l(z)+t row_r(z)].
% If min_box d(z)>0, kept rows imply row_i on the full box.
left=(1-t).*U(l,:);right=t.*U(r,:);bl=(1-t).*V(l);br=t.*V(r);
dA=U(candidate,:)-left-right;db=V(candidate)-bl-br;
mag=abs(V(candidate))+abs(bl)+abs(br)+sum((abs(U(candidate,:))+abs(left)+abs(right)).*max(abs(lo),abs(hi)).',2);
margin=db+sum(min(dA.*lo.',dA.*hi.'),2);guard=4096*eps(max(1,mag));
ok=isfinite(margin)&isfinite(guard)&margin>guard;
keep(ix(candidate(ok)))=false;if any(ok),minWitness=min(margin(ok)-guard(ok));end
end

function [z,flag]=centered_qp(A,b,lo,hi,z0,W,anchor,opt)
% z=anchor+D.*x, anchor is the physical box projection. Bijective on box,
% including fixed coordinates via D=1 and xlo=xhi=0. Original objective
% is exactly reproduced up to an additive constant and positive scale.
D=max(anchor-lo,hi-anchor);D(D==0)=1;
xl=(lo-anchor)./D;xh=(hi-anchor)./D;
C=A.*D.';d=b+A*anchor;
rs=max([sum(abs(C),2),abs(d),realmin*ones(size(d))],[],2);
C=C./rs;d=d./rs;
q=W.*D.^2;f=W.*D.*(anchor-z0);os=max([q;abs(f);realmin]);
[x,~,flag]=quadprog(diag(q/os),f/os,-C,d,[],[],xl,xh,[],opt);
if numel(x)~=numel(anchor)||any(~isfinite(x)),z=nan(size(anchor));else,z=anchor+D.*x;end
end



% Archived production source: CBF_REAL_D2T_JET_SOURCE
function jet = CBF_REAL_D2T_JET(x,T,dT,ddT,tau,P)
% Twenty-one-state thrust-dynamic-extension time Taylor jet through order 4.
% State y=[x(19);T;dT], controls v=[ddT;tauX;tauY], tauZ fixed.
% Assumes ddT and all torques CONSTANT through the local continuous interval:
% T(s)=T+dT*s+0.5*ddT*s^2. This is NOT the original thrust ZOH plant.
% 19-state physical equations match CBF_COMMON_MODEL (same quaternion order).
validateattributes(x,{'double'},{'vector','numel',19,'finite','real'});
validateattributes(T,{'double'},{'scalar','finite','real'});
validateattributes(dT,{'double'},{'scalar','finite','real'});
validateattributes(ddT,{'double'},{'scalar','finite','real'});
validateattributes(tau,{'double'},{'vector','numel',3,'finite','real'});
validateattributes(P.m,{'numeric'},{'scalar','positive','finite'});
validateattributes(P.mL,{'numeric'},{'scalar','nonnegative','finite'});
validateattributes(P.cableL,{'numeric'},{'scalar','positive','finite'});
validateattributes(P.gravity,{'numeric'},{'scalar','finite'});
validateattributes(P.J,{'numeric'},{'vector','numel',3,'positive','finite'});
x=x(:);tau=tau(:);
if max(abs([norm(x(1:4))-1;norm(x(14:16))-1]))>1e-5
    error('CBFD2T:UnitState','q and cable direction must be unit.');
end
N=4;X=zeros(19,N+1);X(:,1)=x;
Tc=[T,dT,0.5*ddT,0,0]; % ordinary Taylor coefficients, not derivatives
for k=0:N-1
    X(:,k+2)=rhs_taylor(X(:,1:k+1),Tc,tau,P,k)/(k+1);
end
Y=zeros(21,5);Y(1:19,:)=X;Y(20,:)=Tc;Y(21,1:2)=[dT,ddT];
jet=struct('stateTaylor',X,'extendedTaylor',Y, ...
    'thrustTaylor',Tc,'order',N,'extendedStateDimension',21, ...
    'control',[ddT;tau(1:2)],'fixedYawTorque',tau(3), ...
    'thrustIsZOH',false);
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
if k==0,f(5:7)=f(5:7)+tau./J;end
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

