function report=CBF_ID3_FULL_DOMAIN_SD_TEST_REV127(horizontal,ascent,fastflight)
% Read-only same-state test. No generate, no plant/controller changes.
% Optimization Toolbox. Exact names searched recursively in Data.
root=fileparts(mfilename('fullpath'));
if nargin<1||isempty(horizontal),horizontal='fa_Log(27-Nov-2026_16_39_41).mat';end
if nargin<2||isempty(ascent),ascent='fea_Log(27-Nov-2026_16_46_23).mat';end
if nargin<3||isempty(fastflight),fastflight='fajio_Log(27-Nov-2026_18_24_25).mat';end
paths={horizontal,ascent,fastflight};labels={'HORIZONTAL25','ASCENT25','HORIZONTAL5'};
for f=1:3,paths{f}=findlog126(paths{f},root,labels{f});fprintf('[REV127] %s: %s\n',labels{f},paths{f});end
opt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-10);lp=optimoptions('linprog','Display','none');
P=struct('m',.762,'J',[.02237568;.02985236;.0480374],'gravity',9.81,'mL',.14,'cableL',2);c=cfg124();
selftest127();
methods={'OLD_LOCAL','FULL_BASE','FULL_POINT','FULL_BOUND','FULL_MARGIN_POINT','FULL_DISCRETE_ANGLE'};
F={};E={};G={};Q={};NQ={};SD={};RE={};ANG={};SEL={};warmed=false;
for f=1:3
 tmp=load(paths{f},'log');D=tmp.log.Data;clear tmp;L=D.agent(1);R=L.controller.result;N=numel(R);seen={};lastFail=false;lastAudit=-inf;lastUniform=-inf;
 for k=1:N
  try
   cr=at126(R,k);if ~isstruct(cr)||~isfield(cr,'cbf'),continue;end;cb=cr.cbf;
   if ~isstruct(cb)||~isfield(cb,'paperAngleSDMode')||~isfield(cb,'paperInputLower')||isempty(cb.paperInputLower)||double(at126(D.phase,k))~=102,continue;end
   t=double(at126(D.t,k));[r,a,err]=snapshot126(cr,cb,P,c);assert(err<1e-7,'REV127:AngleReplay','Angle row mismatch %.6g',err);
   init=initial126(r);bn=baseOK126(r,a,a.wn);saved=logical(cb.success);H=a.H;
   if ~warmed
    quadprog(eye(3),[-1;0;0],[1,0,0],.5,[],[],[-1;-1;-1],[1;1;1],[],opt);
    for j=1:6,run127(j,r,a,c,opt,lp);end;warmed=true;
   end
   out=cell(1,6);ms=nan(1,6);
   for j=circshift(1:6,[0,mod(k-1,6)]),tick=tic;out{j}=run127(j,r,a,c,opt,lp);ms(j)=1000*toc(tick);end
   old=out{1};sw=[cb.paperNu;cr.input(2);cr.input(3)];de=NaN;if old.ok&&saved,de=norm((old.w-sw)./a.S,inf);end
   match=old.ok==saved&&(~saved||de<=1e-5);common=~bn||~old.ok||norm((old.w-a.wn)./a.S,inf)>1e-8;
   G(end+1,:)={labels{f},k,t,H,err,saved,old.ok,match,de,logical(cb.nominalFeasible),old.nom,init}; %#ok<AGROW>
   for j=1:6
    o=out{j};delta=NaN;cost=NaN;raw=NaN;scaled=NaN;
    if o.ok,delta=norm((o.w-a.wn)./a.S,inf);cost=.5*sum(a.W.*((o.w-a.wn)./a.S).^2);raw=min(r.b+r.A*o.w);scaled=min((r.b+r.A*o.w)./scale126(r,a));if j>1,assert(baseOK126(r,a,o.w),'REV127:Residual');end;end
    cert=o.ok&&j~=2&&init&&all(isfinite(o.v))&&all(o.v>=0);if j>=3&&o.ok,assert(cert,'REV127:FalseCertificate');end
    own=~bn||~o.ok||delta>1e-8;
    F(end+1,:)={labels{f},k,t,H,methods{j},saved,init,bn,common,own,o.ok,cert,cert&&j~=6,o.nom,o.status,ms(j),o.qpMs,o.calls,o.bounds,o.pointCalls,o.v(1),o.v(2),raw,scaled,delta,cost,o.w(1),o.w(2),o.w(3)}; %#ok<AGROW>
   end
   if init&&(~saved||~old.ok)
    rn=r;non=~ismember(r.names,{'BODY_TILT','CABLE_TILT'});rn.A=r.A(non,:);rn.b=r.b(non);[m0,e0]=margin126(rn,a,lp);[m1,e1]=margin126(r,a,lp);m2=NaN;e2=NaN;
    if ~isempty(old.local),aa=a;aa.lo=old.local.lo;aa.hi=old.local.hi;[m2,e2]=margin126(r,aa,lp);end
    Q(end+1,:)={labels{f},k,t,m0,e0,m1,e1,m2,e2,out{2}.ok,out{3}.ok,out{4}.ok,out{5}.ok,out{6}.ok}; %#ok<AGROW>
   end
   % Select deterministic audit states: first observed row, first negative and preceding tick
   % of each stage per stable obstacle, first failure run, uniform 1.5s,
   % critical windows (stride >= 0.05s). No future information in solvers.
   obs=find(startsWith(r.names,'CABLE_')&~strcmp(r.names,'CABLE_TILT'));
   event=false;reason='';
   for ii=obs(:).'
    nm=stable127(r.names{ii});v=[r.stages{ii}(1:4);r.b(ii)+r.A(ii,:)*sw];
    for d=-1:4
     key=sprintf('%s/%d',nm,d);if (d==-1||v(d+1)<-1e-6)&&~ismember(key,seen),seen{end+1}=key;event=true;reason=[reason,' ',key];end %#ok<AGROW>
    end
   end
   critical=(f==1&&(abs(t-43.775)<.16||abs(t-73.2)<.15||abs(t-86.7)<.2))||(f==2&&abs(t-28.9)<.55)||(f==3&&(abs(t-42.83)<.12||abs(t-51.565)<.1||abs(t-74.095)<.15||abs(t-88.56)<.1));
   preCross=~isempty(obs)&&nextcross127(R,k,seen);
   if ~isempty(obs)&&(event||preCross||(~saved&&~lastFail)||t-lastUniform>=1.5||(critical&&t-lastAudit>=.049))
    if t-lastUniform>=1.5,lastUniform=t;end;lastAudit=t;SEL(end+1,:)={labels{f},k,t,H,event,preCross,critical,reason}; %#ok<AGROW>
    try
     [v0,v1,v2]=audit127(L,D,k,r,a,P,cr,cb,labels{f});SD=[SD;v0];RE=[RE;v1];NQ=[NQ;v2]; %#ok<AGROW>
    catch ME,E(end+1,:)={labels{f},k,t,'SD_AUDIT',ME.identifier,ME.message};end %#ok<AGROW>
    % Numeric angle check for both failed proof and recovered candidates.
    for j=2:6
     if ~out{j}.ok,continue;end
     if j==2||~saved||~out{j-1}.ok
      try,v=dense126(a,c,out{j}.w);ANG(end+1,:)={labels{f},k,t,methods{j},v(1),v(2),v(3),v(4),v(5),v(6),v(7),out{j}.v(1),out{j}.v(2)};catch ME,E(end+1,:)={labels{f},k,t,'ANGLE_DENSE',ME.identifier,ME.message};end %#ok<AGROW>
     end
    end
   end
   lastFail=~saved;
  catch ME,E(end+1,:)={labels{f},k,NaN,'DECISION',ME.identifier,ME.message};end %#ok<AGROW>
  if mod(k,500)==0,fprintf('[REV127] %s %d/%d\n',labels{f},k,N);end
 end
 clear D L R
end
T=tab126(F,{'Flight','Index','Time','H','Method','SavedOK','AngleInitialOK','BaseNominalOK','CommonRepair','OwnRepair','OK','AngleSetCertified','AngleFHoldCertified','NominalOK','Status','DecisionMs','SolverMs','QPCalls','BoundCalls','PointCalls','BodyCertificateLB','CableCertificateLB','RawMin','ScaledMin','DeltaInf','Cost','Nu','TauX','TauY'});
U={};V={};for f=1:3,for j=1:6
 mask=strcmp(T.Flight,labels{f})&strcmp(T.Method,methods{j})&T.Time>0;
 V(end+1,:)={labels{f},methods{j},nnz(mask),nnz(mask&T.OK),nnz(mask&T.AngleSetCertified),nnz(mask&T.AngleFHoldCertified),nnz(mask&T.OK&~T.SavedOK),nnz(mask&~T.OK&T.SavedOK),nnz(mask&T.NominalOK)}; %#ok<AGROW>
 for sc=1:5
  m=mask;switch sc,case 1,s='ALL';case 2,s='COMMON_REPAIR';m=m&T.CommonRepair;case 3,s='COMMON_REPAIR_INITIAL_VALID';m=m&T.CommonRepair&T.AngleInitialOK;case 4,s='OWN_REPAIR';m=m&T.OwnRepair;case 5,s='OLD_FAILED_INITIAL_VALID';m=m&~T.SavedOK&T.AngleInitialOK;end
  p=stats126(T.DecisionMs(m));U(end+1,:)=[{labels{f},methods{j},s,nnz(m),nnz(T.OK(m)),nnz(T.AngleSetCertified(m)),nnz(T.AngleFHoldCertified(m)),sum(T.QPCalls(m)),sum(T.BoundCalls(m)),sum(T.PointCalls(m))},num2cell(p),{nnz(T.DecisionMs(m)>1000*T.H(m))}]; %#ok<AGROW>
 end
end,end
names={'DETAIL.csv','TIMING_SUMMARY.csv','COMPARISON.csv','REPLAY.csv','LP_DIAGNOSTICS.csv','SD_INTEGRAL.csv','SD_ROW_REPLAY.csv','SD_NEXT_STATE.csv','DENSE_ANGLE.csv','AUDIT_SELECTION.csv','ERRORS.csv'};
tables={T,tab126(U,{'Flight','Method','Scope','N','Success','SetCertified','FHoldCertified','QPCalls','BoundCalls','PointCalls','MeanMs','MedianMs','P95Ms','MaxMs','Over3ms','Over25ms','OverActualDt'}),tab126(V,{'Flight','Method','N','Success','SetCertified','FHoldCertified','RecoveredSavedFailure','LostSavedSuccess','NominalOK'}),tab126(G,{'Flight','Index','Time','H','AngleError','SavedOK','OldOK','Match','InputDiff','SavedNom','OldNom','InitialOK'}),tab126(Q,{'Flight','Index','Time','NonAngleMargin','NonAngleFlag','FullBaseMargin','FullBaseFlag','OldLocalMargin','OldLocalFlag','FullBaseOK','PointOK','BoundOK','MarginPointOK','DiscreteAngleOK'}),tab126(SD,{'Flight','Index','Time','H','Obstacle','Stage','PrefixH','Start','End','MinStage','MinNextStage','Integral','IdentityResidual','QuadratureDifference','EndpointMargin','RequiredTopStartShift','DirectHError','FlowConvergence'}),tab126(RE,{'Flight','Index','Time','H','Obstacle','MassUsed','RowError','LowerError','AppliedTopError','HError','SavedSuccess','HoldError','ReferenceTruthMass','TensionAtStart','AffineByJetError','ZeroInputBiasError'}),tab126(NQ,{'Flight','Index','Time','Obstacle','Stage','PredictedEnd','NextStateFrozen','NextMassFrozen','NextLogged','StateJump','MassJump','GeometryOrPlanJump','NextTimeError','TruePlantStateError','NextTruthStateError'}),tab126(ANG,{'Flight','Index','Time','Method','MinBQ','MinBL2','MinFQ','MinFL','MinBodyH','MinCableH','MinTension','BodyCertificateLB','CableCertificateLB'}),tab126(SEL,{'Flight','Index','Time','H','Event','PreCross','Critical','Reason'}),tab126(E,{'Flight','Index','Time','Area','Identifier','Message'})};
work=tempname;mkdir(work);cleanup=onCleanup(@()rmdir(work,'s')); %#ok<NASGU>
for j=1:numel(names),writetable(tables{j},fullfile(work,names{j}));end
fid=fopen(fullfile(work,'SCOPE.txt'),'w');fprintf(fid,['REV127: no production writes; same-state decision replay, not closed loop.\n','OLD_LOCAL reproduces old solver. FULL_BASE has NO hold certificate and may accept initial-invalid state (diagnostic only). FULL_POINT checks a single input. FULL_BOUND builds sufficient rows over the whole physical box. FULL_MARGIN_POINT adds an LP candidate with maximal normalized angle top-row slack, and checks a point certificate. This candidate is not asserted optimal or complete.\n','FULL_DISCRETE_ANGLE: bound BQ/B2 directly via integrated affine F chord; F0>=0 at tick, F may be negative during hold. AngleSetCertified vs AngleFHoldCertified distinguish guarantees. CertificateLB units B for this method, F for other certified methods. Dense negative F not a set failure for this method. No recursive guarantee.\n','All new methods use the entire stored physical input box. No local radius. Full-bound rows are sufficient only. Numerical dense and integral tests are not certificates.\n','DecisionMs includes each attempt (including LP for margin method) but excludes row generation, diagnostic LP and dense ODE. QPCalls does not count LP.\n','P fixed to audited original physical constants; angle replay checked on every state. Translation uses per-record estimated mass from log when readable; exact row replay gate before SD. Geometry/gains audited against saved rows.\n','SD audit: fixed shape and plan, actual held input and independent full quaternion RHS, 41 and 81 nodes, Simpson quadrature and convergence. Prefixes H/5,H/2,H keep same input; no re-optimization or counterfactual flight.\n','EndpointMargin = end - exp(-lambda*prefix)*start; integral identity only, not proof. RequiredTopStartShift is observed drop of psi4, not an enforceable certified bound. Next state/parameter/geometry contributions are separated when next row exists.\n','No obstacle hold guarantee, recursive feasibility, or final production recommendation. Error rows must be checked before conclusions.\n']);for f=1:3,fprintf(fid,'%s: %s\n',labels{f},paths{f});end;fclose(fid);
names{end+1}='SCOPE.txt';output=fullfile(root,'CBF_ID3_FULL_DOMAIN_SD_REV127_RESULTS.zip');if isfile(output),delete(output);end;zip(output,names,work);report=struct('comparison',tables{3},'timing',tables{2},'errors',height(tables{11}),'output',output);disp(report.comparison);fprintf('[REV127] errors %d: %s\n',report.errors,output);
end

function o=run127(j,r,a,c,opt,lp)
if j==1,o=legacy126(r,a);return;end
o=empty126();if j~=2&&~initial126(r),o.status='ANGLE_INITIAL_SET';return;end
if baseOK126(r,a,a.wn)&&all(r.b+r.A*a.wn>=-1e-10*scale126(r,a)),w=a.wn;ok=true;else,[w,ok,ms,~,~,calls]=solve119(r,a,opt,2);o.qpMs=ms;o.calls=calls;end
if ~ok||~baseOK126(r,a,w),o.status='BASE_SOLVER_OR_RESIDUAL_REJECT';return;end
if j==2,o=accept126(o,r,a,w,[NaN,NaN],'BASE_ONLY_NO_CERT');return;end
if j==6,o=discrete127(o,r,a,c,w,opt);return;end
[yes,v]=point126(r,a,c,w);o.pointCalls=1;
if yes,o=accept126(o,r,a,w,v,'BASE_OPT_POINT');return;end
o.v=v;o.status='BASE_POINT_UNPROVEN';if j==3,return;end
% Singleton interval proof does not restrict any optimization domain.
try
 [rr,L,C,D]=tight120(r,a,c,w,w,[true,true]);o.bounds=o.bounds+1;[yes,v]=verify120(r,rr,w,L,C,D,[true,true],a.H);
 if yes,o=accept126(o,r,a,w,v,'BASE_OPT_SINGLETON');return;end
catch ME,o.status=['POINT_BOUND_ERROR:',ME.identifier];end
% Full physical box, no local radius. Both angle bounds constructed on
% the actual full box. No inferred impossibility from sufficient rows.
try
 cc=c;cc.guard=33;[rr,L,C,D]=tight120(r,a,cc,a.lo,a.hi,[true,true]);o.bounds=o.bounds+1;
 [z,yes,ms,~,~,calls]=solve119(rr,a,opt,2);o.qpMs=o.qpMs+ms;o.calls=o.calls+calls;
 if yes&&baseOK126(r,a,z),[yes,v]=verify120(r,rr,z,L,C,D,[true,true],a.H);if yes,o=accept126(o,r,a,z,v,'FULL_BOX_CERT');return;end;end
 o.status='FULL_BOUND_UNPROVEN';
catch ME,o.status=['FULL_BOUND_ERROR:',ME.identifier];end
if j==4,return;end
% Full-domain LP candidate maximizes the minimum normalized angle top row.
% Not a proof by itself; verify the actual selected input separately.
sc=scale126(r,a);A=(r.A.*a.S.')./sc;b=r.b./sc;ang=double(ismember(r.names,{'BODY_TILT','CABLE_TILT'}));
tick=tic;[z,~,flag]=linprog([0;0;0;-1],[-A,ang],b,[],[],[a.lo./a.S;-inf],[a.hi./a.S;inf],lp);o.qpMs=o.qpMs+1000*toc(tick);
if flag<=0||numel(z)~=4,o.status='MARGIN_LP_FAILED';return;end
w=min(a.hi,max(a.lo,a.S.*z(1:3)));if ~baseOK126(r,a,w),o.status='MARGIN_RESIDUAL_REJECT';return;end
[yes,v]=point126(r,a,c,w);o.pointCalls=o.pointCalls+1;if yes,o=accept126(o,r,a,w,v,'FULL_MARGIN_POINT_CERT_NONOPTIMAL');return;end
try,[rr,L,C,D]=tight120(r,a,c,w,w,[true,true]);o.bounds=o.bounds+1;[yes,v]=verify120(r,rr,w,L,C,D,[true,true],a.H);if yes,o=accept126(o,r,a,w,v,'FULL_MARGIN_SINGLETON_CERT_NONOPTIMAL');return;end;catch ME,o.status=['MARGIN_BOUND_ERROR:',ME.identifier];return;end
o.status='FULL_MARGIN_UNPROVEN';
end

function o=discrete127(o,r,a,c,w,opt)
% Candidate sampled-data angle-SET certificate. F at tick still constrained
% by base QP, but F can be negative during hold; B>=0 is the actual goal.
% F(s)>=F0+s*L => e^(k*s)*B(s)>=B0+int exp(k*t)*(F0+t*L)dt.
% If F0>=0 the affine integrand changes sign at most + to -; the minimum
% of the accumulated integral is at an endpoint. This is a sufficient
% continuous hold SET proof, not a guarantee of recursive QP feasibility.
[~,~,sl]=pointnorm122(r,a,c,w);o.pointCalls=1;
[yes,v]=setpoint127(r,a,c,w,sl);
if yes,o=accept126(o,r,a,w,v,'DISCRETE_SET_BASE_POINT');return;end
% Signed body chord is valid at a singleton, independent of cable proof.
try
 Lb=bodytaylor123(a,c,w,zeros(3,1));sl(1)=max(sl(1),min(reshape(Lb(1,1,:),[],1)));o.bounds=o.bounds+1;
 [yes,v]=setpoint127(r,a,c,w,sl);if yes,o=accept126(o,r,a,w,v,'DISCRETE_SET_SIGNED_POINT');return;end
catch ME,o.status=['SET_POINT_ERROR:',ME.identifier];end
% Entire physical input domain; same affine chord rows as current method,
% but integrate them into a B-set sufficient constraint instead of F>=0.
try
 cc=c;cc.guard=33;[~,L,C,D]=tight120(r,a,cc,a.lo,a.hi,[true,true]);o.bounds=o.bounds+1;
 rr=r;[j,B,k]=angleindices127(r,c);ix=D>0;
 for i=1:2
  fscale=scale126(r,a);rr.b(j(i))=rr.b(j(i))-5e-8*fscale(j(i));
  [b0,b1]=weights127(k(i),a.H);
  for m=1:size(L,3)
   slope=zeros(1,3);slope(ix)=L(i,find(ix)+1,m)./D(ix).';
   ar=b0*r.A(j(i),:)+b1*slope;br=B(i)+b0*r.b(j(i))+b1*(L(i,1,m)-slope*C);
   sc=max([abs(br),abs(ar.*a.S.'),1e-12]);rr.A(end+1,:)=ar;rr.b(end+1,1)=br-5e-8*sc;
  end
 end
 [v,ok,ms,~,~,calls]=solve119(rr,a,opt,2);o.qpMs=o.qpMs+ms;o.calls=o.calls+calls;
 if ok&&baseOK126(r,a,v)
  z=zeros(3,1);z(ix)=(v(ix)-C(ix))./D(ix);sl=zeros(1,2);
  if all(abs(z)<=1)&&all(v(~ix)==C(~ix))
   for i=1:2,sl(i)=min(reshape(L(i,1,:),[],1)+reshape(L(i,2:4,:),3,[]).'*z);end
   [yes,lb]=setpoint127(r,a,c,v,sl);if yes,o=accept126(o,r,a,v,lb,'DISCRETE_SET_FULL_BOX');return;end
  end
 end
 o.status='DISCRETE_SET_UNPROVEN';
catch ME,o.status=['DISCRETE_SET_BOUND_ERROR:',ME.identifier];end
end
function [j,B,k]=angleindices127(r,c)
j=[find(strcmp(r.names,'BODY_TILT'),1),find(strcmp(r.names,'CABLE_TILT'),1)];B=[r.stages{j(1)}(1),r.stages{j(2)}(3)];k=[c.kQ,c.kb];
end
function [yes,v]=setpoint127(r,a,c,w,sl)
[j,B,k]=angleindices127(r,c);F=(r.b(j(:))+r.A(j,:)*w).';v=nan(1,2);yes=all(B>=0)&&all(F>=0)&&all(isfinite(sl));
for i=1:2
 [b0,b1]=weights127(k(i),a.H);fin=B(i)+b0*F(i)+b1*sl(i);pad=5e-8*max([abs(B(i)),abs(b0*F(i)),abs(b1*sl(i)),1e-12]);
 v(i)=exp(-k(i)*a.H)*min(B(i),fin-pad);yes=yes&&isfinite(v(i))&&v(i)>=0;
end
end
function selftest127()
% Independent analytic linear-chord test, including sign reversal and tiny H.
for H=[.025,.005,1e-6]
 for k=[4,16]
  [b0,b1]=weights127(k,H);s=linspace(0,H,1001);for L=[-100,0,20]
   B=.2;F=.03;z=B+cumtrapz(s,exp(k*s).*(F+s*L));lb=min(B,B+b0*F+b1*L);assert(min(z)>=lb-1e-7,'REV127:IntegralSelfTest');
   assert(abs(b0-integral(@(t)exp(k*t),0,H))<1e-11&&abs(b1-integral(@(t)t.*exp(k*t),0,H))<1e-11,'REV127:WeightSelfTest');
  end
 end
end
end
function [b0,b1]=weights127(k,H)
% positive moments; series avoids cancellation for small kH.
x=k*H;b0=expm1(x)/k;
if abs(x)<1e-3,b1=H^2*(.5+x/3+x^2/8+x^3/30+x^4/144+x^5/840);else,b1=(x*exp(x)-expm1(x))/k^2;end
end

function key=stable127(n)
key=regexprep(char(n),'^CABLE_[0-9]+_','CABLE_');
end
function flag=nextcross127(R,k,seen)
flag=false;if k>=numel(R),return;end
try
 cn=at126(R,k+1);if ~isstruct(cn)||~isfield(cn,'cbf'),return;end;cb=cn.cbf;nn=cellstr(string(cb.constraintNames(:)));raw=cb.nominalRaw(:);u=cn.input(:);wn=[cb.paperNominalNuRaw;raw(2:3)];wa=[cb.paperNu;u(2:3)];top=cb.nominalBarrierResiduals(:)+cb.paperControlEffect*(wa-wn);
 for i=find(startsWith(nn,'CABLE_')&~strcmp(nn,'CABLE_TILT')).'
  v=[cb.paperAllStages{i}(1:4);top(i)];for d=0:4,if v(d+1)<-1e-6&&~ismember(sprintf('%s/%d',stable127(nn{i}),d),seen),flag=true;return;end;end
 end
catch,flag=false;end
end
function [S,R,N]=audit127(L,D,k,r,a,P0,cr,cb,label)
S=cell(0,18);R=cell(0,16);N=cell(0,15);t=double(at126(D.t,k));H=a.H;hh=cb.paperHold;u=double(at126(L.input,k));u=u(:);w=[hh.nu;u(2:3)];tz=u(4);
he=max(abs([u-double(cr.input(:));u(1)-hh.T0;hh.Tend-hh.T0-H*hh.q0-.5*H^2*hh.nu;hh.qEnd-hh.q0-H*hh.nu;hh.T0-a.y(20);hh.q0-a.y(21);tz-a.tz]));assert(he<1e-7&&hh.active,'REV127:Hold','Applied input mismatch %.3g',he);
[P,parts,G,o,plan]=setup127(L,k,a,cb,P0);z=obs127(a.y,w,tz,P,G,parts,o,plan);[ok,ix]=ismember(z.names,r.names);assert(all(ok)&&~isempty(ix),'REV127:Names');
assert(numel(ix)==sum(startsWith(r.names,'CABLE_')&~strcmp(r.names,'CABLE_TILT')),'REV127:ObsCount');
z0=obs127(a.y,zeros(3,1),tz,P,G,parts,o,plan);AA=zeros(numel(ix),3);for qj=1:3,ww=zeros(3,1);ww(qj)=a.S(qj);zp=obs127(a.y,ww,tz,P,G,parts,o,plan);AA(:,qj)=(zp.last-z0.last)/a.S(qj);end
for j=1:numel(ix)
 i=ix(j);e1=rel126(z.A(j,:),r.A(i,:));e2=rel126(z.stages{j}(1:4),r.stages{i}(1:4));e3=rel126(z.last(j),r.b(i)+r.A(i,:)*w);e4=rel126(z.h(j),cb.paperCurrentH(i));
 R(end+1,:)={label,k,t,H,stable127(z.names{j}),P.mL,e1,e2,e3,e4,logical(cb.success),he,P0.mL,z.tensionN,rel126(AA(j,:),r.A(i,:)),rel126(z0.last(j),r.b(i))}; %#ok<AGROW>
 assert(max([e1,e2,e3,e4])<1e-7,'REV127:ObstacleReplay','%s replay mismatch %.4g (mass %.5g)',z.names{j},max([e1,e2,e3,e4]),P.mL);
end
% Independent full RHS vs Taylor evaluator. Refine ODE tolerance and grid.
s=linspace(0,H,81);[~,Y]=ode45(@(tt,y)rhs127(y,P,w,tz),s,a.y,odeset('RelTol',1e-11,'AbsTol',1e-13));[~,Yc]=ode45(@(tt,y)rhs127(y,P,w,tz),s(1:2:end),a.y,odeset('RelTol',1e-9,'AbsTol',1e-11));
conv=max(abs(Y(1:2:end,:)-Yc),[],'all');V=zeros(81,5,numel(ix));hg=zeros(81,numel(ix));
for j=1:81
 y=norm127(Y(j,:).');zz=obs127(y,w,tz,P,G,parts,o,plan);
 for i=1:numel(ix),V(j,:,i)=zz.stages{i}(:).';hg(j,i)=direct127(y,P,G,parts(i));end
end
% Optional true plant endpoint check uses actual log state (not fabricated truth).
truthErr=NaN;nextTruthErr=NaN;
try
 pr=at126(L.plant.result,k-1);po=at126(L.plant.result,k);pre=double(pr.state.get());post=double(po.state.get());yp=truth127(pre,hh.T0,hh.q0);yt=truth127(post,hh.Tend,hh.qEnd);
 [~,Yt]=ode45(@(tt,y)rhs127(y,P0,w,tz),[0,H],yp,odeset('RelTol',1e-11,'AbsTol',1e-13));truthErr=stateerr127(Yt(end,:).',yt);nextTruthErr=stateerr127(norm127(Y(end,:).'),yt);
catch
 % Truth data may not deserialize in a different checkout. NaN, never claim success.
end
for i=1:numel(ix)
 v=V(:,:,i);name=stable127(z.names{i});dh=max(abs(v(:,1)-hg(:,i)));
 for n=[17,41,81] % H/5, H/2, H; identical applied w (not a new controller).
  sh=s(1:n);h=sh(end);drop=max(0,v(1,5)-min(v(1:n,5)));
  for d=1:4
   la=o.obsLambda(d);g=exp(-la*(h-sh(:))).*v(1:n,d+1);I=simpson127(g,h);Ic=simpson127(g(1:2:end),h);delta=v(n,d)-exp(-la*h)*v(1,d);
   S(end+1,:)={label,k,t,H,name,d-1,h,v(1,d),v(n,d),min(v(1:n,d)),min(v(1:n,d+1)),I,delta-I,abs(I-Ic),delta,drop,dh,conv}; %#ok<AGROW>
  end
 end
 if k>=numel(L.controller.result),continue;end
 cn=at126(L.controller.result,k+1);if ~isstruct(cn)||~isfield(cn,'cbf')||~isfield(cn.cbf,'paperAllStages')||~isfield(cn.cbf,'paperThrust0'),continue;end
 bn=cn.cbf;names=cellstr(string(bn.constraintNames(:)));jj=find(strcmp(cellfun(@stable127,names,'UniformOutput',false),name));if numel(jj)~=1,continue;end
 yn=norm127([double(cn.x(:));bn.paperThrust0;bn.paperRate0]);Pn=P;Pn.mL=mass127(L,k+1,P0.mL);zf=obs127(yn,w,tz,P,G,parts,o,plan);zm=obs127(yn,w,tz,Pn,G,parts,o,plan);
 vn=double(bn.paperAllStages{jj}(:));if numel(vn)~=5,continue;end
 for d=1:4
  p=v(end,d);sf=zf.stages{i}(d);mf=zm.stages{i}(d);nl=vn(d);
  N(end+1,:)={label,k,t,name,d-1,p,sf,mf,nl,sf-p,mf-sf,nl-mf,double(at126(D.t,k+1))-t-H,truthErr,nextTruthErr}; %#ok<AGROW>
 end
end
end
function [P,parts,G,o,plan]=setup127(L,k,a,cb,P0)
P=P0;P.mL=mass127(L,k,P0.mL);se=at126(L.sensor.result,k);world=se.cbfObservedWorld;parts=world.parts;assert(~isempty(parts)&&isempty(world.dynamicIndices),'REV127:Static');
geo=cb.paperGeometry;assert(numel(geo)==1&&strcmp(geo.type,'CABLE'),'REV127:Geometry','Only logged cable ellipsoid supported');
q=a.y(14:16);deltaC=a.y(8:10)-geo.center(:);frac=dot(q,deltaC)/P.cableL;Q=double(geo.Q);long=sqrt(q.'*Q*q);short=sqrt((trace(Q)-long^2)/2);
assert(abs(frac-.5)<1e-7&&rel126(Q,short^2*eye(3)+(long^2-short^2)*q*q.')<1e-7,'REV127:Shape');
G=struct('cableCenterFromLoad',frac,'cableAxisShort',short,'cableAxisLong',long);plan=cb.paperPlanePlan;assert(strcmp(plan.mode,'CENTER'),'REV127:Plan','CENTER logs only');
o=struct('mode',plan.mode,'obsLambda',[2;4;8;16],'cableObstacleEnabled',true,'droneSphereEnabled',false,'loadSphereEnabled',false,'offset',0,'extras',false,'groundZ',geo.groundZ);
end
function m=mass127(L,k,default)
% Read per-record estimator mass; fallback is allowed only if exact replay passes.
m=default;try,es=at126(L.estimator.result,k);v=double(es.state.mL);if isscalar(v)&&isfinite(v)&&v>0,m=v;end;catch,end
end
function y=norm127(y)
y=y(:);y(1:4)=y(1:4)/norm(y(1:4));y(14:16)=y(14:16)/norm(y(14:16));
end
function dx=rhs127(y,P,w,tz)
Q=y(1:4);om=y(5:7);q=y(14:16);ol=y(17:19);R=rot119(Q);f=y(20)*R(:,3);v=cross(ol,q);J=P.J;
dx=zeros(21,1);dx(1:4)=.5*[-dot(Q(2:4),om);Q(1)*om+cross(Q(2:4),om)];dx(5:7)=([w(2:3);tz]-cross(om,J.*om))./J;dx(8:10)=y(11:13);
dx(11:13)=((dot(q,f)-P.m*P.cableL*dot(v,v))/(P.m+P.mL))*q-[0;0;P.gravity];dx(14:16)=v;dx(17:19)=-cross(q,f)/(P.m*P.cableL);dx(20:21)=[y(21);w(1)];
end
function h=direct127(y,P,G,part)
q=y(14:16);D=y(8:10)-G.cableCenterFromLoad*P.cableL*q-part.center(:);n=D/norm(D);Qc=G.cableAxisShort^2*eye(3)+(G.cableAxisLong^2-G.cableAxisShort^2)*(q*q.');
if strcmp(part.kind,'sphere'),Qo=part.params.radius^2*eye(3);else,Qo=part.R*diag(part.params.axes(:).^2)*part.R.';end
h=norm(D)-sqrt(n.'*Qc*n)-sqrt(n.'*Qo*n);
end
function I=simpson127(g,H)
g=g(:);n=numel(g);assert(mod(n,2)==1);I=H/(3*(n-1))*(g(1)+g(end)+4*sum(g(2:2:end-1))+2*sum(g(3:2:end-2)));
end
function y=truth127(x,T,Td)
x=x(:);assert(numel(x)==24);a=x(4:6)/2;c=cos(a);s=sin(a);Q=[prod(c)+prod(s);s(1)*c(2)*c(3)-c(1)*s(2)*s(3);c(1)*s(2)*c(3)+s(1)*c(2)*s(3);c(1)*c(2)*s(3)-s(1)*s(2)*c(3)];y=norm127([Q;x(10:12);x(13:24);T;Td]);
end
function e=stateerr127(a,b)
a=norm127(a);b=norm127(b);if dot(a(1:4),b(1:4))<0,a(1:4)=-a(1:4);end;e=norm(a-b,inf);
end

function path=findlog126(request,root,label)
% Exact-name search only: never substitute a different flight or newest log.
request=char(request);
if isfile(request),[ok,at]=fileattrib(request);assert(ok);path=at.Name;return;end
[folder,stem,ext]=fileparts(request);name=[stem,ext];
if ~isempty(folder)
 candidate=fullfile(root,request);
 if isfile(candidate),[ok,at]=fileattrib(candidate);assert(ok);path=at.Name;return;end
 error('REV126:ExplicitLogMissing','%s log path not found: %s',label,request);
end
% Prefer the same root used by LOGGER, then script/current parent Data roots.
roots={fullfile(pwd,'Data'),fullfile(root,'Data')};
loggerPath=which('LOGGER');
if ~isempty(loggerPath),roots{end+1}=fullfile(fileparts(fileparts(fileparts(loggerPath))),'Data');end
for start={root,pwd}
 parent=start{1};
 for k=1:4
  roots{end+1}=fullfile(parent,'Data'); %#ok<AGROW>
  next=fileparts(parent);if strcmp(next,parent)||isempty(next),break;end;parent=next;
 end
end
roots=unique(roots,'stable');hits={};
if isfile(fullfile(root,name)),hits{end+1}=fullfile(root,name);end
for k=1:numel(roots)
 if ~isfolder(roots{k}),continue;end
 for sub={'Sim_data','Exp_data',''}
  candidate=fullfile(roots{k},sub{1},name);
  if isfile(candidate),hits{end+1}=candidate;end %#ok<AGROW>
 end
 % Also support nested Data layouts, still requiring the exact filename.
 d=dir(fullfile(roots{k},'**',name));
 for j=1:numel(d),if ~d(j).isdir,hits{end+1}=fullfile(d(j).folder,d(j).name);end;end %#ok<AGROW>
end
for k=1:numel(hits),[ok,at]=fileattrib(hits{k});if ok,hits{k}=at.Name;end;end
if ispc,[~,ii]=unique(lower(string(hits)),'stable');hits=hits(ii);else,hits=unique(hits,'stable');end
if numel(hits)==1,path=hits{1};return;end
if numel(hits)>1,error('REV126:AmbiguousLog','%s exact-name log occurs in multiple locations. Pass the intended absolute path:\n%s',label,strjoin(hits,newline));end
error('REV126:LogNotFound','%s log %s not found. Searched Data roots:\n%s\nPlace the exact log in Data/Sim_data or pass its absolute path.',label,name,strjoin(roots,newline));
end

function [r,a,e]=snapshot126(cr,cb,P,c)
x=double(cr.x(:));assert(numel(x)==19);x(1:4)=x(1:4)/norm(x(1:4));x(14:16)=x(14:16)/norm(x(14:16));
validateattributes(cb.paperHold.dt,{'numeric'},{'scalar','real','finite','positive'});raw=double(cb.nominalRaw(:));
a=struct('y',[x;cb.paperThrust0;cb.paperRate0],'P',P,'H',cb.paperHold.dt,'tz',double(cb.input(4)), 'S',double(cb.paperControlScale(:)),'W',double(cb.paperObjectiveWeight(:)), 'wn',[cb.paperNominalNuRaw;raw(2:3)],'lo',double(cb.paperInputLower(:)),'hi',double(cb.paperInputUpper(:)), 'o',struct('bodyDeg',40,'cableDeg',60));
r=struct();r.names=cellstr(string(cb.constraintNames(:)));r.A=double(cb.paperControlEffect);r.b=double(cb.nominalBarrierResiduals(:))-r.A*a.wn;r.stages=cb.paperAllStages(:);r.lower=[];
for j=1:numel(r.names),v=double(r.stages{j}(:));r.lower=[r.lower;v(1:end-1)];v(end)=r.b(j);r.stages{j}=v;end
assert(rel126(r.lower,cb.paperAllLowerStages)<1e-12,'REV126:LowerReplay');
assert(all(isfinite([a.y;a.wn;a.lo;a.hi;a.S;a.W;r.A(:);r.b;r.lower]))&&all(a.lo<=a.hi)&&all(a.S>0)&&all(a.W>0));
r0=anglefast119(a,zeros(3,1),c);ix=[find(strcmp(r.names,'BODY_TILT')),find(strcmp(r.names,'CABLE_TILT'))];assert(numel(ix)==2);
e=max([rel126(r.A(ix,:),r0.A),rel126(r.b(ix),r0.b),rel126(r.stages{ix(1)}(1:end-1),r0.stages{1}(1:end-1)),rel126(r.stages{ix(2)}(1:end-1),r0.stages{2}(1:end-1))]);
end
function e=rel126(x,y),e=max([0;abs(x(:)-y(:))./(1+abs(y(:)))]);end
function x=at126(a,k),if iscell(a),x=a{k};else,x=a(k);end,end
function ok=initial126(r),i=find(ismember(r.names,{'BODY_TILT','CABLE_TILT'}));ok=numel(i)==2&&all(cellfun(@(v)all(v(1:end-1)>=0),r.stages(i)));end
function sc=scale126(r,a),sc=max([abs(r.b),max(abs(r.A.*a.S.'),[],2),1e-12*ones(size(r.b))],[],2);end
function ok=baseOK126(r,a,w),ok=numel(w)==3&&all(isfinite(w))&&all(w>=a.lo&w<=a.hi)&&all(r.b+r.A*w>=-1e-8*scale126(r,a))&&all(r.b+r.A*w>=-1e-7);end
function o=empty126(),o=struct('w',nan(3,1),'ok',false,'nom',false,'status','UNSET','qpMs',0,'calls',0,'bounds',0,'pointCalls',0,'v',[NaN,NaN],'local',[]);end
function o=legacy126(r,a)
 [w,ok,ms,nom,~,d]=baseline126('solve',r,a);o=empty126();o.w=w;o.ok=ok;o.nom=nom;o.status=d.status;o.qpMs=ms;o.calls=d.iter;o.bounds=d.boundCalls;o.pointCalls=double(d.pointTried);o.v=[d.v(2),d.v(1)];o.local=d.local;
 if ok&&any(r.b+r.A*w< -1e-7),o.ok=false;o.status='OUTER_RAW_RESIDUAL';end
end
function [ok,v]=point126(r,a,c,w)
 [ok,v,sl]=pointnorm122(r,a,c,w);if ~ok,[ok,v]=pointsign123(r,a,c,w,v,sl);end
end
function o=accept126(o,r,a,w,v,status),o.w=w;o.ok=true;o.nom=lower119(r)&&all(w==a.wn);o.v=v;o.status=status;end
function [m,flag]=margin126(r,a,opt)
 % max min scaled row slack, independent of objective. Offline only.
 if isempty(r.b),m=inf;flag=1;return;end
 sc=scale126(r,a);A=(r.A.*a.S.')./sc;b=r.b./sc;
 [z,~,flag]=linprog([0;0;0;-1],[-A,ones(size(b))],b,[],[],[a.lo./a.S;-inf],[a.hi./a.S;inf],opt);
 m=NaN;if flag>0&&numel(z)==4,m=z(4);end
end
function v=dense126(a,c,w)
 [~,X]=ode45(@(s,x)angular126(s,x,a,w),linspace(0,a.H,33),a.y,odeset('RelTol',1e-10,'AbsTol',1e-12));v=inf(1,7);
 for i=1:size(X,1)
  b=a;b.y=X(i,:).';b.y(1:4)=b.y(1:4)/norm(b.y(1:4));b.y(14:16)=b.y(14:16)/norm(b.y(14:16));r=anglefast119(b,w,c);
  % r.stages ends are actual evaluation at w (not affine zero bias).
  q=b.y(14:16);qd=cross(b.y(17:19),q);R=rot119(b.y(1:4));
  tension=a.P.mL*(a.P.m*a.P.cableL*dot(qd,qd)-b.y(20)*dot(q,R(:,3)))/(a.P.m+a.P.mL);
  v=min(v,[r.stages{1}(1),r.stages{2}(3),r.stages{1}(end),r.stages{2}(end),r.h(1),r.h(2),tension]);
 end
end
function dx=angular126(~,x,a,w)
 Q=x(1:4);om=x(5:7);q=x(14:16);ol=x(17:19);R=rot119(Q/norm(Q));f=x(20)*R(:,3);J=a.P.J;
 dx=zeros(21,1);dx(1:4)=.5*[-dot(Q(2:4),om);Q(1)*om+cross(Q(2:4),om)];dx(5:7)=([w(2:3);a.tz]-cross(om,J.*om))./J;
 dx(14:16)=cross(ol,q);dx(17:19)=-cross(q,f)/(a.P.m*a.P.cableL);dx(20:21)=[x(21);w(1)];
 % Translation is dynamically decoupled from the angular subsystem; frozen
 % coordinates unused by anglefast119. No claim of obstacle flow validation.
end
function p=stats126(x)
 if isempty(x),p=[NaN,NaN,NaN,NaN,0,0];return;end;x=sort(x(:));i=1+.95*(numel(x)-1);p=[mean(x),median(x),x(floor(i))+(i-floor(i))*(x(ceil(i))-x(floor(i))),max(x),nnz(x>3),nnz(x>25)];
end
function t=tab126(x,n),if isempty(x),x=cell(0,numel(n));end;t=cell2table(x,'VariableNames',n);end

function varargout=baseline126(action,varargin)
% Sampled-data angle safety constraints (SIGNED_ONEPASS, guard=32).
% Fixed candidate coefficients and input box radius; exact original non-angle rows.
% No numerical prediction. Angle rows come from the generated evaluator. Simulation only.
% Binary64 padding is not a directed-rounding proof; no recursive feasibility.
switch char(action)
 case 'solve'
  r=varargin{1};a=varargin{2};c=cfg124();
  persistent opt;if isempty(opt),opt=optimoptions('quadprog','Display','off','ConstraintTolerance',1e-10);end
  [w,ok,qp,nom,res,d]=solveguard119(r,a,opt,c);
  % Guard initial angle set separately; other lower rows keep legacy recovery semantics.
  j=find(strcmp(r.names,'BODY_TILT'));k=find(strcmp(r.names,'CABLE_TILT'));
  d.angleInitialOK=all([r.stages{j}(1:end-1);r.stages{k}(1:end-1)]>=0);
  if ~d.angleInitialOK,ok=false;d.status='CERT_REJECT_ANGLE_INITIAL_SET';end
  if ok
   sc=max([abs(r.b),max(abs(r.A.*a.S.'),[],2),1e-12*ones(size(r.b))],[],2);
   ok=all(isfinite(w))&&all(w>=a.lo&w<=a.hi)&&all(r.b+r.A*w>=-1e-8*sc)&&all(isfinite(d.v(1:2)))&&all(d.v(1:2)>=0);
   if ~ok,d.status='CERT_REJECT_FINAL_CHECK';end
  end
  varargout={w,ok,qp,nom,res,d};
 otherwise,error('CBF_REAL_ANGLE_SD:Action','Unknown action.');
end
end

function q=lower119(r),q=all(r.lower>=-1e-10);end

function R=rot119(Q)
 a=Q(1);b=Q(2);c=Q(3);d=Q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
end

function [w,ok,ms,nom,res,calls]=solve119(r,a,opt,useProj)
 if nargin<4,useProj=false;end
 tt=tic;calls=0;S=a.S;z0=a.wn./S;lo=a.lo./S;hi=a.hi./S;A=r.A.*S.';b=r.b;w=nan(3,1);ok=false;res=NaN;
 sc=max([abs(b),max(abs(A),[],2),1e-12*ones(size(b))],[],2);A=A./sc;b=b./sc;zb=min(hi,max(lo,z0));nom=lower119(r)&&all(z0>=lo&z0<=hi)&&all(A*z0+b>=-1e-10);
 if any(b+sum(max(A.*lo.',A.*hi.'),2)<-1e-10),ms=1000*toc(tt);return;end
 if all(A*zb+b>=-1e-10),z=zb;flag=1;
 else
  flag=0;z=nan(3,1);
  if useProj==2
   [zp,ord]=project122(A,b,lo,hi,z0,a.W);if ord>0,z=zp;flag=1;end
  elseif useProj
   % Exact weighted projection on a single halfspace. If feasible for ALL
   % rows and the box, this is also the full QP minimizer (real arithmetic).
   G=A./a.W(:).';den=sum(A.*G,2);v=-(A*z0+b);ix=find(v>0&den>0);
   if ~isempty(ix)
    [~,i]=max(v(ix)./sqrt(den(ix)));j=ix(i);zp=z0+(v(j)/den(j))*G(j,:).';
    if all(zp>=lo&zp<=hi)&&all(A*zp+b>=-1e-10),z=zp;flag=1;end
   end
  end
  if flag==0,calls=1;[z,~,flag]=quadprog(diag(a.W),-a.W.*z0,-A,b,[],[],lo,hi,[],opt);end
 end
 if flag>0&&numel(z)==3&&all(isfinite(z)),z=min(hi,max(lo,z));res=min(A*z+b);ok=res>=-1e-8;if ok,w=S.*z;end,end
 ms=1000*toc(tt);
end

function [w,ok,qp,nom,res,d]=solveguard119(r,a,opt,c)
 d=struct('base',false,'status','BASE_ONLY','ms',0,'iter',0,'v',nan(1,6),'fastPoint',false,'pointTried',false,'boundCalls',0,'pointMin',nan(1,2),'baseProjectionOrder',0,'local',[],'intervalCalls',0,'signedPointUsed',false,'bodyTaylorBox',false,'cableUniformBox',false);
 if c.guard==0,[w,ok,qp,nom,res]=solve119(r,a,opt);d.base=ok;return;end
 tm=tic;qp=0;w=nan(3,1);ok=false;nom=false;res=NaN;
 d.status='CERT_REJECT_BASE_ROWS';
 sc=max([abs(r.b),max(abs(r.A.*a.S.'),[],2),1e-12*ones(size(r.b))],[],2);
 d.base=all(r.b+sum(max(r.A.*a.lo.',r.A.*a.hi.'),2)>=-1e-10*sc);
 if ~d.base,d.ms=1000*toc(tm);return;end
 x=min(a.hi,max(a.lo,a.wn));protect=[true,true];if c.guard==14,protect(1)=false;end
 % An optimizer of the *base* QP which also has a mathematical hold
 % certificate is necessarily optimal for the more restricted problem.
 xp=nan(3,1);ord=0;
 if c.guard>=27
  [zp,ord]=project122((r.A.*a.S.')./sc,r.b./sc,a.lo./a.S,a.hi./a.S,a.wn./a.S,a.W);
  d.baseProjectionOrder=ord;
  if ord>0
   xp=min(a.hi,max(a.lo,a.S.*zp));
   if all(r.b+r.A*xp>=-1e-10*sc)
    d.pointTried=true;[yes,val,sl]=pointnorm122(r,a,c,xp);
    if c.guard>=31 && ~yes
     [yes,val,sl,d.signedPointUsed]=pointsign123(r,a,c,xp,val,sl);
    end
    d.pointMin=val;
    if yes
     w=xp;ok=true;nom=lower119(r)&&all(a.wn==w);res=min((r.b+r.A*w)./sc);
     d.fastPoint=true;if all(w==x),d.status='CERT_NOMINAL';else,d.status='CERT_QP';end
     d.v=[val(2),val(1),sl(2),sl(1),0,min(val)];d.ms=1000*toc(tm);return;
    end
   else,xp(:)=NaN;ord=0;end
  end
 end
 % If the exact base candidate was already tested, the one-pass candidates
 % intentionally omit the extra singleton interval proof. This changes the
 % sufficient set; baseline 31 retains it to measure the loss/gain.
 if all(r.b+r.A*x>=-1e-10*sc)&&~(c.guard>=32&&d.pointTried)
  [rr,L,C,D,meta]=tight120(r,a,c,x,x,protect);d.boundCalls=d.boundCalls+1;d.intervalCalls=d.intervalCalls+meta(1);
  [yes,val,sl]=verify120(r,rr,x,L,C,D,protect,a.H);
  if yes
   w=x;ok=true;nom=lower119(r)&&all(a.wn==x);res=min((r.b+r.A*w)./sc);d.status='CERT_NOMINAL';d.v=[val(2),val(1),sl(2),sl(1),0,min(val(protect))];d.ms=1000*toc(tm);return;
  end
 end
 if c.guard==11,lo=a.lo;hi=a.hi;else
  % Fixed, inexpensive row projections to choose exploration centre, NOT QP.
  % They only select a local box; they do not assert feasibility.
  if c.guard==30&&ord>0&&all(isfinite(xp))
   x=xp; % exact base optimizer anchor; omit all three heuristic sweeps
  else
   xx=x./a.S;lb=a.lo./a.S;ub=a.hi./a.S;A=r.A.*a.S.';W=a.W(:);
   for k=1:3
    for j=1:numel(r.b)
     v=r.b(j)+A(j,:)*xx;g=A(j,:).'./W;den=A(j,:)*g;
     if v<0&&den>0,xx=min(ub,max(lb,xx-v*g/den));end
    end
   end
   x=xx.*a.S;
  end
  rad=[25;.15;.15];if c.guard==13||c.guard==14,rad=[100;.4;.4];end
  lo=max(a.lo,x-rad);hi=min(a.hi,x+rad);
 end
 [rr,L,C,D,meta]=tight120(r,a,c,lo,hi,protect);d.boundCalls=d.boundCalls+1;
 d.intervalCalls=d.intervalCalls+meta(1);d.bodyTaylorBox=logical(meta(2));d.cableUniformBox=logical(meta(3));aa=a;aa.lo=lo;aa.hi=hi;
 d.local=struct('A',rr.A,'b',rr.b,'lo',lo,'hi',hi);
 proj=double(c.guard==25||c.guard==26);if c.guard>=27,proj=2;end
 [w,ok,qp,nom,res,ncalls]=solve119(rr,aa,opt,proj);d.iter=ncalls;
 d.status='CERT_REJECT_TIGHTENED_ROWS';d.v(5)=hi(1)-lo(1);
 if ok
  [ok,val,sl]=verify120(r,rr,w,L,C,D,protect,a.H);
  d.v=[val(2),val(1),sl(2),sl(1),hi(1)-lo(1),min(val(protect))];
  if ok,d.status='CERT_QP';else,d.status='CERT_REJECT_POSTCHECK';end
 end
 if ~ok,w=nan(3,1);nom=false;res=NaN;end
 d.ms=max(0,1000*toc(tm)-qp);
end

function [rr,L,C,D,meta]=tight120(r,a,c,lo,hi,protect)
 % L is a hold-chord slope lower row (legacy: pointwise Fdot bound; signed method: may use signed Taylor chord).
 C=lo+(hi-lo)/2;D=max(C-lo,hi-C);
 meta=[1,0,0];
 if c.guard<21,L=slopelower120(a,c,C,D);
 elseif c.guard>=33,[L,meta]=hybridbox123(r,a,c,C,D);
 else,cc=c;if c.guard>=31,cc.guard=27;end;L=slopelower121(a,cc,C,D);end
 rr=r;
 names={'BODY_TILT','CABLE_TILT'};
 for i=1:2
  if ~protect(i),continue;end
  j=find(strcmp(r.names,names{i}));ix=D>0;
  sr=max([abs(r.b(j)),abs(r.A(j,:).*a.S.'),1e-12]);rr.b(j)=rr.b(j)-5e-8*sr;
  for m=1:size(L,3)
   slope=zeros(1,3);slope(ix)=L(i,find(ix)+1,m)./D(ix).';
   ar=r.A(j,:)+a.H*slope;br=r.b(j)+a.H*(L(i,1,m)-slope*C);
   se=max([abs(br),abs(ar.*a.S.'),1e-12]);
   rr.A(end+1,:)=ar;rr.b(end+1,1)=br-5e-8*se;
  end
 end
end

function [ok,val,sl]=verify120(r,rr,w,L,C,D,protect,H)
 val=nan(1,2);sl=nan(1,2);z=zeros(3,1);ix=D>0;z(ix)=(w(ix)-C(ix))./D(ix);
 ok=all(abs(z)<=1)&&all(w(~ix)==C(~ix));names={'BODY_TILT','CABLE_TILT'};
 for i=1:2
  if ~protect(i),continue;end
  j=find(strcmp(r.names,names{i}));f=r.b(j)+r.A(j,:)*w;sl(i)=min(reshape(L(i,1,:),[],1)+reshape(L(i,2:4,:),3,[]).'*z);val(i)=min(f,f+H*sl(i));ok=ok&&isfinite(val(i))&&val(i)>=0;
 end
 % All original non-angle rows still enforced with original QP tolerance.
 ok=ok&&all(isfinite(rr.A*w+rr.b));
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

function [ok,val,sl]=pointnorm122(r,a,c,w)
% Fast sufficient test for a single held input. All quantities below are
% analytic norm bounds on [0,H], not a predicted state. Exact model/unit
% rotation and cable assumed; conservative binary64 padding, not formal IA.
y=a.y;P=a.P;H=a.H;J=P.J;ml=P.m*P.cableL;Tr=ml/(2*c.cL);
om0=y(5:7);tau=[w(2:3);a.tz];R=rot119(y(1:4));b0=R(:,3);q0=y(14:16);ol0=y(17:19);
[tl,th,dl,dh]=thrusttube122(y(20),y(21),H,w(1),w(1));
Tm=min(20,max(abs([tl,th])));Td=max(abs([dl,dh]));
% ||omega|| bound from Euler kinetic energy. Component gyro products
% satisfy |omega_i*omega_j|<=O^2/2; derivative product bound <=2 O Od.
O=(sqrt(sum(J.*om0.^2))+H*sqrt(sum(tau.^2./J)))/sqrt(min(J));
O=O+128*eps(max(1,O));g=([J(2)-J(3);J(3)-J(1);J(1)-J(2)])./J;
Od=norm(tau./J)+norm(g)*O^2/2;Od=Od+128*eps(max(1,Od));
Odd=2*norm(g)*O*Od;Ot=min(O,norm(om0(1:2))+H*Od);
B1=Ot;B2=O*Ot+Od;B3=O*B2+2*Od*Ot+O*Od+Odd;
F1=Td+Tm*B1;F2=abs(w(1))+2*Td*B1+Tm*B2;
F3=3*abs(w(1))*B1+3*Td*B2+Tm*B3;
% ||qdot|| <= ||omega_L||. Tighten with initial force/cable angle.
f0=y(20)*b0;olD=Tm/ml;OL=norm(ol0)+H*olD;
olD=min(olD,(norm(cross(q0,f0))+H*(OL*Tm+F1))/ml);OL=min(OL,norm(ol0)+H*olD);
V=OL;Ac=olD+OL*V;olDD=(V*Tm+F1)/ml;
Je=olDD+2*olD*V+OL*Ac;olDDD=(Ac*Tm+2*V*F1+F2)/ml;
Sn=olDDD+3*olDD*V+3*olD*Ac+OL*Je;
% Initial values for tighter norm bounds, using original angular equations.
v0=cross(ol0,q0);old0=-cross(q0,f0)/ml;ac0=cross(old0,q0)+cross(ol0,v0);
od0=(tau-cross(om0,J.*om0))./J;bd0=R*cross(om0,[0;0;1]);
bdd0=R*(cross(om0,cross(om0,[0;0;1]))+cross(od0,[0;0;1]));
fd0=y(21)*b0+y(20)*bd0;fdd0=w(1)*b0+2*y(21)*bd0+y(20)*bdd0;
oldd0=-(cross(v0,f0)+cross(q0,fd0))/ml;je0=cross(oldd0,q0)+2*cross(old0,v0)+cross(ol0,ac0);
z0=f0/Tr-[0;0;1]-c.kap*v0;zd0=fd0/Tr-c.kap*ac0;zdd0=fdd0/Tr-c.kap*je0;
e0=zd0-v0/c.mu+c.kb*z0;ed0=zdd0-ac0/c.mu+c.kb*zd0;
Zdd=F2/Tr+c.kap*Je;Zddd=F3/Tr+c.kap*Sn;
Zd=min(F1/Tr+c.kap*Ac,norm(zd0)+H*Zdd);
Z=min(Tm/Tr+1+c.kap*V,norm(z0)+H*Zd);
Edd=Zddd+Je/c.mu+c.kb*Zdd;
Ed=min(Zdd+Ac/c.mu+c.kb*Zd,norm(ed0)+H*Edd);
Ee=min(Zd+V/c.mu+c.kb*Z,norm(e0)+H*Ed);
% -Fdot <= M follows termwise from Cauchy-Schwarz; positive g terms
% are discarded only in the lower bound, not from the barrier or dynamics.
MQ=B2+2*c.cQ*(Od^2+Ot*Odd)+c.kQ*(B1+2*c.cQ*Ot*Od);
ML=2*c.kap*V*Ac+2*c.mu*c.kb*Z*Zd+c.mu*(Zd*Ee+Z*Ed)+c.kb*c.mu*Z*Ee+c.nuB*(Ed^2+Ee*(Edd+c.kb*Ed));
M=[MQ,ML];M=M+256*eps(max(1,M));
% Exact invariant pure-yaw case: transverse angular rate and torque zero
% imply b3 constant and BQ constant; no artificial negative slope needed.
if all(om0(1:2)==0)&&all(w(2:3)==0),M(1)=0;end
j=[find(strcmp(r.names,'BODY_TILT'),1),find(strcmp(r.names,'CABLE_TILT'),1)];
f=(r.b(j)+r.A(j,:)*w).';sl=-M;val=min(f,f+H*sl);
sc=max([abs(r.b(j)),max(abs(r.A(j,:).*a.S.'),[],2),1e-12*ones(2,1)],[],2).';
margin=5e-8*sc;if M(1)==0,margin(1)=0;end
ok=all(isfinite(val))&&all(val>=margin)&&all(w>=a.lo&w<=a.hi);
end

function [yes,val,sl,used]=pointsign123(r,a,c,w,val,sl)
% Existing point norm certificate remains valid. Only spend extra work if
% the cable has already passed and the body is the blocker. Same held input.
j=[find(strcmp(r.names,'BODY_TILT'),1),find(strcmp(r.names,'CABLE_TILT'),1)];
f=(r.b(j)+r.A(j,:)*w).';sc=max([abs(r.b(j)),max(abs(r.A(j,:).*a.S.'),[],2),1e-12*ones(2,1)],[],2).';
margin=5e-8*sc;if sl(1)==0,margin(1)=0;end
used=false;
if val(2)>=margin(2)&&val(1)<margin(1)
 L=bodytaylor123(a,c,w,zeros(3,1));st=min(reshape(L(1,1,:),[],1));
 v=min(f(1),f(1)+a.H*st);
 if v>val(1),val(1)=v;sl(1)=st;used=true;end
end
yes=all(isfinite(val))&&all(val>=margin)&&all(w>=a.lo&w<=a.hi);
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

function [l,h,dl,dh]=thrusttube122(T,Td,H,ul,uh)
% For s>=0, T(s,u) monotonically increases with u. Exact real-arithmetic
% extrema of two endpoint quadratics, including the stationary time.
vl=[T,T+H*Td+.5*H^2*ul];vh=[T,T+H*Td+.5*H^2*uh];
if ul~=0,s=-Td/ul;if s>0&&s<H,vl(end+1)=T+s*Td+.5*s^2*ul;end,end
if uh~=0,s=-Td/uh;if s>0&&s<H,vh(end+1)=T+s*Td+.5*s^2*uh;end,end
p=64*eps(max([1,abs(T),abs(H*Td),abs(H^2*ul),abs(H^2*uh)]));
l=min(vl)-p;h=max(vh)+p;pd=64*eps(max([1,abs(Td),abs(H*ul),abs(H*uh)]));
dl=min(Td,Td+H*ul)-pd;dh=max(Td,Td+H*uh)+pd;
end

function L=slopelower121(a,c,C,D)
 % Exact real-arithmetic interval enclosure of Fdot for both angles.
 % Each array is n x (1 or 4) x 2: constant/affine coefficients, lower/upper.
 % Affine independent variables z in [-1,1]^3; multiply only by state-only terms.
 P=a.P;H=a.H;y=a.y;J=iv121(P.J);ji=recip121(J);gyro=mul121(ji,sub121(J([2 3 1],:,:),J([3 1 2],:,:)));mi=recip121(mul121(iv121(P.m),iv121(P.cableL)));
 % Tref as defined in REV119 backrow, fixed for this hold.
 Tref=P.m*P.cableL/(2*c.cL);fi=recip121(iv121(Tref));
 % Physical tube: energy bound for angular speed, unit q/R, thrust in [0,20].
 ta=[abs(C(2:3))+D(2:3);abs(a.tz)];
 O=(sqrt(sum(P.J.*y(5:7).^2))+H*sqrt(sum(ta.^2./P.J)))/sqrt(min(P.J));
 O=O+64*eps(max(1,O));
 R0=rot119(y(1:4));om0=y(5:7);q0=y(14:16);ol0=y(17:19);
 si=range121(0,H);s2=mul121(iv121(.5),mul121(si,si));
 U=aff121(C,D);nu=U(1,:,:);tau=cat(1,U(2:3,:,:),affconst121(iv121(a.tz)));
 ur=rangeaff121(U);T=add121(iv121(y(20)),add121(mul121(si,iv121(y(21))),mul121(s2,ur(1,:,:))));T=inter121(T,range121(0,20));
 Td=add121(iv121(y(21)),mul121(si,ur(1,:,:)));
 if c.guard>=28
  [tl,th,dl,dh]=thrusttube122(y(20),y(21),H,ur(1,1,1),ur(1,1,2));
  T=inter121(T,range121(max(0,tl),min(20,th)));Td=inter121(Td,range121(dl,dh));
 end
 Tm=max(abs(T(:)));ml=P.m*P.cableL;oldMax=Tm/ml;OL=norm(ol0)+H*oldMax;OL=OL+64*eps(max(1,OL));
 if c.guard>=28
  F1=max(abs(Td(:)))+Tm*O;
  % Both bounds hold on the same full interval; no numerical prediction.
  crossBound=(norm(cross(q0,y(20)*R0(:,3)))+H*(OL*Tm+F1))/ml;
  crossBound=crossBound+128*eps(max(1,crossBound));oldMax=min(oldMax,crossBound);
  OL=min(OL,norm(ol0)+H*oldMax+128*eps(max(1,OL)));
 end
 odmax=ta./P.J+abs([P.J(3)-P.J(2);P.J(1)-P.J(3);P.J(2)-P.J(1)])./P.J*O^2/2;odmax=odmax+64*eps(max(1,odmax));
 om=inter121(add121(iv121(om0),mul121(si,range121(-odmax,odmax))),range121(-O*ones(3,1),O*ones(3,1)));
 % Enclose initial floating point rotation (mathematical exact unit state assumed).
 R0i=range121(R0(:)-16*eps,R0(:)+16*eps);Rspan=H*O*ones(9,1);
 if c.guard>=28
  omm=max(abs(om(:,:,1)),abs(om(:,:,2)));rs=H*min(O,sqrt(omm([2 3 1]).^2+omm([3 1 2]).^2));rs=rs+128*eps(max(1,rs));Rspan=repelem(rs,3);
 end
 R=inter121(add121(R0i,range121(-Rspan,Rspan)),range121(-ones(9,1),ones(9,1)));
 q=inter121(add121(iv121(q0),range121(-H*OL*ones(3,1),H*OL*ones(3,1))),range121(-ones(3,1),ones(3,1)));
 if c.guard>=28,olspan=H*oldMax;else,olspan=H*Tm/(P.m*P.cableL);end
 ol=add121(iv121(ol0),range121(-olspan*ones(3,1),olspan*ones(3,1)));
 % Two fixed enclosure contractions (not numerical time steps). If X is a
 % valid tube then x0+[0,H]*f(X,U) is also one. Intersect valid tubes.
 nContract=2;if c.guard==24||c.guard>=26,nContract=1;end
 for it=1:nContract
  od=gyro121(om,urTau121(ur,a.tz),ji,gyro);
  rd=cat(1,mat121(R,cross121(om,iv121([1;0;0]))),mat121(R,cross121(om,iv121([0;1;0]))),mat121(R,cross121(om,iv121([0;0;1]))));
  qd=cross121(ol,q);old=neg121(mul121(mi,cross121(q,mul121(T,R(7:9,:,:)))));
  om=inter121(om,add121(iv121(om0),mul121(si,od)));R=inter121(R,add121(R0i,mul121(si,rd)));
  q=inter121(q,add121(iv121(q0),mul121(si,qd)));ol=inter121(ol,add121(iv121(ol0),mul121(si,old)));
 end
 % Derivatives of body axis and cable, with constant held torque and ddT.
 e3=iv121([0;0;1]);od=gyro121(om,tau,ji,gyro);
 odd=mul121(gyro,add121(mul121(od([2 3 1],:,:),om([3 1 2],:,:)),mul121(om([2 3 1],:,:),od([3 1 2],:,:))));
 t1=cross121(om,e3);t2=add121(cross121(om,t1),cross121(od,e3));
 t3=add121(cross121(om,t2),add121(cross121(od,t1),add121(cross121(om,cross121(od,e3)),cross121(odd,e3))));
 b=R(7:9,:,:);bd=mat121(R,t1);bdd=mat121(R,t2);bddd=mat121(R,t3);
 f=mul121(T,b);fd=add121(mul121(Td,b),mul121(T,bd));
 fdd=add121(mul121(nu,b),add121(mul121(iv121(2),mul121(Td,bd)),mul121(T,bdd)));
 fddd=add121(mul121(iv121(3),add121(mul121(nu,bd),mul121(Td,bdd))),mul121(T,bddd));
 v=cross121(ol,q);old=neg121(mul121(mi,cross121(q,f)));
 ac=add121(cross121(old,q),cross121(ol,v));oldd=neg121(mul121(mi,add121(cross121(v,f),cross121(q,fd))));
 jerk=add121(cross121(oldd,q),add121(mul121(iv121(2),cross121(old,v)),cross121(ol,ac)));
 olddd=neg121(mul121(mi,add121(cross121(ac,f),add121(mul121(iv121(2),cross121(v,fd)),cross121(q,fdd)))));
 snap=add121(cross121(olddd,q),add121(mul121(iv121(3),add121(cross121(oldd,v),cross121(old,ac))),cross121(ol,jerk)));
 % FQdot = BQddot + kQ*BQdot. Negative squares bounded by secant.
 cq2=iv121(2*c.cQ);omxy=om(1:2,:,:);odxy=od(1:2,:,:);
 BQd=sub121(bd(3,:,:),mul121(cq2,dot121(omxy,odxy)));
 if c.guard==29,nq=negsqcenter122(odxy);else,nq=negsq121(odxy);end
 BQdd=add121(sub121(bdd(3,:,:),mul121(cq2,dot121(omxy,odd(1:2,:,:)))),mul121(cq2,nq));
 FQd=add121(BQdd,mul121(iv121(c.kQ),BQd));
 % Backstep E, z, e. These formulas are the exact derivatives of REV119.
 z=sub121(sub121(mul121(fi,f),e3),mul121(iv121(c.kap),v));
 zd=sub121(mul121(fi,fd),mul121(iv121(c.kap),ac));
 zdd=sub121(mul121(fi,fdd),mul121(iv121(c.kap),jerk));
 zddd=sub121(mul121(fi,fddd),mul121(iv121(c.kap),snap));
 mui=recip121(iv121(c.mu));kb=iv121(c.kb);mu=iv121(c.mu);nb=iv121(c.nuB);
 ee=add121(sub121(zd,mul121(mui,v)),mul121(kb,z));
 ed=add121(sub121(zdd,mul121(mui,ac)),mul121(kb,zd));
 edd=add121(sub121(zddd,mul121(mui,jerk)),mul121(kb,zdd));
 % Exact cancellation on |q|=1, q dot v=0: Ed = v dot (f/Tref-e3).
 if c.guard==21
  fn=sub121(mul121(fi,f),e3);
  Ed=dot121(v,fn);Edd=add121(dot121(ac,fn),dot121(v,mul121(fi,fd)));
  Bd=sub121(sub121(Ed,mul121(mu,dot121(z,zd))),mul121(nb,dot121(ee,ed)));
  Bdd=add121(sub121(Edd,mul121(mu,add121(dot121(zd,zd),dot121(z,zdd)))),mul121(nb,sub121(negsq121(ed),dot121(ee,edd))));
  FLd=add121(Bdd,mul121(kb,Bd));
 else
  % Bdot = g - nuB * e dot ed, with g=kap*v^2+mu*kb*z^2-mu*z dot e.
  % Fdot = gdot+kb*g -nuB*(ed^2+e dot (edd+kb*ed)).
  g=sub121(add121(mul121(iv121(c.kap),dot121(v,v)),mul121(mul121(mu,kb),dot121(z,z))),mul121(mu,dot121(z,ee)));
  gd=sub121(add121(mul121(iv121(2*c.kap),dot121(v,ac)),mul121(iv121(2*c.mu*c.kb),dot121(z,zd))),mul121(mu,add121(dot121(zd,ee),dot121(z,ed))));
  if c.guard==29,nl=negsqcenter122(ed);else,nl=negsq121(ed);end
  FLd=add121(add121(gd,mul121(kb,g)),mul121(nb,sub121(nl,dot121(ee,add121(edd,mul121(kb,ed))))));
 end
 if c.guard>=23&&any(D>0),L=cat(1,signrows121(FQd),signrows121(FLd));else,L=[robust121(FQd);robust121(FLd)];end
 assert(all(isfinite(L(:))),'CBF_REAL_ANGLE_SD:BoundNonfinite');
end

function b=negsqcenter122(a)
% a = a0 + sum aj*zj, |zj|<=1. For fixed actual coefficients,
% (sum aj*zj)^2 <= (sum Mj)*sum Mj*|zj|, Mj>=|aj|.
% Use lower constant -max(a0^2); retain affine cross term and absorb the
% |zj| penalty by widening each interval coefficient symmetrically.
a=affconstif121(a);ac=a(:,1,:);aj=a(:,2:4,:);
M=max(abs(aj(:,:,1)),abs(aj(:,:,2)));S=sum(M,2);S=S+8*eps(max(1,S));
pen=S.*M;pen=pen+8*eps(max(abs(pen),realmin));
cc=mul121(iv121(-2),mul121(ac,aj));
cc=out121(cc(:,:,1)-pen,cc(:,:,2)+pen);
v=max(abs(ac(:,:,1)),abs(ac(:,:,2)));v=v.^2;cv=out121(-v,-v);
b=sum121(cat(2,cv,cc));
end

function [L,meta]=hybridbox123(r,a,c,C,D)
% All certificates valid on SAME box; no reuse of fixed-input proof when
% optimizing a different input. Selection uses center only for performance;
% it never asserts one envelope dominates the other everywhere.
B=bodytaylor123(a,c,C,D);meta=[1,0,0];
if c.guard==34
 ml=cableuniform123(a,c,C,D);
 j=find(strcmp(r.names,'CABLE_TILT'),1);fmin=r.b(j)+r.A(j,:)*C-sum(abs(r.A(j,:).*D.'));
 scale=max([abs(r.b(j)),abs(r.A(j,:).*a.S.'),1e-12]);
 % Uniform certificate for every candidate in the local box. Then the
 % full interval routine is unnecessary; still enforce body Taylor rows.
 if min(fmin,fmin-a.H*ml)>=5e-8*scale
  L=cat(1,B,repmat(reshape([-ml,0,0,0],1,4,1),1,1,8));meta=[0,1,1];return;
 end
end
cc=c;cc.guard=27;L=slopelower121(a,cc,C,D);
if size(L,3)==1,L=repmat(L,1,1,8);end
if min(B(1,1,:))>min(L(1,1,:)),L(1,:,:)=B;meta(2)=1;end
end

function ML=cableuniform123(a,c,C,D)
% Uniform extension of the existing fixed-input norm certificate. Initial
% ed uncertainty is bounded analytically by ||delta fdd||/Tref. Everything
% else uses bounds valid on the complete input box. No numerical prediction.
y=a.y;P=a.P;H=a.H;J=P.J;ml=P.m*P.cableL;Tr=ml/(2*c.cL);
om0=y(5:7);tau=[C(2:3);a.tz];tm=abs(tau)+[D(2:3);0];R=rot119(y(1:4));b0=R(:,3);q0=y(14:16);ol0=y(17:19);
[tl,th,dl,dh]=thrusttube122(y(20),y(21),H,C(1)-D(1),C(1)+D(1));
Tm=min(20,max(abs([tl,th])));Td=max(abs([dl,dh]));numax=abs(C(1))+D(1);
O=(sqrt(sum(J.*om0.^2))+H*sqrt(sum(tm.^2./J)))/sqrt(min(J));O=O+128*eps(max(1,O));
g=(J([2 3 1])-J([3 1 2]))./J;Od=norm(tm./J)+norm(g)*O^2/2;Od=Od+128*eps(max(1,Od));
Odd=2*norm(g)*O*Od;Ot=min(O,norm(om0(1:2))+H*Od);
B1=Ot;B2=O*Ot+Od;B3=O*B2+2*Od*Ot+O*Od+Odd;
F1=Td+Tm*B1;F2=numax+2*Td*B1+Tm*B2;F3=3*numax*B1+3*Td*B2+Tm*B3;
f0=y(20)*b0;olD=Tm/ml;OL=norm(ol0)+H*olD;
olD=min(olD,(norm(cross(q0,f0))+H*(OL*Tm+F1))/ml);OL=min(OL,norm(ol0)+H*olD);
V=OL;Ac=olD+OL*V;olDD=(V*Tm+F1)/ml;Je=olDD+2*olD*V+OL*Ac;olDDD=(Ac*Tm+2*V*F1+F2)/ml;Sn=olDDD+3*olDD*V+3*olD*Ac+OL*Je;
v0=cross(ol0,q0);old0=-cross(q0,f0)/ml;ac0=cross(old0,q0)+cross(ol0,v0);
od0=(tau-cross(om0,J.*om0))./J;bd0=R*cross(om0,[0;0;1]);bdd0=R*(cross(om0,cross(om0,[0;0;1]))+cross(od0,[0;0;1]));
fd0=y(21)*b0+y(20)*bd0;fdd0=C(1)*b0+2*y(21)*bd0+y(20)*bdd0;
oldd0=-(cross(v0,f0)+cross(q0,fd0))/ml;je0=cross(oldd0,q0)+2*cross(old0,v0)+cross(ol0,ac0);
z0=f0/Tr-[0;0;1]-c.kap*v0;zd0=fd0/Tr-c.kap*ac0;zdd0=fdd0/Tr-c.kap*je0;
e0=zd0-v0/c.mu+c.kb*z0;ed0=zdd0-ac0/c.mu+c.kb*zd0;
% Only fdd0 depends on w in ed0, and initial jerk is independent of w.
er=(D(1)+abs(y(20))*norm(D(2:3)./J(1:2)))/Tr;
Zdd=F2/Tr+c.kap*Je;Zddd=F3/Tr+c.kap*Sn;
Zd=min(F1/Tr+c.kap*Ac,norm(zd0)+H*Zdd);Z=min(Tm/Tr+1+c.kap*V,norm(z0)+H*Zd);
Edd=Zddd+Je/c.mu+c.kb*Zdd;Ed=min(Zdd+Ac/c.mu+c.kb*Zd,norm(ed0)+er+H*Edd);Ee=min(Zd+V/c.mu+c.kb*Z,norm(e0)+H*Ed);
ML=2*c.kap*V*Ac+2*c.mu*c.kb*Z*Zd+c.mu*(Zd*Ee+Z*Ed)+c.kb*c.mu*Z*Ee+c.nuB*(Ed^2+Ee*(Edd+c.kb*Ed));
ML=ML+512*eps(max(1,ML));
end

function L=slopelower120(a,c,C,D)
 % Exact real-arithmetic interval enclosure of Fdot for both angles.
 % Each array is n x (1 or 4) x 2: constant/affine coefficients, lower/upper.
 % Affine independent variables z in [-1,1]^3; multiply only by state-only terms.
 P=a.P;H=a.H;y=a.y;J=iv120(P.J);ji=recip120(J);mi=recip120(mul120(iv120(P.m),iv120(P.cableL)));
 % Tref as defined in REV119 backrow, fixed for this hold.
 Tref=P.m*P.cableL/(2*c.cL);fi=recip120(iv120(Tref));
 % Physical tube: energy bound for angular speed, unit q/R, thrust in [0,20].
 ta=[abs(C(2:3))+D(2:3);abs(a.tz)];
 O=(sqrt(sum(P.J.*y(5:7).^2))+H*sqrt(sum(ta.^2./P.J)))/sqrt(min(P.J));
 O=O+64*eps(max(1,O));
 R0=rot119(y(1:4));om0=y(5:7);q0=y(14:16);ol0=y(17:19);
 si=range120(0,H);s2=mul120(iv120(.5),mul120(si,si));
 U=aff120(C,D);nu=U(1,:,:);tau=cat(1,U(2:3,:,:),affconst120(iv120(a.tz)));
 ur=rangeaff120(U);T=add120(iv120(y(20)),add120(mul120(si,iv120(y(21))),mul120(s2,ur(1,:,:))));T=inter120(T,range120(0,20));
 Td=add120(iv120(y(21)),mul120(si,ur(1,:,:)));
 Tm=max(abs(T(:)));OL=norm(ol0)+H*Tm/(P.m*P.cableL);OL=OL+64*eps(max(1,OL));
 odmax=ta./P.J+abs([P.J(3)-P.J(2);P.J(1)-P.J(3);P.J(2)-P.J(1)])./P.J*O^2/2;odmax=odmax+64*eps(max(1,odmax));
 om=inter120(add120(iv120(om0),mul120(si,range120(-odmax,odmax))),range120(-O*ones(3,1),O*ones(3,1)));
 % Enclose initial floating point rotation (mathematical exact unit state assumed).
 R0i=range120(R0(:)-16*eps,R0(:)+16*eps);R=inter120(add120(R0i,range120(-H*O*ones(9,1),H*O*ones(9,1))),range120(-ones(9,1),ones(9,1)));
 q=inter120(add120(iv120(q0),range120(-H*OL*ones(3,1),H*OL*ones(3,1))),range120(-ones(3,1),ones(3,1)));
 ol=add120(iv120(ol0),range120(-H*Tm/(P.m*P.cableL)*ones(3,1),H*Tm/(P.m*P.cableL)*ones(3,1)));
 % Two fixed enclosure contractions (not numerical time steps). If X is a
 % valid tube then x0+[0,H]*f(X,U) is also one. Intersect valid tubes.
 for it=1:2
  od=mul120(ji,sub120(urTau120(ur,a.tz),cross120(om,mul120(J,om))));
  rd=cat(1,mat120(R,cross120(om,iv120([1;0;0]))),mat120(R,cross120(om,iv120([0;1;0]))),mat120(R,cross120(om,iv120([0;0;1]))));
  qd=cross120(ol,q);old=neg120(mul120(mi,cross120(q,mul120(T,R(7:9,:,:)))));
  om=inter120(om,add120(iv120(om0),mul120(si,od)));R=inter120(R,add120(R0i,mul120(si,rd)));
  q=inter120(q,add120(iv120(q0),mul120(si,qd)));ol=inter120(ol,add120(iv120(ol0),mul120(si,old)));
 end
 % Derivatives of body axis and cable, with constant held torque and ddT.
 e3=iv120([0;0;1]);od=mul120(ji,sub120(tau,cross120(om,mul120(J,om))));
 odd=neg120(mul120(ji,add120(cross120(od,mul120(J,om)),cross120(om,mul120(J,od)))));
 t1=cross120(om,e3);t2=add120(cross120(om,t1),cross120(od,e3));
 t3=add120(cross120(om,t2),add120(cross120(od,t1),add120(cross120(om,cross120(od,e3)),cross120(odd,e3))));
 b=R(7:9,:,:);bd=mat120(R,t1);bdd=mat120(R,t2);bddd=mat120(R,t3);
 f=mul120(T,b);fd=add120(mul120(Td,b),mul120(T,bd));
 fdd=add120(mul120(nu,b),add120(mul120(iv120(2),mul120(Td,bd)),mul120(T,bdd)));
 fddd=add120(mul120(iv120(3),add120(mul120(nu,bd),mul120(Td,bdd))),mul120(T,bddd));
 v=cross120(ol,q);old=neg120(mul120(mi,cross120(q,f)));
 ac=add120(cross120(old,q),cross120(ol,v));oldd=neg120(mul120(mi,add120(cross120(v,f),cross120(q,fd))));
 jerk=add120(cross120(oldd,q),add120(mul120(iv120(2),cross120(old,v)),cross120(ol,ac)));
 olddd=neg120(mul120(mi,add120(cross120(ac,f),add120(mul120(iv120(2),cross120(v,fd)),cross120(q,fdd)))));
 snap=add120(cross120(olddd,q),add120(mul120(iv120(3),add120(cross120(oldd,v),cross120(old,ac))),cross120(ol,jerk)));
 % FQdot = BQddot + kQ*BQdot. Negative squares bounded by secant.
 cq2=iv120(2*c.cQ);omxy=om(1:2,:,:);odxy=od(1:2,:,:);
 BQd=sub120(bd(3,:,:),mul120(cq2,dot120(omxy,odxy)));
 BQdd=add120(sub120(bdd(3,:,:),mul120(cq2,dot120(omxy,odd(1:2,:,:)))),mul120(cq2,negsq120(odxy)));
 FQd=add120(BQdd,mul120(iv120(c.kQ),BQd));
 % Backstep E, z, e. These formulas are the exact derivatives of REV119.
 z=sub120(sub120(mul120(fi,f),e3),mul120(iv120(c.kap),v));
 zd=sub120(mul120(fi,fd),mul120(iv120(c.kap),ac));
 zdd=sub120(mul120(fi,fdd),mul120(iv120(c.kap),jerk));
 zddd=sub120(mul120(fi,fddd),mul120(iv120(c.kap),snap));
 mui=recip120(iv120(c.mu));kb=iv120(c.kb);mu=iv120(c.mu);nb=iv120(c.nuB);
 ee=add120(sub120(zd,mul120(mui,v)),mul120(kb,z));
 ed=add120(sub120(zdd,mul120(mui,ac)),mul120(kb,zd));
 edd=add120(sub120(zddd,mul120(mui,jerk)),mul120(kb,zdd));
 Ed=sub120(neg120(v(3,:,:)),mul120(iv120(2*c.cL),dot120(v,ac)));
 Edd=sub120(neg120(ac(3,:,:)),mul120(iv120(2*c.cL),add120(dot120(ac,ac),dot120(v,jerk))));
 Bd=sub120(sub120(Ed,mul120(mu,dot120(z,zd))),mul120(nb,dot120(ee,ed)));
 Bdd=add120(sub120(Edd,mul120(mu,add120(dot120(zd,zd),dot120(z,zdd)))),mul120(nb,sub120(negsq120(ed),dot120(ee,edd))));
 FLd=add120(Bdd,mul120(kb,Bd));
 L=[robust120(FQd);robust120(FLd)];assert(all(isfinite(L(:))),'CBF_REAL_ANGLE_SD:BoundNonfinite');
end

function r=urTau120(u,tz),r=cat(1,u(2:3,:,:),iv120(tz));end

function a=iv120(x),x=x(:);a=cat(3,x,x);end

function a=range120(l,h),a=out120(l(:),h(:));end

function a=out120(l,h)
 a=cat(3,l-eps(max(abs(l),realmin)),h+eps(max(abs(h),realmin)));z=l==0&h==0;
 % Do not zero underflow products; eps padding remains safe. Exact zero
 % coefficient identities are handled explicitly by multiplication/addition.
 assert(all(isfinite(a(:)))&&all(l(:)<=h(:)),'CBF_REAL_ANGLE_SD:Interval');
end

function a=aff120(C,D),x=[C(:),diag(D(:))];a=cat(3,x,x);end

function a=affconst120(a),a=cat(2,a,zeros(size(a,1),3,2));end

function a=expand120(a,b),if size(a,2)==1&&size(b,2)==4,a=affconst120(a);end,end

function c=add120(a,b)
 a=expand120(a,b);b=expand120(b,a);c=out120(a(:,:,1)+b(:,:,1),a(:,:,2)+b(:,:,2));
end

function b=neg120(a),b=-a(:,:,[2,1]);end

function c=sub120(a,b),c=add120(a,neg120(b));end

function c=mul120(a,b)
 assert(size(a,2)==1||size(b,2)==1,'CBF_REAL_ANGLE_SD:NonAffineProduct');
 p=cat(3,a(:,:,1).*b(:,:,1),a(:,:,1).*b(:,:,2),a(:,:,2).*b(:,:,1),a(:,:,2).*b(:,:,2));c=out120(min(p,[],3),max(p,[],3));
end

function b=recip120(a),assert(all(a(:)>0));b=out120(1./a(:,:,2),1./a(:,:,1));end

function c=inter120(a,b)
 l=max(a(:,:,1),b(:,:,1));h=min(a(:,:,2),b(:,:,2));assert(all(l(:)<=h(:)),'CBF_REAL_ANGLE_SD:EmptyTube');c=cat(3,l,h);
end

function c=cross120(a,b)
 c=sub120(mul120(a([2 3 1],:,:),b([3 1 2],:,:)),mul120(a([3 1 2],:,:),b([2 3 1],:,:)));
end

function s=sum120(a)
 s=a(1,:,:);for i=2:size(a,1),s=add120(s,a(i,:,:));end
end

function c=dot120(a,b),c=sum120(mul120(a,b));end

function c=mat120(R,v)
 c=add120(mul120(R(1:3,:,:),v(1,:,:)),add120(mul120(R(4:6,:,:),v(2,:,:)),mul120(R(7:9,:,:),v(3,:,:))));
end

function b=rangeaff120(a)
 a=affconstif120(a);r=iv120(zeros(size(a,1),1));for j=2:4,r=add120(r,range120(zeros(size(a,1),1),max(abs(a(:,j,1)),abs(a(:,j,2)))));end
 b=add120(a(:,1,:),cat(3,-r(:,:,2),r(:,:,2)));
end

function a=affconstif120(a),if size(a,2)==1,a=affconst120(a);end,end

function b=negsq120(a)
 % For every component l<=a(z)<=h: -a^2 >= -(l+h)*a+lh.
 r=rangeaff120(a);l=iv120(r(:,:,1));h=iv120(r(:,:,2));b=sum120(sub120(mul120(l,h),mul120(add120(l,h),a)));
end

function v=robust120(a)
 % For affine interval coefficients, pick slope midpoint and subtract
 % each coefficient radius, valid for all normalized input coordinates.
 a=affconstif120(a);lo=a(1,2:4,1);hi=a(1,2:4,2);m=lo+(hi-lo)/2;
 rad=max(m-lo,hi-m);b=a(1,1,1);for j=1:3,b=b-rad(j);b=b-eps(max(abs(b),realmin));end
 v=[b,m];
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


function c=cfg124()
% Fixed as tested (P0); Tref uses actual m*l/(2*cL) in each hold.
c=struct('kind','NEW','cableKind','BACK','cQ',.0105,'kQ',4, ...
 'cL',.762*2/(2*(.762+.14)*9.81),'mu',.25,'nuB',.005,'kap',.1,'kb',4,'guard',32);
end

function r=rows119(z,o,c) %#ok<INUSD>
 r=z;r.A=zeros(0,3);r.b=[];r.names={};r.stages={};r.h=[];r.hTaylor={};
 for j=1:numel(z.names)
  if strcmp(z.names{j},'BODY_TILT')
   om=z.omegaTaylor(1:2,1);omd=z.omegaTaylor(1:2,2);
   B=z.hTaylor{j}(1)-c.cQ*(om.'*om);dB=z.hTaylor{j}(2)-2*c.cQ*(om.'*omd);
   aa=-2*c.cQ*om.'*z.omegaA(1:2,:);
   r=append119(r,z.names{j},[B;dB+c.kQ*B],aa,z.h(j),z.hTaylor{j},z.w);
  elseif strcmp(z.names{j},'CABLE_TILT')
   [s,aa]=backrow119(z,c,j);r=append119(r,z.names{j},s,aa,z.h(j),z.hTaylor{j},z.w);
  else,error('CBF_REAL_ANGLE_SD:UnexpectedAngle');end
 end
 r.lower=[];r.last=zeros(numel(r.stages),1);for j=1:numel(r.stages),s=r.stages{j};r.lower=[r.lower;s(1:end-1)];r.last(j)=s(end);end
 assert(all(isfinite([r.A(:);r.b;r.lower])),'CBF_REAL_ANGLE_SD:Nonfinite');
end

function r=append119(r,n,s,A,h,v,w)
 r.names{end+1}=n;r.stages{end+1}=s(:);r.A(end+1,:)=A;r.b(end+1,1)=s(end)-A*w;r.h(end+1,1)=h;r.hTaylor{end+1}=v;
end

function [st,A]=backrow119(z,c,j)
 % All derivatives from the original 3D model. Force f=T*b3, not virtual input.
 % E=h-cL|qdot|^2; fref scale m*l/(2*cL), fixed during hold.
 Tref=z.ml/(2*c.cL);v=-z.cableAxisTaylor(:,2);a=-2*z.cableAxisTaylor(:,3);jerk=-6*z.cableAxisTaylor(:,4);
 f=z.forceTaylor(:,1)/Tref;fd=z.forceTaylor(:,2)/Tref;fdd=2*z.forceTaylor(:,3)/Tref;
 zz=f-[0;0;1]-c.kap*v;zd=fd-c.kap*a;zdd=fdd-c.kap*jerk;
 ee=zd-v/c.mu+c.kb*zz;ed=zdd-a/c.mu+c.kb*zd;
 E=z.hTaylor{j}(1)-c.cL*dot(v,v);dE=z.hTaylor{j}(2)-2*c.cL*dot(v,a);
 B1=E-.5*c.mu*dot(zz,zz);B2=B1-.5*c.nuB*dot(ee,ee);
 dB2=dE-c.mu*dot(zz,zd)-c.nuB*dot(ee,ed);
 st=[E;B1;B2;dB2+c.kb*B2];A=-c.nuB*ee.'*z.forceA/Tref;
end

function r=anglefast119(a,w,c)
 % Exact time derivatives at an angular state, independent of RK4 prediction.
 y=a.y;P=a.P;R=rot119(y(1:4));e=R(:,3);om=y(5:7);J=P.J;ml=P.m*P.cableL;
 omd=([w(2:3);a.tz]-cross(om,J.*om))./J;ed=R*cross(om,[0;0;1]);edd=R*(cross(om,cross(om,[0;0;1]))+cross(omd,[0;0;1]));
 f=y(20)*e;fd=y(21)*e+y(20)*ed;fdd=w(1)*e+2*y(21)*ed+y(20)*edd;
 q=y(14:16);ol=y(17:19);v=cross(ol,q);old=-cross(q,f)/ml;acc=cross(old,q)+cross(ol,v);oldd=-(cross(v,f)+cross(q,fd))/ml;
 jerk=cross(oldd,q)+2*cross(old,v)+cross(ol,acc);olddd=-(cross(acc,f)+2*cross(v,fd)+cross(q,fdd))/ml;
 snap=cross(olddd,q)+3*cross(oldd,v)+3*cross(old,acc)+cross(ol,jerk);
 Db=[zeros(3,1),-R(:,2)/J(1),R(:,1)/J(2)];G=[e,y(20)*Db(:,2:3)];Dp=-(eye(3)-q*q.')*G/ml;
 b=[e(3)-cosd(a.o.bodyDeg),ed(3),edd(3)/2,0,0];l=-[q(3),v(3),acc(3)/2,jerk(3)/6,snap(3)/24];l(1)=l(1)-cosd(a.o.cableDeg);
 z=struct('names',{{'BODY_TILT','CABLE_TILT'}},'h',[b(1);l(1)],'hTaylor',{{b,l}},'A',[Db(3,:);-Dp(3,:)],'b',[0;0],'stages',{{[b(1);0],[l(1);0]}},'w',w,'omegaTaylor',[om,omd],'omegaA',[zeros(3,1),[1/J(1);0;0],[0;1/J(2);0]],'bodyAxisTaylor',[e,ed,edd/2,zeros(3,2)],'bodyAxisA',Db,'cableAxisTaylor',-[q,v,acc/2,jerk/6,snap/24],'cableAxisA',-Dp,'forceTaylor',[f,fd,fdd/2],'forceA',G,'ml',ml);
 r=rows119(z,a.o,c);
end


function out=obs127(y,w,tauZ,P,G,parts,opt,plan)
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
J=jet127(y(1:19),y(20),y(21),w(1),[w(2:3);tauZ],P);X=J.extendedTaylor;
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

function jet = jet127(x,T,dT,ddT,tau,P)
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
