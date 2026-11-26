function report=CBF_ID3_PROTECTION_TEST_REV91(mode)
% UNIT: standalone synthetic tests (default). FLIGHT: stopped valid GUI log.
% Read-only unit test or post-flight audit. Flight mode needs a valid stopped app.
% No setup/Reload/GUI start, no path changes, no source replacements.
root=fileparts(mfilename('fullpath'));out=fullfile(root,'CBF_ID3_PROTECTION_REV91_RESULTS.zip');
tmp=tempname;mkdir(tmp);clean=onCleanup(@()rmdir(tmp,'s')); %#ok<NASGU>
report=struct('status','NOT_RUN','error','','scope','Independent unit or recorded-state QP comparison; not a new flight or sampled-data proof');
try
 if nargin<1 || isempty(mode),mode='unit';end
 assert(ischar(mode)||(isstring(mode)&&isscalar(mode)),'REV87:Mode','Use unit or flight.');
 if strcmpi(mode,'unit'),mode='unit';elseif strcmpi(mode,'flight'),mode='flight';else,error('REV87:Mode','Use unit or flight.');end
 report.mode=mode;
 assert(exist('CBF_REAL_D2T_ALL_EVAL','file')==2 && exist('CBF_REAL_D2T_JET','file')==2,'REV87:Path','Run mainGUI to initialize paths (no flight needed in unit mode), or use the documented specific paths.');
 for f={'CBF_REAL_D2T_ALL_EVAL','CBF_REAL_D2T_JET','CBF_REAL_D2T_INPUT_KERNEL','CBF_REAL_INIT','CBF_REAL_SCHEME_03_PAPER_EXTENSION','CBF_COMMON_GEOMETRY'}
  p=which(f{1}); assert(~isempty(p),'REV87:Path');copyfile(p,fullfile(tmp,['USED_',f{1},'.m']));
 end
 % Byte hashes ignoring CR only (avoid locale-dependent Japanese text decoding).
 assert(strcmp(hashfile86(which('CBF_REAL_D2T_ALL_EVAL')),'2d1ac7157b1b474015c410f132b67e74ed58077edefd672ce7dba6d1615c4ca5'),'REV87:Source','Active CBF_REAL_D2T_ALL_EVAL differs from original archive. Inspect USED source.');
 assert(strcmp(hashfile86(which('CBF_REAL_D2T_JET')),'ac687a6168edd51070f36b7067eebeb09e6d7868c87f2272666444b836a780c6'),'REV87:Source','Active CBF_REAL_D2T_JET differs from original archive. Inspect USED source.');
 assert(strcmp(hashfile86(which('CBF_REAL_D2T_INPUT_KERNEL')),'d2c4721a1eb6e89966602b41057725fd50d10be2865b33a1654b71d699844c0a'),'REV87:Source','Active CBF_REAL_D2T_INPUT_KERNEL differs from original archive. Inspect USED source.');
 assert(strcmp(hashfile86(which('CBF_REAL_INIT')),'0699cc22ef05cf5f5e203c8bee0cbc452f45bab6894b36510780ba9ac1e610e6'),'REV87:Source','Active CBF_REAL_INIT differs from original archive. Inspect USED source.');
 assert(strcmp(hashfile86(which('CBF_REAL_SCHEME_03_PAPER_EXTENSION')),'30242fd4566d5a5fea592fee10fd96d647574273dac536788852bb11f88ceb13'),'REV87:Source','Active CBF_REAL_SCHEME_03_PAPER_EXTENSION differs from original archive. Inspect USED source.');
 assert(strcmp(hashfile86(which('CBF_COMMON_GEOMETRY')),'bd5f8592b48f238c3647071d4ea07caf2a05f60c80036ffa4e37a40ef8622004'),'REV87:Source','Active CBF_COMMON_GEOMETRY differs from original archive. Inspect USED source.');
 assert(exist('quadprog','file')>0 && exist('linprog','file')>0,'REV87:Toolbox','Optimization Toolbox required.');
 if strcmp(mode,'unit')
  % Explicit REV82 synthetic baseline; not claimed to be live flight parameters.
  [P,cfg,visual]=baseline86();H=cfg.dt;G=geom85(P,cfg);o=opts85(cfg);
  report.cfg=cfg;report.P=P;report.visual=visual;report.parameterSource='REV82 synthetic baseline / archived ID3 settings';
  unit85(P,G,o,tmp);
  sn=synthetic86(P,G,o,cfg);
  V=zeros(numel(sn),7);for i=1:numel(sn),a=sn(i);V(i,:)=[a.k,2*atan2d(a.y(3),a.y(1)),atan2d(a.y(14),-a.y(16)),a.parts.center(1)-G.loadSafetyRadius-.5,a.y(11),a.y(20),a.y(21)];end
  writetable(array2table(V,'VariableNames',{'index','bodyPitchDeg','cableTiltDeg','loadGap','vx','T','Tdot'}),fullfile(tmp,'SYNTHETIC_STATES.csv'));report.syntheticCases=numel(sn);report.replayOK=0;report.scanRows=0;
  report.scope='SYNTHETIC ONLY: individual constructed states; no logged flight, no new trajectory';
 else
 assert(evalin('base','exist(''app'',''var'')==1'),'REV87:NoApp','Run original GUI flight, stop, do not Reload.');
 app=evalin('base','app');
 assert(isa(app,'SimExp')&&isscalar(app)&&isvalid(app),'REV87:DeletedApp','GUI app is deleted. Keep original GUI open after flight, no Reload/close; or run unit mode.');
 % REV89: use public stopped-GUI predicates, as documented in REV57.
 % fStart and isReady are PRIVATE SimExp properties. Do not read/write them.
 timer0=app.update_timer;
 gate=struct('timerEmpty',isempty(timer0),'startButtonRestored',false, ...
     'phaseStoppedOrEmpty',false,'previousPhaseStopped',false,'loggerCount',NaN);
 gate.startButtonRestored=isgraphics(app.StartButton)&&startsWith(string(app.StartButton.Text),"Start");
 gate.phaseStoppedOrEmpty=isempty(app.cha)||strcmp(char(app.cha),'s');
 gate.previousPhaseStopped=strcmp(char(app.cha0),'s');
 gate.loggerCount=app.logger.k;
 report.guiGate=gate;
 fidGate=fopen(fullfile(tmp,'GUI_GATE.txt'),'w');
 fprintf(fidGate,'%s',evalc('disp(gate)'));fclose(fidGate);
 assert(gate.timerEmpty&&gate.startButtonRestored&&gate.phaseStoppedOrEmpty&&gate.previousPhaseStopped, ...
     'REV89:Running','Normal stop required. See GUI_GATE.txt. Keep GUI open; do not Reload.');
 hlc=app.agent(1).controller.hlc_suspended;cfg=hlc.cbfConfig;
 assert(cfg.cbfId==3,'REV87:ID','ID3 required');assert(~isfield(cfg,'paperPayloadProtectMode'),'REV87:OldOverride','REV84 override config detected. Use original GUI.');
 assert(strcmp(cfg.paperPlaneMethod,'CENTER'),'REV87:Mode','This test is scoped to current CENTER baseline.');
 H=cfg.dt;assert(abs(H-.025)<1e-12,'REV87:Dt','Expected 25 ms baseline.');
 pv=double(app.agent(1).parameter.get(["mass","jx","jy","jz","gravity","loadmass","cableL"]));pv=pv(:);
 P=struct('m',pv(1),'J',pv(2:4),'gravity',pv(5),'mL',pv(6),'cableL',pv(7),'dstx',0,'dsty',0);
 G=geom85(P,cfg);o=opts85(cfg); report.cfg=cfg;report.P=P;
 param=app.agent(1).parameter; visual=struct('Lx',param.Lx,'Ly',param.Ly,'rotor',param.rotor_r,'load',param.Length);
 report.visual=visual;
 % Unit tests: all 8 shape flags, both sphere kinds, ground gate, no parts.
 unit85(P,G,o,tmp);
 % Actual LOGGER entries; no controller calls or live handle writes.
 D=app.logger.Data;L=D.agent(1);n=min([app.logger.k,numel(D.t),numel(L.controller.result),numel(L.estimator.result),numel(L.sensor.result)]);
 assert(n>5,'REV87:NoFlight','No completed flight. Start original GUI and stop after flight.');
 scan=cell(0,5);sn=struct('k',{},'t',{},'y',{},'P',{},'parts',{},'cb',{},'w',{},'tz',{},'raw',{});
 for k=5:n
  try
   cr=L.controller.result{k};if ~isfield(cr,'cbf'),continue;end;cb=cr.cbf;
   if ~isfield(cb,'paperHold')||isempty(cb.paperHold)||~isfield(cb.paperHold,'active')||~cb.paperHold.active,continue;end
   assert(cb.success&&isfield(cb,'paperHOCBFResidual')&&~isempty(cb.paperHOCBFResidual),'REV87:Uncertified','Logged failure or empty rows');
   assert(isfield(cr,'x')&&numel(cr.x)==19,'REV87:State');x=double(cr.x(:));
   est=L.estimator.result{k}.state; PP=P;PP.mL=double(est.mL);assert(PP.mL>0,'REV87:Mass');
   assert(abs(norm(x(1:4))-1)<=cfg.paperStateProjectionLimit&&abs(norm(x(14:16))-1)<=cfg.paperStateProjectionLimit,'REV87:Manifold');
   x(1:4)=x(1:4)/norm(x(1:4));x(14:16)=x(14:16)/norm(x(14:16));
   hold0=cb.paperHold; y=[x;hold0.T0;hold0.q0];u=double(L.input{k}(:));w=[hold0.nu;u(2:3)];tz=u(4);
   obs=L.sensor.result{k}.cbfObservedWorld;parts=obs.parts;
   assert(~isfield(obs,'dynamicIndices')||isempty(obs.dynamicIndices),'REV87:Dynamic');
   assert(numel(parts)==cb.observedParts,'REV87:Parts');
   gg=geom85(PP,cfg);oo=o;oo.groundEnabled=logical(cb.groundActive);
   old=CBF_REAL_D2T_ALL_EVAL(y,w,tz,PP,gg,parts,oo,cb.paperPlanePlan);
   e=max([scaled85(old.A,cb.paperControlEffect),scaled85(old.lower,cb.paperAllLowerStages),scaled85(old.last,cb.paperHOCBFResidual)]);
   assert(isequal(old.names,cb.constraintNames)&&e<1e-7,'REV87:Replay','Logged row replay mismatch');
   sn(end+1)=struct('k',k,'t',double(D.t(k)),'y',y,'P',PP,'parts',parts,'cb',cb,'w',w,'tz',tz,'raw',double(cb.nominalRaw(:))); %#ok<AGROW>
   scan(end+1,:)={k,double(D.t(k)),"OK",e,numel(parts)}; %#ok<AGROW>
  catch ME
   scan(end+1,:)={k,double(D.t(k)),string(ME.identifier)+": "+string(ME.message),NaN,NaN}; %#ok<AGROW>
  end
 end
 writetable(cell2table(scan,'VariableNames',{'index','time','status','replayError','parts'}),fullfile(tmp,'SCAN.csv'));
 report.replayOK=numel(sn);report.scanRows=size(scan,1);assert(~isempty(sn),'REV87:Replay','No exact replay snapshots. See SCAN.csv.');
 end
 % Sample chronological records, plus first obstacle and deepest clearance.
 kobs=find(arrayfun(@(s)~isempty(s.parts),sn));[~,imin]=min(arrayfun(@(s)min(s.cb.paperCurrentH),sn));
 idx=unique([1:10:numel(sn),numel(sn),imin,kobs(1:min(1,numel(kobs)))]);if strcmp(mode,'unit'),idx=1:numel(sn);end
 offsets=[0,.001,.005,.01,.025,.05,.10,.20,.30];results=cell(0,15);rows=cell(0,11);issues=cell(0,4);
 qopt=optimoptions('quadprog','Display','off');lopt=optimoptions('linprog','Display','none');
 for i=idx
  a=sn(i);gg=geom85(a.P,cfg);oo=o;oo.groundEnabled=logical(a.cb.groundActive);K=CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),H,cfg.paperThrustBounds);
  if ~K.ok,issues(end+1,:)={a.k,a.t,"ALL","Actuator kernel rejected snapshot"};continue;end
  lo=[K.nu(1);cfg.paperTorqueBounds(1:2,1)];hi=[K.nu(2);cfg.paperTorqueBounds(1:2,2)];S=cfg.paperControlScale(:);
  rho=a.cb.paperThrustRateRho;W=[1+4*rho;1;1];nom=[a.cb.paperNominalNuRaw;a.raw(2:3)];
  % legacy exact logged configuration vs linked load OFF, exact sphere, offsets
  for v=-2:numel(offsets)-1
   tt=tic;ot=oo;ot.cableObstacleEnabled=true;ot.offset=0;name="UNSET";
   try
   if v==-2
    name="LEGACY";zz=CBF_REAL_D2T_ALL_EVAL(a.y,zeros(3,1),a.tz,a.P,gg,a.parts,oo,a.cb.paperPlanePlan);
   else
    ot.loadSphereEnabled=v>=0;if v>=0,ot.offset=offsets(v+1);end
    if v==-1,name="LINKED_OFF";else,name="OFFSET_"+string(ot.offset);end
    zz=eval85(a.y,zeros(3,1),a.tz,a.P,gg,a.parts,ot);
   end
   [w,flag,mu]=solve85(zz,lo,hi,S,W,nom,qopt,lopt);ms=1000*toc(tt);minLowerStage=min([Inf;zz.lower(:)]);h=min([Inf;zz.h(:)]);
   res=NaN;te=NaN;cert=false;if all(isfinite(w)),res=min([Inf;zz.b+zz.A*w]);te=a.y(20)+H*a.y(21)+H^2*w(1)/2;cert=CBF_REAL_D2T_INPUT_KERNEL(a.y(20),a.y(21),H,cfg.paperThrustBounds,w(1));end
   results(end+1,:)={a.k,a.t,name,ot.offset,numel(zz.names),h,minLowerStage,mu,flag,res,w(1),w(2),w(3),te,cert}; %#ok<AGROW>
   for j=1:numel(zz.names)
    ss=zz.stages{j};rows(end+1,:)={a.k,a.t,name,string(zz.names{j}),zz.h(j),min(ss(1:end-1)),zz.A(j,1),zz.A(j,2),zz.A(j,3),norm(zz.A(j,:).*S.'),ms}; %#ok<AGROW>
   end
   catch ME
    issues(end+1,:)={a.k,a.t,name,string(ME.identifier)+": "+string(ME.message)}; %#ok<AGROW>
   end
  end
 end
 writetable(cell2table(issues,'VariableNames',{'index','time','mode','error'}),fullfile(tmp,'COMPARE_ERRORS.csv'));
 writetable(cell2table(results,'VariableNames',{'index','time','mode','epsilon','nRows','minH','minLower','lpMargin','qpFlag','minFinal','nu','tauX','tauY','Tend','actuatorCertified'}),fullfile(tmp,'COMPARE.csv'));
 writetable(cell2table(rows,'VariableNames',{'index','time','mode','row','h','minLower','A_nu','A_tx','A_ty','scaledAuthority','offlineMs'}),fullfile(tmp,'ROWS.csv'));
 report.comparedSnapshots=numel(idx);report.expectedComparisonRows=(2+numel(offsets))*numel(idx);report.comparisonRows=size(results,1);report.comparisonErrors=size(issues,1);assert(~isempty(results),'REV87:NoComparison','All comparisons failed.');
 % Exact Taylor coefficient calculation through 6, diagnostic only; no new plant.
 report.degreeAudit=degree91(sn,idx,cfg,o,tmp);
 hover91(P,cfg,o,tmp);
 % Preview and movie from recorded estimates, not a new flight.
 try
  draw85(sn,idx,imin,G,o,visual,tmp,mode);report.visualization='OK';
 catch ME
  report.visualization=getReport(ME,'extended','hyperlinks','off');
 end
 if strcmp(mode,'unit'),report.status='PASS_SYNTHETIC_ONLY';if report.comparisonErrors>0,report.status='PARTIAL_SYNTHETIC_ONLY';end;else,report.status='PASS_REPLAY_COMPARISON_ONLY';if report.replayOK~=report.scanRows||report.comparisonErrors>0,report.status='PARTIAL_REPLAY_COMPARISON';end;end
catch ME
 report.status='FAILED_OR_INCOMPLETE';report.error=getReport(ME,'extended','hyperlinks','off');
end
save(fullfile(tmp,'REPORT.mat'),'report');fid=fopen(fullfile(tmp,'REPORT.txt'),'w');fprintf(fid,'%s\n%s\n',report.status,evalc('disp(report)'));fclose(fid);
files=dir(tmp);files=files(~[files.isdir]);zp=[tempname(root),'.zip'];zip(zp,{files.name},tmp);movefile(zp,out,'f');disp(report);fprintf('Result ZIP: %s\n',out);
end
function [P,c,visual]=baseline86()
 P=struct('m',.762,'J',[.02237568;.02985236;.0480374],'gravity',9.81,'mL',.14009523265823515,'cableL',2,'dstx',0,'dsty',0);
 c=struct('cbfId',3,'dt',.025,'paperPlaneMethod','CENTER','paperDroneSphereEnabled',true,'paperLoadSphereEnabled',false, ...
 'paperBodyTiltEnabled',true,'paperCableTiltEnabled',true,'paperGroundEnabled',true,'paperTensionEnabled',false, ...
 'paperLambda',[2;4;8;16],'paperBodyTiltLambda',[2;2],'paperCableTiltLambda',[1;2;8;16], ...
 'paperGroundLambda',[2;4;8;16],'paperTensionLambda',[2;2],'paperBodyTiltMaxDeg',40,'paperCableTiltMaxDeg',60, ...
 'paperGroundZ',0,'paperTensionMinN',0,'paperCableRadiusM',.20,'paperCableAxialMarginM',.02, ...
 'paperThrustBounds',[0;20],'paperTorqueBounds',[-1,1;-1,1;-1,1],'paperControlScale',[100;1;1]);
 visual=struct('Lx',.195,'Ly',.195,'rotor',.0392,'load',.075);
end
function sn=synthetic86(P,G,o,cfg)
 % Cartesian grid of explicit independent states, not a time integration.
 sn=struct('k',{},'t',{},'y',{},'P',{},'parts',{},'cb',{},'w',{},'tz',{},'raw',{});
 for ang=[0,10,20,-20]
  for tilt=[0,15,-15]
   for gap=[0,.10,.30,.70]
    for speed=[0,.5]
     q=[cosd(ang/2);0;sind(ang/2);0];p=[sind(tilt);0;-cosd(tilt)];pl=[0;0;3];
     x=[q;zeros(3,1);pl;speed;0;0;p;zeros(3,1)];T=(P.m+P.mL)*P.gravity/cosd(ang);y=[x;T;0];
     part=struct('kind','sphere','center',pl+[G.loadSafetyRadius+.5+gap;0;0],'params',struct('radius',.5));
     z=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),0,P,G,part,o);
     cb=struct('groundActive',true,'paperPlanePlan',z.plan,'paperCurrentH',z.h,'paperThrustRateRho',0,'paperNominalNuRaw',0);
     k=numel(sn)+1;sn(k)=struct('k',k,'t',NaN,'y',y,'P',P,'parts',part,'cb',cb,'w',zeros(3,1),'tz',0,'raw',[T;0;0;0]); %#ok<AGROW>
    end
   end
  end
 end
end

function h=hashfile86(path)
 fid=fopen(path,'rb');assert(fid>=0,'REV87:SourceRead');cl=onCleanup(@()fclose(fid)); %#ok<NASGU>
 bytes=fread(fid,Inf,'*uint8');bytes(bytes==13)=[];md=java.security.MessageDigest.getInstance('SHA-256');md.update(typecast(bytes(:),'int8'));h=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]));
end
function e=scaled85(a,b)
 assert(isequal(size(a),size(b)),'REV87:Shape');e=max([0;abs(a(:)-b(:))./(1+abs(b(:)))]);
end
function G=geom85(P,cfg)
 G=CBF_COMMON_GEOMETRY(P,struct());G.cableAxisShort=cfg.paperCableRadiusM;G.cableAxisLong=max(P.cableL/2+cfg.paperCableAxialMarginM,G.cableAxisShort);G.cableCenterFromLoad=.5;
end
function o=opts85(c)
 o=struct('mode',c.paperPlaneMethod,'droneSphereEnabled',c.paperDroneSphereEnabled,'loadSphereEnabled',c.paperLoadSphereEnabled,'extras',true,'bodyEnabled',c.paperBodyTiltEnabled,'cableEnabled',c.paperCableTiltEnabled,'groundEnabled',c.paperGroundEnabled,'tensionEnabled',c.paperTensionEnabled,'obsLambda',c.paperLambda,'bodyLambda',c.paperBodyTiltLambda,'cableLambda',c.paperCableTiltLambda,'groundLambda',c.paperGroundLambda,'tensionLambda',c.paperTensionLambda,'bodyDeg',c.paperBodyTiltMaxDeg,'cableDeg',c.paperCableTiltMaxDeg,'groundZ',c.paperGroundZ,'tensionMin',c.paperTensionMinN,'cableObstacleEnabled',true,'offset',0);
end
function sh=shapes85(P,G,o)
 % Order matches obstacle rows. Shape OFF => its ground row OFF.
 sh=struct('type',{},'fraction',{},'short',{},'long',{},'ground',{});
 if o.cableObstacleEnabled,sh(end+1)=mk85('CABLE',G.cableCenterFromLoad,G.cableAxisShort,G.cableAxisLong,'GROUND_CABLE');end
 if o.droneSphereEnabled,sh(end+1)=mk85('DRONE_SPHERE',1,G.droneSafetyRadius,G.droneSafetyRadius,'GROUND_BODY');end
 if o.loadSphereEnabled
  assert(isfinite(o.offset)&&o.offset>=0&&o.offset<P.cableL,'REV87:Offset');r=G.loadSafetyRadius+o.offset;name='LOAD_SPHERE';if o.offset>0,name='LOAD_PROTECT_SPHERE';end
  sh(end+1)=mk85(name,o.offset/P.cableL,r,r,'GROUND_LOAD');
 end
end
function s=mk85(t,f,b,a,g),s=struct('type',t,'fraction',f,'short',b,'long',a,'ground',g);end
function [w,flag,mu]=solve85(z,lo,hi,S,W,nom,qo,lp)
 w=nan(3,1);flag=-999;mu=NaN;A=z.A.*S.';b=z.b;
 if isempty(b),w=min(hi,max(lo,nom));flag=1;mu=Inf;return;end
 rs=max([abs(b),max(abs(A),[],2),1e-9*ones(size(b))],[],2);A=A./rs;b=b./rs;
 [v,~,lf]=linprog([0;0;0;-1],[-A,ones(size(b))],b,[],[],[lo./S;-Inf],[hi./S;Inf],lp);if lf>0,mu=v(4);end
 [v,~,flag]=quadprog(diag(W),-W.*(nom./S),-A,b,[],[],lo./S,hi./S,[],qo);if flag>0&&~isempty(v),w=min(hi,max(lo,S.*v));end
end
function unit85(P,G,o,tmp)
 % Complete 8-mask x 2 offset x 2 ground x 2 sensor cases.
 p=[.3;.2;-1];p=p/norm(p);x=[1;0;0;0;zeros(3,1);0;0;3;zeros(3,1);p;zeros(3,1)];y=[x;(P.m+P.mL)*P.gravity;0];
 part=struct('kind','sphere','center',[3;0;3],'params',struct('radius',.5));rec=cell(0,7);
 for mask=0:7
  for eps=[0,.1]
   for g=0:1
    for obs=0:1
     q=o;q.extras=true;q.cableObstacleEnabled=logical(bitget(mask,1));q.droneSphereEnabled=logical(bitget(mask,2));q.loadSphereEnabled=logical(bitget(mask,3));q.offset=eps;q.groundEnabled=logical(g);q.bodyEnabled=false;q.cableEnabled=false;q.tensionEnabled=false;
     sh=shapes85(P,G,q);pp=part([]);if obs,pp=part;end
     a=eval85(y,zeros(3,1),0,P,G,pp,q);w=[.7;.1;-.2];b=eval85(y,w,0,P,G,pp,q,a.plan);
     assert(numel(a.names)==numel(sh)*(obs+g),'REV87:RowCount');assert(sum(cellfun(@(v)strncmp(v,'GROUND_',7),a.names))==g*numel(sh),'REV87:Ground');
     assert(scaled85(a.lower,b.lower)<1e-9&&scaled85(b.last,a.b+a.A*w)<1e-9,'REV87:Affine');
     for j=1:numel(sh)
      c=y(8:10)-sh(j).fraction*P.cableL*p;Q=sh(j).short^2*eye(3)+(sh(j).long^2-sh(j).short^2)*(p*p.');
      if g,ii=find(strcmp(a.names,sh(j).ground));assert(numel(ii)==1&&abs(a.h(ii)-(c(3)-sqrt(Q(3,3))-q.groundZ))<1e-10,'REV87:GroundGeom');end
      if obs,ii=find(startsWith(a.names,[sh(j).type,'_']));d=c-part.center;n=d/norm(d);assert(numel(ii)==1&&abs(a.h(ii)-(norm(d)-sqrt(n.'*Q*n)-part.params.radius))<1e-10,'REV87:ObstacleGeom');end
     end
     rec(end+1,:)={mask,eps,g,obs,numel(sh),numel(a.names),"PASS"}; %#ok<AGROW>
    end
   end
  end
 end
 writetable(cell2table(rec,'VariableNames',{'mask','offset','ground','obstacle','shapes','rows','status'}),fullfile(tmp,'UNIT.csv'));
 % Original exact geometry when all flags ON: all rows match by name.
 q=o;q.cableObstacleEnabled=true;q.droneSphereEnabled=true;q.loadSphereEnabled=true;q.offset=0;q.extras=true;q.groundEnabled=true;
 old=CBF_REAL_D2T_ALL_EVAL(y,zeros(3,1),0,P,G,part,q);new=eval85(y,zeros(3,1),0,P,G,part,q);
 for j=1:numel(old.names)
  k=find(strcmp(new.names,old.names{j}));assert(numel(k)==1&&scaled85(new.A(k,:),old.A(j,:))<1e-10&&scaled85(new.stages{k},old.stages{j})<1e-10,'REV87:LegacyIdentity');
 end
 % At upright cable / horizontal obstacle, old load has zero 4th-order authority.
 % New sphere boundary tested at its own tangent point (not old boundary).
 x(14:16)=[0;0;-1];y=[x;(P.m+P.mL)*P.gravity;0];q.cableObstacleEnabled=false;q.droneSphereEnabled=false;q.bodyEnabled=false;q.cableEnabled=false;q.tensionEnabled=false;q.groundEnabled=false;
 B=cell(0,7);
 for e=[0,.001,.005,.01,.025,.05,.10,.20,.30]
  if e>=P.cableL,continue;end
  q.offset=e;sh=shapes85(P,G,q);c=y(8:10)-e*y(14:16);part.center=c+[sh.short+.5;0;0];v=eval85(y,zeros(3,1),0,P,G,part,q);
  assert(abs(v.h)<1e-10,'REV87:Boundary');if e==0,assert(norm(v.A)<1e-10,'REV87:OldDegenerate');else,assert(norm(v.A)>0,'REV87:NewDegenerate');end
  B(end+1,:)={e,v.h,v.A(1),v.A(2),v.A(3),norm(v.A),sh.short}; %#ok<AGROW>
 end
 writetable(cell2table(B,'VariableNames',{'offset','h','A_nu','A_tx','A_ty','rowNorm','radius'}),fullfile(tmp,'BOUNDARY.csv'));
 % Repeat REV82 counterexample using identical physical state/obstacle for all offsets.
 x(1:4)=[cosd(10);0;sind(10);0];y=[x;(P.m+P.mL)*P.gravity/cosd(20);0];
 part.center=y(8:10)+[G.loadSafetyRadius+.5;0;0];rec2=cell(0,9);
 for e=[0,.001,.005,.01,.025,.05,.10,.20,.30]
  if e>=P.cableL,continue;end
  q.offset=e;v=eval85(y,zeros(3,1),0,P,G,part,q);st=v.stages{1};
  if e==0,assert(norm(v.A)<1e-9&&v.last<0,'REV87:REV82Boundary');end
  rec2(end+1,:)={e,st(1),st(2),st(3),st(4),st(5),v.A(1),v.A(2),v.A(3)}; %#ok<AGROW>
 end
 writetable(cell2table(rec2,'VariableNames',{'offset','h','psi1','psi2','psi3','psi4','A_nu','A_tx','A_ty'}),fullfile(tmp,'SAME_STATE_BOUNDARY.csv'));


end
function draw85(sn,idx,imin,G,o,visual,tmp,mode)
 % Estimated CBF geometry only. Do not mix truth and estimated endpoints.
 f=figure('Color','w','Visible','on','Position',[100 100 1280 720]);clean=onCleanup(@()close(f)); %#ok<NASGU>
 a=sn(imin);render85(f,a,G,o,visual);if strcmp(mode,'unit'),sgtitle(f,'SYNTHETIC STATE - not a flight');end;exportgraphics(f,fullfile(tmp,'GEOMETRY_COMPARISON.png'),'Resolution',160);
 if strcmp(mode,'unit'),return;end
 writetable(table([sn(idx).k].',[sn(idx).t].','VariableNames',{'index','loggedTime'}),fullfile(tmp,'VIDEO_FRAMES.csv'));
 writer=VideoWriter(fullfile(tmp,'GEOMETRY_REPLAY.mp4'),'MPEG-4');writer.FrameRate=10;open(writer);
 try
  for i=idx,render85(f,sn(i),G,o,visual);drawnow;writeVideo(writer,getframe(f));end
 catch ME,close(writer);rethrow(ME);end
 close(writer);
end
function render85(f,a,G,o,visual)
 clf(f);[xx,yy,zz]=sphere(28);p=a.y(14:16);pl=a.y(8:10);pq=pl-a.P.cableL*p;
 for k=1:2
  ax=subplot(1,2,k,'Parent',f);hold(ax,'on');axis(ax,'equal');grid(ax,'on');view(ax,35,18);xlabel(ax,'x [m]');ylabel(ax,'y [m]');zlabel(ax,'z [m]');
  q=o;q.cableObstacleEnabled=true;q.loadSphereEnabled=true;q.offset=.1*(k-1);sh=shapes85(a.P,G,q);
  for j=1:numel(sh)
   c=pl-sh(j).fraction*a.P.cableL*p;Q=sh(j).short^2*eye(3)+(sh(j).long^2-sh(j).short^2)*p*p.';
   color=[.1 .65 .45];if strcmp(sh(j).ground,'GROUND_BODY'),color=[.12 .42 .9];elseif strcmp(sh(j).ground,'GROUND_LOAD'),color=[.85 .55 .12];end
   mesh85(ax,c,Q,xx,yy,zz,color,.22);text(ax,c(1),c(2),c(3),strrep(sh(j).type,'_',' '),'FontSize',8);
  end
  plot3(ax,[pq(1),pl(1)],[pq(2),pl(2)],[pq(3),pl(3)],'k-','LineWidth',2);
  physical85(ax,a.y(1:4),pq,pl,visual,xx,yy,zz);
  c=(pq+pl)/2;[gx,gy]=meshgrid(c(1)+[-4,4],c(2)+[-4,4]);surf(ax,gx,gy,o.groundZ*ones(2),'FaceColor',[.5 .5 .5],'FaceAlpha',.10,'EdgeColor','none');
  % Original load safety sphere wireframe, identical in both panels.
  mesh(ax,pl(1)+G.loadSafetyRadius*xx,pl(2)+G.loadSafetyRadius*yy,pl(3)+G.loadSafetyRadius*zz,'FaceColor','none','EdgeColor',[.35 .35 .35],'EdgeAlpha',.22);
  for j=1:numel(a.parts)
   b=a.parts(j);if strcmp(b.kind,'ellipsoid'),Q=b.R*diag(b.params.axes(:).^2)*b.R.';else,Q=b.params.radius^2*eye(3);end
   mesh85(ax,b.center(:),Q,xx,yy,zz,[.65 .25 .2],.12);
  end
  c=(pq+pl)/2; xlim(ax,c(1)+[-4 4]);ylim(ax,c(2)+[-4 4]);zlim(ax,c(3)+[-3 3]);if isnan(a.t),title(ax,sprintf('Synthetic case %d | eps=%.2f m',a.k,q.offset));else,title(ax,sprintf('Estimated CBF shapes | eps=%.2f m | t=%.3f s',q.offset,a.t));end
 end
end
function physical85(ax,q,pq,pl,v,x,y,z)
 % Original visualization dimensions, estimated orientation (quaternion scalar first).
 a=q(1);b=q(2);c=q(3);d=q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
 rc=[v.Lx/2,v.Lx/2,-v.Lx/2,-v.Lx/2;v.Ly/2,-v.Ly/2,v.Ly/2,-v.Ly/2;.02,.02,.02,.02];
 theta=linspace(0,2*pi,40);disk=[v.rotor*cos(theta);v.rotor*sin(theta);zeros(size(theta))];
 for j=1:4
  t=pq+R*rc(:,j);plot3(ax,[pq(1),t(1)],[pq(2),t(2)],[pq(3),t(3)],'Color',[.1 .1 .1],'LineWidth',2);
  vv=t+R*disk;patch(ax,vv(1,:),vv(2,:),vv(3,:),[.15 .18 .22],'FaceAlpha',.85,'EdgeColor','none');
 end
 surf(ax,pl(1)+v.load*x,pl(2)+v.load*y,pl(3)+v.load*z,'FaceColor',[.1 .7 .85],'FaceAlpha',.75,'EdgeColor','none');
end
function mesh85(ax,c,Q,x,y,z,col,alpha)
 V=chol(Q,'lower')*[x(:).';y(:).';z(:).'];surf(ax,reshape(V(1,:),size(x))+c(1),reshape(V(2,:),size(y))+c(2),reshape(V(3,:),size(z))+c(3),'FaceColor',col,'FaceAlpha',alpha,'EdgeColor','none');
end

function out=eval85(y,w,tauZ,P,G,parts,opt,plan)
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
sh=shapes85(P,G,opt);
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
    if opt.bodyEnabled
        st=[st,{stages(qb,opt.bodyLambda)}];hT=[hT,{qb}];names=[names,{'BODY_TILT'}];A=[A;Db(3,:)];
    end
    if opt.cableEnabled
        st=[st,{stages(hc,opt.cableLambda)}];hT=[hT,{hc}];names=[names,{'CABLE_TILT'}];A=[A;-Dp(3,:)];
    end
    if opt.groundEnabled
        % Same shape descriptors for obstacle, ground, and rendering.
        for j=1:numel(sh)
            f=sh(j).fraction; de=sh(j).long^2-sh(j).short^2;
            zg=X(10,:)-f*P.cableL*p(3,:);zg(1)=zg(1)-opt.groundZ;
            zz=de*mul_series49(p(3,:),p(3,:));zz(1)=zz(1)+sh(j).short^2;
            sup=jetsqrt(zz);hground=zg-sup;
            aa=DL(3,:)-(f*P.cableL+de*p(3,1)/sup(1))*Dp(3,:);
            st=[st,{stages(hground,opt.groundLambda)}];hT=[hT,{hground}];
            names=[names,{sh(j).ground}];A=[A;aa];
        end
    end
    if opt.tensionEnabled
        [hh,BB]=extra_point51(X,P,struct('groundEnabled',false,'tensionEnabled',true,'tensionMin',opt.tensionMin),DL,Dp,Db);
        st=[st,{stages(hh{1},opt.tensionLambda)}];hT=[hT,hh];names=[names,{'TENSION_MIN'}];A=[A;BB];
    end
end
last=zeros(numel(st),1);low=[];hs=last;for i=1:numel(st),last(i)=st{i}(end);hs(i)=st{i}(1);low=[low;st{i}(1:end-1)];end
[tension,~]=extra_point51(X,P,struct('groundEnabled',false,'tensionEnabled',true,'tensionMin',0),DL,Dp,Db);
out=struct('tensionN',tension{1}(1),'A',A,'b',last-A*w,'last',last,'lower',low,'h',hs,'stages',{st},'hTaylor',{hT},'names',{names},'plan',plan,'normal',normals,'certifiedSampledData',false);
assert(all(isfinite([A(:);out.b;low(:);normals(:)])),'REV55:Nonfinite');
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




function count=degree91(sn,idx,cfg,o,tmp)
% Exact Taylor recurrence on the audited original compact RHS; no future-cycle assumptions.
% Input probes are diagnostic, not a feasible command set. Current D2T and physical D4T
% compare at identical x,T,Tdot,Tddot. T3=0 for D4T diagnostic, not causal initialization.
D=cell(0,15);V=cell(0,10);NN=cell(0,12);count=0;maxErr=0;
for ii=idx
 a=sn(ii);if isempty(a.parts),continue;end
 P=a.P;G=geom85(P,cfg);y=a.y;nu=a.w(1);tz=a.tz;
 % Choose zero XY torques as common diagnostic center, with the recorded yaw held.
 Tc=[y(20),y(21),nu/2,0,0,0,0];tau=zeros(3,7);tau(3,1)=tz;
 X0=jet91(y,Tc,tau,P);
 z0=CBF_REAL_D2T_JET(y(1:19),y(20),y(21),nu,[0;0;tz],P);
 err=scaled85(X0(:,1:5),z0.stateTaylor);assert(err<1e-10,'REV91:Jet4');maxErr=max(maxErr,err);
 % Independent probes in physical derivative units. D2T: nu, tauX, tauY.
 % D4T: T4, tauX, tauY; tauDot/tauDDot are diagnostic additional derivatives only.
 keys={'D2T_nu','D2T_tauX','D2T_tauY','D4T_T4','D4T_tauX','D4T_tauY','D4T_tauXdot','D4T_tauYdot','D4T_tauXddot','D4T_tauYddot'};
 steps=[100,.1,.1,1e5,.1,.1,.1,.1,.1,.1];
 XP=cell(1,numel(keys));XM=XP;
 for j=1:numel(keys),XP{j}=probe91(y,Tc,tau,P,j,steps(j));XM{j}=probe91(y,Tc,tau,P,j,-steps(j));end
 for jj=1:numel(a.parts)
  part=a.parts(jj);[oc,Qo,~]=obstacle_shape(part,jj);
  for ep=[0,.001,.005,.01,.025,.05,.10,.20,.30]
   if ep>=P.cableL,continue;end
   ot=o;ot.cableObstacleEnabled=true;ot.droneSphereEnabled=true;ot.loadSphereEnabled=true;ot.offset=ep;ot.extras=false;
   sh=shapes85(P,G,ot);z=eval85(y,[nu;0;0],tz,P,G,part,ot);
   for m=1:numel(sh)
    h0=gap91(X0,P,sh(m),oc,Qo);ee=scaled85(h0(1:5),z.hTaylor{m});assert(ee<1e-9,'REV91:Gap4');maxErr=max(maxErr,ee);
    fac=factorial(0:6);d0=h0.*fac;
    % Actual 4th row, geometric margin and 3x3 center-map conditioning.
    p=y(14:16);q=y(1:4);r=q(1);s=q(2);v=q(3);u=q(4);
    R=[r*r+s*s-v*v-u*u,2*(s*v-r*u),2*(s*u+r*v);2*(s*v+r*u),r*r-s*s+v*v-u*u,2*(v*u-r*s);2*(s*u-r*v),2*(v*u+r*s),r*r-s*s-v*v+u*u];
    B=[R(:,3),-y(20)*R(:,2)/P.J(1),y(20)*R(:,1)/P.J(2)];
    f=sh(m).fraction;M=p*p.'/(P.m+P.mL)+f*(eye(3)-p*p.')/P.m;
    sv=svd(M*B*diag(cfg.paperControlScale(:)));
    V(end+1,:)={a.k,a.t,jj,ep,sh(m).type,h0(1),norm(z.A(m,:).*cfg.paperControlScale(:).'),sv(end),sv(1),ee}; %#ok<AGROW>
    for j=1:numel(keys)
     step=steps(j); hp=gap91(XP{j},P,sh(m),oc,Qo).*fac;
     hm=gap91(XM{j},P,sh(m),oc,Qo).*fac;
     sec=(hp-hm)/(2*step);even=(hp+hm)/2-d0;
     if j<=3
      e4=abs(sec(5)-z.A(m,j))/(1+abs(z.A(m,j)));assert(e4<1e-8,'REV91:Input4');
      assert(max(abs(sec(1:4)))<1e-8,'REV91:LowerInput');
     elseif j==4 || j>=7
      assert(max(abs(sec(1:5)))<1e-8,'REV91:HigherInput');
     end
     D(end+1,:)={a.k,a.t,jj,ep,sh(m).type,keys{j},step,sec(1),sec(2),sec(3),sec(4),sec(5),sec(6),sec(7),even(7)}; %#ok<AGROW>
    end
    % Equal h4, different input: examine h5/h6 in a subset of payload rows.
    if m==numel(sh) && (ii==idx(1) || mod(ii,50)==1) && ismember(ep,[0,.001,.01,.1,.2])
     SS=diag(cfg.paperControlScale(:));AA=z.A(m,:)*SS;Z=null(AA);
     for kk=1:size(Z,2)
      dw=.1*SS*Z(:,kk);t1=Tc;t2=Tc;ta=tau;tb=tau;
      t1(3)=t1(3)+dw(1)/2;t2(3)=t2(3)-dw(1)/2;
      ta(1:2,1)=ta(1:2,1)+dw(2:3);tb(1:2,1)=tb(1:2,1)-dw(2:3);
      hp=gap91(jet91(y,t1,ta,P),P,sh(m),oc,Qo).*fac;
      hm=gap91(jet91(y,t2,tb,P),P,sh(m),oc,Qo).*fac;diffh=hp-hm;
      assert(abs(diffh(5))<1e-7*(1+abs(hp(5))+abs(hm(5))),'REV91:Null4');
      NN(end+1,:)={a.k,a.t,jj,ep,kk,dw(1),dw(2),dw(3),diffh(5),diffh(6),diffh(7),abs(AA*Z(:,kk))}; %#ok<AGROW>
     end
    end
    count=count+1;
   end
  end
 end
end
writetable(cell2table(V,'VariableNames',{'index','time','part','epsilon','shape','h','scaledRowNorm4','scaledCenterSigmaMin','scaledCenterSigmaMax','jet4Error'}),fullfile(tmp,'DEGREE_AUTHORITY.csv'));
writetable(cell2table(D,'VariableNames',{'index','time','part','epsilon','shape','probe','step','d0','d1','d2','d3','d4','d5','d6','evenDefect6'}),fullfile(tmp,'DEGREE_456.csv'));
writetable(cell2table(NN,'VariableNames',{'index','time','part','epsilon','direction','deltaNu','deltaTx','deltaTy','diffH4','diffH5','diffH6','nullResidual'}),fullfile(tmp,'NULLSPACE_456.csv'));
count=struct('shapeRows',count,'probeRows',size(D,1),'maxJet4Error',maxErr,'scope','Exact order-6 Taylor recurrence; D4T seed nu=logged or synthetic, T3=0; not a T4 controller or safety certificate');
end
function X=probe91(y,Tc,tau,P,j,a)
switch j
 case 1,Tc(3)=Tc(3)+a/2;
 case {2,3},tau(j-1,1)=tau(j-1,1)+a;
 case 4,Tc(5)=Tc(5)+a/24;
 case {5,6},tau(j-4,1)=tau(j-4,1)+a;
 case {7,8},tau(j-6,2)=tau(j-6,2)+a;
 case {9,10},tau(j-8,3)=tau(j-8,3)+a/2;
end
X=jet91(y,Tc,tau,P);
end
function X=jet91(y,Tc,tau,P)
X=zeros(19,7);X(:,1)=y(1:19);
for k=0:5,X(:,k+2)=rhs_taylor91(X(:,1:k+1),Tc,tau,P,k)/(k+1);end
end
function h=gap91(X,P,sh,oc,Qo)
p=X(14:16,:);D=X(8:10,:)-sh.fraction*P.cableL*p;D(:,1)=D(:,1)-oc;
ss=dot91(D,D);rad=sqrt91(ss);i=inv91(rad);N=zeros(3,7);
for j=1:3,N(j,:)=mul91(D(j,:),i);end
pn=dot91(p,N);c=(sh.long^2-sh.short^2)*mul91(pn,pn);c(1)=c(1)+sh.short^2;
h=rad-sqrt91(c)-sqrt91(dot91(N,Qo*N));
end
function c=dot91(A,B)
c=zeros(1,7);for j=1:size(A,1),c=c+mul91(A(j,:),B(j,:));end
end
function c=mul91(a,b)
c=conv(a,b);c=c(1:7);
end
function r=sqrt91(s)
assert(s(1)>0&&isfinite(s(1)),'REV91:Sqrt');r=zeros(1,7);r(1)=sqrt(s(1));
for k=1:6,r(k+1)=(s(k+1)-sum(r(2:k).*r(k:-1:2)))/(2*r(1));end
end
function r=inv91(s)
assert(s(1)~=0,'REV91:Inverse');r=zeros(1,7);r(1)=1/s(1);
for k=1:6,r(k+1)=-sum(s(2:k+1).*r(k:-1:1))/s(1);end
end

function f=rhs_taylor91(X,Tc,tau,P,k)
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

function hover91(P,cfg,o,tmp)
% Same upright state; place spherical obstacle at each candidate's own boundary.
G=geom85(P,cfg);p=[0;0;-1];x=[1;0;0;0;zeros(3,1);0;0;3;zeros(3,1);p;zeros(3,1)];
% Disturbances not included in this special analytic identity.
P.dstx=0;P.dsty=0;
T=(P.m+P.mL)*P.gravity;y=[x;T;0];Tc=[T,0,0,0,0,0,0];tau=zeros(3,7);hstep=.1;
Xp=probe91(y,Tc,tau,P,3,hstep);Xm=probe91(y,Tc,tau,P,3,-hstep);X0=jet91(y,Tc,tau,P);
k=T/(P.m*P.cableL);fac=factorial(0:6);rec=cell(0,9);
for ep=[0,.001,.005,.01,.025,.05,.10,.20,.30]
 if ep>=P.cableL,continue;end
 ot=o;ot.cableObstacleEnabled=false;ot.droneSphereEnabled=false;ot.loadSphereEnabled=true;ot.offset=ep;ot.extras=false;
 sh=shapes85(P,G,ot);oc=y(8:10)-ep*p+[sh.short+.5;0;0];Qo=.25*eye(3);
 hp=gap91(Xp,P,sh,oc,Qo).*fac;hm=gap91(Xm,P,sh,oc,Qo).*fac;h0=gap91(X0,P,sh,oc,Qo).*fac;
 d=(hp-hm)/(2*hstep);a4=-ep*k/P.J(2);a6=-k/P.J(2)*(P.gravity-ep*k);
 assert(abs(h0(1))<1e-10&&abs(d(5)-a4)<1e-9*(1+abs(a4))&&abs(d(7)-a6)<1e-8*(1+abs(a6)),'REV91:HoverIdentity');
 ratio=NaN;if ep>0,ratio=abs(d(7)/d(5))*cfg.dt^2/30;end
 rec(end+1,:)={ep,sh.short,d(5),d(6),d(7),a4,a6,ratio,(hp(7)+hm(7))/2-h0(7)}; %#ok<AGROW>
end
writetable(cell2table(rec,'VariableNames',{'epsilon','radius','d4_tauY','d5_tauY','d6_tauY','analyticD4','analyticD6','ratioAtH','evenDefect6'}),fullfile(tmp,'HOVER_456.csv'));
end
