function report=CBF_ID3_CABLE_CAUSE_TEST_REV94()
% Read-only post-flight audit. REV89 public GUI gate and exact logged replay.
% Original plant RHS and actual saved solver handle; no controller/plant writes.
root=fileparts(mfilename('fullpath'));out=fullfile(root,'CBF_ID3_CABLE_CAUSE_REV94_RESULTS.zip');
tmp=tempname;mkdir(tmp);clean=onCleanup(@()rmdir(tmp,'s')); %#ok<NASGU>
report=struct('status','NOT_RUN','error','','scope','Post-flight numerical causal replay; not an interval certificate or new flight');
try
 assert(evalin('base','exist(''app'',''var'')==1'),'REV94:NoApp','Run original GUI flight, stop, do not Reload.');
 app=evalin('base','app');
 assert(isa(app,'SimExp')&&isscalar(app)&&isvalid(app),'REV94:DeletedApp','GUI app is deleted. Keep original GUI open after flight, no Reload/close.');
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
     'REV94:Running','Normal stop required. See GUI_GATE.txt. Keep GUI open; do not Reload.');
 hlc=app.agent(1).controller.hlc_suspended;cfg=hlc.cbfConfig;
 assert(cfg.cbfId==3 && isfield(cfg,'paperCableObstacleEnabled') && isfield(cfg,'paperLoadSphereOffsetM'),'REV94:Config','REV92 linked-geometry ID3 required.');
 assert(cfg.paperCableObstacleEnabled && ~cfg.paperDroneSphereEnabled && ~cfg.paperLoadSphereEnabled,'REV94:Shapes','Keep current cable-only geometry.');
 H=cfg.dt;assert(abs(H-.025)<1e-12,'REV94:Dt','Expected 25 ms baseline.');
 plant=app.agent(1).plant;assert(isa(plant,'MODEL_CLASS')&&strcmp(func2str(plant.method),'with_load_model_euler_for_HL')&&strcmp(plant.time_scale,'continuous'),'REV94:Plant','Original continuous Euler-angle RHS required.');
 assert(isequal(string(plant.state.list(:)).', ["p","q","v","w","pL","vL","pT","wL"])&&numel(plant.state.get())==24,'REV94:PlantState');
 pp=double(plant.param);assert(isnumeric(pp)&&isrow(pp)&&numel(pp)==21&&all(isfinite(pp)),'REV94:PlantParam');
 assert(strcmp(regexprep(func2str(plant.projection),'\s',''),'@(x)x'),'REV94:Projection','Nonidentity plant projection requires explicit audit.');
 assert(abs(plant.dt-H)<1e-10,'REV94:PlantDt');
 rhs=plant.method; baseSolver=[];sf=functions(plant.solver);
 if isfield(sf,'workspace')
  for ii=1:numel(sf.workspace)
   ws=sf.workspace{ii};if isfield(ws,'oldSolver'),baseSolver=ws.oldSolver;break;end
  end
 end
 assert(contains(func2str(plant.solver),'CBF_REAL_PAPER_INPUT_ADAPTER')&&isa(baseSolver,'function_handle'),'REV94:Adapter','Cannot recover original solver handle from installed adapter.');
 assert(ismember(func2str(baseSolver),{'ode15s','ode45','ode23','ode23s','ode23t','ode23tb','ode113','ode78','ode89'}),'REV94:Solver','Unknown original solver; no guessed replacement.');
 report.baseSolver=func2str(baseSolver);report.plantParams=pp;report.cfg=cfg;
 report.trueMass=pp(20);report.H=H;
 % Audit active generated file vs REV92 expected source, and unchanged original plant/jet/adapter.
 names={'CBF_REAL_D2T_ALL_EVAL','CBF_REAL_D2T_JET','CBF_REAL_D2T_INPUT_KERNEL','CBF_REAL_INIT','CBF_REAL_SCHEME_03_PAPER_EXTENSION','CBF_COMMON_GEOMETRY','with_load_model_euler_for_HL','CBF_REAL_PAPER_INPUT_ADAPTER','MODEL_CLASS','LOGGER','Eul2Quat','Quat2Eul','SUSPENDED_LOAD_STATE_MANAGER','CBF_REAL_D2T_ALL_EVAL_SOURCE','generate_CBF_REAL_D2T_OBSTACLE'};
 expectedNames={'CBF_REAL_D2T_ALL_EVAL','CBF_REAL_D2T_JET','with_load_model_euler_for_HL','CBF_REAL_PAPER_INPUT_ADAPTER','MODEL_CLASS','LOGGER'};
 expectedHashes={'1947a55f118526fafe6c3d60a09a79d415d458a2430f80937b74c9f855707270','ac687a6168edd51070f36b7067eebeb09e6d7868c87f2272666444b836a780c6','d1a7b7e3fec8f165b8544afa816a0562f3bcfe6c9e5f392a68a93bd950d69de4','a8ec36d99cb02cd791a1f70afa332d96ed7c5f21c2e3f1a2189b5ec70ee53db3','8e670e90defbd4e406bc318adeddd3ae7c7b660adec10649be884a75c0568c59','cb8683e5627de35f845dceb0c0e04ddfa73b4fd3e97336d6195d3a4c7b992e9d'};
 sourceRows=cell(0,5);
 for ii=1:numel(names)
  nm=names{ii};path0=which(nm);actualHash='';expectedHash='';match='NOT_GATED';
  if ~isempty(path0),copyfile(path0,fullfile(tmp,['USED_',nm,'.m']));actualHash=hashfile86(path0);else,match='NOT_ON_PATH';end
  j=find(strcmp(expectedNames,nm),1);if ~isempty(j),expectedHash=expectedHashes{j};if strcmp(actualHash,expectedHash),match='MATCH';else,match='MISMATCH';end;end
  sourceRows(end+1,:)={nm,path0,actualHash,expectedHash,match}; %#ok<AGROW>
 end
 writetable(cell2table(sourceRows,'VariableNames',{'name','path','actualHash','expectedHash','status'}),fullfile(tmp,'SOURCE.csv'));
 calcFile=fullfile(root,'@SimExp','do_calculation.m');
 assert(isfile(calcFile),'REV94:LoggerOrder','Missing actual do_calculation.m under project root.');
 copyfile(calcFile,fullfile(tmp,'USED_do_calculation.m'));
 assert(strcmp(hashfile86(calcFile),'59b321f78f6109083086fd14b0e8e14f714399de3fee25855cb3a53fb266aa19'),'REV94:LoggerOrder','Logger timing source changed.');
 assert(~any(strcmp(sourceRows(:,5),'MISMATCH')),'REV94:Source','Core source differs from audited REV92/archived original; see SOURCE.csv and USED files.');
 pv=double(app.agent(1).parameter.get(["mass","jx","jy","jz","gravity","loadmass","cableL"]));pv=pv(:);
 P=struct('m',pv(1),'J',pv(2:4),'gravity',pv(5),'mL',pv(6),'cableL',pv(7),'dstx',0,'dsty',0);
 Pt=P;Pt.m=pp(1);Pt.J=pp(6:8).';Pt.gravity=pp(9);Pt.mL=pp(20);Pt.cableL=pp(21);
 report.Ptrue=Pt;report.PfinalEstimate=P;report.parameterScope='Plant uses fixed numeric plant.param; estimated mass from each logged estimator state; other CBF parameters assumed fixed and checked by row replay.';
 assert(max(abs([P.m;P.J;P.gravity;P.cableL]-[Pt.m;Pt.J;Pt.gravity;Pt.cableL]))<1e-10,'REV94:OtherParameters','Other parameters differ; this audit isolates mass only.');
 D=app.logger.Data;L=D.agent(1);n=min([app.logger.k,numel(D.t),numel(L.controller.result),numel(L.estimator.result),numel(L.sensor.result),numel(L.plant.result),numel(L.input)]);
 assert(n>5,'REV94:NoFlight');
 scan=cell(0,9);stageRows=cell(0,7);massRows=cell(0,8);sn=cell(n,1);failCount=0;
 fprintf('[REV94] Exact replay of %d logger records...\n',n);
 for k=5:n
  try
   cr=L.controller.result{k};if ~isfield(cr,'cbf'),continue;end;cb=cr.cbf;
   if ~isfield(cb,'paperHold')||isempty(cb.paperHold)||~isfield(cb.paperHold,'active')||~cb.paperHold.active,continue;end
   assert(isfield(cb,'paperHOCBFResidual')&&~isempty(cb.paperHOCBFResidual)&&cb.success,'REV94:Uncertified','Logged failure or missing exact row replay');
   PP=P;PP.mL=double(L.estimator.result{k}.state.mL);assert(isfinite(PP.mL)&&PP.mL>0,'REV94:Mass');
   x=double(cr.x(:));assert(numel(x)==19 && abs(norm(x(1:4))-1)<=cfg.paperStateProjectionLimit&&abs(norm(x(14:16))-1)<=cfg.paperStateProjectionLimit,'REV94:Manifold');
   x=normalize94(x);hh=cb.paperHold;y=[x;hh.T0;hh.q0];u=double(L.input{k}(:));w=[hh.nu;u(2:3)];tz=u(4);
   assert(abs(hh.dt-H)<1e-10&&abs(u(1)-hh.T0)<1e-8&&abs(hh.Tend-(hh.T0+H*hh.q0+H^2*hh.nu/2))<1e-8&&abs(hh.qEnd-(hh.q0+H*hh.nu))<1e-8,'REV94:Hold');
   assert(max(abs(u-double(cr.input(:))))<1e-10,'REV94:Input');
   obs=L.sensor.result{k}.cbfObservedWorld;parts=obs.parts;
   assert(~isfield(obs,'dynamicIndices')||isempty(obs.dynamicIndices),'REV94:Dynamic','Static scene audit only.');
   assert(numel(parts)==cb.observedParts,'REV94:Parts');
   G=geom85(PP,cfg);o=opts85(cfg);o.groundEnabled=logical(cb.groundActive);
   z=CBF_REAL_D2T_ALL_EVAL(y,w,tz,PP,G,parts,o,cb.paperPlanePlan);
   assert(isfield(cb,'paperGeometry')&&numel(z.geometry)==numel(cb.paperGeometry),'REV94:Geometry','Logged geometry missing or count mismatch');
   for j=1:numel(z.geometry),g1=z.geometry(j);g2=cb.paperGeometry(j);assert(strcmp(g1.type,g2.type)&&g1.groundActive==g2.groundActive&&abs(g1.groundZ-g2.groundZ)<1e-10&&scaled85(g1.center,g2.center)<1e-10&&scaled85(g1.Q,g2.Q)<1e-10,'REV94:Geometry','Logged geometry differs from replay');end
   e=max([scaled85(z.A,cb.paperControlEffect),scaled85(z.lower,cb.paperAllLowerStages),scaled85(z.last,cb.paperHOCBFResidual)]);
   assert(isequal(z.names,cb.constraintNames)&&e<1e-7,'REV94:Replay','Logged row replay mismatch');
   % Logger is AFTER plant.do: truth(k-1) is pre-input truth(k), truth(k) is post-input truth(k).
   xpre=double(L.plant.result{k-1}.state.get());xpost=double(L.plant.result{k}.state.get());
   xpre=xpre(:);xpost=xpost(:);assert(numel(xpre)==24&&numel(xpost)==24&&all(isfinite([xpre;xpost])),'REV94:Truth');
   zMass=CBF_REAL_D2T_ALL_EVAL(y,w,tz,Pt,G,parts,o,cb.paperPlanePlan);
   for j=1:numel(z.names),v=z.stages{j};vt=zMass.stages{j};for d=0:numel(v)-1,massRows(end+1,:)={k,double(D.t(k)),string(z.names{j}),d,PP.mL,Pt.mL,v(d+1),vt(d+1)};end;end %#ok<AGROW>
   sn{k}=struct('k',k,'t',double(D.t(k)),'y',y,'P',PP,'G',G,'o',o,'parts',parts,'plan',cb.paperPlanePlan,'w',w,'tz',tz,'u',u,'hold',hh,'z',z,'pre',xpre,'post',xpost);
   scan(end+1,:)={k,double(D.t(k)),"OK",e,numel(parts),PP.mL,min(z.lower),min(z.last),norm(xpre(19:21))-1}; %#ok<AGROW>
   for j=1:numel(z.names),v=z.stages{j};for d=0:numel(v)-1,stageRows(end+1,:)={k,double(D.t(k)),string(z.names{j}),d,v(d+1),d==numel(v)-1,PP.mL};end;end %#ok<AGROW>
  catch ME
   failCount=failCount+1;scan(end+1,:)={k,double(D.t(k)),string(ME.identifier)+": "+string(ME.message),NaN,NaN,NaN,NaN,NaN,NaN}; %#ok<AGROW>
  end
 end
 writetable(cell2table(scan,'VariableNames',{'index','time','status','replayError','parts','massHat','minLower','minFinal','trueCableNormError'}),fullfile(tmp,'SCAN.csv'));
 writetable(cell2table(stageRows,'VariableNames',{'index','time','row','stage','value','isFinal','massHat'}),fullfile(tmp,'STAGES.csv'));
 writetable(cell2table(massRows,'VariableNames',{'index','time','row','stage','massHat','trueMass','valueHat','valueTrueMass'}),fullfile(tmp,'MASS.csv'));
 valid=find(~cellfun(@isempty,sn));report.replayOK=numel(valid);report.replayErrors=failCount;assert(numel(valid)>1,'REV94:Replay','No exact adjacent snapshots.');
 save(fullfile(tmp,'SNAPSHOTS.mat'),'sn','cfg','P','Pt','pp','H','-v7.3');
 % Every consecutive valid pair: detect transitions and all positive-to-negative crossings.
 pairs=valid(ismember(valid+1,valid));dtPair=double(D.t(pairs+1))-double(D.t(pairs));pairs=pairs(abs(dtPair(:)-H)<1e-9);
 report.adjacentPairs=numel(pairs);assert(~isempty(pairs),'REV94:Pairs');
 trans=cell(0,13);crossings=cell(0,5);critical=[];
 for k=pairs(:).'
  a=sn{k};b=sn{k+1};same=isequaln(a.parts,b.parts);sameOpts=isequaln(a.o,b.o);sameNames=isequal(a.z.names,b.z.names);
  if ~same||~sameOpts||~sameNames,critical(end+1)=k;end %#ok<AGROW>
  trans(end+1,:)={k,a.t,b.t,a.P.mL,b.P.mL,b.P.mL-a.P.mL,b.y(20)-a.hold.Tend,b.y(21)-a.hold.qEnd,same,sameOpts,sameNames,strjoin(string(setdiff(b.z.names,a.z.names)),";"),strjoin(string(setdiff(a.z.names,b.z.names)),";")}; %#ok<AGROW>
  for j=1:numel(b.z.names)
   nm=b.z.names{j};ia=find(strcmp(a.z.names,nm),1);if isempty(ia)||(~same && isObs94(nm)),continue;end
   va=a.z.stages{ia};vb=b.z.stages{j};if numel(va)~=numel(vb),continue;end
   for d=1:numel(vb)-1
    if va(d)>=0&&vb(d)<0,crossings(end+1,:)={k,a.t,string(nm),d-1,vb(d)};critical(end+1)=k;end %#ok<AGROW>
   end
  end
 end
 writetable(cell2table(trans,'VariableNames',{'index','t0','t1','mass0','mass1','massDelta','Treset','qReset','sameParts','sameOptions','sameNames','enteredRows','removedRows'}),fullfile(tmp,'TRANSITIONS.csv'));
 writetable(cell2table(crossings,'VariableNames',{'index','t0','row','stage','nextValue'}),fullfile(tmp,'CROSSINGS.csv'));
 % Include EVERY crossing and transition, neighbours of each, all row minima, plus a periodic control sample.
 [~,im]=min(cell2mat(stageRows(:,5)));critical=[critical,stageRows{im,1}];
 keys=unique(string(stageRows(:,3))+"/"+string(cell2mat(stageRows(:,4))));
 for jj=1:numel(keys),mask=string(stageRows(:,3))+"/"+string(cell2mat(stageRows(:,4)))==keys(jj);ids=find(mask);[~,mi]=min(cell2mat(stageRows(ids,5)));critical(end+1)=stageRows{ids(mi),1};end %#ok<AGROW>
 idx=unique([pairs(1:20:end).',pairs(end),reshape(critical(:)+(-2:2),1,[])]);idx=intersect(idx,pairs);report.selectedPairs=numel(idx);
 endpoint=cell(0,30);dense=cell(0,9);check=cell(0,15);err=cell(0,3);summary=cell(0,10);
 fprintf('[REV94] Selected %d intervals / %d adjacent replay pairs. Offline only.\n',numel(idx),numel(pairs));
 count94=0;
 for k=idx(:).'
  count94=count94+1;if count94==1||mod(count94,20)==0,fprintf('[REV94] Interval %d/%d, t=%.3f s\n',count94,numel(idx),sn{k}.t);end
  try
   a=sn{k};b=sn{k+1};tgrid=linspace(0,H,33).';parHat=pp;parHat(20)=a.P.mL;
   % Estimate-initialized original 24-state model: reconstruct redundant drone pose/velocity exactly from taut-link state.
   xe=expand94(a.y,a.P.cableL);funHat=@(s,x)rhs(x,profile94(a,s),parHat);funTrue=@(s,x)rhs(x,profile94(a,s),pp);
   [~,xa]=ode45(funHat,tgrid,xe,odeset('RelTol',1e-11,'AbsTol',1e-12));
   [~,xb]=ode45(funTrue,[0 H],xe,odeset('RelTol',1e-11,'AbsTol',1e-12));
   [~,xc]=ode45(funTrue,tgrid,a.pre,odeset('RelTol',1e-11,'AbsTol',1e-12));
   [~,xd]=baseSolver(funTrue,[0 H],a.pre);
   [~,xz]=ode45(@(s,x)rhs(x,a.u,pp),[0 H],a.pre,odeset('RelTol',1e-11,'AbsTol',1e-12));
   % Independent tighter numerical convergence comparison, not validated reachability.
   [~,xr]=ode45(funHat,[0 H],xe,odeset('RelTol',1e-13,'AbsTol',1e-14));
   [~,xtr]=ode45(funTrue,[0 H],a.pre,odeset('RelTol',1e-13,'AbsTol',1e-14));
   endT=[a.hold.Tend;a.hold.qEnd];
   za=eval94(a,reduce94(xa(end,:).',endT),a.P,a.w,a.tz,a.plan);
   zb=eval94(a,reduce94(xb(end,:).',endT),a.P,a.w,a.tz,a.plan);
   zc=eval94(a,reduce94(xc(end,:).',endT),a.P,a.w,a.tz,a.plan);
   zd=eval94(a,reduce94(xd(end,:).',endT),a.P,a.w,a.tz,a.plan);
   ze=eval94(a,reduce94(a.post,endT),a.P,a.w,a.tz,a.plan);
   yy=[b.y(1:19);endT];zf=eval94(a,yy,a.P,a.w,a.tz,a.plan);
   zg=eval94(a,yy,b.P,a.w,a.tz,a.plan);
   zh=eval94(a,b.y,b.P,a.w,a.tz,a.plan);
   zi=eval94(a,b.y,b.P,b.w,b.tz,a.plan);
   zj=eval94(a,b.y,b.P,b.w,b.tz,[]);
   zz=eval94(a,reduce94(xz(end,:).',[a.y(20);0]),a.P,[0;a.w(2:3)],a.tz,a.plan);
   zactualTrue=eval94(a,reduce94(a.post,endT),Pt,a.w,a.tz,a.plan);
   zra=eval94(a,reduce94(xr(end,:).',endT),a.P,a.w,a.tz,a.plan);
   zrc=eval94(a,reduce94(xtr(end,:).',endT),Pt,a.w,a.tz,a.plan);
   zct=eval94(a,reduce94(xc(end,:).',endT),Pt,a.w,a.tz,a.plan);
   % Dense grid of exact evaluator values under old input and old plan; two physical initial states.
   gridA=cell(numel(tgrid),1);gridC=gridA;
   for l=1:numel(tgrid)
    s=tgrid(l);Tq=[a.y(20)+a.y(21)*s+.5*a.w(1)*s^2;a.y(21)+a.w(1)*s];
    gridA{l}=eval94(a,reduce94(xa(l,:).',Tq),a.P,a.w,a.tz,a.plan);
    gridC{l}=eval94(a,reduce94(xc(l,:).',Tq),Pt,a.w,a.tz,a.plan);
   end
   sameParts=isequaln(a.parts,b.parts);sameOpts=isequaln(a.o,b.o);
   for j=1:numel(a.z.names)
    nm=a.z.names{j};v0=a.z.stages{j};r=numel(v0)-1;
    va=za.stages{j};vb=zb.stages{j};vc=zc.stages{j};vd=zd.stages{j};ve=ze.stages{j};vf=zf.stages{j};vg=zg.stages{j};vh=zh.stages{j};vi=zi.stages{j};vj=zj.stages{j};vk=nan(size(v0));
    ib=find(strcmp(b.z.names,nm),1);matched=~isempty(ib)&&(sameParts||~isObs94(nm));if matched&&numel(b.z.stages{ib})==numel(v0),vk=b.z.stages{ib};else,matched=false;end
    vgridA=zeros(numel(tgrid),r+1);vgridC=vgridA;
    for l=1:numel(tgrid),vgridA(l,:)=gridA{l}.stages{j}.';vgridC(l,:)=gridC{l}.stages{j}.';for d=0:r,dense(end+1,:)={k,a.t,tgrid(l),string(nm),d,vgridA(l,d+1),vgridC(l,d+1),a.P.mL,Pt.mL};end;end %#ok<AGROW>
    lam=lambda94(a.o,nm);assert(numel(lam)==r,'REV94:Gain');
    % Numerical integral identity for highest lower stage; residual is quadrature/model consistency diagnostic.
    I=trapz(tgrid,exp(-lam(end)*(H-tgrid)).*vgridA(:,end));defect=va(end-1)-exp(-lam(end)*H)*v0(end-1)-I;
    [mn,ii]=min(vgridA(:,end));[mc,ic]=min(vgridC(:,end));
    summary(end+1,:)={k,a.t,string(nm),mn,tgrid(ii),mc,tgrid(ic),I,defect,matched}; %#ok<AGROW>
    for d=1:r+1
     chain=[v0(d),va(d),vb(d),vc(d),vd(d),ve(d),vf(d),vg(d),vh(d),vi(d),vj(d),vk(d)];delta=diff(chain);
     closure=vk(d)-v0(d)-sum(delta);
     endpoint(end+1,:)={k,a.t,string(nm),d-1,matched,sameParts,sameOpts,chain(1),chain(2),chain(3),chain(4),chain(5),chain(6),chain(7),chain(8),chain(9),chain(10),chain(11),chain(12),delta(1),delta(2),delta(3),delta(4),delta(5),delta(6),delta(7),delta(8),delta(9),delta(10),delta(11)}; %#ok<AGROW>
     check(end+1,:)={k,a.t,string(nm),d-1,closure,zra.stages{j}(d)-va(d),zrc.stages{j}(d)-zct.stages{j}(d),min(vgridA(:,d)),min(vgridC(:,d)),zz.stages{j}(d),zactualTrue.stages{j}(d),norm(xd(end,:).'-a.post,inf),norm(xz(end,:).'-a.post,inf),norm(xc(end,:).'-a.post,inf),norm(xa(end,:).'-xr(end,:).',inf)}; %#ok<AGROW>
    end
   end
  catch ME
   err(end+1,:)={k,sn{k}.t,string(ME.identifier)+": "+string(ME.message)}; %#ok<AGROW>
  end
 end
 writetable(cell2table(endpoint,'VariableNames',{'index','time','row','stage','matchedNext','sameParts','sameOptions','start','flowHat','flowTrueMass','flowTruthInit','baseSolver','loggedTruth','nextEstimateOldMass','nextEstimateNewMass','nextHoldState','nextInput','reselectedPlan','nextLogged','deltaFlow','deltaMassDynamics','deltaInitialEstimate','deltaIntegration','deltaPlantReplayResidual','deltaNextEstimate','deltaMassUpdate','deltaHoldReset','deltaInputSwitch','deltaPlanReselection','deltaGeometryOrLoggedPlan'}),fullfile(tmp,'CAUSE_ROWS.csv'));
 writetable(cell2table(dense,'VariableNames',{'index','time','s','row','stage','estimateFlow','truthFlow','massHat','trueMass'}),fullfile(tmp,'DENSE.csv'));
 writetable(cell2table(check,'VariableNames',{'index','time','row','stage','closure','refineEstimateStageDiff','refineTruthStageDiff','minEstimateFlow','minTruthFlow','zohCounterfactualStage','loggedTruthTrueMassStage','baseSolverTruthError','zohTruthError','highAccuracyTruthError','refineEstimateStateError'}),fullfile(tmp,'CHECK.csv'));
 writetable(cell2table(summary,'VariableNames',{'index','time','row','minFinalEstimate','sMinEstimate','minFinalTruth','sMinTruth','weightedIntegral','integralDefect','matchedNext'}),fullfile(tmp,'INTERVAL.csv'));
 writetable(cell2table(err,'VariableNames',{'index','time','error'}),fullfile(tmp,'PAIR_ERRORS.csv'));
 report.pairErrors=size(err,1);report.endpointRows=size(endpoint,1);report.crossings=size(crossings,1);report.completedPairs=numel(unique(cell2mat(endpoint(:,1))));
 assert(report.completedPairs>0,'REV94:Pairs','No completed cause replays');
 report.status='PASS_NUMERICAL_CAUSE_AUDIT_ONLY';if failCount>0||~isempty(err)||report.completedPairs~=report.selectedPairs,report.status='PARTIAL_NUMERICAL_CAUSE_AUDIT';end
catch ME
 report.status='FAILED_OR_INCOMPLETE';report.error=getReport(ME,'extended','hyperlinks','off');
end
save(fullfile(tmp,'REPORT.mat'),'report');fid=fopen(fullfile(tmp,'REPORT.txt'),'w');fprintf(fid,'%s\n%s\n',report.status,evalc('disp(report)'));fclose(fid);
files=dir(tmp);files=files(~[files.isdir]);zp=[tempname(root),'.zip'];zip(zp,{files.name},tmp);movefile(zp,out,'f');disp(report);fprintf('Result ZIP: %s\n',out);
end
function x=normalize94(x)
x=x(:);assert(all(isfinite(x))&&numel(x)==19&&norm(x(1:4))>0&&norm(x(14:16))>0,'REV94:State');x(1:4)=x(1:4)/norm(x(1:4));x(14:16)=x(14:16)/norm(x(14:16));
end
function x=expand94(y,L)
p=y(14:16);pd=cross(y(17:19),p);x=[y(8:10)-L*p;Quat2Eul(y(1:4));y(11:13)-L*pd;y(5:7);y(8:19)];
end
function y=reduce94(x,Tq)
y=[normalize94([Eul2Quat(x(4:6));x(10:12);x(13:24)]);Tq(:)];
end
function u=profile94(a,s)
u=[a.y(20)+a.y(21)*s+.5*a.w(1)*s^2;a.u(2:4)];
end
function z=eval94(a,y,P,w,tz,plan)
z=CBF_REAL_D2T_ALL_EVAL(y,w,tz,P,a.G,a.parts,a.o,plan);
end
function tf=isObs94(nm)
tf=startsWith(nm,'CABLE_')&&~strcmp(nm,'CABLE_TILT')||startsWith(nm,'DRONE_SPHERE_')||startsWith(nm,'LOAD_SPHERE_')||startsWith(nm,'LOAD_PROTECT_SPHERE_');
end
function l=lambda94(o,nm)
if strcmp(nm,'BODY_TILT'),l=o.bodyLambda;elseif strcmp(nm,'CABLE_TILT'),l=o.cableLambda;elseif startsWith(nm,'GROUND_'),l=o.groundLambda;elseif strcmp(nm,'TENSION_MIN'),l=o.tensionLambda;else,l=o.obsLambda;end
l=l(:);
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
 o=struct('mode',c.paperPlaneMethod,'droneSphereEnabled',c.paperDroneSphereEnabled,'loadSphereEnabled',c.paperLoadSphereEnabled,'extras',true,'bodyEnabled',c.paperBodyTiltEnabled,'cableEnabled',c.paperCableTiltEnabled,'groundEnabled',c.paperGroundEnabled,'tensionEnabled',c.paperTensionEnabled,'obsLambda',c.paperLambda,'bodyLambda',c.paperBodyTiltLambda,'cableLambda',c.paperCableTiltLambda,'groundLambda',c.paperGroundLambda,'tensionLambda',c.paperTensionLambda,'bodyDeg',c.paperBodyTiltMaxDeg,'cableDeg',c.paperCableTiltMaxDeg,'groundZ',c.paperGroundZ,'tensionMin',c.paperTensionMinN,'cableObstacleEnabled',c.paperCableObstacleEnabled,'offset',c.paperLoadSphereOffsetM);
end
