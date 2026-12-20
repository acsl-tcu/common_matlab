function q=CBF_ARPI_RUNTIME_BANK(root,design,settings,hlcParam,manifest)
% Preflight only. All numerical parameters originate in the current Sim Init.
% Never use a nearby bank or a bank selected by the true payload mass.
% A cache hit must match the full numerical design and generated code.
cacheRoot=fullfile(root,'GENERATED','RUNTIME_BANKS');
if ~isfolder(cacheRoot),mkdir(cacheRoot);end
stage=tempname(cacheRoot);mkdir(stage);cleanup=onCleanup(@()cleanupStage(stage));
% RPI dynamics and hold rows do not contain sensor radius or HLC gains.
% A neutral positive metadata value is stored in the numerical cache.
% The ACTUAL radius is reattached and checked before use, not assumed.
activeDesign=design;design.sensorRadius=1;
identity=struct('schemaVersion',manifest.schemaVersion,'design',design,'settings',settings, ...
 'sourceSignature',{manifest.sourceSignature},'mexHash',manifest.mexHash,'coeffHash',manifest.coeffHash,'d1Hash',manifest.d1Hash,'stopHash',manifest.stopHash, ...
 'inputHash',manifest.inputHash,'guideHash',manifest.guideHash,'runtimeHash',manifest.runtimeHash, ...
 'matlabRelease',manifest.matlabRelease,'mexExtension',manifest.mexExtension);
keyFile=fullfile(stage,'identity.json');writeText(keyFile,jsonencode(identity));
key=CBF_ARPI_FILE_HASH(keyFile);
cacheFile=fullfile(cacheRoot,['BANK_',key,'.mat']);
cacheHit=false;
if isfile(cacheFile)
 try
  q=load(cacheFile);
  if isequaln(q.identity,identity)&&isequaln(q.design,design)&&isequaln(q.settings,settings)&& ...
      isequal(q.conditionalNumericalOnly,true)&&isequal(q.deployable,false)&&~isempty(q.banks)
   fprintf('[ARPI Init] Reusing audited numerical bank: %s\n',key);
   cacheHit=true;
  else
   warning('CBFARPI:CacheMismatch','Cache metadata mismatch; recomputing the audited bank.');
  end
 catch ME
  warning('CBFARPI:CacheRead','Cache could not be read; recomputing: %s',ME.message);
 end
end
if cacheHit,q=bindSensor(q,activeDesign);return;end
fprintf('[ARPI Init] Preparing numerical bank for current Sim parameters (before flight).\n');
fprintf('[ARPI Init] m=%.9g kg, L=%.9g m, dt=%.9g s, sensor=%.9g m\n',design.m,design.L,design.H,activeDesign.sensorRadius);
jsonfile=fullfile(stage,'design.json');writeText(jsonfile,jsonencode(design));
cmd=sprintf('"%s" "%s" --config "%s" --out "%s" --eps %.17g --rate %.17g', ...
 manifest.pythonCommand,fullfile(root,'OFFLINE','generate_family.py'),jsonfile,stage, ...
 settings.massCompensationError,settings.massRate);
if ~isempty(settings.massGridRange)
 cmd=[cmd sprintf(' --mass-range %.17g %.17g',settings.massGridRange)];
end
if ~isempty(settings.massOperatingRange)
 if isfield(settings,'localTransfer')&&settings.localTransfer
  cmd=[cmd sprintf(' --local-cover-range %.17g %.17g',settings.massOperatingRange)];
 else
  cmd=[cmd sprintf(' --cover-range %.17g %.17g',settings.massOperatingRange)];
 end
end
[code,log]=system(cmd,'-echo');
writeText(fullfile(cacheRoot,['LOG_',key,'.txt']),log);
reportFile=fullfile(stage,'GENERATION_REPORT.json');
if isfile(reportFile)
 copyfile(reportFile,fullfile(cacheRoot,['REPORT_',key,'.json']),'f');
end
assert(code==0,'CBFARPI:Generation','Runtime bank synthesis failed. See %s',fullfile(cacheRoot,['LOG_',key,'.txt']));
assert(isfile(fullfile(stage,'CELLS.mat'))&&isfile(fullfile(stage,'JOINT.mat')), ...
 'CBFARPI:Generation','No candidate cells/common tubes. See runtime generation report: %s',key);
c=load(fullfile(stage,'CELLS.mat'),'cells');j=load(fullfile(stage,'JOINT.mat'),'joint');
[banks,audit]=CBF_ARPI_PREPARE_BANKS(j.joint,c.cells,design,settings.massRate);
save(fullfile(cacheRoot,['AUDIT_',key,'.mat']),'audit');
assert(~isempty(banks),'CBFARPI:Generation','No common tube passed the numerical audit. See AUDIT_%s.mat',key);
% Existing R6/R7 safety/geometry and MATLAB-vs-MEX smoke checks unchanged.
% Test only with a synthetic stationary sensor ball large enough for
% the stationary envelope. Actual radius is checked separately below.
for k=1:numel(banks)
 B=banks{k};D=B.D;v=zeros(3,1);p0=[0;0;max(5,D.ground+1)];
 [~,~,need]=CBF_ARPI_STOP_REGION(p0,v,v,zeros(4,1),zeros(3,4),D);
 assert(isfinite(need),'CBFARPI:Smoke','Invalid stationary sensor envelope.');
 testDesign=design;testDesign.sensorRadius=need+1;
 B=bindOne(B,testDesign);
 CBF_ARPI_GENERATED_SMOKE({B},hlcParam);
end
conditionalNumericalOnly=true;deployable=false;
tmp=fullfile(stage,'bank.mat');
save(tmp,'banks','audit','design','settings','identity','conditionalNumericalOnly','deployable','-v7.3');
[ok,msg]=movefile(tmp,cacheFile,'f');assert(ok,'CBFARPI:CacheWrite','%s',msg);
q=load(cacheFile);
fprintf('[ARPI Init] Audited numerical bank ready: %d groups.\n',numel(q.banks));
q=bindSensor(q,activeDesign);
end
function q=bindSensor(q,design)
% Only the three sensor metadata fields change. All dynamics, hold rows,
% observer contracts, and MEX inputs are identical.
assert(isfinite(design.sensorRadius)&&design.sensorRadius>0,'CBFARPI:Sensor','Invalid sensor radius.');
ready={};minimum=Inf;massCompatible=0;P=q.settings.massOperatingRange;
local=isfield(q.settings,'localTransfer')&&q.settings.localTransfer;
for k=1:numel(q.banks)
 B=bindOne(q.banks{k},design);
 if ~isempty(P)
  % Entire declared range must fit the common tube. The numerical
  % certificate already bounds dynamics for all its cells.
  if local
   B.localTransfer=true;
   try,B.band=CBF_ARPI_LOCAL_BAND(B,P);catch ME
    warning('CBFARPI:LocalBand','Group %d excluded: %s',B.group,ME.message);continue;
   end
   if B.band(2)<P(1)||B.band(1)>P(2),continue;end
  elseif P(1)<B.band(1)||P(2)>B.band(2),continue;end
  B.physical=P(:);
  for j=1:numel(B.Q),B.Q{j}.physical=P(:);end
 end
 massCompatible=massCompatible+1;
 D=B.D;p0=[0;0;max(5,D.ground+1)];v=zeros(3,1);
 [margin,~,need]=CBF_ARPI_STOP_REGION(p0,v,v,zeros(4,1),zeros(3,4),D);
 minimum=min(minimum,need);
 if isfinite(margin)&&margin>=0,ready{end+1}=B;end %#ok<AGROW>
end
assert(massCompatible>0,'CBFARPI:MassDomain', ...
 'No audited tube is compatible with the declared physical payload range.');
assert(~isempty(ready),'CBFARPI:SensorAdmission', ...
 'Sensor radius %.6g m is below all stationary certified covers (minimum %.6g m).',design.sensorRadius,minimum);
if local
 % Necessary mass-only coverage, not a state/geometry/transition proof.
 bands=cell2mat(cellfun(@(b)b.band(:).',ready,'UniformOutput',false).');
 bands=sortrows(bands,1);edge=P(1);
 for j=1:size(bands,1)
  if bands(j,2)<edge,continue;end
  if bands(j,1)>edge,break;end
  edge=max(edge,bands(j,2));if edge>=P(2),break;end
 end
 assert(edge>=P(2),'CBFARPI:LocalCoverage','Audited local bands do not cover declared mass range. Covered up to %.9g kg.',edge);
end
q.banks=ready;q.design=design;
end
function B=bindOne(B,design)
B.D.sensor_radius=design.sensorRadius;B.cfg.sensorRadius=design.sensorRadius;
for j=1:numel(B.C),B.C{j}.sensorRadius=design.sensorRadius;end
end
function writeText(filename,txt)
fid=fopen(filename,'w');assert(fid>=0,'CBFARPI:IO','Cannot write %s',filename);
cl=onCleanup(@()fclose(fid));fwrite(fid,txt,'char');
end
function cleanupStage(stage)
if isfolder(stage),rmdir(stage,'s');end
end
