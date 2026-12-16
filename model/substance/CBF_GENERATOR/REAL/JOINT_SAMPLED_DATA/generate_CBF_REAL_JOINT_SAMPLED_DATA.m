function result=generate_CBF_REAL_JOINT_SAMPLED_DATA(buildMex,buildExperimentalMex,buildBatchMex)
if nargin<1,buildMex=true;end
if nargin<2,buildExperimentalMex=false;end
if nargin<3,buildBatchMex=true;end
validateattributes(buildBatchMex,{'logical'},{'scalar'});
validateattributes(buildExperimentalMex,{'logical'},{'scalar'});
validateattributes(buildMex,{'logical'},{'scalar'});
% Generate the named analytic numerical evaluators from their source templates.
% The source templates are authoritative. Regenerate both evaluators after
% editing a template; do not edit GENERATED files directly.
sourceDirectory=fileparts(mfilename('fullpath'));
generatedDirectory=fullfile(sourceDirectory,'GENERATED');
names={'CBF_REAL_JOINT_SD_FILTER','CBF_REAL_JOINT_SD_HLC_RESIDUAL','CBF_REAL_JOINT_SD_HLC_COEFFICIENTS','CBF_REAL_JOINT_SD_SCHEDULE_KERNEL','CBF_TRAJ_SD_SWEEP_KERNEL','CBF_REAL_JOINT_SD_BATCH_KERNEL'};
result=struct('files',{{}},'sourceTemplateGeneration',true,'symbolicGeneration',false,'matlabFlightValidated',false);
% Invalidate the previous MEX attestation before regenerating anything.
manifest=fullfile(generatedDirectory,'CBF_D1_MEX_MANIFEST.mat');
if isfile(manifest),delete(manifest);end
batchManifest=fullfile(generatedDirectory,'CBF_BATCH_MEX_MANIFEST.mat');
if isfile(batchManifest),delete(batchManifest);end
clear CBF_REAL_JOINT_SD_HLC_COEFFICIENTS_MEX CBF_REAL_JOINT_SD_SCHEDULE_KERNEL_MEX CBF_TRAJ_SD_SWEEP_KERNEL_MEX CBF_REAL_JOINT_SD_BATCH_KERNEL_MEX
% Read and validate every source before replacing any generated file.
generatedTexts=cell(size(names));
for k=1:numel(names)
    name=names{k};sourceFile=fullfile(sourceDirectory,[name '_SOURCE.m']);
    assert(isfile(sourceFile),'CBFJointSD:MissingSource','Missing generator source: %s',sourceFile);
    sourceText=fileread(sourceFile);
    assert(contains(sourceText,[name '_SOURCE(']),'CBFJointSD:SourceSignature','The generator source signature is missing: %s',sourceFile);
    generatedTexts{k}=strrep(sourceText,[name '_SOURCE'],name);
end
if ~isfolder(generatedDirectory),mkdir(generatedDirectory);end
for k=1:numel(names)
    destination=fullfile(generatedDirectory,[names{k} '.m']);
    % Write a temporary file first, verify it, then replace the old output.
    temporaryFile=[tempname(generatedDirectory) '.tmp'];
    cleanup=onCleanup(@()removeTemporaryFile(temporaryFile));
    writeGeneratedText(temporaryFile,generatedTexts{k});
    assert(strcmp(normalizeLineEndings(fileread(temporaryFile)),normalizeLineEndings(generatedTexts{k})), ...
        'CBFJointSD:GeneratedMismatch','The generated file differs from the source template: %s',destination);
    [ok,message]=movefile(temporaryFile,destination,'f');
    assert(ok,'CBFJointSD:Write','Cannot replace generated file %s: %s',destination,message);
    clear cleanup
    result.files{end+1}=destination;
    fprintf('[CBF JOINT SD GENERATE] %s\n',destination);
end
% Discard cached implementations and put this generator's output on the path.
clear CBF_REAL_JOINT_SD_FILTER CBF_REAL_JOINT_SD_HLC_RESIDUAL CBF_REAL_JOINT_SD_HLC_COEFFICIENTS CBF_REAL_JOINT_SD_SCHEDULE_KERNEL CBF_TRAJ_SD_SWEEP_KERNEL CBF_REAL_JOINT_SD_BATCH_KERNEL
addpath(generatedDirectory,'-begin');
rehash
result.mex=struct('status','DISABLED','ready',false);
result.scheduleMex=result.mex;result.sweepMex=result.mex;result.batchMex=result.mex;
if buildMex
    result.mex=buildCoefficientMex(generatedDirectory);
    % Previous trials showed no full-selector benefit and worse sweep tails.
    % Keep sources for explicit regression only, never build by default.
    if buildExperimentalMex
        result.scheduleMex=buildNumericMex(generatedDirectory,1);
        result.sweepMex=buildNumericMex(generatedDirectory,2);
    end
end
if buildMex&&buildBatchMex,result.batchMex=buildBatchKernel(generatedDirectory);end
fprintf('[CBF JOINT SD MEX] %s (offline opt-in only)\n',result.mex.status);
end

function R=buildCoefficientMex(folder)
R=struct('status','CODER_NOT_AVAILABLE','ready',false,'message','','maxRelativeError',NaN);
if exist('codegen','file')==0||~license('test','MATLAB_Coder'),return;end
% Numeric TYPES and sizes only. All physical parameters and gains remain
% runtime inputs; the artificial values are not coder.Constant objects.
p=struct('m',.8,'ml',.15,'L',2,'J',[.02;.03;.05],'g',9.81, ...
 'Tmin',0,'Tmax',20,'tauMax',[1;1;1],'vz6Max',1000,'rQ',.2,'rL',.1,'rC',.02,'clear',.05, ...
 'sensor',5,'bodyDeg',40,'cableDeg',60,'lambda',4,'gamma',1,'angleFactorQ',.5,'angleFactorC',.5, ...
 'brakeFactorQ',.5,'brakeFactorC',.5,'rectFactor',1,'energyFactorC',1,'recoveryTime',.50,'recoveryKP',36,'recoveryKD',10,'recoveryCableTilt',30);
name='CBF_REAL_JOINT_SD_HLC_COEFFICIENTS';mexName=[name '_MEX'];
build=tempname;mkdir(build);old=pwd;cleanup=onCleanup(@()finishBuild(old,build));
x=zeros(24,1);x(3)=5;x(15)=3;x(21)=-1;rr=zeros(4,7);rr(3)=3;
args={x,p,rr,[1 2],ones(1,6),[1 2]};
try
 cd(build);cfg=coder.config('mex');cfg.GenerateReport=false;
 codegen('-config',cfg,name,'-args',args,'-o',mexName);
 addpath(build,'-begin');rehash;
 assert(strcmp(which(mexName),fullfile(build,[mexName '.' mexext])));
 err=0;
 for j=1:24
  v=.02*sin(j);a=args;a{1}(4:6)=[v;-v;v];a{1}(10:12)=[v;2*v;0];
  a{1}(19:21)=[sin(v);0;-cos(v)];a{1}(22:24)=[0;v;0];
  a{2}.m=p.m+.01*j;a{2}.ml=p.ml+.002*j;a{2}.L=p.L+.01*j;a{2}.J=p.J*(1+.005*j);
  a{3}(2,2)=v;a{5}=a{5}*(1+.01*j);
  m=feval(name,a{:});n=feval(mexName,a{:});
  assert(all(isfinite(m(:)))&&all(isfinite(n(:))));
  err=max(err,norm(m-n,'fro')/max(1,norm(m,'fro')));
 end
 assert(err<=1e-12,'CBFJointSD:MexParity','Synthetic MEX parity failed.');
 clear CBF_REAL_JOINT_SD_HLC_COEFFICIENTS_MEX
 rmpath(build);cd(old);
 binary=fullfile(folder,[mexName '.' mexext]);
 [ok,msg]=movefile(fullfile(build,[mexName '.' mexext]),binary,'f');assert(ok,msg);
 rehash;assert(strcmp(which(mexName),binary),'Unexpected MEX on path');
 generatedSource=fileread(fullfile(folder,[name '.m']));
 release=version('-release');architecture=mexext;maxRelativeError=err;
 save(fullfile(folder,'CBF_D1_MEX_MANIFEST.mat'),'generatedSource','release','architecture','maxRelativeError');
 R=struct('status','GENERATED_PARITY_PASS','ready',true,'message','','maxRelativeError',err);
catch ME
 R.status='MEX_BUILD_OR_PARITY_FAILED';R.message=getReport(ME,'extended','hyperlinks','off');
 warning('CBFJointSD:MexBuild','%s',R.message);
end
clear cleanup
end

function finishBuild(old,build)
clear CBF_REAL_JOINT_SD_HLC_COEFFICIENTS_MEX
cd(old);
if contains([path pathsep],[build pathsep]),rmpath(build);end
if isfolder(build),rmdir(build,'s');end
rehash
end

function writeGeneratedText(fileName,sourceText)
fileId=fopen(fileName,'w','n','UTF-8');
assert(fileId>=0,'CBFJointSD:Write','Cannot open the generated file for writing: %s',fileName);
cleanup=onCleanup(@()fclose(fileId));
fprintf(fileId,'%s',sourceText);
end

function text=normalizeLineEndings(text)
text=strrep(text,char(13),'');
end

function removeTemporaryFile(fileName)
if isfile(fileName),delete(fileName);end
end

function R=buildNumericMex(folder,kind)
% Fresh build; no stale binary is attested. Offline caller uses ready only.
R=struct('status','CODER_NOT_AVAILABLE','ready',false,'message','','maxError',NaN);
if exist('codegen','file')==0||~license('test','MATLAB_Coder'),return;end
try
if kind==1
 name='CBF_REAL_JOINT_SD_SCHEDULE_KERNEL';
 vec=coder.typeof(0,[Inf 1],[true false]);
 args={coder.typeof(0,[Inf 2],[true false]),vec,vec,vec,vec,.025,vec,vec};
else
 name='CBF_TRAJ_SD_SWEEP_KERNEL';args={zeros(3),eye(3),eye(3),zeros(3,1)};
end
catch ME
 R.status='MEX_TYPES_FAILED';R.message=getReport(ME,'extended','hyperlinks','off');return;
end
mexName=[name '_MEX'];build=tempname;mkdir(build);old=pwd;
cleanup=onCleanup(@()finishNumericBuild(old,build,mexName));
try
 cd(build);cfg=coder.config('mex');cfg.GenerateReport=false;
 codegen('-config',cfg,name,'-args',args,'-o',mexName);
 addpath(build,'-begin');rehash;
 assert(strcmp(which(mexName),fullfile(build,[mexName '.' mexext])));
 exact=true;err=0;
 for j=1:120
  if kind==1
   n=3+mod(j,29);i=(1:n)';pair=[i,1+mod(i,n)];pair(1,:)=[1 1];
   a={pair,sin(i+j),cos(i-j),sin(i/3+j),.1+0*i,.025,.2+0*i,cos(i/2+j)};
   if mod(j,3)==0,a{4}=zeros(n,1);a{8}=zeros(n,1);end
   x=cell(1,4);y=x;
  else
   A=reshape(sin((1:9)+j),3,3);B=reshape(cos((1:9)*.3+j),3,3);
   a={reshape(cos((1:9)+j),3,3),A'*A+.1*eye(3),B'*B+.2*eye(3),sin((1:3)'+j)};
   if mod(j,3)==0,a{4}=zeros(3,1);end
   if mod(j,5)==0,a{1}(:,2)=0;end
   x=cell(1,2);y=x;
  end
  [x{:}]=feval(name,a{:});[y{:}]=feval(mexName,a{:});
  for k=1:numel(x)
   assert(isequal(size(x{k}),size(y{k}))&&isequal(isfinite(x{k}),isfinite(y{k}))); 
   assert(isequal(x{k}(~isfinite(x{k})),y{k}(~isfinite(y{k}))));
   ix=isfinite(x{k});d=abs(x{k}(ix)-y{k}(ix));
   if ~isempty(d),err=max(err,max(d));end
   exact=exact&&isequaln(x{k},y{k});
   if kind==1,assert(isequal(x{k}>=0,y{k}>=0));end
  end
 end
 % Safety kernel requires exact values; guide remains a proposal only.
 if kind==1,assert(exact,'Schedule MEX not bitwise identical on build trials.');else,assert(err<=1e-12,'Sweep MEX numerical mismatch.');end
 clear(mexName);rmpath(build);cd(old);
 binary=fullfile(folder,[mexName '.' mexext]);[ok,msg]=movefile(fullfile(build,[mexName '.' mexext]),binary,'f');assert(ok,msg);
 rehash;assert(strcmp(which(mexName),binary));
 R=struct('status','GENERATED_PARITY_PASS','ready',true,'message','','maxError',err,'exact',exact);
catch ME
 R.status='MEX_BUILD_OR_PARITY_FAILED';R.message=getReport(ME,'extended','hyperlinks','off');warning('CBFJointSD:NumericMex','%s',R.message);
end
clear cleanup
end

function finishNumericBuild(old,build,name)
clear(name);cd(old);
if contains([path pathsep],[build pathsep]),rmpath(build);end
if isfolder(build),rmdir(build,'s');end
rehash
end

function R=buildBatchKernel(folder)
R=struct('status','CODER_NOT_AVAILABLE','ready',false,'message','','maxRelativeError',NaN,'trials',0);
if exist('codegen','file')==0||~license('test','MATLAB_Coder'),return;end
name='CBF_REAL_JOINT_SD_BATCH_KERNEL';mexName=[name '_MEX'];build=tempname;mkdir(build);old=pwd;
cleanup=onCleanup(@()finishNumericBuild(old,build,mexName));
try
 f=CBF_REAL_JOINT_SD_ROBUST_ANGULAR_TERMINAL('batch_fixture');B=f{1};Z=f{2};
 % coder.typeof accepts coder.Type objects for variable-size fields.
 t=B;t.planes=coder.typeof(0,[9 96],[false true]);t.schedules=coder.typeof(0,[48 2],[true false]);
 t.cap=coder.typeof(0,[96 1],[true false]);t.acceleration=t.cap;
 z=Z;z.lp=t.cap;z.lv=t.cap;
 args={coder.typeof(t),coder.typeof(z),coder.typeof(0,[4 32],[false true]),false};
 cd(build);cfg=coder.config('mex');cfg.GenerateReport=false;
 codegen('-config',cfg,name,'-args',args,'-o',mexName);
 addpath(build,'-begin');rehash;
 assert(strcmp(which(mexName),fullfile(build,[mexName '.' mexext])),'CBFBatch:Path','Unexpected batch MEX on path.');
 err=0;counts=0;safeCount=0;badCount=0;
 for j=1:120
  C=B;P=Z;n=3+mod(j,20);i=(1:n)';C.planes=repmat(B.planes(:,1),1,n);C.planes(9,:)=B.referenceOffset*(mod(i,3)'/2);C.schedules=[i i];
  if mod(j,2)==0,C.schedules(1,:)=[1 2];end
  C.cap=.101*ones(n,1);C.acceleration=2*ones(n,1);P.lp=sin(i+j)+.8;P.lv=.1*cos(i+j);
  P.xh(1)=.001*sin(j);P.xh(7)=.001*cos(j);P.initial=abs(P.xh([1 4 7 9]))+1e-5;
  C.radius=.002+.01*mod(j,3);C.candidateMatchedThrust=mod(j,2)==0;
  U=[P.witness,[4;0;0;0],[8;.001;0;0],[18;0;0;0],[0;0;0;0]];
  [a,b,c,d]=feval(name,C,P,U,false);[e,g,h,k]=feval(mexName,C,P,U,false);
  assert(isequal(a,e),'CBFBatch:Parity','Batch build classification mismatch.');
  x=[b(:);c(:);d(:)];y=[g(:);h(:);k(:)];
  assert(isequal(isfinite(x),isfinite(y))&&isequal(x(~isfinite(x)),y(~isfinite(y)))&&isequal(x>=0,y>=0),'CBFBatch:Parity','Batch build row mismatch.');
  ix=isfinite(x);if any(ix),err=max(err,max(abs(x(ix)-y(ix))./max(1,abs(x(ix)))));end
  aa=feval(name,C,P,U,true);ee=feval(mexName,C,P,U,true);
  expected=false(size(a));ix=find(a,1);if ~isempty(ix),expected(ix)=true;end
  assert(isequal(aa,expected)&&isequal(ee,expected),'CBFBatch:Prefix','First-safe prefix mismatch.');
  counts=counts+numel(a);safeCount=safeCount+nnz(a);badCount=badCount+nnz(~a);
 end
 assert(err<=1e-12&&safeCount>0&&badCount>0,'CBFBatch:Parity','Batch build values or coverage failed.');
 clear(mexName);rmpath(build);cd(old);
 binary=fullfile(folder,[mexName '.' mexext]);[ok,msg]=movefile(fullfile(build,[mexName '.' mexext]),binary,'f');assert(ok,msg);
 rehash;assert(strcmp(which(mexName),binary),'CBFBatch:Path','Unexpected batch MEX on path.');
 generatedSource=fileread(fullfile(folder,[name '.m']));
 release=version('-release');architecture=mexext;maxRelativeError=err;trials=counts;
 save(fullfile(folder,'CBF_BATCH_MEX_MANIFEST.mat'),'generatedSource','release','architecture','maxRelativeError','trials');
 R=struct('status','GENERATED_TRIAL_PARITY_PASS','ready',true,'message','','maxRelativeError',err,'trials',counts);
catch ME
 R.status='MEX_BUILD_OR_PARITY_FAILED';R.message=getReport(ME,'extended','hyperlinks','off');warning('CBFBatch:Build','%s',R.message);
end
clear cleanup
end
