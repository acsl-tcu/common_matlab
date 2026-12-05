function result=CBF_ID3_TRAJ_GEOMETRY_TEST_REV214
% Offline structural yaw-row and acceleration image audit, using REV212 confirmed records.
% Does not run HLC.do, CBF, simulation, or alter any source or trajectory.
root=fileparts(mfilename('fullpath'));input=fullfile(root,'CBF_ID3_TRAJ_GEOMETRY_REV212_RESULTS.zip');
out=fullfile(root,'CBF_ID3_TRAJ_GEOMETRY_REV214_RESULTS.zip');
assert(isfile(input),'REV214:MissingInput','Put the REV212 results ZIP beside this m-file.');
work=tempname;mkdir(work);cl=onCleanup(@()cleanup214(work)); %#ok<NASGU>
% Restore original path independently of cleanup of the work folder.
oldpath=path;pc=onCleanup(@()path(oldpath)); %#ok<NASGU>
indir=fullfile(work,'input');mkdir(indir);unzip(input,indir);data=fullfile(work,'results');mkdir(data);t=tic;
assert(strcmp(strtrim(fileread(fullfile(indir,'BUILD_ID.txt'))),'REV212_UNIFIED_THEORY_AUDIT'),'REV214:WrongBuild');
project=root;if ~isfile(fullfile(project,'DRONE.m'))&&isfile(fullfile(root,'project','DRONE.m')),project=fullfile(root,'project');end
assert(isfile(fullfile(project,'DRONE.m')),'REV214:ProjectRoot','Run in original common_matlab directory.');
addpath(genpath(fullfile(project,'controller')),'-begin');addpath(project,'-begin');rehash;
classfile=which('HLC_SUSPENDED_LOAD_CBF_REAL');assert(~isempty(classfile)&&startsWith(string(classfile),string([project,filesep]),'IgnoreCase',ispc),'REV214:HLCPath');
files={'Vfd_SuspendedLoadxyDst.m','Vs_SuspendedLoadxyDst.m','Uf_SuspendedLoadxyDst.m','Beta2_SuspendedLoadxyDst.m','V2_alpha2_SuspendedLoadxyDst.m'};expected={'1e449c6165412692895aee2abf769bf4bd08f9eba61df0a4045e31dace203e5c','780d7e83ec099da2b005f5bddf07b2c9553f14fea60a41a68d1360eca7bbea97','2e8d53881045046ce6ef8451834517ac43ed721d02b06e0ed98ea07475751c63','12f7bea641e30ccec044bbffac7e375c4238a537d7db0a9bd0cea07a9c10d4ed','1aeb6c07441e8eb46cc6cb6a7c1a1b8babdbe3c9a80b4c54b2c3813a461fe361'};actual=strings(numel(files),1);
for k=1:numel(files),actual(k)=hash214(fileread(fullfile(fileparts(classfile),files{k})));end
match=actual==string(expected(:));writetable(table(string(files(:)),string(expected(:)),actual,match,'VariableNames',{'file','expected','actual','match'}),fullfile(data,'SOURCE_CHECK_214.csv'));
assert(all(match),'REV214:SourceChanged','Generated HLC formulas differ from archived original; no inference allowed.');
F=dir(fullfile(indir,'**','HLC_MAP_INPUTS_212.mat'));assert(numel(F)==5,'REV214:InputCount');
allR=table();Q=cell(numel(F),19);errors=strings(numel(F),1);
for i=1:numel(F)
 folder=F(i).folder;[~,section]=fileparts(fileparts(folder));
 try
  A=load(fullfile(folder,F(i).name));D=readtable(fullfile(folder,'DETAIL.csv'),'TextType','string');
  assert(size(A.S,1)==height(D)&&size(A.A,1)==height(D)&&size(A.S,2)==19&&size(A.A,2)==28,'REV214:Shape');
  % Only a nominal formula object. ID0 constructor has no application lifecycle.
  h=HLC_SUSPENDED_LOAD_CBF_REAL([],A.par,0);
  ids=unique([A.sel(:);find(D.currentActive==1);find(D.rawOutOfBox==1|D.cbfSuccess==0)]);
  R=nan(numel(ids),30);status=strings(numel(ids),1);
  for l=1:numel(ids)
   k=ids(l);x=A.S(k,:).';j=A.A(k,:).';raw=[D.Traw(k);D.tauXraw(k);D.tauYraw(k);D.tauZraw(k)];
   % T0 is the beginning-of-hold thrust, NOT an assumed constant thrust.
   target=[D.T0(k);D.tauX(k);D.tauY(k);D.tauZ(k)];
   R(l,1:6)=[k,D.time(k),D.currentValid(k),D.currentActive(k),D.cbfSuccess(k),D.rawOutOfBox(k)];
   R(l,7:14)=[raw(:).',target(:).'];
   try
    [u,M,b,vf]=map214(h,A.par,A.P,x,j);pe=norm(u-raw,inf);R(l,15)=pe;
    assert(pe<=1e-8*(1+norm(raw,inf)),'REV214:Parity');
    if D.currentValid(k)~=1||any(~isfinite(target)),status(l)="UNCONFIRMED_TARGET";continue;end
    row=M(3,:);assert(norm(row)>0,'REV214:YawRow');
    % Probe all translational orders 0:6 together, with yaw fixed.
    idsP=reshape((1:3)'+4*(0:6),[],1);me=0;be=0;
    for ip=1:3
     jj=j;delta=0.03*sin((1:21)'*(ip+0.41));jj(idsP)=jj(idsP)+delta;
     [~,Mp,bp]=map214(h,A.par,A.P,x,jj);
     me=max(me,norm(Mp(3,:)-row,inf));be=max(be,abs(bp(3)-b(3)));
    end
    R(l,16:19)=[me,be,abs(row*target(2:4)-b(3))/norm(row),max(0,abs(b(3))-sum(abs(row)))/norm(row)];
    % First match thrust with z acceleration, recomputing the original map.
    jp=j;jp(11)=jp(11)+1;up=h.Uf_SuspendedLoadxyDst(x,jp.',vf,A.P);g=up(1)-u(1);
    jm=j;jm(11)=jm(11)-.37;um=h.Uf_SuspendedLoadxyDst(x,jm.',vf,A.P);
    assert(isfinite(g)&&abs(g)>1e-12&&abs(um(1)-(u(1)-.37*g))<=1e-8*(1+abs(um(1))),'REV214:ThrustAffine');
    ja=j;ja(11)=ja(11)+(target(1)-u(1))/g;
    [ua,Ma,ba]=map214(h,A.par,A.P,x,ja);
    R(l,20)=ja(11)-j(11);
    % x/y acceleration -> first two virtual torque equations; yaw accel -> third.
    K=diag([A.par.F2(3),A.par.F3(3),1]);
    assert(all(isfinite(K(:)))&&all(abs(diag(K))>1e-12),'REV214:GainRank');
    G=Ma\K;ae=0;probe=[.13,-.41;.37,.19;-.23,.51];
    for ip=1:2
     jj=ja;jj([9,10,12])=jj([9,10,12])+probe(:,ip);
     [up,Mp,bp]=map214(h,A.par,A.P,x,jj);
     ae=max([ae,norm(Mp-Ma,inf),norm(bp-ba-K*probe(:,ip),inf),norm(up-ua-[0;G*probe(:,ip)],inf)]);
    end
    R(l,21:22)=[ae,rank(G)];
    assert(ae<=1e-8*(1+norm(ba,inf)+norm(ua,inf)+norm(G,inf)),'REV214:AccelerationAffine');
    % Fixed yaw diagnostic: least torque residual after matching thrust.
    dx=pinv(G(:,1:2))*(target(2:4)-ua(2:4));jj=ja;jj(9:10)=jj(9:10)+dx;
    uv=map214(h,A.par,A.P,x,jj);tol=1e-8*(1+norm(target));
    R(l,23:25)=[norm(dx),norm(uv(2:4)-target(2:4)),double(norm(uv-target)<=tol)];
    % Free yaw acceleration diagnostic ONLY: full local algebraic inverse.
    dy=K\(Ma*target(2:4)-ba);jj=ja;jj([9,10,12])=jj([9,10,12])+dy;
    uv=map214(h,A.par,A.P,x,jj);
    R(l,26:30)=[norm(dy(1:2)),dy(3),norm(uv(2:4)-target(2:4)),abs(uv(1)-target(1)),double(norm(uv-target)<=tol)];
    rowTol=1e-8*(1+norm(row,inf));rhsTol=1e-8*(1+abs(b(3)));
    if me>rowTol||be>rhsTol,status(l)="ERROR_YAW_ROW_NOT_INVARIANT";
    elseif abs(R(l,24)-R(l,18))>tol,status(l)="ERROR_FIXED_YAW_BOUND";
    elseif R(l,22)~=3||R(l,30)~=1,status(l)="ERROR_FREE_YAW_INVERSE";
    else,status(l)="OK";end
   catch ME,status(l)="ERROR_"+string(ME.identifier);end
  end
  names={'cycle','time','confirmed','active','cbfSuccess','rawOut','issuedT','issuedTauX','issuedTauY','issuedTauZ','targetT0','targetTauX','targetTauY','targetTauZ','issuedParityError','yawRowProbeError','yawRhsProbeError','fixedYawTorqueLowerBound','fixedYawBoxResidual','deltaAccelZ','accelAffineError','accelRank','fixedYawDeltaXYNorm','fixedYawTorqueResidual','fixedYawFullMatch','freeYawDeltaXYNorm','freeYawDeltaYawAccel','freeYawTorqueResidual','freeYawThrustResidual','freeYawFullMatch'};
  T=array2table(R,'VariableNames',names);T.status=status;T.section=repmat(string(section),height(T),1);
  writetable(T,fullfile(data,[section,'_STRUCTURE_DETAIL_214.csv']));
  if isempty(allR),allR=T;else,allR=[allR;T];end %#ok<AGROW>
  ok=status=="OK";act=ok&T.active==1;bad=ok&T.rawOut==1;
  Q(i,:)={string(section),height(T),sum(ok),sum(startsWith(status,'ERROR_')),sum(status=="UNCONFIRMED_TARGET"),sum(act),sum(bad),sum(ok&T.cbfSuccess==0),maxFinite214(T.issuedParityError),maxFinite214(T.yawRowProbeError),maxFinite214(T.yawRhsProbeError),sum(ok&T.accelRank==3),sum(act&T.fixedYawFullMatch==1),sum(act&T.freeYawFullMatch==1),sum(bad&T.fixedYawBoxResidual>1e-8),maxFinite214(T.accelAffineError),maxFinite214(T.freeYawTorqueResidual),maxFinite214(abs(T.freeYawDeltaYawAccel)),maxFinite214(T.freeYawDeltaXYNorm)};
 catch ME
  errors(i)=string(getReport(ME,'extended','hyperlinks','off'));Q(i,:)=[{string(section)},num2cell(nan(1,18))];
 end
end
S=cell2table(Q,'VariableNames',{'section','selected','valid','errors','unconfirmed','active','rawOut','cbfFailure','maxParity','maxYawRowProbeError','maxYawRhsProbeError','rankThree','activeFixedYawFullMatch','activeFreeYawFullMatch','rawOutFixedYawBoxImpossible','maxAccelAffineError','maxFreeYawTorqueResidual','maxAbsFreeYawAccel','maxFreeYawDeltaXY'});S.errorReport=errors;
writetable(S,fullfile(data,'STRUCTURE_SUMMARY_214.csv'));if ~isempty(allR),writetable(allR,fullfile(data,'STRUCTURE_ALL_214.csv'));end
ok=all(S.errors==0)&all(strlength(errors)==0)&all(S.selected==S.valid+S.unconfirmed);
result=struct('finished',ok,'selected',sum(S.selected),'valid',sum(S.valid),'wallSeconds',toc(t),'output',out);
fid=fopen(fullfile(data,'REPORT.txt'),'w');fprintf(fid,'REV214 offline structural audit; finished=%d; selected=%d; valid=%d; elapsed=%.3f s\nNo closed-loop flight, no production changes, no feasibility/safety certificate. Target T0 is an instantaneous thrust only. Free yaw acceleration is counterfactual only.\n',ok,result.selected,result.valid,result.wallSeconds);fclose(fid);
archive214(data,out);fprintf('[REV214] finished=%d: %s\n',ok,out);
end

function [u,M,b,vf]=map214(h,par,P,x,j)
vf=h.Vfd_SuspendedLoadxyDst(par.dt,x,j.',par.F1);vs=h.Vs_SuspendedLoadxyDst(x,j.',vf,P,par.F2,par.F3,par.F4);
uf=h.Uf_SuspendedLoadxyDst(x,j.',vf,P);M=h.Beta2_SuspendedLoadxyDst(x,j.',vf,P);b=h.V2_alpha2_SuspendedLoadxyDst(x,j.',vf,vs.',P);
assert(all(isfinite([uf(:);M(:);b(:)]))&&rcond(M)>1e-12,'REV214:IllConditioned');u=[uf(1);M\b];
end
function x=maxFinite214(v)
v=v(isfinite(v));if isempty(v),x=NaN;else,x=max(v);end
end
function h=hash214(s)
md=java.security.MessageDigest.getInstance('SHA-256');md.update(typecast(uint8(unicode2native(strrep(s,char(13),''),'UTF-8')),'int8'));h=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]));
end
function cleanup214(w)
if isfolder(w),try,rmdir(w,'s');catch,end,end
end
function archive214(data,out)
staged=[tempname(fileparts(out)),'.zip'];ls=dir(data);ls=ls(~ismember({ls.name},{'.','..'}));zip(staged,{ls.name},data);assert(isfile(staged),'REV214:ZipMissing');
[ok,msg]=movefile(staged,out,'f');assert(ok,'REV214:ZipReplace','%s',msg);
end
