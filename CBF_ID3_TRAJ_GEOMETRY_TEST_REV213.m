function result=CBF_ID3_TRAJ_GEOMETRY_TEST_REV213
% Offline exact reference-jet inverse audit, using REV212 confirmed records.
% Does not run HLC.do, CBF, simulation, or alter any source or trajectory.
root=fileparts(mfilename('fullpath'));input=fullfile(root,'CBF_ID3_TRAJ_GEOMETRY_REV212_RESULTS.zip');
out=fullfile(root,'CBF_ID3_TRAJ_GEOMETRY_REV213_RESULTS.zip');
assert(isfile(input),'REV213:MissingInput','Put the REV212 results ZIP beside this m-file.');
work=tempname;mkdir(work);cl=onCleanup(@()cleanup213(work)); %#ok<NASGU>
% Restore original path independently of cleanup of the work folder.
oldpath=path;pc=onCleanup(@()path(oldpath)); %#ok<NASGU>
indir=fullfile(work,'input');mkdir(indir);unzip(input,indir);data=fullfile(work,'results');mkdir(data);t=tic;
assert(strcmp(strtrim(fileread(fullfile(indir,'BUILD_ID.txt'))),'REV212_UNIFIED_THEORY_AUDIT'),'REV213:WrongBuild');
project=root;if ~isfile(fullfile(project,'DRONE.m'))&&isfile(fullfile(root,'project','DRONE.m')),project=fullfile(root,'project');end
assert(isfile(fullfile(project,'DRONE.m')),'REV213:ProjectRoot','Run in original common_matlab directory.');
addpath(genpath(fullfile(project,'controller')),'-begin');addpath(project,'-begin');rehash;
classfile=which('HLC_SUSPENDED_LOAD_CBF_REAL');assert(~isempty(classfile)&&startsWith(string(classfile),string([project,filesep]),'IgnoreCase',ispc),'REV213:HLCPath');
files={'Vfd_SuspendedLoadxyDst.m','Vs_SuspendedLoadxyDst.m','Uf_SuspendedLoadxyDst.m','Beta2_SuspendedLoadxyDst.m','V2_alpha2_SuspendedLoadxyDst.m'};expected={'1e449c6165412692895aee2abf769bf4bd08f9eba61df0a4045e31dace203e5c','780d7e83ec099da2b005f5bddf07b2c9553f14fea60a41a68d1360eca7bbea97','2e8d53881045046ce6ef8451834517ac43ed721d02b06e0ed98ea07475751c63','12f7bea641e30ccec044bbffac7e375c4238a537d7db0a9bd0cea07a9c10d4ed','1aeb6c07441e8eb46cc6cb6a7c1a1b8babdbe3c9a80b4c54b2c3813a461fe361'};actual=strings(numel(files),1);
for k=1:numel(files),actual(k)=hash213(fileread(fullfile(fileparts(classfile),files{k})));end
match=actual==string(expected(:));writetable(table(string(files(:)),string(expected(:)),actual,match,'VariableNames',{'file','expected','actual','match'}),fullfile(data,'SOURCE_CHECK_213.csv'));
assert(all(match),'REV213:SourceChanged','Generated HLC formulas differ from archived original; no inference allowed.');
F=dir(fullfile(indir,'**','HLC_MAP_INPUTS_212.mat'));assert(numel(F)==5,'REV213:InputCount');
allR=table();Q=cell(numel(F),17);errors=strings(numel(F),1);
for i=1:numel(F)
 folder=F(i).folder;[~,section]=fileparts(fileparts(folder));
 try
  A=load(fullfile(folder,F(i).name));D=readtable(fullfile(folder,'DETAIL.csv'),'TextType','string');
  assert(size(A.S,1)==height(D)&&size(A.A,1)==height(D)&&size(A.S,2)==19&&size(A.A,2)==28,'REV213:Shape');
  % Only a nominal formula object. ID0 constructor has no application lifecycle.
  h=HLC_SUSPENDED_LOAD_CBF_REAL([],A.par,0);
  ids=unique([A.sel(:);find(D.currentActive==1);find(D.rawOutOfBox==1|D.cbfSuccess==0)]);
  R=nan(numel(ids),48);status=strings(numel(ids),1);
  for l=1:numel(ids)
   k=ids(l);x=A.S(k,:).';j=A.A(k,:).';raw=[D.Traw(k);D.tauXraw(k);D.tauYraw(k);D.tauZraw(k)];
   % T0 is the beginning-of-hold thrust, NOT an assumed constant thrust.
   target=[D.T0(k);D.tauX(k);D.tauY(k);D.tauZ(k)];
   R(l,40:48)=[raw(:).',target(:).',norm(j(25:27))];
   R(l,1:8)=[k,D.time(k),D.currentValid(k),D.currentActive(k),D.cbfSuccess(k),D.rawOutOfBox(k),norm(target(2:4)-raw(2:4)),abs(target(1)-raw(1))];
   try
    [u,M,b,vf]=map213(h,A.par,A.P,x,j);pe=norm(u-raw,inf);R(l,9)=pe;
    assert(pe<=1e-8*(1+norm(raw,inf)),'REV213:Parity');
    if D.currentValid(k)~=1||any(~isfinite(target)),status(l)="UNCONFIRMED_TARGET";continue;end
    L=lift213(x);[z1,st1]=inverse213(h,A.par,A.P,x,j,target,L,u,M,b,vf);R(l,10:22)=z1;
    % Exact affine thrust dependence on translational z acceleration. Keep PV
    % and yaw fixed; all other lower jet components remain as issued.
    jp=j;jp(11)=jp(11)+1;up=h.Uf_SuspendedLoadxyDst(x,jp.',vf,A.P);g=up(1)-u(1);
    jm=j;jm(11)=jm(11)-.37;um=h.Uf_SuspendedLoadxyDst(x,jm.',vf,A.P);te=abs(um(1)-(u(1)-.37*g));
    R(l,23:24)=[g,te];assert(isfinite(g)&&abs(g)>1e-12&&te<=1e-8*(1+abs(um(1))),'REV213:ThrustAffine');
    da=(target(1)-u(1))/g;ja=j;ja(11)=ja(11)+da;R(l,25)=da;
    [ua,Ma,ba,vfa]=map213(h,A.par,A.P,x,ja);R(l,26)=abs(ua(1)-target(1));
    [z2,st2]=inverse213(h,A.par,A.P,x,ja,target,L,ua,Ma,ba,vfa);R(l,27:39)=z2;
    status(l)=st1+"/"+st2;
   catch ME,status(l)="ERROR_"+string(ME.identifier);end
  end
  names={'cycle','time','confirmed','active','cbfSuccess','rawOut','targetTorqueDifference','targetThrustDifference','issuedParityError'};
  metrics={'rcondM','rankG','affineError','boxYawResidual','delta6x','delta6y','delta6z','delta6Norm','torqueResidual','thrustResidual','inversePredictionError','targetTorqueMatch','targetFullMatch'};
  names=[names,strcat('six_',metrics),{'thrustSlope','thrustAffineError','deltaAccelZ','accelThrustResidual'},strcat('accelSix_',metrics),{'issuedT','issuedTauX','issuedTauY','issuedTauZ','targetT0','targetTauX','targetTauY','targetTauZ','issuedSixNorm'}];
  T=array2table(R,'VariableNames',names);T.status=status;T.section=repmat(string(section),height(T),1);
  writetable(T,fullfile(data,[section,'_INVERSE_DETAIL_213.csv']));
  if isempty(allR),allR=T;else,allR=[allR;T];end %#ok<AGROW>
  ok=status=="OK/OK";act=ok&T.active==1;bad=ok&T.rawOut==1;fail=ok&T.cbfSuccess==0;
  Q(i,:)={string(section),height(T),sum(ok),sum(startsWith(status,'ERROR_')),sum(status=="UNCONFIRMED_TARGET"),sum(act),sum(bad),sum(fail),maxFinite213(T.issuedParityError),sum(ok&T.six_rankG==2),sum(act&T.six_targetFullMatch==1),sum(act&T.accelSix_targetFullMatch==1),sum(bad&T.six_boxYawResidual>1e-8),sum(bad&T.accelSix_boxYawResidual>1e-8),maxFinite213(T.six_affineError),maxFinite213(T.accelSix_affineError),maxFinite213(T.accelSix_inversePredictionError)};
 catch ME
  errors(i)=string(getReport(ME,'extended','hyperlinks','off'));Q(i,:)=[{string(section)},num2cell(nan(1,16))];
 end
end
S=cell2table(Q,'VariableNames',{'section','selected','valid','errors','unconfirmed','active','rawOut','cbfFailure','maxParity','rankTwo','activeSixFullMatch','activeAccelSixFullMatch','rawOutSixBoxImpossible','rawOutAccelSixBoxImpossible','maxSixAffineError','maxAccelSixAffineError','maxInversePredictionError'});S.errorReport=errors;
writetable(S,fullfile(data,'INVERSE_SUMMARY_213.csv'));if ~isempty(allR),writetable(allR,fullfile(data,'INVERSE_ALL_213.csv'));end
ok=all(S.errors==0)&all(strlength(errors)==0)&all(S.selected==S.valid+S.unconfirmed);
result=struct('finished',ok,'selected',sum(S.selected),'valid',sum(S.valid),'wallSeconds',toc(t),'output',out);
fid=fopen(fullfile(data,'REPORT.txt'),'w');fprintf(fid,'REV213 offline audit; finished=%d; selected=%d; valid=%d; elapsed=%.3f s\nNo closed-loop flight, no production changes, no feasibility/safety certificate. Target T0 is an instantaneous thrust only.\n',ok,result.selected,result.valid,result.wallSeconds);fclose(fid);
archive213(data,out);fprintf('[REV213] finished=%d: %s\n',ok,out);
end

function L=lift213(x)
p=x(14:16);assert(all(isfinite(p))&&abs(p(3))>1e-12,'REV213:ChartSingular');
L=[1,0,-p(1)/p(3);0,1,-p(2)/p(3);0,0,0];
end
function [u,M,b,vf]=map213(h,par,P,x,j)
vf=h.Vfd_SuspendedLoadxyDst(par.dt,x,j.',par.F1);vs=h.Vs_SuspendedLoadxyDst(x,j.',vf,P,par.F2,par.F3,par.F4);
uf=h.Uf_SuspendedLoadxyDst(x,j.',vf,P);M=h.Beta2_SuspendedLoadxyDst(x,j.',vf,P);b=h.V2_alpha2_SuspendedLoadxyDst(x,j.',vf,vs.',P);
assert(all(isfinite([uf(:);M(:);b(:)]))&&rcond(M)>1e-12,'REV213:IllConditioned');u=[uf(1);M\b];
end
function [z,status]=inverse213(h,par,P,x,j,target,L,u,M,b,vf)
G=M\L;sv=svd(G);r=sum(sv>max(size(G))*eps(max(sv)));assert(r==2,'REV213:Rank');
% Two independent probes check exact affine map, not finite-difference fitting.
probe=[1,-.31;-.4,.77;.7,1.13];ae=0;
for k=1:2
 jj=j;jj(25:27)=jj(25:27)+probe(:,k);[up,Mp,bp,vfp]=map213(h,par,P,x,jj);
 er=max([norm(Mp-M,inf),norm(vfp-vf,inf),norm(bp-b-L*probe(:,k),inf),norm(up-u-[0;G*probe(:,k)],inf)]);ae=max(ae,er);
 assert(er<=1e-8*(1+norm(b,inf)+norm(u,inf)+norm(G,inf)),'REV213:AffineMismatch');
end
% Characterize torque-box intersection (original +/-1 Nm, no new limit).
% M(3,:)*tau=b(3) must hold because L(3,:)=0.
row=M(3,:);assert(norm(row)>0,'REV213:YawRow');boxResidual=max(0,abs(b(3))-sum(abs(row)))/norm(row);
% Moore-Penrose: least torque residual, then minimum Euclidean sixth-jet change.
d=pinv(G)*(target(2:4)-u(2:4));jj=j;jj(25:27)=jj(25:27)+d;[uv,~,~,~]=map213(h,par,P,x,jj);
pred=u+[0;G*d];predErr=norm(uv-pred,inf);assert(predErr<=1e-8*(1+norm(uv,inf)+norm(pred,inf)),'REV213:InverseMismatch');
tr=norm(uv(2:4)-target(2:4));expectedResidual=abs(row*target(2:4)-b(3))/norm(row);assert(abs(tr-expectedResidual)<=1e-8*(1+norm(target)+norm(uv)),'REV213:ProjectionResidual');fr=abs(uv(1)-target(1));tol=1e-8*(1+norm(target));
z=[rcond(M),r,ae,boxResidual,d(:).',norm(d),tr,fr,predErr,double(tr<=tol),double(tr<=tol&&fr<=tol)];status="OK";
end
function x=maxFinite213(v)
v=v(isfinite(v));if isempty(v),x=NaN;else,x=max(v);end
end
function h=hash213(s)
md=java.security.MessageDigest.getInstance('SHA-256');md.update(typecast(uint8(unicode2native(strrep(s,char(13),''),'UTF-8')),'int8'));h=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]));
end
function cleanup213(w)
if isfolder(w),try,rmdir(w,'s');catch,end,end
end
function archive213(data,out)
staged=[tempname(fileparts(out)),'.zip'];ls=dir(data);ls=ls(~ismember({ls.name},{'.','..'}));zip(staged,{ls.name},data);assert(isfile(staged),'REV213:ZipMissing');
[ok,msg]=movefile(staged,out,'f');assert(ok,'REV213:ZipReplace','%s',msg);
end
