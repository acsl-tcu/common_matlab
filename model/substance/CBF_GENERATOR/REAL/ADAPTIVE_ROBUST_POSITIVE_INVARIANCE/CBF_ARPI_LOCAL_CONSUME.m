function [A,renewed,status]=CBF_ARPI_LOCAL_CONSUME(A,xh,directMass)
if nargin<3,directMass=[];end
% Work on a value copy: only GUI_SESSION commit publishes the active bank.
renewed=false;status='local_observer_contract';S=A.S;B=A.B;q=B.Q{S.cell};
if S.age<q.N,return;end
if S.age~=q.N||~S.certified||~isfield(S,'pendingLocal')||isempty(S.pendingLocal),A=[];return;end
R=S.pendingLocal;
if R.source~=A.bankIndex||R.cell~=S.cell||R.tick~=S.tick||~isequal(R.p,S.p)||~isequal(R.v,S.v)||~isequal(R.a,S.a)||~isequal(R.ids,S.ids)||~isequal(R.c,S.c)||~isequal(R.Q,S.Q)||~isequal(R.center,S.sensorCenter),A=[];return;end
native=isfield(B,'runtimeKernel')&&B.runtimeKernel;
if isempty(directMass)
 [I,st]=CBF_ARPI_CAPACITY_OBSERVE(S.I,q,xh(13)-S.v0,S.Blo,S.Bhi,native);
else
 [I,st]=CBF_ARPI_DIRECT_MASS_SAMPLE(S.I,q,S.age,directMass);
 status='local_direct_mass_contract';
end
if st~=1||I(1)<R.L-1e-10||I(2)>R.U+1e-10||diff(I)>R.w+1e-10,A=[];return;end
T=A.family.banks{R.target};cellId=CBF_ARPI_FLIGHT_CELL(T,I);h=CBF_ARPI_FLIGHT_HORIZON(T,I);
if isempty(cellId)||h<max(1,sum(R.n)),status='local_target_mass';A=[];return;end
D=T.D;D.center=mean(I);[z,~,valid]=CBF_ARPI_ERROR_STATE(xh,S.p,S.v,S.a,D);
if ~valid,status='local_target_state';A=[];return;end
pack=A.family.target{R.target};[pass,~]=CBF_ARPI_LOCAL_GATE(T.M,T.ME,pack.block,pack.blockME,z,A.family.block);
if ~pass,status='local_target_state';A=[];return;end
% Target geometry was reserved from the previous sensor snapshot. Force
% a fresh full row calculation for the new sensor snapshot in FLIGHT_STEP.
S.I=I;S.cell=cellId;S.age=0;S.v0=xh(13);S.Blo=[];S.Bhi=[];S.expiry=S.tick+h;
changed=R.target~=A.bankIndex||~isequal(R.n,S.planN)||~isequal(R.e,S.planEnd)||~isequal(R.N,S.N)||~isequal(R.b,S.b);
S.planN=R.n;S.planEnd=R.e;S.N=R.N;S.b=R.b;S.pendingLocal=[];S.forcePlaneRefresh=changed;
if changed,S.regionCache=[];end
A.B=T;A.bankIndex=R.target;A.S=S;renewed=true;status='renewed';
end
