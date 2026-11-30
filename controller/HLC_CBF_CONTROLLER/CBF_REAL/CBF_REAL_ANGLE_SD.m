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

