function r=CBF_REAL_D2T_ANGLE_ROWS_SOURCE(action,varargin)
% Generation source for body and cable angle rows; limits and period supplied by caller.
% Physical model and derivatives unchanged. Use original w=[ddotT;tauX;tauY].
switch char(action)
 case 'config'
  r=cfg124();
 case 'rows'
  a=varargin{1};w=varargin{2};
  assert(a.o.bodyEnabled && a.o.cableEnabled,'CBF_REAL_ANGLE_SD:AngleFlags','Both tested angle flags must be enabled.');
  % Limits are configuration values; the barrier offsets use these values.
  % Retain both enabled flags and fixed design coefficients.
  validateattributes(a.o.bodyDeg,{'numeric'},{'scalar','real','finite','>',0,'<',90});
  validateattributes(a.o.cableDeg,{'numeric'},{'scalar','real','finite','>',0,'<',90});
  % H is the actual simulation/controller sampling period, not a design constant.
  validateattributes(a.H,{'numeric'},{'scalar','real','finite','positive'});
  r=anglefast119(a,w,cfg124());
 otherwise,error('CBF_REAL_ANGLE_SD:Action','Unknown angle evaluator action.');
end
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

function R=rot119(Q)
 a=Q(1);b=Q(2);c=Q(3);d=Q(4);R=[a*a+b*b-c*c-d*d,2*(b*c-a*d),2*(b*d+a*c);2*(b*c+a*d),a*a-b*b+c*c-d*d,2*(c*d-a*b);2*(b*d-a*c),2*(c*d+a*b),a*a-b*b-c*c+d*d];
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

