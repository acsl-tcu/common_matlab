function S=CBF_REAL_JOINT_SD_MASS_INTERVAL(action,D,S,x,u)
% Causal set-membership update, constant positive load mass.
% Assumes original taut model, known exact mQ,L,J,g, executed ZOH input,
% and deterministic state-error bounds D.errorBounds. No true mass input.
% Observe at start of hold; commit only the input that is actually applied.
% Block length 20 holds. Noninformative blocks skipped. Contradiction fails
% closed, rather than using a point estimate as a safety guarantee.
% Real-arithmetic inclusion; numerical padding below is NOT roundoff proof.
switch action
 case 'init'
  m=D.massInterval(:);assert(numel(m)==2&&all(isfinite(m))&&m(1)>0&&m(2)>=m(1));
  S=struct('massInterval',m,'count',0,'integral',[0;0],'vstart',NaN,'updates',0,'skipped',0,'blockHolds',20);
 case 'observe'
  if isnan(S.vstart),S.vstart=x(13);end
  if S.count<S.blockHolds,return;end
  assert(S.count==S.blockHolds,'CBFMass:Order','Missing observe call.');
  p=D.p;e=D.errorBounds;
  num=x(13)-S.vstart+p.g*D.H*S.count+[-2;2]*e(2);
  den=S.integral;
  % Small outward padding for numerical robustness only.
  num=num+[-1;1]*1e-10*(1+max(abs(num)));
  den=den+[-1;1]*1e-10*(1+max(abs(den)));
  if den(1)>0&&num(1)>0
   eta=[num(1)/den(2);num(2)/den(1)];
   m=[1/eta(2);1/eta(1)]-p.m;
   m=m+[-1;1]*1e-10*(1+max(abs(m)));
   old=S.massInterval;next=[max(old(1),m(1));min(old(2),m(2))];
   assert(all(isfinite(next))&&next(1)<=next(2),'CBFMass:Inconsistent','Mass interval inconsistent with model/measurement assumptions.');
   S.massInterval=next;S.updates=S.updates+1;
  else
   S.skipped=S.skipped+1;
  end
  S.vstart=x(13);S.count=0;S.integral=[0;0];
 case 'commit'
  assert(isfinite(S.vstart)&&S.count<S.blockHolds,'CBFMass:Order','Observe before commit.');
  p=D.p;e=D.errorBounds(:);J=D.J(:);H=D.H;T=u(1);tau=u(2:4);
  assert(T>0&&all(isfinite(x))&&all(isfinite(u)),'CBFMass:Input','Invalid hold.');
  Q=x(1:4)/norm(x(1:4));q=x(14:16)/norm(x(14:16));w=x(5:7);
  qd=cross(x(17:19),q);b=[2*(Q(2)*Q(4)+Q(1)*Q(3));2*(Q(3)*Q(4)-Q(1)*Q(2));1-2*(Q(2)^2+Q(3)^2)];
  W=(norm(sqrt(J).*w)+e(6)+H*norm(tau./sqrt(J)))/sqrt(min(J));
  Ta=T/(p.m*p.L);v0=norm(qd)+e(5);Z=v0+H*Ta;delta0=acos(min(1,max(-1,-q'*b)));
  for it=1:3
   angle=min(pi/2,delta0+e(3)+e(4)+H*(W+Z));
   Z=min(Z,v0+H*Ta*sin(angle));
  end
  B=min(pi,e(3)+H*W);A=min(pi,e(4)+H*Z);delta=min(pi,delta0+B+A);
  zmin=max(0,norm(qd)-e(5)-H*Ta*sin(min(pi/2,delta)));
  dot=[-cos(max(0,delta0-B-A));-cos(delta)];ch=2*sin(A/2);
  qz=[max(-1,q(3)-ch);min(1,q(3)+ch)];
  a=T*dot-p.m*p.L*[Z^2;zmin^2];
  v=a*qz.';I=H*[min(v(:));max(v(:))];
  I=I+[-1;1]*1e-10*(1+max(abs(I)));
  S.integral=S.integral+I;S.count=S.count+1;
 otherwise
  error('CBFMass:Action','Unknown action.');
end
end
