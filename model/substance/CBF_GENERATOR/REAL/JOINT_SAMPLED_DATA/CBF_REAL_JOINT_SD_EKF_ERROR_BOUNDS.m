function out=CBF_REAL_JOINT_SD_EKF_ERROR_BOUNDS(action,varargin)
% Theoretical EKF/CBF error tools. Offline unless explicitly called by user.
% No controller, estimator, certificate or runtime policy is modified.
% Covariance is NOT a deterministic error bound. Conditional statements
% below require actual noise, model and initial-error containment.
switch char(action)
 case 'live',out=liveParameters(varargin{:});
 case 'covariance',out=covarianceBounds(varargin{:});
 case 'box',out=boxBounds(varargin{:});
 case 'update_box',out=updateBox(varargin{:});
 case 'intersect_measurement',out=intersectMeasurement(varargin{:});
 case 'measurement_bounds',out=measurementBounds(varargin{:});
 case 'propagate',out=propagate(varargin{:});
 case 'mass_interval',out=massInterval(varargin{:});
 case 'mass_position_interval',out=massPositionInterval(varargin{:});
 case 'mass_weighted_impulse',out=massWeightedImpulse(varargin{:});
 case 'velocity_from_positions',out=velocityFromPositions(varargin{:});
 case 'mass_effect',out=massEffect(varargin{:});
 case 'unobserved_load',out=unobservedLoad(varargin{:});
 case 'selftest',out=selftest();
 otherwise,error('CBFJointSD:EKFAction','Unknown EKF error action.');
end
end

function out=liveParameters(agent,x19,risk,method,p)
% This adapter deliberately supports only the exact current state order.
% A different EKF model must supply a verified mapping, not reuse indices.
if nargin<4,method='gaussian';end
E=agent.estimator.ekf;
assert(strcmp(string(E.model.name),'Load_mL_HL'),'CBFJointSD:EKFModel','Unsupported EKF model.');
assert(isequal(string(E.model.state.list(:)),["p";"q";"v";"w";"pL";"vL";"pT";"wL";"mL"]),'CBFJointSD:EKFOrder','Unsupported EKF state order.');
assert(isequal(double(E.model.state.num_list(:)),[3;3;3;3;3;3;3;3;1]),'CBFJointSD:EKFOrder','Unsupported block sizes.');
assert(nargin>=5,'CBFJointSD:EKFModelSource','Supply the certificate physical parameter vector explicitly; no implicit simulation truth.');
p=double(p(:));physical(p);
out=covarianceBounds(E.result.state.get(),x19,E.result.P,p,risk,method);
out.Q=E.Q;out.R=E.R;out.B=E.B;out.G=E.result.G;out.P=E.result.P;
out.processDesignCovariance=E.B*E.Q*E.B';out.dt=E.dt;
out.observationMatrix=E.JacobianH(0,0);out.physicalParameters=p;
end

function out=covarianceBounds(xhat,x19,P,p,risk,method)
% Risk is per sample. Gaussian: zero mean true error, actual covariance
% <= P. Secondmoment: actual E[e*e'] <= P (allows bias). No such
% dominance is established by the EKF Riccati recursion alone.
if nargin<6,method='gaussian';end
validateattributes(risk,{'numeric'},{'scalar','real','finite','>',0,'<',1});
validateattributes(P,{'numeric'},{'size',[25 25],'real','finite'});
assert(norm(P-P','fro')<=1e-10*max(1,norm(P,'fro')),'CBFJointSD:EKFCovariance','Covariance is not symmetric.');
P=(P+P')/2;
assert(min(eig(P))>=0,'CBFJointSD:EKFCovariance','Covariance is not positive semidefinite; no silent repair.');
switch char(method)
 case 'gaussian',scale=sqrt(2*gammaincinv(1-risk,25/2));
 case 'secondmoment',scale=sqrt(25/risk);
 otherwise,error('CBFJointSD:EKFRisk','Use gaussian or secondmoment.');
end
% E e'e metric argument is valid also on the support of singular P.
block=@(idx)scale*sqrt(max(0,max(eig(P(idx,idx)))));
J=physical(p);J=diag(sqrt(J.J));
% Exact maximum l1 bound over the Euler-error ellipsoid (8 sign vectors).
S=2*(dec2bin(0:7,3)-'0')-1;Pa=P(4:6,4:6);
att=scale*sqrt(max(0,max(sum((S*Pa).*S,2))));
r=[block(13:15);block(16:18);att;block(19:21);block(22:24); ...
 scale*sqrt(max(0,max(eig(J*P(10:12,10:12)*J))))];
out=mapBounds(xhat,x19,p,r);
out.kind='CONDITIONAL_COVARIANCE_ONLY';out.riskPerSample=risk;out.scale=scale;out.method=char(method);
out.stateBox=scale*sqrt(max(0,diag(P)));out.massRadius=out.stateBox(25);
out.covarianceDominanceEstablished=false;
out.deterministicCertified=false;out.robustForwardInvarianceCertified=false;
end

function out=boxBounds(xhat,x19,rad,p)
validateattributes(rad,{'numeric'},{'vector','numel',25,'nonnegative','real','finite'});rad=double(rad(:));
a=physical(p);
r=[norm(rad(13:15));norm(rad(16:18));sum(rad(4:6));norm(rad(19:21));norm(rad(22:24));norm(sqrt(a.J).*rad(10:12))];
out=mapBounds(xhat,x19,p,r);out.kind='CONDITIONAL_COMPONENT_BOX';out.stateBox=rad;out.massRadius=rad(25);
out.deterministicCertified=false;out.robustForwardInvarianceCertified=false;
end

function out=mapBounds(xhat,x19,p,r)
% Map to the exact reconstructed state used by the CBF, including any
% difference between the logged HLC center and the raw EKF coordinates.
validateattributes(xhat,{'numeric'},{'vector','numel',25,'real','finite'});xhat=double(xhat(:));
validateattributes(x19,{'numeric'},{'vector','numel',19,'real','finite'});x19=double(x19(:));
a=physical(p);k=a.m*a.L/(a.m+a.ml);
qc=x19(14:16);assert(norm(qc)>sqrt(eps));qc=qc/norm(qc);
qraw=xhat(19:21);wc=x19(17:19);wr=xhat(22:24);
% True q is unit length. Direct triangle bound avoids differentiating the
% EKF normalization and retains any center discrepancy exactly.
eq=min(2,r(4)+norm(qraw-qc));
% qdot = wL cross q. Use true unit q, and the actual CBF angular center.
eqd=r(5)+norm(wr-wc)+norm(wc)*eq;
ePL=r(1)+norm(xhat(13:15)-x19(8:10));
eVL=r(2)+norm(xhat(16:18)-x19(11:13));
R=quatRotation(x19(1:4));Re=eulerRotation(xhat(4:6));
E=Re'*R;sk=[E(3,2)-E(2,3);E(1,3)-E(3,1);E(2,1)-E(1,2)];
centerAngle=atan2(norm(sk)/2,max(-1,min(1,(trace(E)-1)/2)));
eR=min(pi,r(3)+centerAngle);
ey=r(6)+norm(sqrt(a.J).*(xhat(10:12)-x19(5:7)));
% rReduced=[position COM, velocity COM, full SO(3) geodesic angle,
% cable chord, cable direction rate, sqrt(J) angular momentum].
rr=[ePL+k*eq;eVL+k*eqd;eR;eq;eqd;ey];
out=struct('reducedRadius',rr,'certificateRadius',certificateRadius(rr), ...
 'centerAngle',centerAngle,'cableCenterDifference',norm(qraw-qc),'massErrorUsedAsFixedPlantParameter',false, ...
 'physicalParameters',double(p(:)));
end

function out=updateBox(r,A,G,C,predRemainder,measurementBound)
% e^- = A e + rho, |rho| <= predRemainder. A may be the Euler EKF A
% ONLY if rho rigorously includes nonlinear/discretization/model errors.
% Linear measurement y=C*x+v in one consistent chart, |v|<=bound.
% Mass clipping max(0,m) is non-expansive if true mass is nonnegative.
% No unmodelled state manager modifications are allowed in this theorem.
validateattributes(r,{'numeric'},{'vector','numel',25,'nonnegative','real','finite'});r=r(:);
validateattributes(A,{'numeric'},{'size',[25 25],'real','finite'});
validateattributes(C,{'numeric'},{'size',[12 25],'real','finite'});
validateattributes(G,{'numeric'},{'size',[25 12],'real','finite'});
validateattributes(predRemainder,{'numeric'},{'vector','numel',25,'nonnegative','real','finite'});
validateattributes(measurementBound,{'numeric'},{'vector','numel',12,'nonnegative','real','finite'});
K=eye(25)-G*C;
out=struct('predictedRadius',abs(A)*r+predRemainder(:), ...
 'posteriorRadius',abs(K*A)*r+abs(K)*predRemainder(:)+abs(G)*measurementBound(:), ...
 'conditionalOnValidRemainderAndNoiseBounds',true,'boundsVerifiedFromCovariance',false);
end

function out=measurementBounds(dronePositionBox,eulerBox,loadPositionBox,p)
% Actual sensor: y=[pQ;Euler;pL; normalize(pL-pQ)]. The normalized
% cable measurement is correlated with both position measurements.
% Do not interpret diagonal design R as its physical covariance.
validateattributes(dronePositionBox,{'numeric'},{'vector','numel',3,'real','finite','nonnegative'});
validateattributes(eulerBox,{'numeric'},{'vector','numel',3,'real','finite','nonnegative'});
validateattributes(loadPositionBox,{'numeric'},{'vector','numel',3,'real','finite','nonnegative'});
a=physical(p);dr=norm(dronePositionBox)+norm(loadPositionBox);
assert(dr<a.L,'CBFJointSD:EKFSensorDirection','Position bounds do not ensure a nondegenerate cable measurement.');
% For true delta=L*q, norm(normalize(delta+e)-q)<=2*norm(e)/L.
cableChord=min(2,2*dr/a.L);
out=struct('measurementBox',[dronePositionBox(:);eulerBox(:);loadPositionBox(:);repmat(cableChord,3,1)], ...
 'cableChordBound',cableChord,'conditionalOnSensorBounds',true);
end

function out=intersectMeasurement(predCenter,predRadius,y,C,noiseRadius,posteriorCenter)
% Set-membership update for selection observations only. A nonempty box
% contains every consistent true state when prediction/noise bounds hold.
% Recenter on actual EKF corrected state, not a guessed new covariance.
validateattributes(predCenter,{'numeric'},{'vector','numel',25,'real','finite'});
validateattributes(predRadius,{'numeric'},{'vector','numel',25,'nonnegative','real','finite'});
validateattributes(y,{'numeric'},{'vector','numel',12,'real','finite'});
validateattributes(C,{'numeric'},{'size',[12 25],'real','finite'});
validateattributes(noiseRadius,{'numeric'},{'vector','numel',12,'nonnegative','real','finite'});
validateattributes(posteriorCenter,{'numeric'},{'vector','numel',25,'real','finite'});
assert(all(sum(C==1,2)==1)&&all(sum(C~=0,2)==1),'CBFJointSD:EKFObservation','Requires exact coordinate selection C.');
lo=predCenter(:)-predRadius(:);hi=predCenter(:)+predRadius(:);
for i=1:12
 j=find(C(i,:)==1);lo(j)=max(lo(j),y(i)-noiseRadius(i));hi(j)=min(hi(j),y(i)+noiseRadius(i));
end
lo(25)=max(lo(25),0);ok=all(lo<=hi);
if ok,rad=max(abs(lo-posteriorCenter(:)),abs(hi-posteriorCenter(:)));else,rad=nan(25,1);end
out=struct('consistent',ok,'lower',lo,'upper',hi,'posteriorRadius',rad,'requiresValidPredictionAndNoiseBounds',true);
end

function out=propagate(x19,u,p,H,r0,d)
% Exact continuous comparison theorem for two taut-cable trajectories
% with the same fixed known parameters and same held physical command.
% d: certified additive RATE residual bounds in reduced coordinates;
% entries 1 and 4 must be zero (exact kinematics), entries 2,3,5,6
% are COM acceleration, SO(3) rate, qdd and normalized momentum rate.
% No unknown mass/inertia/length mismatch is silently absorbed.
if nargin<6,d=zeros(6,1);end
validateattributes(x19,{'numeric'},{'vector','numel',19,'real','finite'});x19=x19(:);
validateattributes(u,{'numeric'},{'vector','numel',4,'real','finite'});u=u(:);assert(u(1)>=0);
validateattributes(H,{'numeric'},{'scalar','real','finite','nonnegative'});
validateattributes(r0,{'numeric'},{'vector','numel',6,'real','finite','nonnegative'});r0=r0(:);
validateattributes(d,{'numeric'},{'vector','numel',6,'real','finite','nonnegative'});d=d(:);assert(d(1)==0&&d(4)==0);
a=physical(p);q=x19(14:16);assert(norm(q)>sqrt(eps));q=q/norm(q);
Y0=norm(sqrt(a.J).*x19(5:7));S0=norm(cross(x19(17:19),q));
Ta=u(1)/(a.m*a.L);Yhat=Y0+H*norm(u(2:4)./sqrt(a.J));Ytrue=Yhat+r0(6)+H*d(6);
Shat=S0+H*Ta;Strue=Shat+r0(5)+H*d(5);
ci=abs(a.J([2 3 1])-a.J([3 1 2]))/sqrt(prod(a.J));
A=zeros(6);A(1,2)=1;A(2,3)=u(1)/(a.m+a.ml);A(3,6)=1/sqrt(min(a.J));
A(4,5)=1;A(5,3)=Ta;A(5,4)=Strue^2+2*Ta;A(5,5)=Strue+Shat;A(6,6)=norm(ci)*(Ytrue+Yhat);
% Nonnegative comparison: r(t) monotone, so endpoint also bounds hold.
% Augmented exponential avoids inversion when A is singular.
z=expm(H*[A,d;zeros(1,7)])*[r0;1];rr=max(r0,z(1:6));
out=struct('A',A,'reducedInitialRadius',r0,'reducedEndRadius',rr,'certificateEndRadius',certificateRadius(rr), ...
 'momentumNormUpper',[Yhat;Ytrue],'cableSpeedUpper',[Shat;Strue],'rateDisturbanceBound',d, ...
 'duration',H,'physicalParameters',double(p(:)),'conditionalComparisonTheorem',true, ...
 'roundoffCertified',false,'robustForwardInvarianceCertified',false);
end

function out=massInterval(prior,mQ,g,H,dvQ,dvL,impulse,rQ,rL,rI)
% Fixed unknown positive payload mass; mQ,g known. Integrated momentum:
% mL*(dvL+g*H*e3)=impulse-mQ*(dvQ+g*H*e3).
% impulse is the actual integral of thrust direction times thrust. rI must
% enclose force realization, quadrature and external impulse error.
% rQ,rL enclose velocity DIFFERENCES, not endpoint velocity errors.
% The box relaxation gives an OUTER mass interval (not an estimate).
validateattributes(prior,{'numeric'},{'vector','numel',2,'real','finite','positive'});
assert(prior(1)<=prior(2));validateattributes(mQ,{'numeric'},{'scalar','real','finite','positive'});
validateattributes(g,{'numeric'},{'scalar','real','finite','positive'});
validateattributes(H,{'numeric'},{'scalar','real','finite','positive'});
for v={dvQ,dvL,impulse},validateattributes(v{1},{'numeric'},{'vector','numel',3,'real','finite'});end
for v={rQ,rL,rI},validateattributes(v{1},{'numeric'},{'vector','numel',3,'real','finite','nonnegative'});end
A=dvL(:)+[0;0;g*H];B=impulse(:)-mQ*(dvQ(:)+[0;0;g*H]);
eA=rL(:);eB=rI(:)+mQ*rQ(:);
% For m>=0, overlap of [m*Alo,m*Ahi] with [Blo,Bhi] iff
% m*Alo<=Bhi and -m*Ahi<=-Blo. Avoid division by zero.
a=[A-eA;-(A+eA)];b=[B+eB;-(B-eB)];lo=prior(1);hi=prior(2);ok=true;
for j=1:6
 if a(j)>0,hi=min(hi,b(j)/a(j));elseif a(j)<0,lo=max(lo,b(j)/a(j));elseif b(j)<0,ok=false;end
end
ok=ok&&lo<=hi;
if ok,interval=[lo;hi];else,interval=[NaN;NaN];end
out=struct('interval',interval,'consistent',ok,'prior',prior(:),'excitationInterval',[A-eA,A+eA], ...
 'informative',ok&&(lo>prior(1)||hi<prior(2)),'conditionalOnImpulseAndVelocityBounds',true, ...
 'massRobustCBFCertified',false,'roundoffCertified',false);
end

function out=velocityFromPositions(p0,p1,H,r0,r1,aBound,vhat)
% Causal terminal velocity enclosure for bounded acceleration per axis.
% Position errors are component boxes. Recenter on the actual EKF velocity.
for v={p0,p1,vhat},validateattributes(v{1},{'numeric'},{'vector','numel',3,'real','finite'});end
for v={r0,r1,aBound},validateattributes(v{1},{'numeric'},{'vector','numel',3,'real','finite','nonnegative'});end
validateattributes(H,{'numeric'},{'scalar','real','finite','positive'});
center=(p1(:)-p0(:))/H;rad=(r0(:)+r1(:))/H+H*aBound(:)/2;
out=struct('center',center,'radius',rad,'ekfRadius',rad+abs(center-vhat(:)), ...
 'conditionalOnPositionAndAccelerationBounds',true,'roundoffCertified',false);
end

function out=massWeightedImpulse(t,T,b,angleBound,forceError)
% Causal [0,2H] window, t relative to oldest sample; columns of b are
% nominal thrust-axis directions at each hold start. T>=0 held input.
% angleBound(j) encloses the angle between true b(s) and nominal b(:,j)
% over the ENTIRE hold; e.g. measurement angle bound + angular-rate*dt.
% forceError(:,j) is componentwise residual net-force bound including
% thrust realization and external disturbances, throughout that hold.
validateattributes(t,{'numeric'},{'vector','real','finite'});t=t(:).';
assert(numel(t)>=2&&t(1)==0&&all(diff(t)>0));N=numel(t)-1;H=t(end)/2;
validateattributes(T,{'numeric'},{'vector','numel',N,'real','finite','nonnegative'});T=T(:).';
validateattributes(b,{'numeric'},{'size',[3 N],'real','finite'});
assert(all(abs(vecnorm(b)-1)<=1e-10),'CBFJointSD:ImpulseDirection','Nominal directions must be unit vectors.');
validateattributes(angleBound,{'numeric'},{'vector','numel',N,'real','finite','nonnegative'});angleBound=angleBound(:).';
validateattributes(forceError,{'numeric'},{'size',[3 N],'real','finite','nonnegative'});
% Antiderivative of the triangular weight w(s)=min(s,2H-s).
F=.5*t.^2-max(0,t-H).^2;W=diff(F);
assert(all(W>=0),'CBFJointSD:ImpulseWeights','Invalid triangular weights.');
I=b*(W.*T).';chord=2*sin(min(pi,angleBound)/2);
rad=forceError*W.'+sum(W.*T.*chord)*ones(3,1);
out=struct('impulse',I,'radius',rad,'halfWindow',H,'weights',W, ...
 'conditionalOnForceAndAngleBounds',true,'roundoffCertified',false);
end

function out=massPositionInterval(prior,mQ,g,H,pQ,pL,impulse,rQ,rL,rI)
% Position-only integrated momentum with triangular weight on [-H,H].
% pQ/pL: columns at -H,0,+H, measured positions in a common frame.
% rQ/rL: componentwise endpoint position error bounds, 3-by-3, or 3-by-1
% shared bound. impulse = integral (H-|t|)*T*b dt; rI encloses all
% weighted impulse errors including external forces. H is half-window.
% No acceleration or velocity numerical differentiation is required.
validateattributes(prior,{'numeric'},{'vector','numel',2,'real','finite','positive'});assert(prior(1)<=prior(2));
validateattributes(mQ,{'numeric'},{'scalar','real','finite','positive'});
validateattributes(g,{'numeric'},{'scalar','real','finite','positive'});
validateattributes(H,{'numeric'},{'scalar','real','finite','positive'});
for v={pQ,pL},validateattributes(v{1},{'numeric'},{'size',[3 3],'real','finite'});end
validateattributes(impulse,{'numeric'},{'vector','numel',3,'real','finite'});
validateattributes(rI,{'numeric'},{'vector','numel',3,'real','finite','nonnegative'});
if numel(rQ)==3,rQ=repmat(rQ(:),1,3);end
if numel(rL)==3,rL=repmat(rL(:),1,3);end
for v={rQ,rL},validateattributes(v{1},{'numeric'},{'size',[3 3],'real','finite','nonnegative'});end
w=[1;-2;1];A=pL*w+[0;0;g*H^2];B=impulse(:)-mQ*(pQ*w+[0;0;g*H^2]);
eA=rL*abs(w);eB=rI(:)+mQ*rQ*abs(w);
a=[A-eA;-(A+eA)];b=[B+eB;-(B-eB)];lo=prior(1);hi=prior(2);ok=true;
for j=1:6
 if a(j)>0,hi=min(hi,b(j)/a(j));elseif a(j)<0,lo=max(lo,b(j)/a(j));elseif b(j)<0,ok=false;end
end
ok=ok&&lo<=hi;if ok,interval=[lo;hi];else,interval=[NaN;NaN];end
out=struct('interval',interval,'consistent',ok,'prior',prior(:),'informative',ok&&(lo>prior(1)||hi<prior(2)), ...
 'conditionalOnPositionAndWeightedImpulseBounds',true,'massRobustCBFCertified',false,'roundoffCertified',false);
end

function out=massEffect(p,interval,Tmax,qdotUpper)
% Isolate changes caused by the unknown constant load mass alone. Same
% physical drone, cable length, gravity and input; same q,qdot at comparison.
% COM coordinates themselves depend on the mass. These are contributions,
% not a complete robust membership/hold test for uncertain mass.
a=physical(p);validateattributes(interval,{'numeric'},{'vector','numel',2,'real','finite','positive'});
assert(interval(1)<=a.ml&&a.ml<=interval(2),'CBFJointSD:MassCenter','Nominal mass must be in the interval.');
validateattributes(Tmax,{'numeric'},{'scalar','real','finite','nonnegative'});
validateattributes(qdotUpper,{'numeric'},{'scalar','real','finite','nonnegative'});
d=max(abs(1./(a.m+interval(:))-1/(a.m+a.ml)));
k=a.m*a.L*d;
out=struct('reciprocalTotalMassDeviation',d,'comPositionContribution',k, ...
 'comVelocityContribution',k*qdotUpper,'comAccelerationContribution',Tmax*d, ...
 'massInterval',interval(:),'massRobustCBFCertified',false);
end

function out=unobservedLoad(pQ,vQ,qhat,qdotHat,L,rp,rv,angle,rqd)
% Geometry only, for a taut cable with known fixed length. The direction
% and direction-rate error bounds must be supplied/proved separately.
% No observer convergence or cable-angle invariant is assumed here.
for v={pQ,vQ,qhat,qdotHat},validateattributes(v{1},{'numeric'},{'vector','numel',3,'real','finite'});end
validateattributes(L,{'numeric'},{'scalar','real','finite','positive'});
for v={rp,rv,angle,rqd},validateattributes(v{1},{'numeric'},{'scalar','real','finite','nonnegative'});end
assert(angle<=pi&&abs(norm(qhat)-1)<=1e-10&&abs(qhat(:)'*qdotHat(:))<=1e-10*max(1,norm(qdotHat)));
chord=2*sin(angle/2);
out=struct('loadPositionCenter',pQ(:)+L*qhat(:),'loadVelocityCenter',vQ(:)+L*qdotHat(:), ...
 'loadPositionRadius',rp+L*chord,'loadVelocityRadius',rv+L*rqd, ...
 'cableChordRadius',chord,'conditionalOnTautCableAndDirectionBounds',true,'observerConvergenceCertified',false);
end

function e=certificateRadius(r)
% Existing terminal audit expects thrust-axis angle and cable angle.
% Full SO(3) angle also bounds thrust-axis angle.
e=r(:);e(3)=min(pi,e(3));e(4)=2*asin(min(1,e(4)/2));
end
function p=physical(v)
validateattributes(v,{'numeric'},{'vector','numel',9,'real','finite'});v=double(v(:));
assert(all(v(1:7)>0)&&all(v(8:9)==0),'CBFJointSD:EKFPhysical','Requires positive fixed known physical parameters and no nominal xy disturbance.');
p=struct('m',v(1),'J',v(2:4),'g',v(5),'ml',v(6),'L',v(7));
end
function R=quatRotation(q)
assert(norm(q)>sqrt(eps));q=q(:)/norm(q);v=q(2:4);
R=(q(1)^2-v'*v)*eye(3)+2*v*v'+2*q(1)*[0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];
end
function R=eulerRotation(q)
c=cos(q);s=sin(q);R=[c(3) -s(3) 0;s(3) c(3) 0;0 0 1]*[c(2) 0 s(2);0 1 0;-s(2) 0 c(2)]*[1 0 0;0 c(1) -s(1);0 s(1) c(1)];
end
function out=selftest()
p=[.762;.022;.03;.048;9.81;.14;2;0;0];x=zeros(25,1);x(21)=-1;x(25)=p(6);x19=[1;zeros(14,1);-1;zeros(3,1)];
r=boxBounds(x,x19,zeros(25,1),p);assert(all(r.reducedRadius==0));
v=propagate(x19,[sum(p([1 6]))*p(5);zeros(3,1)],p,.025,zeros(6,1));assert(all(v.reducedEndRadius==0));
c=covarianceBounds(x,x19,eye(25)*1e-6,p,.01,'gaussian');assert(all(c.reducedRadius>0)&&~c.deterministicCertified);
C=zeros(12,25);C(:,[1:6,13:15,19:21])=eye(12);G=zeros(25,12);
b=updateBox(ones(25,1),eye(25),G,C,zeros(25,1),zeros(12,1));assert(all(b.posteriorRadius==1));
m=intersectMeasurement(x,ones(25,1),C*x,C,zeros(12,1),x);assert(m.consistent&&all(m.posteriorRadius([1:6,13:15,19:21])==0));
M=massInterval([.01;2],p(1),p(5),.1,zeros(3,1),zeros(3,1),[0;0;sum(p([1 6]))*p(5)*.1],zeros(3,1),zeros(3,1),zeros(3,1));
assert(M.consistent&&max(abs(M.interval-p(6)))<1e-12);
N=massInterval([.01;2],p(1),p(5),.1,[0;0;-p(5)*.1],[0;0;-p(5)*.1],zeros(3,1),zeros(3,1),zeros(3,1),zeros(3,1));assert(N.consistent&&isequal(N.interval,[.01;2]));
% Observed-load position-only mass method: hover with exact observations.
I=massWeightedImpulse([0 .025 .05 .075 .1],repmat(sum(p([1 6]))*p(5),1,4),repmat([0;0;1],1,4),zeros(1,4),zeros(3,4));
M=massPositionInterval([.01;2],p(1),p(5),I.halfWindow,zeros(3,3),zeros(3,3),I.impulse,zeros(3,1),zeros(3,1),I.radius);
assert(M.consistent&&max(abs(M.interval-p(6)))<1e-12);
V=velocityFromPositions(zeros(3,1),[1;0;0],.5,zeros(3,1),zeros(3,1),[2;0;0],[2;0;0]);
assert(isequal(V.center,[2;0;0])&&isequal(V.radius,[.5;0;0]));
L=unobservedLoad(zeros(3,1),zeros(3,1),[0;0;-1],zeros(3,1),p(7),0,0,pi/3,0);assert(abs(L.loadPositionRadius-p(7))<1e-12);
out=struct('passed',true,'scope','MATLAB arithmetic smoke test only, not a robust invariance theorem');disp(out);
end
