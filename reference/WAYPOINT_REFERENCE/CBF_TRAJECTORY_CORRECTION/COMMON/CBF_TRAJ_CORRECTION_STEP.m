function [s,after,d]=CBF_TRAJ_CORRECTION_STEP(s,evt,p,v,pD,before,parts,blend,o)
% Single production law from REV162 STALL_GUIDE. No HLC/CBF calls.
after=before;d=struct('reason','NOMINAL_FAST_PATH','blocked',NaN,'allowed',evt.returnGate, ...
    'directionWeight',NaN,'curveAllowance',NaN,'geometryMs',0,'detourMs',0, ...
    'detourWeight',0,'detourGuide',zeros(3,1),'detourTangent',zeros(3,1), ...
    'desiredTracking',nan(3,1),'blockerName','','blockerComponent',NaN,'stallStart',false);
if ~evt.active&&s.mode==0,return;end
vb=before(5:7);ep=p-before(1:3);ev=v-vb;
[n,d.directionWeight,sp]=localDirection(vb,o);w=d.directionWeight;
stallChecked=false;
if evt.returnGate
    d.blocked=false;
    if ~isempty(parts)
        gt=tic;[d.blocked,d.curveAllowance,ib]=returnBlocked(parts,p,pD,ep,n,w,sp,before(9:11),o);d.geometryMs=1000*toc(gt);
        if d.blocked
            d.blockerName=parts(ib).obstacleName;d.blockerComponent=parts(ib).componentIndex;
            if s.mode==1
                dt=tic;stallChecked=true;[s,engaged,d.stallStart]=stallGate(s,parts(ib),ep,v,o);
                if engaged,[d.detourGuide,d.detourWeight,d.detourTangent,s]=detourGuide(s,parts(ib),p,pD,ep,v,o);end
                d.detourMs=1000*toc(dt);
            end
        end
    end
    d.allowed=~d.blocked;
end
if ~stallChecked,s.stallCount=0;end
[corr,s,d.reason,d.desiredTracking]=generalCore(s,evt.active,evt.returnGate,d.allowed,ep,ev,n,w,blend,o,d.detourGuide-v,d.detourWeight);
if s.mode~=1,s.stallCount=0;s.stallLatched=false;end
if s.mode~=0,after(1:3)=p;after(5:7)=vb+corr(:,2);end
end

function [n,w,speed]=localDirection(vb,o)
% Directional weight is C1 in speed and exactly zero near stationary.
% Neither normalization of zero nor previous/future route orientation needed.
speed=norm(vb);n=zeros(3,1);w=0;
if speed<=o.zeroDirectionSpeed,return;end
n=vb/speed;
a=min(1,(speed-o.zeroDirectionSpeed)/(o.fullDirectionSpeed-o.zeroDirectionSpeed));w=a*a*(3-2*a);
end

function f=returnField(ep,n,w,o)
% A convex blend of two attractive fields, independent of CBF details.
% e'*f <=0, strictly negative for e~=0, in ideal velocity tracking.
if w==0,f=-smoothSat(o.returnGain*ep,o.alongReturnCap);return;end
ea=dot(n,ep);ec=ep-n*ea;
f=-n*smoothSat(o.returnGain*ea,o.alongReturnCap)-smoothSat(o.returnGain*ec,o.crossReturnCap);
if w<1,f=w*f-(1-w)*smoothSat(o.returnGain*ep,o.alongReturnCap);end
end

function [corr,s,reason,ve]=generalCore(s,active,gate,allowed,ep,ev,n,w,blend,o,detError,detWeight)
% Common correction, depends only on current PV reference and physical event.
old=s.mode;reason='NONE';ve=nan(3,1);gate=gate&&~active;allowed=allowed&&gate;
if old==0&&~active,corr=s.corr;return;end
if old==0,s.mode=1;s.quiet=0;reason='PHYSICAL_INTERVENTION';
elseif old==2
 if ~allowed,s.mode=1;s.quiet=0;if gate,reason='DIRECTIONAL_RETURN_BLOCKED';else,reason='RETURN_GATE_LOST';end,end
else
 if allowed,s.quiet=s.quiet+1;else,s.quiet=0;end
 if s.quiet>=o.quietSamples,s.mode=2;s.quiet=0;reason='DIRECTIONAL_QUIET_ELIGIBLE';end
end
if s.mode==1
 along=dot(n,ev);da=-.5*w*along;
 if ~gate&&~active,da=min(0,da);end
 ve=n*da;
 if gate,ve=ve-o.crossDamping*(ev-w*n*along);end
 if gate&&~allowed&&detWeight>0,ve=ve+detWeight*(detError-ve);end
else
 ve=-ev+returnField(ep,n,w,o);
 % Keep the last orbit orientation through RETURN; reset only at NOMINAL.
end
anchor=s.trackingError(:,2);if old==0,anchor=-ev;end
% Blend the tracking error, without clipping.
err=anchor+blend*(ve-anchor);cv=ev+err;
corr=[ep,cv,zeros(3,5)];
if s.mode==2&&allowed&&norm(ep)<=.005&&norm(ev)<=.04&&norm(cv)<=.01
 s.mode=0;s.quiet=0;corr=zeros(3,7);reason='RESIDUAL_COMPLETE';
end
s.corr=corr;s.trackingError(:,1)=0;s.trackingError(:,2)=err;if s.mode==0,s.trackingError(:)=0;s.detourAxis(:)=0;s.detourName='';s.detourComponent=NaN;end
end

function [blocked,extra,ib]=returnBlocked(parts,pL,pD,ep,n,w,speed,ab,o)
% Only a guide screen. No claim of safety, reachability or recursive feasibility.
% At normal speed retain REV157 geometry, with a bounded curvature allowance.
% At slow speed use full 3D midpoint-to-reference translation with gradually
% reduced forward/back extents, independent of tangent at a stop.
blocked=false;extra=0;ib=0;if isempty(parts),return;end
if w>0,[extra,~]=curveAllowance(n,w,speed,ab,o);end
o.margin=o.margin+extra;
if w==1,[blocked,ib]=returnBlockedFullDirection(parts,pL,pD,ep,n,o);return;end
mid=.5*(pL+pD);half=.5*(pD-pL);shift=-ep+w*n*dot(n,ep);ss=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);
 if ss>1e-16,u=min(1,max(0,-dot(d,shift)/ss));d=d+u*shift;end
 r=norm(d);if r<=1e-12,blocked=true;ib=j;return;end
 z=d/r;
 if strcmp(part.kind,'ellipsoid'),rz=norm(part.params.axes(:).*(part.R.'*z));
 elseif strcmp(part.kind,'sphere'),rz=part.params.radius;
 else,error('CBFTraj:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
 % Along z, compare the obstacle support to the full translation segment,
 % cable half-vector, and asymmetric longitudinal lookahead support.
 along=dot(z,n);look=w*max(o.backLook*along,-o.forwardLook*along);
 if r<=rz+abs(dot(z,half))+look+o.margin,blocked=true;ib=j;return;end
end
end

function [blocked,ib]=returnBlockedFullDirection(parts,pL,pD,ep,n,o)
% Conservative directional SCREEN, not a safety certificate. On straight
% routes, consider transverse return of the cable midpoint to the local
% path and longitudinal overlap with current cable plus a short lookahead.
% Only current sensor approximation parts are used. Any separating support
% direction excludes that part from this guide screen; otherwise block.
blocked=false;ib=0;if isempty(parts),return;end
mid=.5*(pL+pD);half=.5*(pD-pL);longHalf=abs(dot(n,half));halfPerp=half-n*dot(n,half);
shift=-(ep-n*dot(n,ep));shift2=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);along=dot(n,d);
 if strcmp(part.kind,'ellipsoid'),ax=part.params.axes(:);R=part.R;rn=norm(ax.*(R.'*n));
 elseif strcmp(part.kind,'sphere'),ax=part.params.radius;rn=ax;
 else,error('CBFTraj:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
 % obstacle projection vs cable interval enlarged in forward/back direction
 if along-longHalf-o.backLook>rn+o.margin || along+longHalf+o.forwardLook<-(rn+o.margin),continue;end
 d=d-n*along;
 if shift2>1e-16,u=min(1,max(0,-dot(d,shift)/shift2));d=d+u*shift;end
 r=norm(d);if r<=1e-12,blocked=true;ib=j;return;end
 z=d/r;
 if strcmp(part.kind,'ellipsoid'),rz=norm(ax.*(R.'*z));else,rz=ax;end
 % Exact support along z for the transverse projection of the ellipsoid
 % and cable half-vector. Overlap does NOT prove collision.
 if r<=rz+abs(dot(z,halfPerp))+o.margin,blocked=true;ib=j;return;end
end
end

function y=smoothSat(x,c)
% x and c have speed units; smooth at zero, asymptotic norm c.
y=x*(c/hypot(c,norm(x)));
end

function [extra,tl]=curveAllowance(n,w,speed,ab,o)
extra=0;tl=0;if w==0,return;end
aperp=norm(ab-n*dot(n,ab));D=o.forwardLook;
a=norm(ab);tl=2*D/(speed+hypot(speed,sqrt(2*a*D)));
extra=w*(.5*aperp*tl^2); % local quadratic distance budget, not a future safety proof
end

function [s,engaged,started]=stallGate(s,part,ep,v,o)
% Caller guarantees gated, blocked CARRY. A continuous dwell of nearly
% stationary measured motion is required. Latch avoids on/off at threshold.
key=part.obstacleName;component=part.componentIndex;
if ~strcmp(s.stallName,key)||~isequal(s.stallComponent,component)
 s.stallName=key;s.stallComponent=component;s.stallCount=0;s.stallLatched=false;
end
started=false;
if ~s.stallLatched
 if dot(v,v)<=o.stallSpeed^2&&dot(ep,ep)>.005^2,s.stallCount=s.stallCount+1;else,s.stallCount=0;end
 if s.stallCount>=o.stallSamples,s.stallLatched=true;started=true;end
end
engaged=s.stallLatched;
end

function [guide,weight,tangent,s]=detourGuide(s,part,pL,pD,ep,v,o)
% Same REV161 orbit geometry. Only invoked after sustained actual stall.
% Existing tracking-error blend supplies continuous onset; no new speed cap.
guide=zeros(3,1);tangent=zeros(3,1);weight=1;
mid=.5*(pL+pD);half=.5*(pD-pL);rad=mid-part.center(:);r=norm(rad);goal=-ep;
if r<=1e-12
 % Degenerate center: choose a finite outward direction; no safety claim.
 if norm(goal)>1e-12,rad=goal/norm(goal);else,rad=[1;0;0];end
else,rad=rad/r;end
% Same obstacle component retains the oriented orbit plane. Avoid left/right
% switching near collinearity. A changed component starts a new plane.
key=part.obstacleName;component=part.componentIndex;
axis=s.detourAxis;candidate=cross(axis,rad);
if ~strcmp(s.detourName,key)||~isequal(s.detourComponent,component)||norm(candidate)<=1e-10
 t=goal-rad*dot(rad,goal);
 if norm(t)<=1e-8*max(1,norm(goal)),t=v-rad*dot(rad,v);end
 if norm(t)<=1e-8*max(1,norm(v))
  % Head-on with no useful measured tangential velocity: deterministic
  % horizontal tangent where possible; no arbitrary global path direction.
  t=cross([0;0;1],rad);if norm(t)<=1e-10,t=cross([1;0;0],rad);end
 end
 t=t/norm(t);axis=cross(rad,t);axis=axis/norm(axis);
 s.detourAxis=axis;s.detourName=key;s.detourComponent=component;candidate=cross(axis,rad);
end
tangent=candidate/norm(candidate);
if strcmp(part.kind,'ellipsoid'),support=norm(part.params.axes(:).*(part.R.'*rad));
elseif strcmp(part.kind,'sphere'),support=part.params.radius;
else,error('CBFTraj:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
% A local support-gap estimate, NOT the actual signed distance. Outward
% radial component is nonnegative; tangent is orthogonal to radial.
gap=max(0,support+abs(dot(rad,half))+o.margin-r);
vt=smoothSat(o.returnGain*norm(ep),o.crossReturnCap);
vr=smoothSat(o.returnGain*gap,o.crossReturnCap);
guide=vt*tangent+vr*rad;
end
