function varargout=CBF_ARPI_MOTION_CORRECTION(action,varargin)
% Causal motion-based trajectory correction for the verified ID3 geometry contract.
% init(a,hlc,H,world,folder,method) at rest after plant/HLC initialization.
% step(st,evt,p,v,pD,before,parts,blend,opts): one causal prior-hold event.
switch char(action)
 case 'init'
  [o,st,beta]=initializeMotion(varargin{:});varargout={o,st,beta};
 case 'reset'
  varargout={phaseInit151()};
 case 'step'
  [st,after,d,q]=stepMotion(varargin{:});varargout={st,after,d,q};
 case 'r6_exact_sweep_selftest'
  varargout={testExactSweepR6()};
 case 'geometry_runtime_regression'
  varargout={testSweptGeometryRuntime()};
 case 'geometry_snapshot_diagnostic'
  varargout={geometrySnapshotDiagnostic(varargin{:})};
 otherwise
  error('CBFTraj:Action','Unknown common kernel action.');
end
end

function [opts,st,blend]=initializeMotion(a,hlc,H,world,folder,methodName)
assert(isscalar(H)&&isfinite(H)&&H>0&&abs(H-hlc.param.dt)<1e-10,'CBFTraj:Period','HLC period mismatch.');
% This is the exact 25 ms tested contract; other periods require a separate validation.
assert(abs(H-.025)<1e-10,'CBFTraj:Period','The verified motion correction contract requires a 25 ms period.');
% Select once per flight. Historical internal identifiers are kept only
% to reproduce the previously verified option sets without retuning.
switch char(methodName)
 case 'DAMPED_RETURN'
  method='MOTION_GROUND226';
 case 'PROGRESS_RETURN'
  method='MOTION_PROGRESS_PARTIAL228';
 case 'HLC_LAYER_DECOUPLED'
  method='MOTION_LAYER_BLOCK236';
 otherwise
  error('CBFTraj:Method','Unsupported motion correction method: %s',char(methodName));
end
method219=method;block236=strcmp(method,'MOTION_LAYER_BLOCK236');preflight234=block236||strcmp(method,'MOTION_PREFLIGHT234');hierarchy233=strcmp(method,'MOTION_HIERARCHY233');if hierarchy233||preflight234,method='MOTION_PROGRESS_PARTIAL228';end;issuedGuard231=strcmp(method,'MOTION_ISSUED_PROGRESS231');progressGuard229=issuedGuard231||strcmp(method,'MOTION_GUARDED_PROGRESS229');progressCarry228=progressGuard229||any(strcmp(method,{'MOTION_PROGRESS228','MOTION_PROGRESS_PARTIAL228'}));ground226=progressGuard229||any(strcmp(method,{'MOTION_GROUND226','MOTION_FINAL227','MOTION_PROGRESS228','MOTION_PROGRESS_PARTIAL228'}));partial225=progressGuard229||any(strcmp(method,{'MOTION_PARTIAL225','MOTION_FINAL227','MOTION_PROGRESS_PARTIAL228'}));reset224=strcmp(method,'MOTION_RESET224');dwell222=strcmp(method,'MOTION_DWELL222');noGuide219=strcmp(method,'MOTION_DAMP219')||dwell222||reset224||partial225||ground226;if noGuide219,method='GEO_STALL_CONT_FREE_SHAPE187_KEEP191_PROGRESS196_RESERVE199_PHASE200_SHAPEZERO203_CHORD207_TRACK211_HALF';end
opts=directionOptions158();opts.trackingCap=false;opts.returnCap=true;opts.smoothReturn=true;opts.adaptiveCurve=true;opts.detourEnabled=true;opts=stallOptions162(opts,H);opts.relativeDamping=false;opts.geoDamping=contains(method,'GEO')||strcmp(method,'ALL171');opts.returnRamp174=strcmp(method,'GEO_RAMP');opts.stallAssist178=strcmp(method,'GEO_STALL')||startsWith(method,'GEO_STALL_CONT');opts.stallContinuous180=startsWith(method,'GEO_STALL_CONT');opts.freeDamping182=contains(method,'_FREE');opts.levelDetour182=startsWith(method,'GEO_STALL_CONT_FREE_LEVEL');opts.geomDir186=strcmp(method,'GEO_STALL_CONT_FREE_GEOM');opts.damp3d186=false;opts.shapeGuide187=startsWith(method,'GEO_STALL_CONT_FREE_SHAPE187')||startsWith(method,'GEO_STALL_CONT_FREE_SHAPE188');opts.commonReturn188=startsWith(method,'GEO_STALL_CONT_FREE_SHAPE188');opts.dampScale187=1;if endsWith(method,'_HALF'),opts.dampScale187=.5;elseif endsWith(method,'_OFF'),opts.dampScale187=0;end
opts.screen203=0;if contains(method,'_LINEZERO203_'),opts.screen203=1;elseif contains(method,'_SHAPEZERO203_'),opts.screen203=2;end
opts.cont204=contains(method,'_CONT204_');opts.common205=true;opts.chord207=contains(method,'_CHORD207_');opts.mix208=contains(method,'_MIX208_');opts.preview209=contains(method,'_PREVIEW209_');opts.guard210=contains(method,'_GUARD210_');opts.track211=contains(method,'_TRACK211_');
opts.local200=contains(method,'_LOCAL200_')||contains(method,'_BOTH200_');opts.phase200=contains(method,'_PHASE200_')||contains(method,'_BOTH200_');
opts.reserve199=contains(method,'_RESERVE199_');opts.steer198=contains(method,'_STEER198_');opts.keepPlane191=contains(method,'191_');opts.resume191=contains(method,'_RESUME191_');
opts.returnScale195=1;opts.guideScale195=1;opts.progress196=contains(method,'_PROGRESS196_');
if contains(method,'_RET195_')||contains(method,'_BOTH195_'),opts.returnScale195=1.5;end
if contains(method,'_GUIDE195_')||contains(method,'_BOTH195_'),opts.guideScale195=1.5;end
if contains(method,'_GATE191_'),opts.stallAssist178=false;opts.stallContinuous180=false;end
opts.vector189=contains(method,'_RAY');opts.norm189=contains(method,'_RAY_NORM');
opts.motion217=0;if strcmp(method,'CBF_ONLY217'),opts.motion217=1;elseif strcmp(method,'MOTION_ONLY217'),opts.motion217=2;elseif strcmp(method,'MOTION_RETURN217'),opts.motion217=3;elseif strcmp(method,'MOTION_RESUME218'),opts.motion217=4;end
if opts.motion217>0
 % A/B/C share the actual geometry provider and retained recovery scales.
 % No detour, autonomous damping, preview, new HLC or additional input solve.
 opts.geoDamping=false;opts.detourEnabled=false;opts.stallAssist178=false;opts.stallContinuous180=false;opts.progress196=false;
 opts.screen203=2;opts.phase200=true;opts.chord207=true;opts.track211=false;
end
% REV228: closed gate uses the existing REV162 longitudinal velocity-error
% demand only. Do not re-enable the geometric damping removed by TRACK211.
opts.progressCarry228=progressCarry228;opts.progressGuard229=progressGuard229;opts.issuedGuard231=issuedGuard231;opts.hierarchy233=hierarchy233;opts.preflight234=preflight234;
if progressCarry228,opts.track211=false;opts.geoDamping=false;end
opts.noGuide219=noGuide219;opts.dwell222=dwell222;opts.reset224=reset224;opts.partial225=partial225;opts.ground226=ground226;method=method219;
if noGuide219,opts.detourEnabled=false;opts.stallAssist178=false;opts.stallContinuous180=false;opts.progress196=false;end

if opts.preflight234
 checkHierarchySource233(folder);
 opts.calibration234=prepareFlight234(a,hlc,folder);opts.calibration234.block236=block236;
end
opts.correctionMethod=char(methodName);
opts=configureTrajectoryGeometry(opts,hlc.cbfConfig,a.parameter.cableL,world);
st=phaseInit151();blend=-expm1(-H/.15);
end

function [st,after,d,q]=stepMotion(st,evt,p,v,pD,before,parts,blend,o)
% No HLC evaluation or plant advance here. Reject unverified combinations.
assert(o.noGuide219&&~o.progressGuard229&&~o.detourEnabled&&~o.stallAssist178, ...
 'CBFTraj:Policy','Only registered motion correction policies are permitted.');
switch o.correctionMethod
 case 'DAMPED_RETURN'
  assert(o.track211&&~o.preflight234&&~o.partial225,'CBFTraj:Policy','Invalid damped-return configuration.');
 case 'PROGRESS_RETURN'
  assert(~o.track211&&~o.geoDamping&&~o.preflight234&&o.partial225,'CBFTraj:Policy','Invalid progress-return configuration.');
 case 'HLC_LAYER_DECOUPLED'
  assert(o.preflight234&&o.calibration234.block236&&~o.geoDamping&&o.partial225,'CBFTraj:Policy','Invalid layer-decoupled configuration.');
 otherwise
  error('CBFTraj:Policy','Unknown motion correction policy.');
end
assert(isfield(evt,'active')&&isfield(evt,'returnGate')&&~(evt.active&&evt.returnGate),'CBFTraj:Event','Inconsistent physical event.');
assert(numel(before)==28&&all(isfinite(before(:)))&&isreal(before),'CBFTraj:Jet','Invalid reference jet.');
[st,after,d,q]=candidateStep164(st,evt,p,v,pD,before,parts,blend,o,'GUARDED_XYZ');
end

function s=phaseInit151()
s=struct('mode',0,'quiet',0,'age',0,'corr',zeros(3,7),'trackingError',zeros(3,2),'detourAxis',zeros(3,1),'detourName','','detourComponent',NaN,'stallCount',0,'stallLatched',false,'stallName','','stallComponent',NaN,'returnAuthority174',0);
end

function o=directionOptions157()
% Trial guide parameters only. Neither input limits nor CBF settings change.
o=struct('alongReturnCap',.5,'crossReturnCap',.35,'returnGain',.6,'crossDamping',.25,'forwardLook',.75,'backLook',.25,'margin',.15,'quietSamples',16);
end

function o=directionOptions158()
o=directionOptions157();
o.zeroDirectionSpeed=.005;o.fullDirectionSpeed=.05;
o.curveMarginCap=.25;o.lookTimeCap=1.5;o.trackingCap=true;o.returnCap=true;o.smoothReturn=false;o.adaptiveCurve=false;
end

function o=stallOptions162(o,H)
% Trial stall detector, not a speed cap: 10% of the existing cross-return
% speed scale, twice the existing quiet interval. No dependence on route speed.
o.stallSpeed=.1*o.crossReturnCap;o.stallSamples=2*o.quietSamples;o.stallTime=H*o.stallSamples;
end

function [s,after,d,partial]=candidateStep164(s,evt,p,v,pD,before,parts,blend,o,method)
partial=emptyPartial164();
% Single production law from REV162 STALL_GUIDE. No HLC/CBF calls.
after=before;d=struct('reason','NOMINAL_FAST_PATH','blocked',NaN,'allowed',evt.returnGate, ...
    'directionWeight',NaN,'curveAllowance',NaN,'geometryMs',0,'detourMs',0, ...
    'detourWeight',0,'detourGuide',zeros(3,1),'detourTangent',zeros(3,1), ...
    'desiredTracking',nan(3,1),'blockerName','','blockerComponent',NaN,'stallStart',false);
if isfield(o,'motion217')&&o.motion217>0
 [s,after,d,partial]=motionStep217(s,evt,p,v,pD,before,parts,blend,o,d,partial);return;
end
useProgress196=isfield(o,'progress196')&&o.progress196;
d.progress196=nan(1,9);progressLow196=false;d.cont204=[0,0,0,s.returnAuthority174,0,0];
if useProgress196
 [s,progressLow196,d.progress196]=progressWindow196(s,p,before(1:3),before(5:7),parts,o);
end
if ~evt.active&&s.mode==0,return;end
vb=before(5:7);ep=p-before(1:3);ev=v-vb;
[n,d.directionWeight,sp]=localDirection(vb,o);w=d.directionWeight;
stallChecked=false;veto210=false;
o.referenceDirection182=n;o.referenceWeight182=w;
continuous=isfield(o,'stallContinuous180')&&o.stallContinuous180;
resume191=isfield(o,'resume191')&&o.resume191;hasPlane191=norm(s.detourAxis)>1e-10&&~isempty(s.detourName);
assist=isfield(o,'stallAssist178')&&o.stallAssist178&&s.mode==1&&(evt.active||continuous)&&~evt.returnGate&&(sp>=o.fullDirectionSpeed||(resume191&&hasPlane191))&&(norm(v)<=o.stallSpeed||s.stallLatched);
if useProgress196
 % A complete displacement window is a dwell test in its own right. Keep
 % existing absolute-speed and static-reference behavior, add moving case.
 progressAssist196=o.stallAssist178&&s.mode==1&&(evt.active||continuous)&&~evt.returnGate&&sp>o.zeroDirectionSpeed&&(progressLow196||(s.stallLatched&&isfield(s,'progress196')&&s.progress196.activated));
 assist=assist||progressAssist196;d.progress196(9)=double(progressAssist196);
end
d.plane191=nan(1,7);d.return200=nan(1,12);d.chord207=nan(1,7);d.mix208=nan(1,5);d.preview209=nan(1,9);
local200=isfield(o,'local200')&&o.local200;
% Only return-gated corridor/partial checks use the new options. Keep guide
% geometry, outward demand, and active-CBF stall logic unchanged.
og=o;screen203=0;if isfield(o,'screen203')&&evt.returnGate&&~evt.active,screen203=o.screen203;end
if evt.returnGate||assist
    d.blocked=false;
    useCommon=isfield(o,'commonReturn188')&&o.commonReturn188;
    if ~isempty(parts)||useCommon||screen203==2||(local200&&evt.returnGate&&~evt.active)
        gt=tic;
        % The common corridor and screen203 use exactly the same current
        % shapes. Construct them once; margin and the ground veto below
        % are consumer settings and do not change the geometry packet.
        if screen203==2&&isfield(o,'geometrySpec205'),o.geometryPacket205=geometryFromSpec205(o.geometrySpec205,p,pD,parts);end
        if useCommon||screen203==2,[basePairs,baseGround,baseNormal]=guideGeometry187(p,pD,parts,o);end
        if useCommon,o.pairs188=basePairs;o.ground188=baseGround;o.normal188=baseNormal;end
        og=o;
        if screen203>0,og.margin=0;end % remove only extra return reserve; keep curve allowance
        if screen203==2,og.pairs188=basePairs;og.ground188=baseGround;og.normal188=baseNormal;end
        % REV226: obstacle corridor and physical-plane screen have different
        % semantics. The plane uses the actual selected translation and
        % actual candidate velocity chord, not the artificial tangent strip.
        useGround226=isfield(o,'ground226')&&o.ground226&&isfield(og,'normal188')&&~isempty(og.normal188);
        if useGround226
            og.floorNormal226=og.normal188;og.floorGaps226=og.ground188;
            og.normal188=[]; % obstacle geometry unchanged; explicit plane test below
        end
        [d.blocked,d.curveAllowance,ib]=returnBlocked(parts,p,pD,ep,n,w,sp,before(9:11),og);
        % Alternative only after the existing full transverse corridor blocks.
        % Use the SAME packet and extent; do not allow a short local chord alone.
        if screen203==2&&d.blocked&&isfield(o,'chord207')&&o.chord207&&w>0
            [vc207,~]=returnCandidate200(s,ep,ev,v,n,w,blend,o);
            [ok207,d.chord207]=fullTarget207(og.pairs188,og.ground188,og.normal188,ep,n,w,d.curveAllowance,vc207,og);
            if ok207,d.blocked=false;ib=0;end
        end
        if useGround226
            [vc226,~]=returnCandidate200(s,ep,ev,v,n,w,blend,o);
            sf226=groundSlack226(og.floorGaps226,og.floorNormal226,-ep);
            sc226=groundSlack226(og.floorGaps226,og.floorNormal226,partialChord225(vc226,o));
            veto226=sf226< -1e-10||sc226< -1e-10;
            d.ground226=[1,min(og.floorGaps226),sf226,sc226,double(veto226)];
            if veto226,d.blocked=true;if d.chord207(7)==1,d.chord207(7)=0;end;end % vetoed chord not admitted
        end
        % Keep legacy screen for stall-only evaluation. When return gate is
        % open, LOCAL200 replaces it with the actual candidate direction.
        if local200&&evt.returnGate&&~evt.active
            legacyBlocked=d.blocked;
            if useCommon||screen203==2,B200=basePairs;h200=baseGround;n200=baseNormal;else,[B200,h200,n200]=guideGeometry187(p,pD,parts,o);end
            [vc200,alpha200]=returnCandidate200(s,ep,ev,v,n,w,blend,o);
            [clear200,ib,slack200,floor200,delta200]=returnScreen200(B200,h200,n200,vc200,o);
            d.blocked=~clear200;
            d.return200=[double(legacyBlocked),double(d.blocked),slack200,floor200,vc200(:).',delta200(:).',alpha200,norm(vc200)];
        end
        d.geometryMs=1000*toc(gt);
        if d.blocked&&ib>0
            d.blockerName=parts(ib).obstacleName;d.blockerComponent=parts(ib).componentIndex;
            if s.mode==1&&~(isfield(o,'noGuide219')&&o.noGuide219)
                dt=tic;stallChecked=true;
                if useProgress196&&isfield(s,'progress196')&&(~strcmp(s.stallName,parts(ib).obstacleName)||~isequal(s.stallComponent,parts(ib).componentIndex)),s.progress196.activated=false;end
                [s,engaged,d.stallStart]=stallGate(s,parts(ib),ep,v,o);
                if useProgress196&&progressLow196&&norm(ep)>.005
                    same196=progressSamePart196(s,parts(ib));d.progress196(7)=double(same196);
                    if same196&&~engaged
                        s.stallCount=o.stallSamples;s.stallLatched=true;engaged=true;d.stallStart=true;d.progress196(8)=1;s.progress196.activated=true;
                    end
                end
                % Resume only a genuinely re-stalled, off-goal encounter with
                % the SAME blocker after an earlier selected orbit. Do not
                % turn ordinary CARRY into guidance at high measured speed.
                canResume191=resume191&&hasPlane191&&strcmp(s.detourName,parts(ib).obstacleName)&&isequal(s.detourComponent,parts(ib).componentIndex)&&norm(v)<=o.stallSpeed&&norm(ep)>.005;
                resumed191=canResume191&&~engaged;
                if resumed191,s.stallLatched=true;s.stallCount=o.stallSamples;engaged=true;end
                d.plane191(5:7)=[canResume191,resumed191,norm(v)];
                if engaged
                    if isfield(o,'shapeGuide187')&&o.shapeGuide187
                        [d.detourGuide,d.detourWeight,d.detourTangent,s,d.geom186,pa191,d.preview209]=detourGuide187(s,parts,ib,p,pD,ep,v,o);d.plane191(1:4)=pa191;
                    elseif isfield(o,'geomDir186')&&o.geomDir186
                        [d.detourGuide,d.detourWeight,d.detourTangent,s,d.geom186]=detourGuide186(s,parts,ib,p,pD,ep,v,o);
                    else
                        [d.detourGuide,d.detourWeight,d.detourTangent,s]=detourGuide(s,parts(ib),p,pD,ep,v,o);
                    end
                end
                d.detourMs=1000*toc(dt);
            end
        end
    end
    d.allowed=evt.returnGate&&~d.blocked;
    % REV210: supplement the established corridor; never replace it with a
    % local chord. CHORD207 already applied the same local witness when used.
    % Use the current packet, no dynamics replay or new clearance reserve.
    if screen203==2&&d.allowed&&isfield(o,'guard210')&&o.guard210&&d.chord207(7)~=1
        t210=tic;
        [vc210,a210]=returnCandidate200(s,ep,ev,v,n,w,blend,o);
        [ok210,i210,sl210,fl210,dp210]=returnScreen200(og.pairs188,og.ground188,og.normal188,vc210,og);
        d.return200=[0,double(~ok210),sl210,fl210,vc210(:).',dp210(:).',a210,norm(vc210)];
        veto210=~ok210;
        if veto210
            d.allowed=false;d.blocked=true;
            if i210>0,d.blockerName=parts(i210).obstacleName;d.blockerComponent=parts(i210).componentIndex;end
        end
        d.geometryMs=d.geometryMs+1000*toc(t210);
    end
end
if ~stallChecked,s.stallCount=0;if assist,s.stallLatched=false;end;end
% Only modify the blocked, gated carry demand. Preserve detour precedence and low-speed behavior.
if evt.returnGate&&~evt.active&&d.blocked&&d.detourWeight==0&&~veto210&&~strcmp(method,'REV162_BASELINE')
    ts=tic;
    if strcmp(method,'GUARDED_XYZ')
        partial=chooseGuarded169(parts,p,pD,ep,ev,vb,n,w,d.curveAllowance,og,s,blend);
    elseif strcmp(method,'LOCAL_XYZ')
        partial=chooseLocal164(parts,p,pD,ep,ev,vb,n,w,d.curveAllowance,og,s,blend);
    elseif w==1
        partial=choosePartial164(parts,p,pD,ep,n,w,d.curveAllowance,og,method);
    end
    partial.ms=1000*toc(ts);
end
% Evaluate partial candidates on top of the actual retained guide demand.
% Only gated CARRY, same full protected shape packet, no new phase transition.
if isfield(o,'mix208')&&o.mix208&&screen203==2&&s.mode==1&&evt.returnGate&&~evt.active&&d.blocked&&d.detourWeight==1
 ts=tic;[partial,d.mix208]=guidePartial208(ep,ev,vb,n,w,d.curveAllowance,og,s.trackingError(:,2),blend,d.detourGuide);
 partial.ms=1000*toc(ts);
end
if isfield(o,'geoDamping')&&o.geoDamping&&~evt.returnGate
 raw=geoTerm171(parts,p,pD,ev,n,w,o);scale=1;if isfield(o,'dampScale187'),scale=o.dampScale187;end
 o.geoTerm=scale*raw;d.damp187=[raw(:).',o.geoTerm(:).',scale,norm(v),sp,double(d.detourWeight>0),double(evt.active)];
end
% REV204: only a decaying carry-over of an already requested return.
% The normal gate and CARRY/RETURN state machine remain unchanged.
% Do not change the legacy stall screen or override a selected detour.
o.continue204=false;
if isfield(o,'cont204')&&o.cont204&&isfield(evt,'same204')&&evt.same204&&evt.active&&~evt.returnGate
 d.cont204(1)=1;
 if s.returnAuthority174>eps&&s.mode~=0&&d.detourWeight==0&&~partial.applied
  t204=tic;d.cont204(2)=1;
  o204=o;o204.margin=0;[o204.pairs188,o204.ground188,o204.normal188]=guideGeometry187(p,pD,parts,o);
  [blocked204,~,~]=returnBlocked(parts,p,pD,ep,n,w,sp,before(9:11),o204);
  d.cont204(3)=double(~blocked204);o.continue204=~blocked204;d.cont204(6)=1000*toc(t204);
 end
end
% REV229: constrain ONLY the additional longitudinal demand, not the plant
% velocity or a future trajectory. Current observed geometry, one scalar.
if isfield(o,'progressGuard229')&&o.progressGuard229
 d.progressGuard229=[0,1,NaN];o.progressScale229=1;
 if ~evt.returnGate||evt.active
  da=-.5*w*dot(n,ev);if ~evt.active,da=min(0,da);end
  demand=n*da;
  if any(demand~=0)
   [BG,hG,nG]=guideGeometry187(p,pD,parts,o);
   if isfield(o,'issuedGuard231')&&o.issuedGuard231
     % EXACT same pre-filter anchor as generalCore, including first onset.
     anchor231=s.trackingError(:,2);if s.mode==0,anchor231=-ev;end
     [o.progressScale229,slack229]=issuedProgressScale231(BG,hG,nG,v,anchor231,demand,blend,o);
    else
     [o.progressScale229,slack229]=progressScale229(BG,hG,nG,partialChord225(demand,o));
    end
   d.progressGuard229=[1,o.progressScale229,slack229];
  end
 end
end
[corr,s,d.reason,d.desiredTracking]=generalCore(s,evt.active,evt.returnGate,d.allowed,ep,ev,n,w,blend,o,d.detourGuide-v,d.detourWeight,partial);
if o.continue204,d.cont204(5)=double(s.returnAuthority174>0);end
if s.mode~=1,s.stallCount=0;s.stallLatched=false;end
if useProgress196&&isfield(s,'progress196')&&~s.stallLatched,s.progress196.activated=false;end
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
if isfield(o,'returnScale195'),o.alongReturnCap=o.alongReturnCap*o.returnScale195;o.crossReturnCap=o.crossReturnCap*o.returnScale195;end
% A convex blend of two attractive fields, independent of CBF details.
% e'*f <=0, strictly negative for e~=0, in ideal velocity tracking.
if w==0,f=-smoothSat(o.returnGain*ep,o.alongReturnCap);return;end
ea=dot(n,ep);ec=ep-n*ea;
f=-n*smoothSat(o.returnGain*ea,o.alongReturnCap)-smoothSat(o.returnGain*ec,o.crossReturnCap);
if w<1,f=w*f-(1-w)*smoothSat(o.returnGain*ep,o.alongReturnCap);end
end


function [corr,s,reason,ve]=generalCore(s,active,gate,allowed,ep,ev,n,w,blend,o,detError,detWeight,partial)
% Common correction, depends only on current PV reference and physical event.
old=s.mode;oldAuthority200=s.returnAuthority174;reason='NONE';ve=nan(3,1);gate=gate&&~active;allowed=allowed&&gate;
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
 if gate,ve=ve-o.crossDamping*(ev-w*n*along);
 elseif isfield(o,'geoTerm'),ve=ve-o.geoTerm;
 elseif isfield(o,'relativeDamping')&&o.relativeDamping,ve=ve-relativeExcess169(ev-w*n*along,o.crossReturnCap);end
 if (gate&&~allowed||(~gate&&(active||(isfield(o,'stallContinuous180')&&o.stallContinuous180))&&isfield(o,'stallAssist178')&&o.stallAssist178&&detWeight>0))&&detWeight>0,ve=ve+detWeight*(detError-ve);end
 if gate&&~allowed&&partial.applied,ve=ve+partial.P*(-ev+partial.f-ve);end
 % REV211 isolation: with closed return gate and no selected guide, do
 % not request additional reference-relative acceleration/deceleration.
 % ve is desired TRACKING error, not absolute velocity. The existing
 % filter drives it toward zero, preserving its state and physical CBF.
 if isfield(o,'track211')&&o.track211&&~gate&&detWeight==0,ve=zeros(3,1);end
 if isfield(o,'progressScale229')&&~gate&&detWeight==0,ve=o.progressScale229*ve;end
  if isfield(o,'hierarchy233')&&o.hierarchy233&&~gate&&detWeight==0,ve=hierarchyDemand233(n,w,ev,active);end
   if isfield(o,'preflight234')&&o.preflight234&&~gate&&detWeight==0,ve=preflightDemand234(n,w,ev,active,o.calibration234);end
 else
 ve=-ev+returnField(ep,n,w,o);
 if isfield(o,'returnRamp174')&&o.returnRamp174
  % Homotopy from eligible CARRY demand to full RETURN demand. Same existing
  % blend time constant. Low-speed limit exactly preserves legacy demand.
  if old~=2,s.returnAuthority174=0;end
  s.returnAuthority174=s.returnAuthority174+blend*(1-s.returnAuthority174);
  beta=1-w*(1-s.returnAuthority174);
  along=dot(n,ev);carry=-.5*w*n*along-o.crossDamping*(ev-w*n*along);
  ve=(1-beta)*carry+beta*ve;
 else,s.returnAuthority174=1;end
 % Keep the last orbit orientation through RETURN; reset only at NOMINAL.
end
if s.mode~=2,s.returnAuthority174=0;end
% PHASE200: during the existing quiet dwell begin gradual return rather
% than waiting for a discrete change of demand. On gate loss the return
% demand is withdrawn; the existing tracking-error filter remains intact.
if isfield(o,'phase200')&&o.phase200
 if allowed&&s.mode~=0&&(~isfield(o,'dwell222')||~o.dwell222||s.mode==2)
  [ve,s.returnAuthority174]=returnDemand200(oldAuthority200,ep,ev,n,w,blend,o);
 else
  s.returnAuthority174=0;
  if isfield(o,'continue204')&&o.continue204&&s.mode==1&&active&&oldAuthority200>eps&&detWeight==0&&~partial.applied
   ret=-ev+returnField(ep,n,w,o);a204=(1-blend)*oldAuthority200;
   % Only retain a component that improves instantaneous commanded error descent relative to carry.
   if a204>eps&&dot(ep,ret-ve)<0
    ve=ve+a204*(ret-ve);s.returnAuthority174=a204;
   end
  end
 end
end
anchor=s.trackingError(:,2);if old==0,anchor=-ev;end
% Blend the tracking error, without clipping.
err=anchor+blend*(ve-anchor);
% REV224 diagnostic candidate: actual previous physical intervention, not
% obstacle detection or QP failure alone. Preserve the original first onset.
% No extra demand/direction. This deliberately removes ALL retained velocity
% tracking residual in already-corrected CARRY after a confirmed intervention.
if isfield(o,'reset224')&&o.reset224&&active&&old~=0,err=zeros(3,1);end
cv=ev+err;
corr=[ep,cv,zeros(3,5)];
if s.mode==2&&allowed&&norm(ep)<=.005&&norm(ev)<=.04&&norm(cv)<=.01
 s.mode=0;s.quiet=0;s.returnAuthority174=0;corr=zeros(3,7);reason='RESIDUAL_COMPLETE';
end
s.corr=corr;s.trackingError(:,1)=0;s.trackingError(:,2)=err;if s.mode==0,s.trackingError(:)=0;s.detourAxis(:)=0;s.detourName='';s.detourComponent=NaN;end
end


function [blocked,extra,ib]=returnBlocked(parts,pL,pD,ep,n,w,speed,ab,o)
% Only a guide screen. No claim of safety, reachability or recursive feasibility.
% At normal speed retain REV157 geometry, with a bounded curvature allowance.
% At slow speed use full 3D midpoint-to-reference translation with gradually
% reduced forward/back extents, independent of tangent at a stop.
blocked=false;extra=0;ib=0;
if isfield(o,'pairs188')
 if w>0,[extra,~]=curveAllowance(n,w,speed,ab,o);end
 shift=-ep+w*n*dot(n,ep);
 [clear,ib]=commonShift188(o.pairs188,o.ground188,o.normal188,shift,n,w,o.margin+extra,o);
 blocked=~clear;return;
end
if isempty(parts),return;end
if w>0,[extra,~]=curveAllowance(n,w,speed,ab,o);end
o.margin=o.margin+extra;
if w==1,[blocked,ib]=returnBlockedFullDirection(parts,pL,pD,ep,n,o);return;end
mid=.5*(pL+pD);half=.5*(pD-pL);shift=-ep+w*n*dot(n,ep);ss=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);
 if ss>1e-16,u=min(1,max(0,-dot(d,shift)/ss));d=d+u*shift;end
 r=norm(d);if r<=1e-12,blocked=true;ib=j;return;end
 z=d/r;
 rz=partSupport194(part,z);
 % Along z, compare the obstacle support to the full translation segment,
 % cable half-vector, and asymmetric longitudinal lookahead support.
 along=dot(z,n);look=w*max(o.backLook*along,-o.forwardLook*along);
 if r<=rz+segmentSupport194(half,z)+look+o.margin,blocked=true;ib=j;return;end
end
end


function [blocked,ib]=returnBlockedFullDirection(parts,pL,pD,ep,n,o)
% Conservative directional SCREEN, not a safety certificate. On straight
% routes, consider transverse return of the cable midpoint to the local
% path and longitudinal overlap with current cable plus a short lookahead.
% Only current sensor approximation parts are used. Any separating support
% direction excludes that part from this guide screen; otherwise block.
blocked=false;ib=0;if isempty(parts),return;end
mid=.5*(pL+pD);half=.5*(pD-pL);longHalf=segmentSupport194(half,n);halfPerp=half-n*dot(n,half);
shift=-(ep-n*dot(n,ep));shift2=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);along=dot(n,d);
 rn=partSupport194(part,n);
 % obstacle projection vs cable interval enlarged in forward/back direction
 if along-longHalf-o.backLook>rn+o.margin || along+longHalf+o.forwardLook<-(rn+o.margin),continue;end
 d=d-n*along;
 if shift2>1e-16,u=min(1,max(0,-dot(d,shift)/shift2));d=d+u*shift;end
 r=norm(d);if r<=1e-12,blocked=true;ib=j;return;end
 z=d/r;
 rz=partSupport194(part,z);
 % Exact support along z for the transverse projection of the ellipsoid
 % and cable half-vector. Overlap does NOT prove collision.
 if r<=rz+segmentSupport194(halfPerp,z)+o.margin,blocked=true;ib=j;return;end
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
% REV182: task-plane preference only for a defined level reference. Not a
% new constraint or a forced X/Y side. Vertical/oblique tasks retain old guide.
levelTask=isfield(o,'levelDetour182')&&o.levelDetour182&&isfield(o,'referenceWeight182')&&o.referenceWeight182>=1-1e-12&&abs(o.referenceDirection182(3))<=1e-8;
outward=rad;
if levelTask
 h=cross([0;0;1],rad);rh=rad;rh(3)=0;
 if norm(h)>1e-8
  h=h/norm(h);if dot(h,tangent)<-1e-10,h=-h;end
  tangent=h;outward=rh/norm(rh);
  axis=cross(rad,tangent);s.detourAxis=axis/norm(axis);
 end
end
if strcmp(part.kind,'ellipsoid'),support=norm(part.params.axes(:).*(part.R.'*rad));
elseif strcmp(part.kind,'sphere'),support=part.params.radius;
else,error('CBFTraj:UnsupportedGuideGeometry','Unknown observed part kind: %s',part.kind);end
% A local support-gap estimate, NOT the actual signed distance. Outward
% radial component is nonnegative; tangent is orthogonal to radial.
gap=max(0,support+abs(dot(rad,half))+o.margin-r);
vt=smoothSat(o.returnGain*norm(ep),o.crossReturnCap);
vr=smoothSat(o.returnGain*gap,o.crossReturnCap);
guide=vt*tangent+vr*outward;
end



function q=emptyPartial164()
q=struct('applied',false,'ms',0,'checks',0,'mask',zeros(3,1),'f',zeros(3,1),'projectedError',zeros(3,1),'P',zeros(3),'localEvaluated',false,'fullEvaluated',false);
end

function q=choosePartial164(parts,p,pD,ep,n,w,extra,o,method)
% Exhaustive tiny projection-set test, NOT physical-input optimization.
% Screen selected displacement of the cable with current orientation and the
% existing short longitudinal lookahead. No new distance/speed cap.
q=emptyPartial164();q.fullEvaluated=true;
if strcmp(method,'PARTIAL_TANGENT_CROSS'),G=cat(3,n*n.',eye(3)-n*n.');m=2;
else,G=zeros(3,3,3);for k=1:3,G(k,k,k)=1;end;m=3;end
best=0;mid=.5*(p+pD);half=.5*(pD-p);margin=o.margin+extra;
for k=1:2^m-1
 mask=zeros(3,1);P=zeros(3);
 for j=1:m,if bitget(k,j),mask(j)=1;P=P+G(:,:,j);end,end
 E=P*ep;if norm(E)<=1e-10,continue;end % numerical zero only
 F=P*returnField(E,n,w,o);score=-dot(ep,F);
 if score<=best,continue;end
 q.checks=q.checks+1;
 if ~clearShift164(parts,mid,half,-E,n,w,margin,o),continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
end
end

function clear=clearShift164(parts,mid,half,shift,n,w,margin,o)
% Sufficient separation of fixed-orientation cable segment, translation
% segment, and lookahead segment from each observed approximation part.
% The direction chosen here may fail even if disjoint (conservative screen).
% Does not include orientation evolution, tracking dynamics, or unseen parts.
if isfield(o,'pairs188')
 [clear,~]=commonShift188(o.pairs188,o.ground188,o.normal188,shift,n,w,margin,o);return;
end
clear=true;ss=dot(shift,shift);
for j=1:numel(parts)
 part=parts(j);d=mid-part.center(:);
 if ss>1e-20,d=d+min(1,max(0,-dot(d,shift)/ss))*shift;end
 r=norm(d);if r<=1e-12,clear=false;return;end
 z=d/r;along=dot(z,n);look=w*max(o.backLook*along,-o.forwardLook*along);
 support=partSupport194(part,z);
 if r<=support+segmentSupport194(half,z)+look+margin,clear=false;return;end
end
end

function q=chooseLocal164(parts,p,pD,ep,ev,vb,n,w,extra,o,s,blend)
% Test the actual composed, smoothed candidate velocity, not the entire
% position error. Reuse the existing forward look DISTANCE, not a new cap
% on velocity or position. This is a frozen-orientation guide only.
q=emptyPartial164();q.localEvaluated=true;best=0;mid=.5*(p+pD);half=.5*(pD-p);
along=dot(n,ev);ve0=-.5*w*n*along-o.crossDamping*(ev-w*n*along);
anchor=s.trackingError(:,2);
for k=1:7
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end;P=diag(mask);E=P*ep;
 if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);score=-dot(ep,F);if score<=best,continue;end
 ve=ve0+P*(-ev+F-ve0);err=anchor+blend*(ve-anchor);
 V=vb+ev+err; % exactly the velocity sent by generalCore in blocked CARRY
 speed=norm(V);if speed<=1e-12,continue;end
 shift=o.forwardLook*V/speed;
 q.checks=q.checks+1;
 if ~clearShift164(parts,mid,half,shift,zeros(3,1),0,o.margin+extra,o),continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
end
end


function s=readUtf8169(f)
id=fopen(f,'rb');assert(id>=0,'CBFTraj:SourceRead','Trajectory correction check failed: SourceRead.');cl=onCleanup(@()fclose(id));s=native2unicode(fread(id,Inf,'*uint8').','UTF-8');
end

function h=hash169(s)
s=strrep(s,char(13),'');d=java.security.MessageDigest.getInstance('SHA-256');d.update(typecast(uint8(unicode2native(s,'UTF-8')),'int8'));h=lower(reshape(dec2hex(typecast(d.digest(),'uint8'),2).',1,[]));
end

function q=chooseGuarded169(parts,p,pD,ep,ev,vb,n,w,extra,o,s,blend)
% No new HLC solve. Compare actual composed smoothed candidate velocity to
% baseline CARRY velocity. Full displacement screen retained at speed;
% smoothly shorten its tested displacement near zero speed. Local screen
% is only a geometric candidate filter, not a physical safety certificate.
q=emptyPartial164();q.localEvaluated=true;best=0;mid=.5*(p+pD);half=.5*(pD-p);margin=o.margin+extra;
along=dot(n,ev);ve0=-.5*w*n*along-o.crossDamping*(ev-w*n*along);anchor=s.trackingError(:,2);
V0=vb+ev+anchor+blend*(ve0-anchor);
for k=1:7
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end;P=diag(mask);E=P*ep;if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);ve=ve0+P*(-ev+F-ve0);V=vb+ev+anchor+blend*(ve-anchor);delta=V-V0;
 score=-dot(ep,delta);if score<=best||dot(ep,V-vb)>=0,continue;end
 if w>0&&dot(n,ep)*dot(n,delta)>1e-12,continue;end
 if isfield(o,'partial225')&&o.partial225
  % Test the displacement actually selected for return, not -w*E (which
  % vanishes at zero nominal speed). Verify selected-component descent.
  if dot(E,V-vb)>=0,continue;end
  shift=-E;chord=partialChord225(V,o);
 else
  if norm(V)<=1e-12,continue;end
  shift=-w*E;chord=o.forwardLook*V/norm(V);
 end
 q.checks=q.checks+1;
 if isfield(o,'floorNormal226')&&~isempty(o.floorNormal226)
  if groundSlack226(o.floorGaps226,o.floorNormal226,-E)< -1e-10|| ...
     groundSlack226(o.floorGaps226,o.floorNormal226,partialChord225(V,o))< -1e-10,continue;end
 end
 if ~clearShift164(parts,mid,half,shift,n,w,margin,o),continue;end
 if ~clearShift164(parts,mid,half,chord,zeros(3,1),0,margin,o),continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
end
end

function v=relativeExcess169(e,c)
% Relative speed excess, no global flight-speed bound. Continuous radial
% feedback in the transverse subspace (all axes when reference stops).
r=norm(e);v=zeros(3,1);if r>c,v=(1-c/r)*e;end
end


function v=geoTerm171(parts,p,pD,ev,n,w,o)
% Damp only excess relative motion tangent to nearby support normals.
% Local guidance only: not true signed distance, not a braking guarantee.
% All observed nearby normals simultaneously; no prescribed avoidance axis.
v=zeros(3,1);free=isfield(o,'freeDamping182')&&o.freeDamping182;
if free,v=o.crossDamping*(ev-w*n*dot(n,ev));end
if isempty(parts),return;end
mid=(p+pD)/2;half=(pD-p)/2;N=zeros(3,0);
for k=1:numel(parts)
 q=parts(k);d=mid-q.center(:);r=norm(d);if r<1e-10,v=zeros(3,1);return;end;z=d/r;
 if ~any(strcmp(q.kind,{'ellipsoid','sphere'})),v=zeros(3,1);return;end;sup=partSupport194(q,z);
 gap=r-sup-segmentSupport194(half,z);
 if gap<=o.margin+o.forwardLook,N(:,end+1)=z;end %#ok<AGROW>
end
if isempty(N),return;end
[U,~,~]=svd(N,'econ');r=sum(svd(N)>1e-9);P=eye(3)-U(:,1:r)*U(:,1:r).';
% Include nominal longitudinal axis when well-defined to avoid changing its progress.
% Project again jointly, not sequentially, to keep every normal orthogonal.
if w>=1-1e-12,[U,~,~]=svd([N,n],'econ');r=sum(svd([N,n])>1e-9);P=eye(3)-U(:,1:r)*U(:,1:r).';end
v=relativeExcess169(P*ev,o.crossReturnCap);
end


function sh=dtShapes178(P,G,o)
sh=struct('type',{},'f',{},'s',{},'l',{},'ground',{});
if o.cableObstacleEnabled,sh(end+1)=dtShape178('CABLE',G.cableCenterFromLoad,G.cableAxisShort,G.cableAxisLong,'GROUND_CABLE');end
if o.droneSphereEnabled,sh(end+1)=dtShape178('DRONE_SPHERE',1,G.droneSafetyRadius,G.droneSafetyRadius,'GROUND_BODY');end
if o.loadSphereEnabled
 assert(o.offset>=0&&o.offset<P.cableL,'CBFTraj:Offset','Trajectory correction check failed: Offset.');r=G.loadSafetyRadius+o.offset;name='LOAD_SPHERE';if o.offset>0,name='LOAD_PROTECT_SPHERE';end
 sh(end+1)=dtShape178(name,o.offset/P.cableL,r,r,'GROUND_LOAD');
end
end

function s=dtShape178(t,f,b,a,g),s=struct('type',t,'f',f,'s',b,'l',a,'ground',g);end

function [c,Q,label]=dtPart178(part,j)
c=part.center(:);kind='ellipsoid';if isfield(part,'kind'),kind=char(part.kind);end
switch kind
 case 'sphere',if isfield(part,'params'),a=part.params.radius;else,a=part.radius;end;a=repmat(a,3,1);R=eye(3);
 case 'ellipsoid',if isfield(part,'params'),a=part.params.axes;else,a=part.axes;end;R=eye(3);if isfield(part,'R'),R=part.R;end
 otherwise,error('CBFTraj:PartKind','Unknown part kind');
end
a=a(:);assert(numel(a)==3&&all(a>0)&&all(isfinite(a))&&norm(R.'*R-eye(3),'fro')<=1e-5&&det(R)>0,'CBFTraj:PartDomain','Trajectory correction check failed: PartDomain.');Q=R*diag(a.^2)*R.';
label=sprintf('obstacle%d',j);if isfield(part,'obstacleName'),label=char(part.obstacleName);elseif isfield(part,'name'),label=char(part.name);end
end


function o=configureTrajectoryGeometry(o,cfg,L,world)
% Use the registered CBF geometry; preserve the legacy ID3 descriptor.
P=struct('cableL',L);
if isfield(cfg,'trajectoryGeometryProvider')&&strcmp(cfg.trajectoryGeometryProvider,'RPI_CERTIFIED_COVERS')
 % R5: only the guide geometry descriptor is adapted. The RPI governor
 % and input certificate are independent of this optional performance law.
 parts=cfg.rpiParts;assert(isequal(size(parts),[3,3])&&all(parts(:,1)>=0)&&all(parts(:,1)<=L)&&all(parts(:,2)>0)&&all(parts(:,3)>=0),'CBFTraj:RpiGeometry','Invalid certified covers');
 sh=struct('type',{},'f',{},'s',{},'l',{},'ground',{});
 for i=1:size(parts,1)
  sh(i)=dtShape178(sprintf('RPI_PART_%d',i),parts(i,1)/L,sqrt(parts(i,2)),sqrt(parts(i,2)+parts(i,3)),sprintf('RPI_GROUND_%d',i));
 end
 assert(isfield(world,'ground')&&strcmp(world.ground.kind,'halfspace')&&isequal(world.ground.normal(:),[0;0;1])&&world.ground.point(3)==0,'CBFTraj:RpiGround','RPI requires z=0 ground');
 o.shapes186=sh;o.floor186=true;o.floorZ186=0;o.floorReserve186=o.margin;
 o.geometrySpec205=struct('systemDefinitions',sh,'groundDefinitions',sh,'groundNormal',[0;0;1],'groundPoint',zeros(3,1));
 return
end
if isfield(cfg,'trajectoryGeometryProvider')&&strcmp(cfg.trajectoryGeometryProvider,'COMMON_JOINT_ZOH')
 G=CBF_COMMON_GEOMETRY(P,cfg.jointZoh.geometryOptions);
 f=struct('cableObstacleEnabled',true,'droneSphereEnabled',true,'loadSphereEnabled',true,'offset',0);
 o.floor186=logical(G.includeGround);o.floorZ186=G.groundZ;
else
 G=CBF_COMMON_GEOMETRY(P,struct());
 G.cableCenterFromLoad=.5;G.cableAxisShort=cfg.paperCableRadiusM;
G.cableAxisLong=max(L/2+cfg.paperCableAxialMarginM,G.cableAxisShort);
f=struct('cableObstacleEnabled',cfg.paperCableObstacleEnabled,'droneSphereEnabled',cfg.paperDroneSphereEnabled,'loadSphereEnabled',cfg.paperLoadSphereEnabled,'offset',cfg.paperLoadSphereOffsetM);
o.floor186=logical(cfg.paperGroundEnabled);o.floorZ186=cfg.paperGroundZ;
end
o.shapes186=dtShapes178(P,G,f);assert(~isempty(o.shapes186),'CBFTraj:NoShapes','Trajectory correction check failed: NoShapes.');
if o.floor186
 assert(isfield(world,'ground')&&isstruct(world.ground)&&strcmp(world.ground.kind,'halfspace')&&norm(world.ground.normal(:)-[0;0;1])<1e-10,'CBFTraj:GroundInterface','Trajectory correction check failed: GroundInterface.');
 assert(abs(world.ground.point(3)-o.floorZ186)<1e-10,'CBFTraj:GroundZMismatch','Scene and CBF floor heights differ.');
end
% Guide-only reserve, reusing existing obstacle screening margin; not a new CBF clearance.
o.floorReserve186=o.margin;
% Configuration-specific provider only. No new inflation of the existing shapes.
if isfield(o,'common205')&&o.common205
 ng=[];pg=zeros(3,1);if o.floor186,ng=[0;0;1];pg(3)=o.floorZ186;end
 o.geometrySpec205=struct('systemDefinitions',o.shapes186,'groundDefinitions',o.shapes186,'groundNormal',ng,'groundPoint',pg);
end
end


function [centers,Q,hg]=guideShapes186(p,pD,o)
% A frozen translation of the configured shapes; not a prediction of rotation.
L=norm(pD-p);assert(L>1e-10,'CBFTraj:CableLength','Trajectory correction check failed: CableLength.');a=(pD-p)/L;
sh=o.shapes186;centers=zeros(3,numel(sh));Q=zeros(3,3,numel(sh));hg=inf;
for j=1:numel(sh)
 centers(:,j)=p+sh(j).f*(pD-p);Q(:,:,j)=sh(j).s^2*eye(3)+(sh(j).l^2-sh(j).s^2)*(a*a.');
 if o.floor186,hg=min(hg,centers(3,j)-o.floorZ186-sqrt(Q(3,3,j)));end
end
end


function B=guidePairs186(parts,centers,Q)
% Fixed candidate separating axes with exact ellipsoid support on each axis.
B=struct('d',{},'Qo',{},'Qs',{},'A',{},'offset',{},'h0',{},'n',{},'partIndex',{});
for k=1:numel(parts)
 [c,Qo]=dtPart178(parts(k),k);
 for j=1:size(centers,2)
  Qs=Q(:,:,j);d=centers(:,j)-c;A=axes186(d,Qo,Qs,zeros(3,1));
  off=sqrt(sum(A.*(Qo*A),1))+sqrt(sum(A.*(Qs*A),1));h=A.'*d-off.';[h0,ii]=max(h);
  B(end+1)=struct('d',d,'Qo',Qo,'Qs',Qs,'A',A,'offset',off(:),'h0',h0,'n',A(:,ii),'partIndex',k); %#ok<AGROW>
 end
end
end


function A=axes186(d,Qo,Qs,shift)
% For each metric, use the closest center on the translation segment.
% These axes need not maximize the separating support globally.
A=zeros(3,0);
for k=1:4
 switch k,case 1,M=eye(3);case 2,M=Qo;case 3,M=Qs;otherwise,M=Qo+Qs;end
 % Zero translation is the common geometry-packet construction case.
 % Skip the exactly zero right-hand-side solve; witness is unchanged.
 t=0;if any(shift~=0),if k==1,b=shift;else,b=M\shift;end;den=dot(shift,b);if den>1e-18,t=max(0,min(1,-dot(d,b)/den));end;end
 if k==1,a=d+t*shift;else,a=M\(d+t*shift);end;r=norm(a);if r>1e-12,A(:,end+1)=a/r;end %#ok<AGROW>
end
if isempty(A),[V,~]=eig(Qo+Qs);A=[V,-V];end
end


function axesByCenter=sweptAxesBatch186(D,Qo,Qs,shift)
% Same four metric witnesses as axes186, in the same center/metric order.
% A single factorization/solve per metric for the three shifted centers.
N=size(D,2);axesByCenter=repmat({zeros(3,0)},1,N);
for k=1:4
 switch k,case 1,M=eye(3);case 2,M=Qo;case 3,M=Qs;otherwise,M=Qo+Qs;end
 t=zeros(1,N);
 if any(shift~=0)
  % One factorization per SPD metric for all RHS, exact linear identity.
  if k==1,b=shift;V=D;else,Y=M\[shift,D];b=Y(:,1);V=Y(:,2:end);end
  den=dot(shift,b);
  if den>1e-18,t=max(0,min(1,-(b.'*D)/den));end
  A=V+b*t;
  % Cancellation near a zero witness: use original solve for that column.
  if k~=1
   near=vecnorm(A,2,1)<=1e-9*max(1,vecnorm(V,2,1)+norm(b)*abs(t));
   if any(near),A(:,near)=M\(D(:,near)+shift*t(near));end
  else,A=D+shift*t;end
 else
  if k==1,A=D;else,A=M\D;end
 end
 for j=1:N
  r=norm(A(:,j));if r>1e-12,axesByCenter{j}(:,end+1)=A(:,j)/r;end %#ok<AGROW>
 end
end
for j=1:N
 if isempty(axesByCenter{j}),[V,~]=eig(Qo+Qs);axesByCenter{j}=[V,-V];end
end
end


function h=chordGap186(B,shift,delta,extraAxes)
% min along the entire straight translation, for each fixed axis, is exact.
% max of separating-axis lower bounds remains a lower bound on clearance.
d=B.d+shift;A=B.A;off=B.offset;
if extraAxes
 C=axes186(d,B.Qo,B.Qs,delta);A=[A,C];
 off=[off;supportMatrix194(B.Qo,C).'+supportMatrix194(B.Qs,C).'];
end
h=max(A.'*d-off+min(0,A.'*delta));
end


function [ok,diag]=guideScore186(B,hg,g,goal,o)
% Reuse the original forward look distance; not a time prediction.
% Preserve at least min(initial support gap, existing geometric margin).
% If already below the reserve, require non-worsening in this screen.
if norm(g)<=1e-12,delta=zeros(3,1);else,delta=o.forwardLook*g/norm(g);end
he=hg+delta(3);hr=min(hg,o.floorReserve186);if ~o.floor186,he=inf;hr=-inf;end
slack=inf;ret=inf;
for j=1:numel(B)
 h=chordGap186(B(j),zeros(3,1),delta,false);slack=min(slack,h-min(B(j).h0,o.margin));
 % Rejoin likelihood: geometric lower bound along the chord from the
 % preview point to the original target. It is a score, not a constraint.
 ret=min(ret,chordGap186(B(j),delta,goal-delta,true));
end
if o.floor186,ret=min(ret,min(he,hg+goal(3)));end
ret=min(ret,o.margin);dist=norm(goal-delta);
ok=slack>=-1e-10&&(~o.floor186||min(hg,he)>=hr-1e-10)&&norm(g)>1e-12;
diag=[hg,he,hr,slack,ret,dist];
end


function [guide,weight,tangent,s,log]=detourGuide186(s,parts,ib,p,pD,ep,v,o)
% No horizontal-task switch. Pick among 16 tangent directions + outward.
% Preserve the selected orbit orientation while its geometric preview is
% admissible, and rescore only on a new obstacle or lost preview admissibility.
[centers,Q,hg]=guideShapes186(p,pD,o);B=guidePairs186(parts,centers,Q);
k=find([B.partIndex]==ib);[~,i]=min([B(k).h0]);bb=B(k(i));normal=bb.n;goal=-ep;
vt=smoothSat(o.returnGain*norm(ep),o.crossReturnCap);vr=smoothSat(o.returnGain*max(0,o.margin-bb.h0),o.crossReturnCap);
weight=1;guide=zeros(3,1);tangent=zeros(3,1);count=0;reuse=0;selected=false;
best=[hg,hg,min(hg,o.floorReserve186),NaN,NaN,norm(goal)];
key=parts(ib).obstacleName;component=parts(ib).componentIndex;
previous=cross(s.detourAxis,normal);
if strcmp(s.detourName,key)&&isequal(s.detourComponent,component)&&norm(previous)>1e-10
 t=previous/norm(previous);g=vt*t+vr*normal;[ok,d]=guideScore186(B,hg,g,goal,o);count=1;
 if ok,guide=g;tangent=t;best=d;reuse=1;selected=true;end
end
if ~selected
 t=goal-normal*dot(normal,goal);
 if norm(t)<1e-10,t=v-normal*dot(normal,v);end
 if norm(t)<1e-10,t=[0;0;1]-normal*normal(3);end
 if norm(t)<1e-10,[~,j]=min(abs(normal));e=zeros(3,1);e(j)=1;t=e-normal*dot(e,normal);end
 t=t/norm(t);b=cross(normal,t);b=b/norm(b);bestRet=-inf;bestDist=inf;
 for j=0:16
  if j<16,tt=cos(j*pi/8)*t+sin(j*pi/8)*b;g=vt*tt+vr*normal;
  else,tt=zeros(3,1);g=vt*normal;end
  count=count+1;[ok,d]=guideScore186(B,hg,g,goal,o);if ~ok,continue;end
  if ~selected||d(5)>bestRet+1e-10||(abs(d(5)-bestRet)<=1e-10&&d(6)<bestDist-1e-10)
   selected=true;bestRet=d(5);bestDist=d(6);guide=g;tangent=tt;best=d;
  end
 end
end
% No admissible guide => zero requested velocity, not a certified safe stop.
s.detourName=key;s.detourComponent=component;
if selected&&norm(tangent)>1e-10,ax=cross(normal,tangent);s.detourAxis=ax/norm(ax);else,s.detourAxis=zeros(3,1);end
log=[double(selected),count,reuse,best,guide(3)];
assert(numel(log)==10&&all(isfinite(guide)),'CBFTraj:GuideDiagnostic','Trajectory correction check failed: GuideDiagnostic.');
end


function [B,hg]=commonGeometry187(Cs,Qs,Co,Qo,ng,pg)
% Each column is a center, each page a positive definite shape matrix.
% ng=[] disables ground. Individual ellipsoids, including spheres, are kept.
assert(size(Cs,1)==3&&size(Co,1)==3&&size(Qs,3)==size(Cs,2)&&size(Qo,3)==size(Co,2),'CBFTraj:ShapeSize','Trajectory correction check failed: ShapeSize.');
assert(all(isfinite([Cs(:);Qs(:);Co(:);Qo(:)])),'CBFTraj:ShapeFinite','Trajectory correction check failed: ShapeFinite.');
for k=1:size(Cs,2),q=Qs(:,:,k);[~,f]=chol(q);assert(f==0&&norm(q-q.','fro')<=1e-10*max(1,norm(q,'fro')),'CBFTraj:SystemSPD','Trajectory correction check failed: SystemSPD.');end
for k=1:size(Co,2),q=Qo(:,:,k);[~,f]=chol(q);assert(f==0&&norm(q-q.','fro')<=1e-10*max(1,norm(q,'fro')),'CBFTraj:ObstacleSPD','Trajectory correction check failed: ObstacleSPD.');end
hg=inf(size(Cs,2),1);
if ~isempty(ng)
 ng=ng(:);pg=pg(:);assert(numel(ng)==3&&numel(pg)==3&&all(isfinite([ng;pg]))&&abs(norm(ng)-1)<1e-9,'CBFTraj:GroundNormal','Trajectory correction check failed: GroundNormal.');
 for i=1:size(Cs,2),hg(i)=dot(ng,Cs(:,i)-pg)-supportMatrix194(Qs(:,:,i),ng);end
end
B=struct('d',{},'Qo',{},'Qs',{},'A',{},'offset',{},'h0',{},'n',{},'partIndex',{},'shapeIndex',{});
for j=1:size(Co,2)
 for i=1:size(Cs,2)
  d=Cs(:,i)-Co(:,j);A=axes186(d,Qo(:,:,j),Qs(:,:,i),zeros(3,1));
  off=supportMatrix194(Qo(:,:,j),A)+supportMatrix194(Qs(:,:,i),A);[h,k]=max(A.'*d-off.');
  B(end+1)=struct('d',d,'Qo',Qo(:,:,j),'Qs',Qs(:,:,i),'A',A,'offset',off(:),'h0',h,'n',A(:,k),'partIndex',j,'shapeIndex',i); %#ok<AGROW>
 end
end
end


function [B,hg,ng]=guideGeometry187(p,pD,parts,o)
% Common consumer receives explicit world-frame geometry; legacy path retained for parity.
if isfield(o,'geometryPacket205')
 [B,hg,ng]=geometryKernel205(o.geometryPacket205);return;
elseif isfield(o,'geometrySpec205')
 [B,hg,ng]=geometryKernel205(geometryFromSpec205(o.geometrySpec205,p,pD,parts));return;
end
[Cs,Qs,~]=guideShapes186(p,pD,o);Co=zeros(3,numel(parts));Qo=zeros(3,3,numel(parts));
for j=1:numel(parts),[Co(:,j),Qo(:,:,j)]=dtPart178(parts(j),j);end
ng=[];pg=zeros(3,1);if o.floor186,ng=[0;0;1];pg(3)=o.floorZ186;end
[B,hg]=commonGeometry187(Cs,Qs,Co,Qo,ng,pg);
end


function [guide,weight,tangent,s,log,audit,previewAudit]=detourGuide187(s,parts,ib,p,pD,ep,v,o)
if isfield(o,'guideScale195'),o.crossReturnCap=o.crossReturnCap*o.guideScale195;end
% Retain original radial orbit and original tangent speed law. Select its
% initial plane using shape-dependent lateral clearance length, not return
% chord clearance maximization. Keep plane unless preview becomes inadmissible.
[B,hgv,ng]=guideGeometry187(p,pD,parts,o);hg=min(hgv);goal=-ep;keep=isfield(o,'keepPlane191')&&o.keepPlane191;audit=[0,NaN,NaN,NaN];previewAudit=nan(1,9);
ids=find([B.partIndex]==ib);assert(~isempty(ids),'CBFTraj:Blocker','Trajectory correction check failed: Blocker.');
rad=(p+pD)/2-parts(ib).center(:);if norm(rad)<1e-12,rad=B(ids(1)).n;else,rad=rad/norm(rad);end
vt=smoothSat(o.returnGain*norm(ep),o.crossReturnCap);
% Conservative radial gap of the configured system union against blocker.
gap=inf;for j=ids(:).',b=B(j);gap=min(gap,dot(rad,b.d)-sqrt(rad.'*b.Qs*rad)-sqrt(rad.'*b.Qo*rad));end
vr=smoothSat(o.returnGain*max(0,o.margin-gap),o.crossReturnCap);
% Bound combined orbit demand by existing cross-return speed scale.
% This is a test choice; not a physical speed constraint.
weight=0;guide=zeros(3,1);tangent=zeros(3,1);checked=0;reuse=0;bestCost=inf;best=[hg,hg,min(hg,o.floorReserve186),NaN,NaN,norm(goal)];
key=parts(ib).obstacleName;component=parts(ib).componentIndex;
oldAxis=s.detourAxis;prev=cross(oldAxis,rad);adjusted198=false;
samePlane=strcmp(s.detourName,key)&&isequal(s.detourComponent,component)&&norm(oldAxis)>1e-10;audit(1)=double(samePlane);
if samePlane&&norm(prev)>1e-10
 t=prev/norm(prev);g=smoothGuide187(vt*t+vr*rad,o.crossReturnCap);[ok,d]=screen187(B,hg,ng,g,goal,o);checked=1;audit(2)=double(ok);audit(3)=o.forwardLook;
 if ~ok&&keep
  % Use the largest supported local chord up to the original look distance.
  % This is an advisory geometric screen, not a speed constraint or prediction.
  look=previewLength191(B,hg,ng,g,o);audit(3)=look;
  if look>1e-9,oo=o;oo.forwardLook=look;[ok,d]=screen187(B,hg,ng,g,goal,oo);end
 end
 if ~ok&&keep&&isfield(o,'reserve199')&&o.reserve199
  % This fallback relaxes ONLY the trajectory advisory obstacle reserve.
  % The same fixed-direction screen preserves min(h0,0) for each pair.
  % No change to ground reserve, plant, CBF, or retained orbit axis.
  [ok2,d2,L2,n2]=reserveGuide199(B,hg,ng,g,goal,o);checked=checked+n2;
  if ok2,ok=true;d=d2;audit(3)=L2;end
 end
 if ~ok&&keep&&isfield(o,'steer198')&&o.steer198
  % Preserve the oriented side, but allow local steering when the fixed
  % orbit cannot supply even a short screened chord. Reuse angular grid.
  [g2,t2,L2,n2]=sameSide198(B,hg,ng,rad,t,vt,vr,o);checked=checked+n2;
  if L2>1e-9
   oo=o;oo.forwardLook=L2;[ok2,d2]=screen187(B,hg,ng,g2,goal,oo);
   if ok2,g=g2;t=t2;d=d2;ok=true;adjusted198=true;audit(3)=L2;end
  end
 end
 if ok,guide=g;tangent=t;best=d;weight=1;reuse=double(~adjusted198);end
elseif samePlane&&keep
 audit(2:3)=[0,0];
end
if weight==0&&~(keep&&samePlane)
 t=goal-rad*dot(rad,goal);if norm(t)<1e-10,t=v-rad*dot(rad,v);end
 if norm(t)<1e-10
  [U,~]=eig(B(ids(1)).Qo+B(ids(1)).Qs);[~,j]=max(vecnorm(U-rad*(rad.'*U)));t=U(:,j)-rad*dot(rad,U(:,j));
 end
 t=t/norm(t);z=cross(rad,t);z=z/norm(z);
 widths209=nan(1,16);tangents209=nan(3,16);guides209=nan(3,16);details209=nan(6,16);oldChoice209=0;
 for j=0:15
  tt=cos(j*pi/8)*t+sin(j*pi/8)*z;g=smoothGuide187(vt*tt+vr*rad,o.crossReturnCap);[ok,d]=screen187(B,hg,ng,g,goal,o);checked=checked+1;
  if ~ok,continue;end
  % Translation needed to establish a separating plane perpendicular to tt
  % for ALL system shapes against the blocking ellipsoid. Proxy for detour
  % length, not a feasible path or globally shortest route.
  width=0;for k=ids(:).',b=B(k);width=max(width,sqrt(tt.'*b.Qs*tt)+sqrt(tt.'*b.Qo*tt)+o.margin-dot(tt,b.d));end
  shift=width*tt;
  if ~isempty(ng)&&hg+dot(ng,shift)<min(hg,o.floorReserve186)-1e-10,continue;end
  widths209(j+1)=width;tangents209(:,j+1)=tt;guides209(:,j+1)=g;details209(:,j+1)=d(:);
  cost=width+norm(goal-shift);
  if weight==0||cost<bestCost-1e-10
   weight=1;bestCost=cost;guide=g;tangent=tt;best=d;oldChoice209=j+1;
  end
 end
 if weight>0&&isfield(o,'preview209')&&o.preview209
  [choice209,previewAudit]=choosePreview209(widths209,tangents209,oldChoice209,goal,p,vt,o);
  guide=guides209(:,choice209);tangent=tangents209(:,choice209);best=details209(:,choice209).';
 end
end
if weight>0
 ax=cross(rad,tangent);ax=ax/norm(ax);
 if ~(keep&&samePlane)||adjusted198,s.detourAxis=ax;end
 s.detourName=key;s.detourComponent=component;
 if samePlane,audit(4)=dot(oldAxis,s.detourAxis);end
 if ~samePlane,audit(2:3)=[1,o.forwardLook];end
elseif samePlane&&keep
 audit(4)=dot(oldAxis,s.detourAxis);
end
% With no screened guide, do NOT command a zero absolute velocity. Leave
% normal CARRY/partial-return law in charge; log failure to find a guide.
log=[weight,checked,reuse,best,guide(3)];
end


function g=smoothGuide187(g,cap)
r=norm(g);if r>cap,g=g*(cap/r);end
end


function [ok,d]=screen187(B,hg,ng,g,goal,o)
delta=zeros(3,1);if norm(g)>1e-12,delta=o.forwardLook*g/norm(g);end
he=hg;hr=min(hg,o.floorReserve186);if ~isempty(ng),he=hg+dot(ng,delta);end
slack=inf;ret=inf;
for j=1:numel(B)
 b=B(j);slack=min(slack,chordGap186(b,zeros(3,1),delta,false)-min(b.h0,o.margin));
 ret=min(ret,chordGap186(b,delta,goal-delta,true));
end
ok=norm(g)>1e-12&&slack>=-1e-10&&(isempty(ng)||min(hg,he)>=hr-1e-10);
d=[hg,he,hr,slack,min(ret,o.margin),norm(goal-delta)];
end


function [clear,ib,minGap,groundOK]=commonShift188(B,hg,ng,shift,n,w,margin,o)
% Fixed orientation swept shape: translations alpha*shift + beta*n,
% alpha in [0,1], beta in [-w*backLook,w*forwardLook].
% Each fixed unit axis provides a rigorous support separation lower bound
% for this geometric sweep ONLY. No dynamics or intersample guarantee.
clear=true;ib=0;minGap=inf;groundOK=true;
if ~isempty(ng)
 req=min(hg,0);groundOK=all(hg+min(0,dot(ng,shift))>=req-1e-10);
end
for j=1:numel(B)
 b=B(j);A=b.A;
 % R6: exact logical short circuit. If a retained axis is already a
 % separating witness, adding axes cannot reverse the boolean result.
 % Preserve the full maximum for diagnostic callers requesting minGap.
 fast=nargout<=2&&isfield(o,'rpiExactSweepFast')&&o.rpiExactSweepFast;
 if fast
  proj=A.'*n;
  lower=max(A.'*b.d-b.offset+min(0,A.'*shift)+w*min(-o.backLook*proj,o.forwardLook*proj));
  if lower>margin+1e-10*(1+abs(margin)+norm(b.d)+norm(shift)+max(abs(b.offset))+o.backLook+o.forwardLook),continue;end
 end
 % Additional axes are candidate witnesses, not exact closest normals.
 if w>0
  % All three centers share the same translation and SPD metrics.
  centers=[b.d,b.d-w*o.backLook*n,b.d+w*o.forwardLook*n];
  if isfield(o,'offlineSweepMex')&&o.offlineSweepMex
   [pack,count]=CBF_TRAJ_SD_SWEEP_KERNEL_MEX(centers,b.Qo,b.Qs,shift);
   if all(count>0)
    axesBatch={pack(:,1:count(1),1),pack(:,1:count(2),2),pack(:,1:count(3),3)};
   else
    axesBatch=sweptAxesBatch186(centers,b.Qo,b.Qs,shift);
   end
  else
   axesBatch=sweptAxesBatch186(centers,b.Qo,b.Qs,shift);
  end
  C=[axesBatch{:},n,-n];
 else
  C=axes186(b.d,b.Qo,b.Qs,shift);
 end
 % Existing packet axes already have these exact shape supports. Only new
 % directions need a support evaluation; all original witnesses retained.
 A=[A,C];off=[b.offset.',supportMatrix194(b.Qo,C)+supportMatrix194(b.Qs,C)];
 proj=A.'*n;
 gap=max(A.'*b.d-off.'+min(0,A.'*shift)+ ...
     w*min(-o.backLook*proj,o.forwardLook*proj));
 minGap=min(minGap,gap);
 if gap<=margin
  clear=false;if ib==0,ib=b.partIndex;end
  if fast,return;end % first failing part is already the returned blocker
 end
end
if ~groundOK,clear=false;end
end


function L=previewLength191(B,hg,ng,g,o)
% Union of admissible lengths on each fixed support axis; intersect shape pairs.
% A positive result only certifies a frozen geometric chord, not plant safety.
L=0;if norm(g)<=1e-12,return;end;v=g/norm(g);L=o.forwardLook;
for j=1:numel(B)
 b=B(j);start=b.A.'*b.d-b.offset;req=min(b.h0,o.margin);rate=b.A.'*v;
 feasible=start>=req-1e-12;lim=zeros(size(start));
 q=feasible&rate>=0;lim(q)=inf;q=feasible&rate<0;lim(q)=max(0,(start(q)-req)./(-rate(q)));
 L=min(L,max(lim));
end
if ~isempty(ng)&&dot(ng,v)<0,L=min(L,max(0,(hg-min(hg,o.floorReserve186))/(-dot(ng,v))));end
% Tiny inward roundoff offset only, to avoid hitting an exactly active face.
L=max(0,L*(1-1e-10));
end


function h=partSupport194(part,n)
% Existing approximated part only. Unit directions from guide screens.
% Preserve original factored arithmetic; no refitting, no CBF plane input.
switch char(part.kind)
 case 'ellipsoid',h=norm(part.params.axes(:).*(part.R.'*n));
 case 'sphere',h=part.params.radius; % unit n, legacy exact scalar
 otherwise,error('CBFTraj:UnsupportedPart','Unknown observed part kind %s',part.kind);
end
end

function h=segmentSupport194(half,n)
% PSD segment support: exact factored evaluation avoids cancellation in Q.
h=abs(dot(n,half));
end

function h=supportMatrix194(Q,A)
% Generic symmetric PSD shape support for one or many columns.
% Clamping only roundoff at zero; positive-definite physical shapes validated upstream.
h=sqrt(max(0,sum(A.*(Q*A),1)));
end

function [s,low,a]=progressWindow196(s,p,r,vr,parts,o)
% Causal positions at sample instants. No plant forecast or HLC evaluation.
% Window covers W full past intervals, all sample entries were made in CARRY.
% Net displacement is rotation invariant; lateral detour counts as progress.
low=false;a=[0,NaN,NaN,0,NaN,0,0,0,0];W=o.stallSamples;cap=W+1;
if s.mode~=1
 if isfield(s,'progress196'),s=rmfield(s,'progress196');end
 return;
end
if ~isfield(s,'progress196')
 s.progress196=struct('p',zeros(cap,3),'r',zeros(cap,3),'parts',{cell(cap,1)},'index',0,'count',0,'activated',false);
end
b=s.progress196;b.index=mod(b.index,cap)+1;b.count=min(cap,b.count+1);i=b.index;
b.p(i,:)=p(:).';b.r(i,:)=r(:).';
if isempty(parts),b.parts{i}=struct('names',{{}},'components',[]);
else,b.parts{i}=struct('names',{{parts.obstacleName}},'components',[parts.componentIndex]);end
s.progress196=b;
if b.count<cap,return;end
ix=[i+1:cap,1:i];pp=b.p(ix,:);rr=b.r(ix,:);dr=rr(end,:)-rr(1,:);dp=pp(end,:)-pp(1,:);
R=norm(dr);P=norm(dp);a(1:3)=[1,P,R];
if R<=.005||norm(vr)<=o.zeroDirectionSpeed,return;end
% Reject a reversal inside the window, rather than treating cancellation of
% the nominal chord as a stall. Numerical tolerance is not a speed setting.
monotone=all(diff(rr,1,1)*dr.'>=-1e-12)&&dot(vr(:),dr(:))>=-1e-12;a(4)=double(monotone);
ratio=P/R;a(5)=ratio;
low=monotone&&ratio<=o.stallSpeed/o.crossReturnCap;a(6)=double(low);
end


function same=progressSamePart196(s,part)
same=false;if ~isfield(s,'progress196'),return;end
b=s.progress196;if b.count<size(b.p,1),return;end
for j=1:numel(b.parts)
 q=b.parts{j};if isempty(q)||~any(strcmp(q.names,part.obstacleName)&q.components==part.componentIndex),return;end
end
same=true;
end


function [gBest,tBest,LBest,checks]=sameSide198(B,hg,ng,rad,t,vt,vr,o)
% Only called after old guide fails. Candidate angular spacing is the
% original 16-direction grid; explore only positive dot with old tangent.
% Prefer first full-look candidate (smallest turn); otherwise longest chord.
gBest=zeros(3,1);tBest=zeros(3,1);LBest=0;checks=0;
z=cross(rad,t);if norm(z)<=1e-10,return;end;z=z/norm(z);
for j=1:3
 for sign198=[-1,1]
  ang=sign198*j*pi/8;tt=cos(ang)*t+sin(ang)*z;
  gg=smoothGuide187(vt*tt+vr*rad,o.crossReturnCap);
  L=previewLength191(B,hg,ng,gg,o);checks=checks+1;
  if L>LBest+1e-12,LBest=L;gBest=gg;tBest=tt;end
  if L>=o.forwardLook*(1-2e-10)&&L>1e-9,return;end
 end
end
end


function [ok,d,L,checks]=reserveGuide199(B,hg,ng,g,goal,o)
% No extra physical prediction: only already computed frozen support axes.
oo=o;oo.margin=0;L=previewLength191(B,hg,ng,g,oo);checks=1;ok=false;d=nan(1,6);
if L>1e-9,oo.forwardLook=L;[ok,d]=screen187(B,hg,ng,g,goal,oo);end
end


function [ve,alpha]=returnDemand200(oldAlpha,ep,ev,n,w,blend,o)
% No separate axis law, new speed limit, or new time constant.
alpha=oldAlpha+blend*(1-oldAlpha);
along=dot(n,ev);carry=-.5*w*n*along-o.crossDamping*(ev-w*n*along);
ret=-ev+returnField(ep,n,w,o);
ve=(1-alpha)*carry+alpha*ret;
end


function [vc,alpha]=returnCandidate200(s,ep,ev,v,n,w,blend,o)
% Hypothetical full return demand for LOCAL; exact proposed demand for BOTH
% conditional on the open gate. This is vector arithmetic, not HLC replay.
if isfield(o,'phase200')&&o.phase200
 [ve,alpha]=returnDemand200(s.returnAuthority174,ep,ev,n,w,blend,o);
else,ve=-ev+returnField(ep,n,w,o);alpha=1;end
anchor=s.trackingError(:,2);if s.mode==0,anchor=-ev;end
vc=v+anchor+blend*(ve-anchor);
end


function [clear,ib,slack,floorSlack,delta]=returnScreen200(B,hg,ng,vc,o)
% Frozen protected geometry: only a local directional screen, NOT a CBF,
% not a time horizon, and not a guarantee of a feasible complete return.
% Reuse existing forward look distance, zero added obstacle reserve.
% If the support witness is already negative, only non-worsening is tested.
delta=zeros(3,1);if norm(vc)>1e-12,delta=o.forwardLook*vc/norm(vc);end
slack=inf;floorSlack=inf;ib=0;
for j=1:numel(B)
 b=B(j);h=chordGap186(b,zeros(3,1),delta,true)-min(b.h0,0);
 slack=min(slack,h);if h< -1e-10&&ib==0,ib=b.partIndex;end
end
if ~isempty(ng),floorSlack=min(hg+min(0,dot(ng,delta))-min(hg,0));end
clear=slack>=-1e-10&&floorSlack>=-1e-10;
end


function G=geometryFromSpec205(spec,p,pD,parts)
% Adapter: existing axisymmetric definitions -> world-frame shape matrices.
% This is the sole shape construction boundary for the new guide/corridor path.
[Cs,Qs]=worldShapes205(spec.systemDefinitions,p,pD);
if isequaln(spec.systemDefinitions,spec.groundDefinitions),Cg=Cs;Qg=Qs;
else,[Cg,Qg]=worldShapes205(spec.groundDefinitions,p,pD);end
Co=zeros(3,numel(parts));Qo=zeros(3,3,numel(parts));ids=strings(numel(parts),1);component=nan(numel(parts),1);
for j=1:numel(parts)
 [Co(:,j),Qo(:,:,j)]=dtPart178(parts(j),j);
 ids(j)=string(parts(j).obstacleName);component(j)=parts(j).componentIndex;
end
G=struct('Cs',Cs,'Qs',Qs,'Co',Co,'Qo',Qo,'Cg',Cg,'Qg',Qg, ...
 'objectId',ids,'component',component,'ng',spec.groundNormal,'pg',spec.groundPoint);
end


function [C,Q]=worldShapes205(sh,p,pD)
L=norm(pD-p);assert(L>1e-10,'CBFTraj:CableLength','Trajectory correction check failed: CableLength.');a=(pD-p)/L;
C=zeros(3,numel(sh));Q=zeros(3,3,numel(sh));
for j=1:numel(sh)
 C(:,j)=p+sh(j).f*(pD-p);Q(:,:,j)=sh(j).s^2*eye(3)+(sh(j).l^2-sh(j).s^2)*(a*a.');
end
end


function [B,hg,ng]=geometryKernel205(G)
% No CBF ID, plane method, gain, shape fitting or added safety margin.
% Ground and obstacle protection lists may be different; adapter currently
% sends the same system list to preserve the existing tested ID3 behavior.
assert(numel(G.objectId)==size(G.Co,2)&&numel(G.component)==size(G.Co,2),'CBFTraj:IdentityCount','Trajectory correction check failed: IdentityCount.');
ng=G.ng;
% Fast path: same protected shapes, as in existing ID3; validate and evaluate once.
if isempty(ng)|| (isequaln(G.Cs,G.Cg)&&isequaln(G.Qs,G.Qg))
 [B,hg]=commonGeometry187(G.Cs,G.Qs,G.Co,G.Qo,ng,G.pg);return;
end
[B,hg]=commonGeometry187(G.Cs,G.Qs,G.Co,G.Qo,[],zeros(3,1));
ng=ng(:);pg=G.pg(:);assert(numel(ng)==3&&numel(pg)==3&&all(isfinite([ng;pg]))&&abs(norm(ng)-1)<1e-9,'CBFTraj:GroundNormal','Trajectory correction check failed: GroundNormal.');
assert(~isempty(G.Cg)&&size(G.Cg,1)==3&&size(G.Qg,3)==size(G.Cg,2)&&all(isfinite([G.Cg(:);G.Qg(:)])),'CBFTraj:GroundShape','Trajectory correction check failed: GroundShape.');
hg=inf(max(1,size(G.Cg,2)),1);
for i=1:size(G.Cg,2)
 q=G.Qg(:,:,i);[~,f]=chol(q);assert(f==0&&norm(q-q.','fro')<=1e-10*max(1,norm(q,'fro')),'CBFTraj:GroundSPD','Trajectory correction check failed: GroundSPD.');
 hg(i)=dot(ng,G.Cg(:,i)-pg)-supportMatrix194(q,ng);
end
end


function [ok,a]=fullTarget207(B,hg,ng,ep,n,w,extra,vc,o)
% Full translation to the CURRENT reference, not an extrapolated path.
% Same forward/back extent and curvature allowance as the original corridor.
% Local velocity witness is additional, never sufficient by itself.
shift=-ep;[clear,~,gap,ground]=commonShift188(B,hg,ng,shift,n,w,o.margin+extra,o);
if ~isempty(ng)
 proj=dot(ng,n);ground=ground&&all(hg+min(0,dot(ng,shift))+w*min(-o.backLook*proj,o.forwardLook*proj)>=min(hg,0)-1e-10);
end
local=NaN;slack=NaN;ok=false;
if clear&&ground
 [local,~,slack,~,~]=returnScreen200(B,hg,ng,vc,o);ok=local;
end
a=[1,double(clear),gap,double(ground),double(local),slack,double(ok)];
end


function [q,a]=guidePartial208(ep,ev,vb,n,w,extra,o,anchor,blend,guide)
% This is an advisory component selection; not a CBF or input optimization.
% generalCore's gated blocked CARRY uses guide-v, then adds P*(-ev+F-ve).
% Evaluate the EXACT same blended velocity, with no extra HLC or plant call.
q=emptyPartial164();q.localEvaluated=true;v=vb+ev;ve0=guide-v;
V0=v+anchor+blend*(ve0-anchor);rate0=dot(ep,V0-vb);best=0;
a=[1,0,rate0,NaN,NaN];margin=o.margin+extra;
for k=1:7
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end;P=diag(mask);E=P*ep;
 if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);ve=ve0+P*(-ev+F-ve0);V=v+anchor+blend*(ve-anchor);
 score=dot(ep,V0-V);componentRate=dot(E,V-vb);
 if score<=best||componentRate>=0||norm(V)<=1e-12,continue;end
 % Retain existing longitudinal error guard, as in chooseGuarded169.
 if w>0&&dot(n,ep)*dot(n,V-V0)>1e-12,continue;end
 q.checks=q.checks+1;
 % Full selected error translation (including at a stop), NOT a local-only permission.
 [clear,~]=commonShift188(o.pairs188,o.ground188,o.normal188,-E,n,w,margin,o);
 if ~clear,continue;end
 [clear,~]=commonShift188(o.pairs188,o.ground188,o.normal188,o.forwardLook*V/norm(V),zeros(3,1),0,margin,o);
 if ~clear,continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
 a=[1,1,rate0,dot(ep,V-vb),componentRate];
end
end


function [choice,a]=choosePreview209(widths,tangents,oldChoice,goal,p,vt,o)
% Advisory, route-only preview. All candidates were screened at the current
% frozen geometry. Width/speed is a common time scale, NOT a traversal-time
% certificate. The planned generator is sampled, never a future plant state.
valid=find(isfinite(widths));assert(~isempty(valid)&&ismember(oldChoice,valid),'CBFTraj:Candidates','Trajectory correction check failed: Candidates.');
choice=oldChoice;futureGoal=goal;
look=max(0,min(widths(valid)))/max(vt,eps);
t0=min(max(0,o.previewTime209),o.previewEnd209);
t1=min(o.previewEnd209,t0+look);
if t1>t0
 J=o.previewReference209(t1);J=J(:);assert(numel(J)>=3&&all(isfinite(J(1:3))),'CBFTraj:ReferencePreview','Trajectory correction check failed: ReferencePreview.');
 futureGoal=J(1:3)-o.previewOffset209(:)-p;
end
cost=inf(1,numel(widths));
for j=valid
 cost(j)=widths(j)+norm(futureGoal-widths(j)*tangents(:,j));
end
% Preserve the original orientation when preview cannot improve its score.
best=cost(oldChoice);
for j=valid
 if cost(j)<best-1e-10,choice=j;best=cost(j);end
end
a=[1,numel(valid),t1-t0,norm(futureGoal-goal),oldChoice,choice, ...
 dot(tangents(:,oldChoice),tangents(:,choice)),cost(oldChoice),cost(choice)];
end


function [u,rc,vf]=rawMap212(hlc,par,P,x,j)
% Exactly the algebraic nominal input calculation of archived HLC.do.
% No call to do, CBF, lifecycle or plant. j already has HLC yaw adjustment.
vf=hlc.Vfd_SuspendedLoadxyDst(par.dt,x,j.',par.F1);
vs=hlc.Vs_SuspendedLoadxyDst(x,j.',vf,P,par.F2,par.F3,par.F4);
uf=hlc.Uf_SuspendedLoadxyDst(x,j.',vf,P);
M=hlc.Beta2_SuspendedLoadxyDst(x,j.',vf,P);
b=hlc.V2_alpha2_SuspendedLoadxyDst(x,j.',vf,vs.',P);
rc=rcond(M);u=[uf(1);M\b];
end


function [s,after,d,q]=motionStep217(s,evt,p,v,pD,before,parts,beta,o,d,q)
% A/B/C only. Position anchor is a sampled local jet (not integrated xi).
% No detour or artificial velocity from obstacle normal. Only restoring
% demands toward the CURRENT original reference, and actual velocity matching.
after=before;gate=evt.returnGate&&~evt.active;d.allowed=false;
if o.motion217==1||(~evt.active&&s.mode==0),return;end
old=s.mode;ep=p-before(1:3);vb=before(5:7);ev=v-vb;
[n,w,sp]=localDirection(vb,o);d.directionWeight=w;d.reason='NONE';
anchor=s.trackingError(:,2);if old==0,anchor=-ev;s.mode=1;s.quiet=0;d.reason='PHYSICAL_INTERVENTION';end
ve=zeros(3,1);alpha=0;allowed=false;
if o.motion217>=3&&gate
 t217=tic;
 % Provider obtains already configured shapes. The consumer receives B,hg,ng.
 % Same transverse corridor as REV212 and same optional full-current-target
 % corridor, no added obstacle clearance. Existing curvature heuristic kept.
 og=o;og.margin=0;[og.pairs188,og.ground188,og.normal188]=guideGeometry187(p,pD,parts,o);
 [d.blocked,d.curveAllowance,ib]=returnBlocked(parts,p,pD,ep,n,w,sp,before(9:11),og);
 aTry=s.returnAuthority174+beta*(1-s.returnAuthority174);
 f=returnField(ep,n,w,o);ret=-ev+f;vcTry=v+(1-beta)*anchor+beta*aTry*ret;
 if d.blocked&&w>0
  [ok,d.chord207]=fullTarget207(og.pairs188,og.ground188,og.normal188,ep,n,w,d.curveAllowance,vcTry,og);
  if ok,d.blocked=false;ib=0;end
 end
 allowed=~d.blocked;d.allowed=allowed;
 if ib>0,d.blockerName=parts(ib).obstacleName;d.blockerComponent=parts(ib).componentIndex;end
 d.geometryMs=1000*toc(t217);
 if allowed
  alpha=aTry;ve=alpha*ret;
 else
  t217=tic;q=partial217(ep,ev,v,n,w,d.curveAllowance,og,anchor,beta);q.ms=1000*toc(t217);
  if q.applied,ve=q.P*(-ev+q.f);end
  % REV218: original reference velocity, not a new detour direction.
  % Only if the prior physical gate is open and both return choices failed.
  [ve,used218]=resumeDemand218(ve,ev,o.motion217==4,gate,d.blocked,q.applied);
  if used218,d.reason='NOMINAL_VELOCITY_RESUME';end
 end
end
% Full-return phase is a dwell/diagnostic, never selects an avoidance direction.
if o.motion217>=3
 if allowed
  if old~=2,s.quiet=s.quiet+1;if s.quiet>=o.quietSamples,s.mode=2;s.quiet=0;d.reason='DIRECTIONAL_QUIET_ELIGIBLE';end;else,s.mode=2;end
 else
  s.mode=1;s.quiet=0;
  if old==2,if gate,d.reason='DIRECTIONAL_RETURN_BLOCKED';else,d.reason='RETURN_GATE_LOST';end;end
 end
else
 % B is a negative control: no restoring field, only passive release if the
 % existing residual tolerances happen to hold. It is not a final controller.
 s.mode=1;if gate,s.quiet=s.quiet+1;else,s.quiet=0;end
end
eta=(1-beta)*anchor+beta*ve;cv=ev+eta;
s.returnAuthority174=alpha;d.desiredTracking=ve;
complete=(o.motion217>=3&&s.mode==2&&allowed)||(o.motion217==2&&gate&&s.quiet>=o.quietSamples);
if complete&&norm(ep)<=.005&&norm(ev)<=.04&&norm(cv)<=.01
 s=phaseInit151();d.reason='RESIDUAL_COMPLETE';return;
end
s.corr=[ep,cv,zeros(3,5)];s.trackingError(:,1)=0;s.trackingError(:,2)=eta;
s.stallCount=0;s.stallLatched=false;
after(1:3)=p;after(5:7)=vb+cv;
end


function q=partial217(ep,ev,v,n,w,extra,o,anchor,beta)
% 6 nonempty proper XYZ masks; no additional velocity from a geometric tangent.
% Candidate velocity is the actual filtered demand, not an unfiltered proxy.
% Full selected displacement and local composed velocity BOTH evaluated.
q=emptyPartial164();q.localEvaluated=true;best=0;
base=v+(1-beta)*anchor;vr=v-ev;
for k=1:6
 mask=zeros(3,1);for j=1:3,mask(j)=bitget(k,j);end
 P=diag(mask);E=P*ep;if norm(E)<=1e-10,continue;end
 F=P*returnField(E,n,w,o);ve=P*(-ev+F);vc=base+beta*ve;
 score=-dot(ep,vc-base);
 if score<=best||dot(ep,vc-vr)>=0||dot(E,vc-vr)>=0,continue;end
 q.checks=q.checks+1;
 [ok,~,~,ground]=commonShift188(o.pairs188,o.ground188,o.normal188,-E,n,w,extra,o);
 if ~isempty(o.normal188)
  z=dot(o.normal188,n);ground=ground&&all(o.ground188+min(0,dot(o.normal188,-E))+w*min(-o.backLook*z,o.forwardLook*z)>=min(o.ground188,0)-1e-10);
 end
 if ~ok||~ground,continue;end
 [ok,~,~,~,~]=returnScreen200(o.pairs188,o.ground188,o.normal188,vc,o);if ~ok,continue;end
 best=score;q.applied=true;q.mask=mask;q.P=P;q.f=F;q.projectedError=E;
end
end


function [ve,use]=resumeDemand218(ve,ev,enabled,gate,blocked,partial)
use=enabled&&gate&&blocked&&~partial;
if use,ve=-ev;end
end


function d=partialChord225(v,o)
% A continuous geometric test segment, NOT a predicted plant displacement.
% Existing spatial and time scales: no new tuning or fixed future input.
sp=norm(v);scale=o.lookTimeCap;if sp>o.forwardLook/o.lookTimeCap,scale=o.forwardLook/sp;end;d=scale*v;
end


function slack=groundSlack226(hg,ng,d)
% Frozen-shape segment minimum, exact for the declared plane and geometry.
% Starting outside: no worsening of existing violation (not recovery proof).
% Starting inside: stay within the plane's safe halfspace over this segment.
slack=inf;if isempty(ng),return;end
slack=min(hg(:)+min(0,dot(ng(:),d(:)))-min(hg(:),0));
end


function [lambda,slack]=progressScale229(B,hg,ng,delta)
% Maximal common fraction for the finite existing separating-axis witnesses.
% A fixed witness must remain valid along the entire incremental chord.
% Preserve min(h0,0), not a new reserve; h0<0 is only a support lower bound.
% No assertion about the actual moving/rotating system or CBF feasibility.
lambda=1;
for j=1:numel(B)
 b=B(j);g=b.A.'*b.d-b.offset;req=min(b.h0,0);s=b.A.'*delta;
 ok=g>=req;cap=zeros(size(g));cap(ok)=1;
 ix=ok&s<0;cap(ix)=min(1,max(0,(g(ix)-req)./(-s(ix))));
 lambda=min(lambda,max(cap));
end
if ~isempty(ng)
 s=dot(ng,delta);if s<0,lambda=min(lambda,min(max(hg,0))/(-s));end
end
lambda=max(0,min(1,lambda));slack=inf;
for j=1:numel(B)
 slack=min(slack,chordGap186(B(j),zeros(3,1),lambda*delta,false)-min(B(j).h0,0));
end
if ~isempty(ng),slack=min(slack,min(hg+min(0,lambda*dot(ng,delta))-min(hg,0)));end
assert(isfinite(lambda)&&lambda>=0&&lambda<=1&&slack>=-1e-9,'CBFTraj:GeometricWitness','Trajectory correction check failed: GeometricWitness.');
end


function [lambda,slack,T,Db,Dd]=issuedProgressScale231(B,hg,ng,v,anchor,demand,beta,o)
% Frozen-shape relative screen on ACTUAL issued velocity, not a prediction.
% v_b is the same-state, same-filter zero-additional-demand comparator;
% not the independently flown J trajectory.
vb=v+(1-beta)*anchor;dv=beta*demand;
sp=max(norm(vb),norm(vb+dv));T=o.lookTimeCap;
if sp>o.forwardLook/T,T=o.forwardLook/sp;end
Db=T*vb;Dd=T*dv;
assert(all(isfinite([Db;Dd]))&&isfinite(beta)&&beta>=0&&beta<=1,'CBFTraj:Finite','Trajectory correction check failed: Finite.');
lambda=1;
for j=1:numel(B)
 b=B(j);g=b.A.'*b.d-b.offset;x=b.A.'*Db;y=b.A.'*Dd;
 base=g+min(0,x);req=min(0,max(base));
 ok=base>=req;cap=zeros(size(g));cap(ok)=1;
 ix=ok&y<0;cap(ix)=min(1,max(0,(g(ix)+x(ix)-req)./(-y(ix))));
 lambda=min(lambda,max(cap));
end
if ~isempty(ng)
 x=dot(ng,Db);y=dot(ng,Dd);req=min(0,hg+min(0,x));
 if y<0,lambda=min(lambda,min(max(0,(hg+x-req)/(-y))));end
end
lambda=max(0,min(1,lambda));slack=inf;
for j=1:numel(B)
 b=B(j);g=b.A.'*b.d-b.offset;x=b.A.'*Db;y=b.A.'*Dd;
 req=min(0,max(g+min(0,x)));
 slack=min(slack,max(g+min(0,x+lambda*y))-req);
end
if ~isempty(ng)
 x=dot(ng,Db);y=dot(ng,Dd);req=min(0,hg+min(0,x));
 slack=min(slack,min(hg+min(0,x+lambda*y)-req));
end
assert(isfinite(lambda)&&lambda>=0&&lambda<=1&&slack>=-1e-9,'CBFTraj:GeometricWitness','Trajectory correction check failed: GeometricWitness.');
assert(norm(Db)<=o.forwardLook+1e-10&&norm(Db+Dd)<=o.forwardLook+1e-10,'CBFTraj:ChordBound','Trajectory correction check failed: ChordBound.');
end


function d=hierarchyDemand233(n,w,e,active)
% Closed-gate CARRY only. Exact first-layer nullspace of this HLC.
% The existing N demand is -0.5*w*n*(n'*e).
% P=I-e3*e3', the nullspace projector of the velocity-to-Vfd map.
% Use minmod to keep a correction along P*n dissipative and no larger
% than the projected N demand; no new bypass direction or gain.
p=n;p(3)=0;
a=dot(n,e);b=dot(p,e);
m=0;
if a>0&&b>0,m=min(a,b);elseif a<0&&b<0,m=max(a,b);end
q=-.5*w*m;
if ~active,q=min(0,q);end
d=p*q;
end


function checkHierarchySource233(folder)
% Source-specific certificate for the algebraic nullspace, not a safety certificate.
root=fileparts(which('HLC_SUSPENDED_LOAD_CBF_REAL'));
names={'HLC_SUSPENDED_LOAD_CBF_REAL.m','Vfd_SuspendedLoadxyDst.m','Vs_SuspendedLoadxyDst.m','Uf_SuspendedLoadxyDst.m','Beta2_SuspendedLoadxyDst.m','V2_alpha2_SuspendedLoadxyDst.m'};
expected={'db06d033ecf1bc1639bfb7f8aa84dccdf79e0c362908cd92cf8fb52b812ec4f3','1e449c6165412692895aee2abf769bf4bd08f9eba61df0a4045e31dace203e5c','780d7e83ec099da2b005f5bddf07b2c9553f14fea60a41a68d1360eca7bbea97','2e8d53881045046ce6ef8451834517ac43ed721d02b06e0ed98ea07475751c63','12f7bea641e30ccec044bbffac7e375c4238a537d7db0a9bd0cea07a9c10d4ed','1aeb6c07441e8eb46cc6cb6a7c1a1b8babdbe3c9a80b4c54b2c3813a461fe361'};
actual=cell(numel(names),1);paths=actual;
for k=1:numel(names)
 paths{k}=fullfile(root,names{k});actual{k}=hash169(readUtf8169(paths{k}));
end
% The ID6/7 integration changes only the HLC constructor / CBF initialization.
% The nominal hierarchy and five generated equations are unchanged.
% Accept only the original or the explicitly reviewed integrated source hash.
if strcmp(actual{1},'972b6fc8549868883d44d97f0afa140d6a3d45a679c6de4f9c23d2c7bc94b368')
    expected{1}='972b6fc8549868883d44d97f0afa140d6a3d45a679c6de4f9c23d2c7bc94b368';
end
% Only the ID6/7 INIT argument list changed; nominal HLC equations unchanged.
if strcmp(actual{1},'1465c0291170438a7a72982cc3be8f70be20dcb9f8a048c47e187b1696229422'),expected{1}='1465c0291170438a7a72982cc3be8f70be20dcb9f8a048c47e187b1696229422';end
if strcmp(actual{1},'c478383c43062aad0b2768a721ac3d81d28d0677b0c61fd0374799314f905603'),expected{1}='c478383c43062aad0b2768a721ac3d81d28d0677b0c61fd0374799314f905603';end
ok=strcmp(actual,expected(:));
if ~isempty(folder)
    writetable(table(names(:),paths,actual,expected(:),ok,'VariableNames',{'source','path','actualSHA256','expectedSHA256','match'}),fullfile(folder,'HLC_SOURCE_CHECK.csv'));
end
assert(all(ok),'CBFTraj:HLCSourceChanged','HLC hierarchy has not been verified for this source revision.');
end


function cal=prepareFlight234(a,hlc,folder)
% Actual HLC instance, actual physical parameter vector and current hover state.
% Use the verified generated HLC equations. A_f is EXACT for this affine Vfd.
% G is a LOCAL finite-difference sensitivity at the preflight equilibrium.
% No claim about its value later in flight or closed-loop stability.
tt234=tic;par=hlc.param;P=[a.parameter.get(["mass","jx","jy","jz","gravity","loadmass","cableL"]),0,0];
st=a.plant.state;x=[st.getq('compact');st.w;st.pL;st.vL;st.pT;st.wL];
x=double(x(:));j=zeros(28,1);j(1:3)=st.pL;j(4)=st.q(3);
assert(numel(x)==19&&all(isfinite(x))&&norm(st.vL)+norm(st.w)+norm(st.wL)<1e-10,'CBFTraj:PreflightRest','Preflight calibration requires a finite 19-state rest condition.');
% Input limits are READ from the verified HLC source, not new limits.
f=which('HLC_SUSPENDED_LOAD_CBF_REAL');
assert(~isempty(f),'CBFTraj:InputBoxSource','Cannot locate the active HLC source.');
txt=readUtf8169(f);
[lo,hi]=readInputBox235(txt);
if ~isempty(folder)
    writetable(table(["T";"tauX";"tauY";"tauZ"],lo,hi,'VariableNames',{'input','lower','upper'}),fullfile(folder,'INPUT_BOUNDS.csv'));
end
if ~isempty(folder)
    writetable(table(string(f),string(hash169(txt)),'VariableNames',{'sourcePath','sourceSHA256'}),fullfile(folder,'INPUT_BOUNDS_PROVENANCE.csv'));
end
[u0,rc,vf0]=rawMap212(hlc,par,P,x,j);
assert(all(isfinite(u0))&&isfinite(rc)&&rc>sqrt(eps),'CBFTraj:PreflightMap','HLC nominal map is nonfinite or ill-conditioned at preflight.');
head=min(u0-lo,hi-u0);
assert(all(head>0),'CBFTraj:NoHoverHeadroom','Nominal HLC input has no positive symmetric input headroom.');
% The characteristic speed sqrt(g L) only sets numerical differentiation
% step size, not the controller gain or an input bound.
h=eps^(1/3)*sqrt(P(5)*P(7));assert(isfinite(h)&&h>0,'CBFTraj:DiffStep','Invalid numerical differentiation step.');
A=zeros(numel(vf0),3);
for k=1:3
 q=j;q(4+k)=q(4+k)+1;
 vf=hlc.Vfd_SuspendedLoadxyDst(par.dt,x,q.',par.F1);
 A(:,k)=vf(:)-vf0(:);
 % Exact-affine structural witness at a second value.
 q=j;q(4+k)=q(4+k)-.5;
 vm=hlc.Vfd_SuspendedLoadxyDst(par.dt,x,q.',par.F1);
 assert(norm(vm(:)-vf0(:)+.5*A(:,k),inf)<=1e-10*max(1,norm(A(:,k),inf)),'CBFTraj:VfdAffine','First-layer affine-map check failed.');
end
assert(all(isfinite(A(:))),'CBFTraj:FirstLayerSensitivity','Nonfinite first-layer sensitivity.');
[~,S,V]=svd(A,0);sv=diag(S);
tol=max(size(A))*eps(max([sv;0]));rk=sum(sv>tol);
Pf=eye(3)-V(:,1:rk)*V(:,1:rk).';Pf=(Pf+Pf.')/2;
assert(norm(A*Pf,'fro')<=1e-10*max(1,norm(A,'fro')),'CBFTraj:Projector','Nullspace residual exceeded tolerance.');
J1=jac234(hlc,par,P,x,j,h);J2=jac234(hlc,par,P,x,j,h/2);
G1=diag(1./head)*J1;G=diag(1./head)*J2;
rel=norm(G-G1,'fro')/max(1,norm(G,'fro'));
assert(isfinite(rel)&&rel<1e-3,'CBFTraj:DerivativeRefinement','Local sensitivity failed numerical refinement.');
sh=norm(G*Pf,2);sf=norm(G*(eye(3)-Pf),2);
rho=blendWeight234(sh,sf);
cal=struct('Pf',Pf,'rho',rho,'A',A,'G',G,'sh',sh,'sf',sf,'rank',rk);
if ~isempty(folder)
    writetable(array2table(A,'VariableNames',{'vx','vy','vz'}),fullfile(folder,'FIRST_LAYER_MATRIX.csv'));
end
if ~isempty(folder)
    writetable(array2table(Pf,'VariableNames',{'vx','vy','vz'}),fullfile(folder,'NULLSPACE_MATRIX.csv'));
end
if ~isempty(folder)
    writetable(array2table(G,'VariableNames',{'vx','vy','vz'}),fullfile(folder,'NORMALIZED_INPUT_JACOBIAN.csv'));
end
if ~isempty(folder)
    writetable(table(["T";"tauX";"tauY";"tauZ"],lo,hi,u0,head,'VariableNames',{'input','lower','upper','hoverInput','symmetricHeadroom'}),fullfile(folder,'INPUT_HEADROOM.csv'));
end
if ~isempty(folder)
    writetable(table(rk,sh,sf,rho,h,rel,rc,norm(A*Pf,'fro'),1000*toc(tt234),'VariableNames',{'firstLayerRank','nullSensitivity','firstLayerSensitivity','rho','differenceStep','relativeRefinement','hoverRcond','nullResidual','preflightMs'}),fullfile(folder,'PREFLIGHT_CALIBRATION.csv'));
end
fprintf('[CBF trajectory preflight] rank=%d sh=%.9g sf=%.9g rho=%.9g\n',rk,sh,sf,rho);
end



function [lo,hi]=readInputBox235(txt)
% Verified HLC source declares one literal numeric vector per line.
% No eval, no defaults, no guessed bounds. Fail explicitly for unsupported syntax.
lo=readBound235(txt,'low');hi=readBound235(txt,'high');
assert(all(hi>lo),'CBFTraj:InputBox','HLC input upper limits must exceed lower limits.');
end


function v=readBound235(txt,name)
L=regexp(char(txt),'\r\n|\n|\r','split');
pat=['^[ \t]*',name,'[ \t]*=[ \t]*\[([^\]]+)\][ \t]*;[ \t]*(%.*)?$'];
hits={};
for k=1:numel(L)
 t=regexp(L{k},pat,'tokens','once');
 if ~isempty(t),hits{end+1}=t{1};end %#ok<AGROW>
end
assert(numel(hits)==1,'CBFTraj:InputBoxSource',...
 'Expected exactly one literal numeric assignment for HLC %s; found %d.',name,numel(hits));
tokens=regexp(strtrim(hits{1}),'[ \t,;]+','split');
assert(numel(tokens)==4,'CBFTraj:InputBox','HLC %s must contain four numeric entries.',name);
p='^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?$';
for k=1:4
 assert(~isempty(regexp(tokens{k},p,'once')),'CBFTraj:InputBox','Nonliteral HLC %s entry: %s',name,tokens{k});
end
v=str2double(tokens(:));
assert(isreal(v)&&all(isfinite(v)),'CBFTraj:InputBox','Invalid numeric entries in HLC %s.',name);
end


function J=jac234(hlc,par,P,x,j,h)
J=zeros(4,3);
for k=1:3
 jp=j;jm=j;jp(4+k)=jp(4+k)+h;jm(4+k)=jm(4+k)-h;
 [up,rp]=rawMap212(hlc,par,P,x,jp);[um,rm]=rawMap212(hlc,par,P,x,jm);
 assert(all(isfinite([up;um]))&&min(rp,rm)>sqrt(eps),'CBFTraj:DiffMap','Perturbed HLC map is nonfinite or ill-conditioned.');
 J(:,k)=(up-um)/(2*h);
end
end


function rho=blendWeight234(sh,sf)
assert(isfinite(sh)&&isfinite(sf)&&sh>=0&&sf>=0,'CBFTraj:Scale','Invalid normalized input sensitivity.');
m=hypot(sh,sf);
if m==0,rho=1;else,rho=(sh/m)^2;end
end


function [d,dR,dN,dB]=preflightDemand234(n,w,e,active,cal)
% Closed-gate only. Blend two existing dissipative demands.
% The additional first-layer term is not required to vanish.
% All calibration is frozen for this flight.
p=cal.Pf*n;a=dot(n,e);b=dot(p,e);m=0;
if a>0&&b>0,m=min(a,b);elseif a<0&&b<0,m=max(a,b);end
q=-.5*w*m;qn=-.5*w*a;
if ~active,q=min(0,q);qn=min(0,qn);end
dR=p*q;dN=n*qn;
dB=dR;
if isfield(cal,'block236')&&cal.block236
 % Keep both within-layer demands, reduce only cross-layer coupling.
 % Same preflight rho, no new gain, no additional HLC evaluation.
 qf=n-p;
 qh=-.5*w*dot(p,e);qv=-.5*w*dot(qf,e);
 if ~active,qh=min(0,qh);qv=min(0,qv);end
 dB=p*qh+qf*qv;
 d=dB+cal.rho*(dN-dB);
else
 d=dR+cal.rho*(dN-dR);
end
end



function report=testSweptGeometryRuntime()
% Offline regression of the exact same guide witnesses and corridor screen.
oldRng=rng;cleanup=onCleanup(@()rng(oldRng));rng(901,'twister'); %#ok<NASGU>
maxAxisError=0;maxGapError=0;count=300;
for k=1:count
 A=randn(3);Qo=A*A.'+.1*eye(3);A=randn(3);Qs=A*A.'+.1*eye(3);
 D=randn(3,3);shift=randn(3,1);if mod(k,5)==0,shift=zeros(3,1);end
 if mod(k,7)==0,D(:,1)=0;end
 got=sweptAxesBatch186(D,Qo,Qs,shift);
 for j=1:size(D,2)
  ref=axes186(D(:,j),Qo,Qs,shift);
  assert(isequal(size(ref),size(got{j})),'CBFTraj:RuntimeParity','Swept witness count differs.');
  maxAxisError=max(maxAxisError,max(abs(ref(:)-got{j}(:))));
  a=ref;b=got{j};ga=max(a.'*D(:,j)-supportMatrix194(Qo,a).'-supportMatrix194(Qs,a).'+min(0,a.'*shift));
  gb=max(b.'*D(:,j)-supportMatrix194(Qo,b).'-supportMatrix194(Qs,b).'+min(0,b.'*shift));
  maxGapError=max(maxGapError,abs(ga-gb));
  assert(abs(ga-gb)<=1e-10*(1+abs(ga)),'CBFTraj:RuntimeParity','Swept support gap differs.');
 end
end
assert(maxAxisError<1e-10,'CBFTraj:RuntimeParity','Swept axis differs.');
maxShiftError=0;shiftCases=300;signMismatch=0;
for k=1:shiftCases
 R=randn(3);Qo=R*R.'+.1*eye(3);R=randn(3);Qs=R*R.'+.1*eye(3);
 d=randn(3,1);shift=randn(3,1);n=randn(3,1);n=n/norm(n);w=mod(k,3)/2;
 A=axes186(d,Qo,Qs,zeros(3,1));off=supportMatrix194(Qo,A)+supportMatrix194(Qs,A);
 B=struct('d',d,'Qo',Qo,'Qs',Qs,'A',A,'offset',off(:),'h0',max(A.'*d-off.'),'partIndex',1);
 o=struct('backLook',.5,'forwardLook',1.5);
 if w>0,C=sweptAxesBatch186([d,d-w*o.backLook*n,d+w*o.forwardLook*n],Qo,Qs,shift);AA=[A,C{:},n,-n];else,AA=[A,axes186(d,Qo,Qs,shift)];end
 ref=max(AA.'*d-supportMatrix194(Qo,AA).'-supportMatrix194(Qs,AA).'+min(0,AA.'*shift)+w*min(-o.backLook*(AA.'*n),o.forwardLook*(AA.'*n)));
 margin=ref+(-1)^k*1e-8;[ok,~,got]=commonShift188(B,[],[],shift,n,w,margin,o);
 maxShiftError=max(maxShiftError,abs(got-ref));signMismatch=signMismatch+(ok~=(ref>margin));
end
assert(maxShiftError<1e-10&&signMismatch==0,'CBFTraj:RuntimeParity','Shift screen differs.');
report=struct('cases',count*3,'maxAxisError',maxAxisError,'maxGapError',maxGapError,'shiftCases',shiftCases,'maxShiftError',maxShiftError,'signMismatch',signMismatch);
end


function report=geometrySnapshotDiagnostic(p,pD,parts,phys,before)
% Offline microbenchmark: same geometry builder and one full reference
% corridor call. This is not the entire motion correction state machine.
p=p(:);pD=pD(:);before=before(:);
assert(numel(p)==3&&numel(pD)==3&&numel(before)==28);
o=directionOptions158();o=stallOptions162(o,.025);
% COMMON_JOINT_ZOH registered full-cable geometry, as in INIT.
options=struct('droneRadius',phys.rQ,'loadRadius',phys.rL,'cableRadius',phys.rC, ...
 'safetyMargin',phys.clear,'fullCableEllipsoid',true);
G=CBF_COMMON_GEOMETRY(struct('cableL',phys.L),options);
flags=struct('cableObstacleEnabled',true,'droneSphereEnabled',true,'loadSphereEnabled',true,'offset',0);
sh=dtShapes178(struct('cableL',phys.L),G,flags);
spec=struct('systemDefinitions',sh,'groundDefinitions',sh,'groundNormal',[0;0;1],'groundPoint',zeros(3,1));
[n,w,~]=localDirection(before(5:7),o);
total=tic;build=tic;
packet=geometryFromSpec205(spec,p,pD,parts);
[B,hg,ng]=geometryKernel205(packet);
buildMs=1000*toc(build);
shiftClock=tic;
[ok,ib,gap,ground]=commonShift188(B,hg,ng,before(1:3)-p,n,w,0,o);
shiftMs=1000*toc(shiftClock);
report=struct('totalMs',1000*toc(total),'buildMs',buildMs,'shiftMs',shiftMs,'pairs',numel(B), ...
 'witness',struct('clear',ok,'blocker',ib,'gap',gap,'ground',ground,'axes',{ {B.A} },'offset',{ {B.offset} }));
end

function report=testExactSweepR6()
% Fixed-seed disposable comparison, including blocked and clear cases.
old=rng;clean=onCleanup(@()rng(old));rng(2761,'twister');
o=directionOptions158();o.rpiExactSweepFast=false;of=o;of.rpiExactSweepFast=true;
clearCount=0;blockedCount=0;
for k=1:240
 Cs=[0,0,0;0,0,0;1,2,3];Qs=repmat(diag([.12,.15,.2].^2),1,1,3);
 Co=[randn(2,2);1+2*rand(1,2)];Qo=repmat(diag([.25,.18,.3].^2),1,1,2);
 [B,hg]=commonGeometry187(Cs,Qs,Co,Qo,[0;0;1],zeros(3,1));
 shift=randn(3,1);n=randn(3,1);n=n/norm(n);w=rand;if mod(k,3)==0,w=0;end
 margin=.1*rand;
 [a,ia]=commonShift188(B,hg,[0;0;1],shift,n,w,margin,o);
 [b,ib]=commonShift188(B,hg,[0;0;1],shift,n,w,margin,of);
 assert(a==b&&ia==ib,'CBFTraj:R6ExactSweep','Boolean/blocker mismatch');
 clearCount=clearCount+double(a);blockedCount=blockedCount+double(~a);
end
assert(clearCount>0&&blockedCount>0,'CBFTraj:R6ExactSweep','Missing branch coverage');
report=struct('passed',true,'checks',240,'clear',clearCount,'blocked',blockedCount);
end
