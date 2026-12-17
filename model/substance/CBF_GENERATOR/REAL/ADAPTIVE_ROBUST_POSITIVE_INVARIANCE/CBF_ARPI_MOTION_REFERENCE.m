classdef CBF_ARPI_MOTION_REFERENCE < handle
% GUI adapter for named motion-based trajectory correction methods.
% Current post-SLOAD jet + measured state + previous applied physical hold.
% No independent model, extra HLC/CBF solve, reference probe or propagation.
    properties (SetAccess=private)
        self
        cfg
        st
        lastFlightTime=[]
        opts
        blend
        profileCfg
        packetFcn
        lastGuide
        lastPartial
        passageState=[]
        escapeState=[]
    end
    methods
        function obj=CBF_ARPI_MOTION_REFERENCE(agent,cfg)
            req={'dt','referenceMethod','waypointRef','hlc','world','preflightFolder','correctionMethod'};
            assert(isstruct(cfg)&&all(isfield(cfg,req)),'CBFTraj:Configuration','Missing trajectory configuration');
            validateattributes(cfg.dt,{'numeric'},{'scalar','real','finite','positive'});
            if isfield(cfg,'cbfId'),assert(cfg.cbfId==cfg.hlc.cbfConfig.cbfId,'CBFTraj:Configuration','HLC ID mismatch');end
            cfg.cbfId=cfg.hlc.cbfConfig.cbfId; % logging only; derive from selected controller
            assert(abs(cfg.hlc.param.dt-cfg.dt)<1e-10,'CBFTraj:Configuration','HLC dt mismatch');
            obj.self=agent;obj.cfg=cfg;pc=cfg.hlc.cbfConfig;
            assert(all(isfield(pc,{'inputProfileKind','cbfEnabled'})), ...
                'CBFTraj:HoldKind','Register the physical input contract in scheme INIT.');
            obj.profileCfg=pc;
            if isfield(pc,'trajectoryPacketFcn')&&~isempty(pc.trajectoryPacketFcn)
                obj.packetFcn=pc.trajectoryPacketFcn;
            else
                assert(any(strcmp(pc.inputProfileKind,{'ZOH','QUADRATIC_THRUST'})),'CBFTraj:HoldKind','Unsupported physical hold: %s',pc.inputProfileKind);
                obj.packetFcn=@CBF_TRAJ_PHYSICAL_PACKET;
            end
            assert(isfield(pc,'trajectoryGeometryProvider')&&strcmp(pc.trajectoryGeometryProvider,'RPI_CERTIFIED_COVERS'),'CBFTraj:Provider','Motion correction requires a registered real-input geometry provider.');
            assert(isempty(cfg.preflightFolder)||isfolder(cfg.preflightFolder),'CBFTraj:PreflightFolder','Preflight diagnostic folder is missing.');
            obj.opts=struct('quietSamples',0);obj.blend=0; % compatibility diagnostics only
            obj.reset();
            % The original waypoint still advances time and evaluates its jet
            % once. Only the command for the NEXT interval is deferred.
            assert(isprop(cfg.waypointRef,'deferProgressCommand')&&ismethod(cfg.waypointRef,'completeProgressCommand'), ...
                'CBFTraj:WaypointVersion','Install the matching WAYPOINT_REFERENCE change.');
            cfg.waypointRef.deferProgressCommand=true;
        end
        function reset(obj)
            obj.st=struct('mode',0,'quiet',0,'corr',zeros(3,7),'stallCount',0,'stallLatched',false);
            obj.lastFlightTime=[];
            obj.lastGuide=[];
            obj.lastPartial=[];
            obj.passageState=[];
            obj.escapeState=[];
        end
        function out=do(obj,varargin)
            total=tic;cpu0=cputime;time=varargin{1};cha=char(varargin{2});t=double(time.t);H=obj.cfg.dt;
            % Finalize the prior physically applied interval before reading its
            % controller packet. No-op for stateless methods; not part of the
            % trajectory-only timing or REV162 velocity field.
            syncStart=tic;obj.cfg.hlc.confirmApplication();applicationSyncMs=1000*toc(syncStart);
            base=obj.self.reference.result;before=double(base.state.xd(:));out=base;after=before;
            d=CBF_TRAJ_PHYSICAL_DIAG('FIRST_FLIGHT_CYCLE');d.returnGateReason=d.status;
            packetMs=0;eventMs=0;stepMs=0;copyMs=0;governorMs=0;fromTime=NaN;
            trajectoryEvent=struct('active',false,'returnGate',false,'same204',false);
            modes={'NOMINAL','CARRY','RETURN'};previousMode=modes{obj.st.mode+1};
            trajectoryOnlyMs=0;guidance=[];guideMs=0;guideVelocity=nan(3,1);escapeDiag=[];
            if ~strcmp(cha,'f')
                obj.reset();g=emptyGuide(false);g.reason='NON_FLIGHT';
            else
                assert(numel(before)==28&&isreal(before)&&all(isfinite(before)),'CBFTraj:Reference28Invalid','Expected finite post-SLOAD 28-element jet');
                if ~isempty(obj.lastFlightTime)
                    if abs(t-obj.lastFlightTime-H)<=max(1e-8,1e-4*H)
                        fromTime=obj.lastFlightTime;tp=tic;
                        packet=feval(obj.packetFcn,obj.self.controller.result,H,obj.cfg.hlc.cbfConfig);
                        packetMs=1000*toc(tp);te=tic;d=CBF_TRAJ_PHYSICAL_EVENT(packet);
                        if isfield(packet,'holdDiag')&&~isempty(packet.holdDiag)
                            z=packet.holdDiag;d.T0=z(1);d.Tdot0=z(2);d.TddotApplied=z(3);d.TddotBaseline=z(4);
                            d.TendApplied=z(5);d.TendBaseline=z(6);d.TdotEndApplied=z(7);d.TdotEndBaseline=z(8);
                        end
                        % Do not rewrite the physical-input diagnostic. Trajectory
                        % correction responds only to the classified obstacle event
                        % of the previous committed safety reference.
                        if packet.valid&&isfield(packet,'geometryClassified')&&packet.geometryClassified
                            trajectoryEvent.active=packet.geometryActive;
                            trajectoryEvent.returnGate=~packet.geometryActive;
                        end
                        eventMs=1000*toc(te);d.elapsedMs=packetMs+eventMs;
                    else
                        d.status='NONREGULAR_FLIGHT_PERIOD';d.returnGateReason=d.status;
                    end
                end
                obj.lastFlightTime=t;
                onlyStart=tic;
                ts=tic;est=obj.self.estimator.result.state;
                p=est.pL(:);v=est.vL(:);pd=est.p(:);parts=[];
                assert(all(isfinite([p;v;pd]))&&numel([p;v;pd])==9,'CBFTraj:StateInvalid','Need finite estimated pL,vL,p');
                % Causal current committed jet. The original timed reference
                % remains the independent progress request to the CBF.
                A=obj.cfg.hlc.cbfConfig.arpiSession;s=obj.st;g=emptyGuide(true);partial=[];
                if ~isempty(A)&&A.S.certified&&abs(A.t0+A.S.tick*H-t)<=1e-8
                    S=A.S;assert(isfield(S,'lastJ'),'CBFARPI:CommittedJet','Missing committed jerk.');
                    if obj.profileCfg.arpi.localEscapeEnabled
                        te=tic;opt=obj.profileCfg.arpi.escapeOptions;opt.geometryLimited=~isempty(A.lastHold)&&isfield(A.lastHold,'nominalObstacleLimited')&&A.lastHold.nominalObstacleLimited;
                        [~,obj.escapeState,guidance,escapeDiag]=CBF_ARPI_LOCAL_ESCAPE( ...
                            S,A.B.D,before,before,p,v,obj.escapeState,opt);
                        guideMs=1000*toc(te);
                    end
                    jet=[S.p,S.v,S.a,S.lastJ,zeros(3,3)];
                    for jj=0:6,after(4*jj+(1:3))=jet(:,jj+1);end
                    if ~isempty(escapeDiag)&&escapeDiag.active
                        escapeDiag.jet=jet;g.reason='ARPI_LOCAL_ESCAPE';trajectoryEvent.active=true;trajectoryEvent.returnGate=false;
                    else
                        g.reason='ARPI_COMMITTED_CUBIC';
                    end
                    g.desiredTracking=S.v;g.allowed=~trajectoryEvent.active;s.mode=double(trajectoryEvent.active);
                    if ~s.mode&&norm(after(1:3)-before(1:3))>1e-8,s.mode=2;end
                    if ~isempty(escapeDiag),s.stallCount=round(escapeDiag.dwell/H);s.stallLatched=escapeDiag.active;end
                    cjet=reshape(after-before,4,7);s.corr=cjet(1:3,:);
                else
                    obj.escapeState=[];s.mode=0;s.corr=zeros(3,7);
                end
                obj.st=s;obj.lastGuide=g;obj.lastPartial=partial;
                stepMs=1000*toc(ts);
                tc=tic;
                if any(after~=before)
                    st=state_copy(base.state);st.xd=after;st.p=after(1:3);st.v=after(5:7);out.state=st;
                end
                copyMs=1000*toc(tc);
                trajectoryOnlyMs=1000*toc(onlyStart);
                tg=tic;
                % Exactly one governor command computation; no re-evaluation.
                obj.cfg.waypointRef.completeProgressCommand(before(1:3),true); % unity command in NOMINAL/CARRY/RETURN
                governorMs=1000*toc(tg);
            end
            jet=after-before;c=obj.st.corr;wp=obj.cfg.waypointRef;
            out.cbfTraj=struct('time',t,'sourceIntervalStart',fromTime,'sourceIntervalEnd',t, ...
                'sourceStatus',g.reason,'cbfId',obj.cfg.cbfId,'mode',modes{obj.st.mode+1},'previousMode',previousMode, ...
                'before28',before,'after28',after,'delta28',jet,'signedCarryPosition',c(:,1),'signedCarryVelocity',c(:,2), ...
                'correctionTarget',g.desiredTracking,'episodeAnchor',zeros(3,1),'lastIntervalDeltaPV',nan(6,1), ...
                'quietCount',obj.st.quiet,'quietRequired',obj.opts.quietSamples, ...
                'physicalModel','NONE_LOCAL_AFFINE','physicalPrevious',d,'trajectoryEvent',trajectoryEvent,'interSampleContinuityRequired',false, ...
                'safetyCertified',false,'phase',cha,'enabled',true,'beforeXd',before,'afterXd',after, ...
                'referenceMethod',obj.cfg.referenceMethod,'referenceProbe',struct('status','DISABLED','maxErrorByOrder',nan(1,7)), ...
                'correctionLaw',char(obj.cfg.correctionMethod),'correctionMethod',char(obj.cfg.correctionMethod), ...
                'packetMs',packetMs,'eventMs',eventMs,'correctionStepMs',stepMs,'governorMs',governorMs,'stateCopyMs',copyMs, ...
                'returnGeometryBlocked',g.blocked,'returnAllowed',g.allowed,'geometryMs',g.geometryMs,'directionWeight',g.directionWeight, ...
                'curveAllowanceM',g.curveAllowance,'detourMs',g.detourMs,'detourWeight',g.detourWeight, ...
                'detourGuide',g.detourGuide,'detourTangent',g.detourTangent,'desiredTracking',g.desiredTracking, ...
                'blockingObstacle',g.blockerName,'blockingComponent',g.blockerComponent, ...
                'arpiGuidance',guidance,'arpiGuideMs',guideMs,'arpiGuideVelocity',guideVelocity,'arpiEscape',escapeDiag, ...
                'stallStart',g.stallStart,'stallDwellSeconds',obj.st.stallCount*H,'stallLatched',obj.st.stallLatched);
            if strcmp(cha,'f')
                out.cbfTraj.governorRate=wp.rateState(6);out.cbfTraj.governorCommand=wp.heldRateCommand;
                out.cbfTraj.governorError=wp.lastPositionError;out.cbfTraj.virtualTime=wp.virtualTime;
            end
            out.cbfTraj.applicationSyncMs=applicationSyncMs;
            out.cbfTraj.trajectoryOnlyMs=trajectoryOnlyMs; % excludes packet and waypoint governor
            out.cbfTraj.elapsedMs=1000*toc(total);out.cbfTraj.cpuMs=1000*(cputime-cpu0);
        end
    end
end

function g=emptyGuide(allowed)
g=struct('reason','NOMINAL_FAST_PATH','blocked',NaN,'allowed',allowed, ...
    'directionWeight',NaN,'curveAllowance',NaN,'geometryMs',0,'detourMs',0, ...
    'detourWeight',0,'detourGuide',zeros(3,1),'detourTangent',zeros(3,1), ...
    'desiredTracking',nan(3,1),'blockerName','','blockerComponent',NaN,'stallStart',false);
end
