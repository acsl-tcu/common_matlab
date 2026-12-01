classdef CBF_TRAJ_REFERENCE < handle
% Common local-affine target correction. One policy: REV162 STALL_GUIDE.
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
    end
    methods
        function obj=CBF_TRAJ_REFERENCE(agent,cfg)
            req={'dt','referenceMethod','waypointRef','hlc'};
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
            % Same REV162 settings. Time-based dwell for other sample periods.
            q=ceil(.4/cfg.dt-1e-10);
            obj.opts=struct('alongReturnCap',.5,'crossReturnCap',.35,'returnGain',.6, ...
                'crossDamping',.25,'forwardLook',.75,'backLook',.25,'margin',.15, ...
                'quietSamples',q,'zeroDirectionSpeed',.005,'fullDirectionSpeed',.05, ...
                'stallSpeed',.035,'stallSamples',2*q);
            obj.blend=-expm1(-cfg.dt/.15);
            obj.reset();
            % The original waypoint still advances time and evaluates its jet
            % once. Only the command for the NEXT interval is deferred.
            assert(isprop(cfg.waypointRef,'deferProgressCommand')&&ismethod(cfg.waypointRef,'completeProgressCommand'), ...
                'CBFTraj:WaypointVersion','Install the matching WAYPOINT_REFERENCE change.');
            cfg.waypointRef.deferProgressCommand=true;
        end
        function reset(obj)
            obj.st=struct('mode',0,'quiet',0,'age',0,'corr',zeros(3,7), ...
                'trackingError',zeros(3,2),'detourAxis',zeros(3,1),'detourName','', ...
                'detourComponent',NaN,'stallCount',0,'stallLatched',false,'stallName','', ...
                'stallComponent',NaN);
            obj.lastFlightTime=[];
        end
        function out=do(obj,varargin)
            total=tic;time=varargin{1};cha=char(varargin{2});t=double(time.t);H=obj.cfg.dt;
            % Finalize the prior physically applied interval before reading its
            % controller packet. No-op for stateless methods; not part of the
            % trajectory-only timing or REV162 velocity field.
            syncStart=tic;obj.cfg.hlc.confirmApplication();applicationSyncMs=1000*toc(syncStart);
            base=obj.self.reference.result;before=double(base.state.xd(:));out=base;after=before;
            d=CBF_TRAJ_PHYSICAL_DIAG('FIRST_FLIGHT_CYCLE');d.returnGateReason=d.status;
            packetMs=0;eventMs=0;stepMs=0;copyMs=0;governorMs=0;fromTime=NaN;
            modes={'NOMINAL','CARRY','RETURN'};previousMode=modes{obj.st.mode+1};
            trajectoryOnlyMs=0;
            if ~strcmp(cha,'f')
                obj.reset();g=emptyGuide(false);g.reason='NON_FLIGHT';
            else
                assert(numel(before)==28&&isreal(before)&&all(isfinite(before)),'CBFTraj:Reference28Invalid','Expected finite post-SLOAD 28-element jet');
                if ~isempty(obj.lastFlightTime)
                    if abs(t-obj.lastFlightTime-H)<=max(1e-8,1e-4*H)
                        fromTime=obj.lastFlightTime;tp=tic;
                        packet=feval(obj.packetFcn,obj.self.controller.result,H,obj.profileCfg);
                        packetMs=1000*toc(tp);te=tic;d=CBF_TRAJ_PHYSICAL_EVENT(packet);
                        if isfield(packet,'holdDiag')&&~isempty(packet.holdDiag)
                            z=packet.holdDiag;d.T0=z(1);d.Tdot0=z(2);d.TddotApplied=z(3);d.TddotBaseline=z(4);
                            d.TendApplied=z(5);d.TendBaseline=z(6);d.TdotEndApplied=z(7);d.TdotEndBaseline=z(8);
                        end
                        eventMs=1000*toc(te);d.elapsedMs=packetMs+eventMs;
                    else
                        d.status='NONREGULAR_FLIGHT_PERIOD';d.returnGateReason=d.status;
                    end
                end
                obj.lastFlightTime=t;
                % Nominal fast path: no geometry, state copy or guide computation.
                onlyStart=tic;
                if d.active||obj.st.mode~=0
                    ts=tic;est=obj.self.estimator.result.state;
                    p=est.pL(:);v=est.vL(:);pd=est.p(:);parts=[];
                    assert(all(isfinite([p;v;pd]))&&numel([p;v;pd])==9,'CBFTraj:StateInvalid','Need finite estimated pL,vL,p');
                    if d.returnGate
                        sr=obj.self.sensor.result;
                        assert(isfield(sr,'cbfObservedWorld')&&isstruct(sr.cbfObservedWorld)&&isfield(sr.cbfObservedWorld,'parts'), ...
                            'CBFTraj:Observation','Missing current obstacle observation; cannot screen return.');
                        parts=sr.cbfObservedWorld.parts;
                    end
                    [s,after,g]=CBF_TRAJ_CORRECTION_STEP(obj.st,d,p,v,pd,before,parts,obj.blend,obj.opts);obj.st=s;
                    stepMs=1000*toc(ts);
                    tc=tic;
                    if any(after~=before)
                        st=state_copy(base.state);st.xd=after;st.p=after(1:3);st.v=after(5:7);out.state=st;
                    end
                    copyMs=1000*toc(tc);
                else
                    g=emptyGuide(d.returnGate);
                end
                trajectoryOnlyMs=1000*toc(onlyStart);
                tg=tic;
                % Exactly one governor command computation; no re-evaluation.
                obj.cfg.waypointRef.completeProgressCommand(before(1:3),obj.st.mode~=0);
                governorMs=1000*toc(tg);
            end
            jet=after-before;c=obj.st.corr;wp=obj.cfg.waypointRef;
            out.cbfTraj=struct('time',t,'sourceIntervalStart',fromTime,'sourceIntervalEnd',t, ...
                'sourceStatus',g.reason,'cbfId',obj.cfg.cbfId,'mode',modes{obj.st.mode+1},'previousMode',previousMode, ...
                'before28',before,'after28',after,'delta28',jet,'signedCarryPosition',c(:,1),'signedCarryVelocity',c(:,2), ...
                'correctionTarget',g.desiredTracking,'episodeAnchor',zeros(3,1),'lastIntervalDeltaPV',nan(6,1), ...
                'quietCount',obj.st.quiet,'quietRequired',obj.opts.quietSamples, ...
                'physicalModel','NONE_LOCAL_AFFINE','physicalPrevious',d,'interSampleContinuityRequired',false, ...
                'safetyCertified',false,'phase',cha,'enabled',true,'beforeXd',before,'afterXd',after, ...
                'referenceMethod',obj.cfg.referenceMethod,'referenceProbe',struct('status','DISABLED','maxErrorByOrder',nan(1,7)), ...
                'correctionLaw','LOCAL_PV_DIRECTIONAL_STALL_GUIDE', ...
                'packetMs',packetMs,'eventMs',eventMs,'correctionStepMs',stepMs,'governorMs',governorMs,'stateCopyMs',copyMs, ...
                'returnGeometryBlocked',g.blocked,'returnAllowed',g.allowed,'geometryMs',g.geometryMs,'directionWeight',g.directionWeight, ...
                'curveAllowanceM',g.curveAllowance,'detourMs',g.detourMs,'detourWeight',g.detourWeight, ...
                'detourGuide',g.detourGuide,'detourTangent',g.detourTangent,'desiredTracking',g.desiredTracking, ...
                'blockingObstacle',g.blockerName,'blockingComponent',g.blockerComponent, ...
                'stallStart',g.stallStart,'stallDwellSeconds',obj.st.stallCount*H,'stallLatched',obj.st.stallLatched);
            if strcmp(cha,'f')
                out.cbfTraj.governorRate=wp.rateState(6);out.cbfTraj.governorCommand=wp.heldRateCommand;
                out.cbfTraj.governorError=wp.lastPositionError;out.cbfTraj.virtualTime=wp.virtualTime;
            end
            out.cbfTraj.applicationSyncMs=applicationSyncMs;
            out.cbfTraj.trajectoryOnlyMs=trajectoryOnlyMs; % excludes packet and waypoint governor
            out.cbfTraj.elapsedMs=1000*toc(total);
        end
    end
end

function g=emptyGuide(allowed)
g=struct('reason','NOMINAL_FAST_PATH','blocked',NaN,'allowed',allowed, ...
    'directionWeight',NaN,'curveAllowance',NaN,'geometryMs',0,'detourMs',0, ...
    'detourWeight',0,'detourGuide',zeros(3,1),'detourTangent',zeros(3,1), ...
    'desiredTracking',nan(3,1),'blockerName','','blockerComponent',NaN,'stallStart',false);
end
