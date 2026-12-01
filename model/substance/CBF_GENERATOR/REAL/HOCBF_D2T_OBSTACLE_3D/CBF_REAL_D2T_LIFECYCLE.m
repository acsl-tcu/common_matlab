function varargout=CBF_REAL_D2T_LIFECYCLE(action,varargin)
% Method-owned lifecycle for quadratic thrust. No HLC/plant model equations.
switch char(action)
case 'prepare', [varargout{1:3}]=prepare(varargin{:});
case 'fallback', [varargout{1:2}]=fallback(varargin{:});
case 'profile', [varargout{1:2}]=profile(varargin{:});
case 'evaluator'
    p=varargin{2};
    if strcmp(p.kind,'ZOH'),varargout={[]};
    else
        C=p.coeff; % ascending SI-time coefficients; no repeated validation in RHS
        varargout={@(s,x) [C(1,1)+C(1,2)*s+C(1,3)*s.^2;C(2:4,1)]};
    end
case 'commit', [varargout{1:3}]=commit(varargin{:});
otherwise,error('CBFReal:LifecycleAction','Unknown lifecycle action');
end
end
function [cfg,res,bypass]=prepare(cfg,res,tmp,x,xd,phase,lastU)
bypass=false;
        % PAPER ID3 is activated only for the flight ('f') phase.
        % During takeoff/landing keep original HLC + physical box exactly:
        % obstacle CBF is not called and there is no fictitious thrust rate.
        if ~strcmp(char(phase),'f')
            loBase=[0;-1;-1;-1]; hiBase=[20;1;1;1];
            applied=min(max(double(tmp(:)),loBase),hiBase);
            cfg.paperThrustState=struct( ...
                'initialized',false,'T',NaN,'q',NaN);
            res.cbf=struct('cbfId',cfg.cbfId,'success',true, ...
                'status','PAPER_BYPASS_NON_FLIGHT', ...
                'nominal',double(tmp(:)),'nominalRaw',double(tmp(:)), ...
                'input',applied,'modified',any(applied~=tmp(:)), ...
                'nominalFeasible',all(tmp(:)>=loBase & tmp(:)<=hiBase), ...
                'observedParts',0,'elapsedMs',0,'maxViolation',0, ...
                'stageValues',[],'barrierResiduals',[], ...
                'paperHold',[],'paperStateCommitted',false, ...
                'sampledDataObstacleCertified',false);
            res.input=applied;
            res.xd=xd;
            res.x=x;
            bypass=true;
            return;
        end
        % At first flight cycle, seed T from the actual previously applied
        % held thrust (last takeoff sample). q=0 is an explicit hybrid
        % initialization; we never fabricate q from the current HLC raw T.
        if ~cfg.paperThrustState.initialized
            if ~isnumeric(lastU) || numel(lastU)~=4 || any(~isfinite(lastU(:)))
                error('CBFPaper:MissingTakeoffHandoff', ...
                    'Cannot initialize paper thrust: last applied HLC input missing.');
            end
            lastThrust=double(lastU(1));
            if lastThrust<0 || lastThrust>20
                error('CBFPaper:InvalidTakeoffHandoff', ...
                    'Last applied HLC thrust outside [0,20] N.');
            end
            cfg.paperThrustState=struct( ...
                'initialized',true,'T',lastThrust,'q',0);
        end
end
function [candidate,info]=fallback(cfg,candidate,info,tmp,dt,cbfOut)
            % Unlike physical-thrust ZOH, paper-style ID3 MUST carry a
            % coherent [T,q] and ddot(T)-hold through an unsuccessful QP.
            % The local actuator-only backup uses the same scalar bounds
            % and viability functions as the paper ID3 scheme. No CBF
            % constraint is claimed satisfied by this continuation.
            [candidate,fb] = cfg.executeFcn( ...
                'fallback',cfg,tmp,dt);
            info.paperHold = fb.paperHold;
            info.paperNu = fb.paperNu;
            info.paperThrust0 = fb.paperThrust0;
            info.paperRate0 = fb.paperRate0;
            info.paperThrustEnd = fb.paperThrustEnd;
            info.paperRateEnd = fb.paperRateEnd;
            info.paperStateCommitted = false;
            info.paperActuatorFallbackStatus = fb.status;
            info.paperActuatorFallbackRateReset = fb.rateReset;
            info.paperActuatorFallbackRateResetReason = fb.rateResetReason;
            info.paperUncertifiedFailureStatus = cbfOut.info.status;
            info.input = candidate;
            info.modified = any(abs(candidate(:)-tmp(:))>1e-9);
end
function [p,info]=profile(cfg,info,u,phase)
info.paperStateCommitted=false;
if ~strcmp(phase,'f')
    p=CBF_REAL_INPUT_PROFILE('zoh',u,cfg.dt);return
end
assert(isfield(info,'paperHold')&&isstruct(info.paperHold)&&info.paperHold.active, ...
    'CBFPaper:MissingHold','No valid quadratic thrust hold.');
h=info.paperHold;H=cfg.dt;
assert(all(isfinite([h.T0,h.q0,h.nu,h.Tend,h.qEnd,h.dt]))&&abs(h.dt-H)<=1e-10&& ...
    abs(h.T0-u(1))<=1e-9&&abs(h.Tend-(h.T0+H*h.q0+.5*H^2*h.nu))<=1e-8&& ...
    abs(h.qEnd-(h.q0+H*h.nu))<=1e-8,'CBFPaper:InvalidHold','Inconsistent quadratic hold.');
% The legacy actuator fallback may explicitly reset rate; retain that research
% behavior and its uncertified flags rather than concealing a discontinuity.
p=CBF_REAL_INPUT_PROFILE('polynomial',[h.T0,h.q0,.5*h.nu;u(2:4),zeros(3,2)],H);
[lo,hi]=CBF_REAL_INPUT_PROFILE('bounds',p);
assert(all(lo>=[cfg.paperThrustBounds(1);cfg.paperTorqueBounds(:,1)]-1e-8)&& ...
    all(hi<=[cfg.paperThrustBounds(2);cfg.paperTorqueBounds(:,2)]+1e-8), ...
    'CBFPaper:IntervalInputBounds','Physical input leaves the actuator box within the interval.');
end
function [cfg,info,lastU]=commit(cfg,info,p,phase,~)
lastU=CBF_REAL_INPUT_PROFILE('eval',p,p.dt);
if strcmp(phase,'f')
    h=info.paperHold; % validated before plant advancement
    cfg.paperThrustState=struct('initialized',true,'T',h.Tend,'q',h.qEnd);
    info.paperStateCommitted=true;
else
    cfg.paperThrustState=struct('initialized',false,'T',NaN,'q',NaN);
    info.paperStateCommitted=false;
end
end
