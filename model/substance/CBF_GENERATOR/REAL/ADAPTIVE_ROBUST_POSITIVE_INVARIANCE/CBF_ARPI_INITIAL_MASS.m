function [I,info]=CBF_ARPI_INITIAL_MASS(cfg,rate,t,e)
% Initial mass evidence, separate from RPI flight certification.
% Caller certifies measurement error, model and time stamps. Never infer a
% deterministic bound from EKF covariance. No true mass or bank cell prior.
assert(isscalar(rate)&&isfinite(rate)&&rate>=0&&isscalar(t)&&isfinite(t),'CBF:RpiMassEvidence','Invalid rate/time');
assert(isstruct(e)&&isscalar(e)&&all(isfield(e,{'kind','time'}))&&isscalar(e.time)&&isfinite(e.time)&&e.time<=t,'CBF:RpiMassEvidence','Missing or future evidence');
[P,~,~]=CBF_ARPI_MASS_PHYSICAL_LIMIT(cfg.m,cfg.g,cfg.hi(1),cfg.DU(1));
% P is a declared operating domain: true mass must be inside P independently.
switch char(e.kind)
 case 'bounded_mass'
  assert(all(isfield(e,{'estimate','errorBound'}))&&isscalar(e.estimate)&&isscalar(e.errorBound)&&all(isfinite([e.estimate,e.errorBound]))&&e.errorBound>=0,'CBF:RpiMassEvidence','Explicit deterministic mass error bound required');
  J=e.estimate+[-e.errorBound;e.errorBound];
 case 'force_window'
  assert(all(isfield(e,{'dv','velocityError','Blo','Bhi'}))&&isscalar(e.dv)&&isscalar(e.velocityError)&&isfinite(e.dv)&&isfinite(e.velocityError)&&e.velocityError>=0,'CBF:RpiMassEvidence','Explicit endpoint velocity error bound required');
  % Blo/Bhi independently certified integrated vertical force factor (N*s)
  % during consecutive completed holds of cfg.H ending at e.time.
  [J,st]=CBF_ARPI_ADAPTIVE_MASS_WINDOW(P,P,rate,cfg.H,cfg.m,cfg.g,e.dv,2*e.velocityError,e.Blo,e.Bhi);
  assert(st==1,'CBF:RpiMassEvidence','Inconsistent or invalid force window');
 otherwise
  error('CBF:RpiMassEvidence','Unknown evidence kind');
end
% The declared physical domain is not inferred from a mass estimate.
% Do not silently clip a stale/overlarge direct measurement to a bank cell.
I=J+rate*(t-e.time)*[-1;1];
assert(all(isfinite(I))&&I(1)<=I(2),'CBF:RpiMassEvidence','Invalid mass evidence interval.');
% Nonnegative physical payload is known independently of the measurement.
% Intersect only with the physical prior, never with a candidate tube.
I=[max(P(1),I(1));min(P(2),I(2))];
assert(I(1)<=I(2),'CBF:RpiMassEvidence','Mass evidence contradicts declared physical domain');
info=struct('kind',char(e.kind),'evidenceTime',e.time,'admissionTime',t,'interval',I,'width',diff(I),'physicalDomain',P,'rate',rate,'flightCertified',false);
end
