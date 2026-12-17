function CBF_ARPI_INSTALL_SIM_MASS_PROFILE(agent,settings,amp,period)
% Mode 9 SIM ONLY: continuous parameter variation in the ORIGINAL RHS.
% No extra momentum/impact model. Controller/EKF receive no profile values.
% Installed before the existing application adapter; ZOH input preserved.
plant=agent.plant;solver=plant.solver;par=plant.param;m0=par(20);Hrate=settings.massRate;range=settings.massOperatingRange;
assert(settings.trueMassVariable&&isa(plant,'MODEL_CLASS')&&strcmp(func2str(plant.method),'with_load_model_euler_for_HL')&&numel(par)==21&&isa(solver,'function_handle'),'CBFARPI:SimMassModel','Unsupported variable mass simulation plant.');
validateattributes(amp,{'numeric'},{'scalar','real','finite','positive'});validateattributes(period,{'numeric'},{'scalar','real','finite','positive'});
w=2*pi/period;
assert(m0-amp>=range(1)&&m0+amp<=range(2)&&amp*w<=Hrate,'CBFARPI:SimMassProfile','Simulation mass amplitude/period exceed the declared physical range or rate.');
assert(~contains(func2str(solver),'solveMassInterval'),'CBFARPI:SimMassProfile','Use a fresh plant instance.');
elapsed=0;plant.solver=@solveMassInterval;
 function [t,x]=solveMassInterval(ode,span,x0,varargin)
  % ZOH is already checked by the outer application adapter. The original
  % RHS is evaluated with m(t) at each solver stage, not merely at samples.
  if ~strcmp(char(agent.cha),'f')
   [t,x]=solver(ode,span,x0,varargin{:});return;
  end
  start=elapsed;dt=span(2)-span(1);u=agent.controller.result.input;param=plant.param;
  assert(dt>0&&numel(u)==4&&all(isfinite(u(:)))&&abs(param(20)-(m0+amp*sin(w*start)))<=1e-10,'CBFARPI:SimMassProfile','Mass profile modified externally or invalid held input.');
  [t,x]=solver(@rhs,span,x0,varargin{:});
  assert(~isempty(t)&&abs(t(end)-span(2))<=1e-10&&all(isfinite(x(end,:))),'CBFARPI:SimMassProfile','Incomplete variable mass integration.');
  elapsed=start+dt;param(20)=m0+amp*sin(w*elapsed);plant.param=param;
  function dx=rhs(ti,xi)
   p=param;p(20)=m0+amp*sin(w*(start+ti-span(1)));dx=plant.method(xi,u,p);
  end
 end
end
