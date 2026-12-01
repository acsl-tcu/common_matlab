function CBF_REAL_SIM_INPUT_ADAPTER(agent,application)
% Instance-only adapter for the original MODEL_CLASS continuous SIM plant.
% Only registered lifecycle methods install it. No file/class/RHS replacement.
% The original solver and projection are used once; endpoint confirmation is
% deferred until the next reference/HLC call, after MODEL_CLASS.do returned.
plant=agent.plant;
assert(isa(agent,'DRONE')&&strcmp(class(plant),'MODEL_CLASS')&& ...
    ~contains(plant.time_scale,'discrete')&&isa(application,'function_handle'), ...
    'CBFReal:SimOnly','This lifecycle requires the original continuous MODEL_CLASS simulation plant.');
solver=plant.solver;projection=plant.projection;
assert(isa(solver,'function_handle')&&isa(projection,'function_handle')&& ...
    isa(plant.method,'function_handle'),'CBFReal:ModelInterface');
assert(~contains(func2str(solver),'CBF_REAL_SIM_INPUT_ADAPTER')&& ...
    ~contains(func2str(solver),'CBF_REAL_PAPER_INPUT_ADAPTER')&& ...
    ~contains(func2str(solver),'solveInterval')&& ...
    ~contains(func2str(projection),'projectEndpoint'), ...
    'CBFReal:AdapterAlreadyInstalled','Use a fresh original plant instance for each flight.');
% Retain the original handles, including any solver options passed by MODEL_CLASS.
plant.solver=@solveInterval;
plant.projection=@projectEndpoint;
    function [t,x]=solveInterval(ode,span,x0,varargin)
        assert(isequal(agent.plant,plant)&&numel(span)==2&&span(2)>span(1), ...
            'CBFReal:SolverSpan');
        H=span(2)-span(1);phase=char(agent.cha);u=agent.controller.result.input;
        evaluator=application('begin',phase,H,u);
        if ~isempty(evaluator)
            t0=span(1);
            ode=@(t,x)plant.method(x,evaluator(t-t0,x),plant.param);
        end
        [t,x]=solver(ode,span,x0,varargin{:});
        assert(~isempty(t)&&abs(t(end)-span(2))<=1e-10&& ...
            ~isempty(x)&&size(x,1)==numel(t)&&size(x,2)==numel(x0)&& ...
            isreal(x(end,:))&&all(isfinite(x(end,:))), ...
            'Model:IncompleteInputInterval','Original solver did not complete the input interval.');
        application('integrated',phase,H,u,x(end,:).');
    end
    function y=projectEndpoint(x)
        % Preserve the original projection, including exceptions. Do not commit
        % here: MODEL_CLASS has not written the projected state yet.
        y=projection(x);
        application('projected',char(agent.cha),plant.dt,agent.controller.result.input,x,y);
    end
end
