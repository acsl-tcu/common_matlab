classdef CBF_SIM_MODEL < MODEL_CLASS
    % Optional CBF simulation adapter. MODEL_CLASS and original RHS are unchanged.
    % Construct only the actual SIM plant with this class; EKF retains MODEL_CLASS.
    properties
        inputApplicationFcn = []
    end
    methods
        function obj = CBF_SIM_MODEL(self,args)
            obj@MODEL_CLASS(self,args);
        end
        function result = do(obj,varargin)
            application = obj.inputApplicationFcn;
            phase = char(varargin{2});
            if isempty(application) || any(strcmp(phase,{'q','s','a'}))
                result = do@MODEL_CLASS(obj,varargin{:});
                return
            end
            % Current lifecycle contract supports continuous simulation plants.
            % Refuse unsupported stateful discrete plants before applying anything.
            assert(~contains(obj.time_scale,'discrete'), ...
                'CBFReal:DiscretePlantContract','Stateful discrete plant needs an explicit application contract.');
            dt = varargin{1}.dt;
            u = obj.self.controller.result.input;
            evaluator = application('begin',phase,dt,u);
            baseSolver = obj.solver;
            assert(isa(baseSolver,'function_handle'),'CBFReal:SolverInterface');
            % MODEL_CLASS calls the solver with its original RHS and time span.
            % Scope the replacement to this one call; preserve options and solver.
            restore = onCleanup(@()obj.restoreSolver(baseSolver));
            obj.solver = @(ode,span,x0,varargin) ...
                obj.solveInterval(baseSolver,evaluator,ode,span,x0,varargin{:});
            result = do@MODEL_CLASS(obj,varargin{:});
            clear restore % restore even before commit; also on exceptions
            % Superclass has returned after projection/set_state/result assignment.
            application('commit',phase,dt,u,obj.state);
        end
    end
    methods (Access=private)
        function restoreSolver(obj,solver)
            obj.solver = solver;
        end
        function [t,x] = solveInterval(obj,solver,evaluator,ode,span,x0,varargin)
            assert(numel(span)==2 && span(2)>span(1),'CBFReal:SolverSpan');
            if ~isempty(evaluator)
                t0=span(1);
                % Only input evaluation changes; use the original plant method.
                ode=@(t,x) obj.method(x,evaluator(t-t0,x),obj.param);
            end
            [t,x]=solver(ode,span,x0,varargin{:});
            % Guard before superclass can project/update state. Solvers can
            % return a partial interval without throwing an exception.
            assert(~isempty(t)&&abs(t(end)-span(2))<=1e-10&& ...
                ~isempty(x)&&size(x,1)==numel(t)&&all(isfinite(x(end,:))), ...
                'Model:IncompleteInputInterval','Plant did not complete the input interval.');
        end
    end
end
