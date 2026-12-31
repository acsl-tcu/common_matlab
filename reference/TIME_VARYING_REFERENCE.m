classdef TIME_VARYING_REFERENCE < handle
    % 時間関数としてのリファレンスを生成するクラス
    % obj = TIME_VARYING_REFERENCE()
    properties
        param
        generator_name % 参照軌道の生成関数名
        func % 時間関数のハンドル
        ref % 参照構造体（pYaw/q/rotms など）
        self
        t=[];
        cha='s';
        dfunc
        result
    end

    methods
        function obj = TIME_VARYING_REFERENCE(self, args)
            % 【Input】ref_gen, param, order
            % ref_gen : reference function generator
            % param : parameter to generate the reference function
            % order : derivative order for rigid-body reference
            % args{4}: options struct (useYawFromPYaw, gravity, drag)
            % Body rates require order >= 3 (xd includes jerk).
            arguments
                self
                args
            end
            obj.self = self;
            obj.generator_name = string(args{1});
            gen_func_name = str2func(args{1});
            param_for_gen_func = args{2};
            obj.func = gen_func_name(param_for_gen_func{:});
            options = {};
            if length(args) > 3
                options = namedargs2cell(args{4});
            end
            if obj.generator_name == "gen_ref_random"
                % The numeric spline already supplies all 20 derivatives/values.
                obj.ref = struct('w', @(xd) body_rates_from_xd(xd, options{:}));
            elseif length(args) > 2
                obj.func = gen_ref_for_rigid_body(obj.func, args{3}, options{:});
            end
            if isstruct(obj.func) && isfield(obj.func, "pYaw")
                obj.ref = obj.func;
                obj.func = obj.ref.pYaw;
            end
            initialXd = obj.func(0);
            stateList = ["xd", "p", "q", "v"];
            numList = [numel(initialXd), 3, 3, 3];
            if ~isempty(obj.ref) && isfield(obj.ref, "w") && numel(initialXd) >= 15
                stateList = [stateList, "w"];
                numList = [numList, 3];
            end
            obj.result.state = STATE_CLASS(struct('state_list', stateList, 'num_list', numList));
            obj.result.state.set_state("xd",initialXd);
            if isprop(obj.self.estimator.result.state,"p"), obj.result.state.set_state("p",obj.self.estimator.result.state.get("p"));end
            if isprop(obj.self.estimator.result.state,"q"), obj.result.state.set_state("q",obj.self.estimator.result.state.get("q"));end
            if isprop(obj.self.estimator.result.state,"v"), obj.result.state.set_state("v",obj.self.estimator.result.state.get("v"));end
            if obj.generator_name == "gen_ref_random"
                [~, obj.result.state.q] = obj.ref.w(initialXd);
                obj.result.state.w = zeros(3,1);
            elseif isprop(obj.result.state, "w")
                obj.result.state.w = obj.ref.w(initialXd);
            end
            %syms t real
            %obj.dfunc = matlabFunction(diff(obj.func,t),"Vars",t);
        end
        function result = do(obj, varargin)  
           obj.cha = varargin{2};
           if obj.cha=='f'
               if isempty(obj.t)    %flightからreferenceの時間を開始
                obj.t=varargin{1}.t; % 目標重心位置（絶対座標）
               end
               t = varargin{1}.t-obj.t;
           else
               t =0;
           end
           obj.result.state.xd = obj.func(t); % 目標重心位置（絶対座標）
           obj.result.state.p = obj.result.state.xd(1:3);
           if length(obj.result.state.xd)>4
            obj.result.state.v = obj.result.state.xd(5:7);
           else
            obj.result.state.v = [0;0;0];
           end
           if obj.generator_name == "gen_ref_random"
               [w, obj.result.state.q] = obj.ref.w(obj.result.state.xd);
               if obj.cha ~= 'f'
                   w = zeros(3,1);
               end
               obj.result.state.w = w;
           elseif ~isempty(obj.ref) && isfield(obj.ref, "q")
               qd = obj.ref.q(t);
               obj.result.state.q(:, 1) = qd(1:3);
           else
               obj.result.state.q(3,1) = atan2(obj.result.state.v(2),obj.result.state.v(1));
           end
           if obj.generator_name ~= "gen_ref_random" && isprop(obj.result.state, "w")
               % Reuse the evaluated p/yaw derivatives; no second evaluation.
               obj.result.state.w = obj.ref.w(obj.result.state.xd);
           end
           result = obj.result;
        end
        function show(obj, logger)
            rp = logger.data(1,"p","r");
            plot3(rp(:,1), rp(:,2), rp(:,3));                     % xy平面の軌道を描く
            daspect([1 1 1]);
            hold on
            ep = logger.data(1,"p","e");
            plot3(ep(:,1), ep(:,2), ep(:,3));       % xy平面の軌道を描く
            legend(["reference", "estimate"]);
            title('reference and estimated trajectories');
            xlabel("x [m]");
            ylabel("y [m]");
            hold off
        end
    end
end
