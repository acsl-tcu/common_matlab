classdef SYSTEM_GEOMETRY < handle
    % EKF・状態管理後の推定位置から回避用包含球を更新する。
    properties (SetAccess=private)
        self
        config
        result
    end
    methods
        function obj = SYSTEM_GEOMETRY(self,c)
            validateattributes(c.DroneRadius,{'numeric'},{'scalar','real','finite','positive'});
            validateattributes(c.LoadRadius,{'numeric'},{'scalar','real','finite','positive'});
            validateattributes(c.CableNumSpheres,{'numeric'},{'scalar','integer','positive','finite'});
            obj.self = self; obj.config = c;
            obj.result = struct('systemSpheres',[]);
        end
        function result = do(obj,varargin)
            x = obj.self.estimator.result.state;
            obj.result.systemSpheres = SYSTEM_GEOMETRY_SPHERES(x.p,x.pL,obj.config);
            result = obj.result;
        end
    end
end
