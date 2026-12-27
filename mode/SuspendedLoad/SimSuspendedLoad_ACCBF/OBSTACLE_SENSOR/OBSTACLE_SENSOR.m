classdef OBSTACLE_SENSOR < handle
    % 静的包含球の近傍抽出。機体真位置を使用する。
    properties (SetAccess=private)
        self
        config
        spheres
        token = []
        result = struct('obstacleSphereIDs',zeros(0,1),'obstacleSensorTime',NaN)
    end
    methods
        function obj=OBSTACLE_SENSOR(self, obstacles, config)
            obj.self=self; obj.config=config; obj.spheres=obstacles.Spheres;
            validateattributes(config.Radius,{'double'},{'scalar','finite','nonnegative'});
            if config.UseMex && exist('OBSTACLE_SENSOR_MEX','file')==3
                obj.token=OBSTACLE_SENSOR_MEX('init',obj.spheres.Center,obj.spheres.Radius);
            end
        end
        function result=do(obj,time,varargin)
            p=double(obj.self.plant.state.p(:)); r=obj.config.Radius;
            if isempty(obj.token)
                d=obj.spheres.Center-p.';
                ids=find(sum(d.^2,2)<=(r+obj.spheres.Radius).^2);
            else
                ids=OBSTACLE_SENSOR_MEX('query',obj.token,p,r);
            end
            obj.result.obstacleSphereIDs=ids;
            obj.result.obstacleSensorTime=double(time.t);
            result=obj.result;
        end
        function delete(obj)
            if ~isempty(obj.token)
                OBSTACLE_SENSOR_MEX('free',obj.token);
            end
        end
    end
end
