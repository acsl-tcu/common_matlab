function mov = DRAW_SUSPENDED_LOAD_OBSTACLES(logger,varargin)
% 牽引機体・索・吊荷の既存描画に、ログに保存された障害物を追加する。
% この関数はMATLAB検索パス上の任意のフォルダに配置できる。
mov = DRAW_SUSPENDED_LOAD(logger,varargin{:});
if isfield(logger.Data,'Obstacles')
    mode = 'both';
    if isfield(logger.Data,'ObstacleDrawMode')
        mode = logger.Data.ObstacleDrawMode;
    end
    OBSTACLE_DRAW(mov.ax,logger.Data.Obstacles,mode);
end
end
