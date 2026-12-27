function c = OBSTACLE_SENSOR_CONFIG()
% 観測半径 [m]（仮設定、安全保証距離ではない）
c.Radius = 10;
% MEX が存在する場合に使用する
c.UseMex = true;
end
