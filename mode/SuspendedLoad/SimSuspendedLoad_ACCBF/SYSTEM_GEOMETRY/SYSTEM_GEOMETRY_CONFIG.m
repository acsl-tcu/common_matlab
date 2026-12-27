function c = SYSTEM_GEOMETRY_CONFIG()
% 半径 [m]：実機寸法に合わせて変更すること（初期値は仮設定）。
c.DroneRadius = 0.50;
c.LoadRadius = 0.50;
c.CableNumSpheres = 1; % 露出区間の分割数
c.Draw = true; % 水色の包含球を表示
end
