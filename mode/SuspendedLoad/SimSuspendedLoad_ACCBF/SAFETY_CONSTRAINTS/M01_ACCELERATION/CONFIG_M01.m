function c=CONFIG_M01()
% 方式別設定。角度制約は個別に切替可能。
c.Obstacle.Enable=true;
c.Obstacle.Gamma=2;
c.BodyAngle.Enable=true;
c.BodyAngle.MaxDeg=30;
c.CableAngle.Enable=true;
c.CableAngle.MaxDeg=40;
c.BodyAngle.Gamma=2;
c.CableAngle.Gamma=2;
c.UseMex=true;
% 制約介入・違反・QP失敗時の表示（制御には影響しない）
c.Diagnostics.Enable=true;
c.Diagnostics.Tolerance=1e-6;
% 全制約行の詳細表示（falseで従来の集約表示）
c.Diagnostics.Detail=true;
end
