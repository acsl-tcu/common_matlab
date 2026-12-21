function Controller = Controller_HL_Suspended_Load(dt,agent)
%% controller class demo (1) : construct
% controller property をController classのインスタンス配列として定義
    % 線形化後のシステムの係数行列
        A2 = diag(1,1);
        B2 = [0;1];
        A6 = diag([1,1,1,1,1],1);
        B6 = [0;0;0;0;0;1];
        Controller.P=agent.parameter.get();
    % simとexpでゲインを変える
    if class(agent.plant)~="DRONE_EXP_MODEL"
        % sim用これでないと上手く飛ばない
        % 仮想状態の並び順番は微分階数が小さいものから([h,dh,ddh,...]')
        Controller.F1 = lqrd(A2,B2,diag([150,10]),0.01,dt);                        % z方向サブシステム, h1^(i) i = 0~1
        Controller.F2 = lqrd(A6,B6,diag([100,150,100,10,1,0.1]),0.001,dt);   % x方向サブシステム, h2^(i) i = 0~5 
        Controller.F3 = lqrd(A6,B6,diag([100,150,100,10,1,0.1]),0.001,dt);   % y方向サブシステム, h3^(i) i = 0~5
        % Controller.F2 = lqrd(A6,B6,diag([750000,500000,50000,10,10,10]),0.00001,dt);   % x方向サブシステム, h2^(i) i = 0~5 
        % Controller.F3 = lqrd(A6,B6,diag([750000,500000,50000,10,10,10]),0.00001,dt);   % y方向サブシステム, h3^(i) i = 0~5
        Controller.F4 = lqrd(A2,B2,diag([10,1]),0.01,dt);                        % yaw方向サブシステム, h4^(i) i = 0~1
    else
        % exp用
        % Controller.F1 = lqrd([0 1;0 0],[0;1],diag([100,1]),[1],dt);             %位置z、速度z
        % Controller.F2 = lqrd(A6,B6,diag([100,100,10,0.1,0.001,0.001]),1,dt);%より制御周期速くなると0.008とかが良くなると思う．
        % Controller.F3 = lqrd(A6,B6,diag([100,100,10,0.1,0.001,0.001]),1,dt);
        % Controller.F4 = lqrd([0 1;0 0],[0;1],diag([10,1]),[1],dt);                %yawの位置、速度、100,1,1
        % Controller.F1 = lqrd([0 1;0 0],[0;1],diag([100,10]),[1],dt);             %位置z、速度z
        % Controller.F2 = lqrd(A6,B6,diag([150000,300000,20000,1,0.001,0.001]),0.08,dt);%より制御周期速くなると0.008とかが良くなると思う．
        % Controller.F3 = lqrd(A6,B6,diag([150000,300000,20000,1,0.001,0.001]),0.08,dt);
        % Controller.F4 = lqrd([0 1;0 0],[0;1],diag([10,1]),[1],dt);                %yawの位置、速度、100,1,1
        % %去年のゲイン

        % % 2026/01/19 田中チューニング %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        % Controller.F1 = lqrd([0 1;0 0],[0;1],diag([100,1]),1,dt);             %位置z、速度z
        % % Controller.F2 = lqrd(A6,B6,diag([150000,350000,10000,1,0.001,0.001]),0.08,dt);%より制御周期速くなると0.008とかが良くなると思う．
        % % Controller.F3 = lqrd(A6,B6,diag([150000,350000,10000,1,0.001,0.001]),0.08,dt);
        % Controller.F2 = lqrd(A6,B6,diag([15000,550,150,15,1,0.1]),0.001,dt);%より制御周期速くなると0.008とかが良くなると思う．
        % Controller.F3 = lqrd(A6,B6,diag([15000,550,150,15,1,0.1]),0.001,dt);
        % Controller.F4 = lqrd([0 1;0 0],[0;1],diag([10,1]),1,dt);
        % %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

        % 2026/04/15 Yamato 田中チューニング %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        % Controller.F1 = lqrd([0 1;0 0],[0;1],diag([100,1]),1,dt);             %位置z、速度z
        % Controller.F2 = lqrd(A6,B6,diag([1500,1000,500,100,1,0.1]),0.001,dt);%より制御周期速くなると0.008とかが良くなると思う．
        % Controller.F3 = lqrd(A6,B6,diag([1500,1000,500,100,1,0.1]),0.001,dt);
        % Controller.F4 = lqrd([0 1;0 0],[0;1],diag([10,1]),1,dt);
        % project_drone2 で円旋回に使っているゲイン (config/controller/hlc_sl_rc.yaml) %%%%%%%%
        % lqrd ではなく，離散化した系に対する dlqr で求める
        sys2 = c2d(ss(A2,B2,eye(2),0),dt);
        sys6 = c2d(ss(A6,B6,eye(6),0),dt);
        Controller.F1 = dlqr(sys2.A,sys2.B,diag([100,10]),1);                      % 位置z、速度z
        Controller.F2 = dlqr(sys6.A,sys6.B,diag([40000,50000,5000,500,50,1]),0.001); % x方向
        Controller.F3 = Controller.F2;                                             % y方向
        Controller.F4 = dlqr(sys2.A,sys2.B,diag([100,10]),0.1);                    % yaw
        Controller.Ki_xy = 0.1; % 荷物xy位置の積分ゲイン [1/s]．0で無効
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

 %        %↓ゲイン調整・確認用
 %        At = A6;
 %        Bt = B6;
 %        f2 = lqr(At,Bt,diag([150000,250000,10000,1,0.001,0.001]),0.08);         %質量推定用
 %        pc = eig(At-Bt*f2);
 %        tt = 0.025;
 %        pd = exp(pc*tt);
 %        sysc = ss(At,Bt,eye(6),0);
 %        sysd = c2d(sysc,tt);
 %        [Ad,Bd, ~,~] = ssdata(sysd);
 %        Controller.F2 = place(Ad,Bd,pd);
 %        Controller.F3 = Controller.F2;
 %        %↑ゲイン調整・確認用
 
    end
    
    Controller.dt = dt;
    eig(diag([1,1,1,1,1],1)-[0;0;0;0;0;1]*Controller.F2)

end
