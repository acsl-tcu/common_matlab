function TEST_MODEL_ALL(parameter)
% mainGUIで既存パスを設定後に実行。結果はこのフォルダのZIPのみ。
% 引数省略時は現行Simのplant設定を再現する。変更時は実パラメータを渡す。
if nargin==0
    obj=DRONE_PARAM_SUSPENDED_LOAD("DIATONE");
    obj.set("loadmass",0.14); obj.set("cableL",2.0);
    parameter=obj.get;
end
p=parameter(:).'; assert(numel(p)==21 && all(isfinite(p)) && all(p([1 9 20 21])>0));
H=.025; rng(123); N=200; err=zeros(N,4); tension=zeros(N,1); timing=zeros(N,3);
for k=1:N
    e=.35*randn(3,1); q=[.3*randn(2,1);-1]; q=q/norm(q); w=.5*randn(3,1); w=w-q*(q'*w);
    x=[randn(3,1);randn(3,1);q;w];
    Rz=[cos(e(3)) -sin(e(3)) 0;sin(e(3)) cos(e(3)) 0;0 0 1]; Ry=[cos(e(2)) 0 sin(e(2));0 1 0;-sin(e(2)) 0 cos(e(2))]; Rx=[1 0 0;0 cos(e(1)) -sin(e(1));0 sin(e(1)) cos(e(1))];
    f=(p(1)+p(20))*p(9)*(.8+.4*rand); F=f*Rz*Ry*Rx*[0;0;1]; u=[f;.1*randn(3,1)];
    z=[x(1:3);e;x(4:6);.2*randn(3,1);x(1:3)+p(21)*q;x(4:6)+p(21)*w;q;cross(q,w)];
    t=tic; [~,y0]=PM_FULL(z,u,p); timing(k,1)=toc(t);
    t=tic; [d2,y2]=PM_DYNAMICS(2,x,F,p); timing(k,2)=toc(t);
    t=tic; [d1,y1]=PM_DYNAMICS(1,x,y2.aQ,p); timing(k,3)=toc(t);
    err(k,:)=[norm(y0.aQ-y2.aQ),norm(y0.aL-y2.aL),norm(d1-d2),norm(y1.F-F)]; tension(k)=y2.Tension;
end
% 時系列比較: 姿勢一定、推力一定、初期索振動あり。
q=[.2;0;-1]; q=q/norm(q); w=[0;.2;0]; x=[0;0;4;zeros(3,1);q;w]; e=[.1;-.15;0]; f=(p(1)+p(20))*p(9); F=f*[sin(e(2))*cos(e(1));-sin(e(1));cos(e(2))*cos(e(1))]; u=[f;0;0;0];
z=[x(1:3);e;x(4:6);zeros(3,1);x(1:3)+p(21)*q;x(4:6)+p(21)*w;q;cross(q,w)]; a=x; b=x; time=0:H:1; history=zeros(numel(time),10);
for k=1:numel(time)
    [~,y0]=PM_FULL(z,u,p); [~,y2]=PM_DYNAMICS(2,b,F,p); [~,y1]=PM_DYNAMICS(1,a,y2.aQ,p);
    history(k,:)=[time(k),y0.pL',y1.pL',y2.pL'];
    if k<numel(time)
        z=PM_RK4(@(s) PM_FULL(s,u,p),z,H);
        b=PM_RK4(@(s) PM_DYNAMICS(2,s,F,p),b,H);
        a=PM_RK4(@(s) equivalent(s,F,p),a,H);
    end
end
% ZIPに直接テキストを書き込む。中間ファイル・フォルダは生成しない。
lines={sprintf('parameter=%s',mat2str(p,16)),sprintf('max_errors=%s',mat2str(max(err),16)),sprintf('min_tension=%g',min(tension)),sprintf('median_seconds=%s',mat2str(median(timing),10)),sprintf('max_seconds=%s',mat2str(max(timing),10))};
folder=fileparts(mfilename('fullpath')); target=fullfile(folder,['MODEL_RESULT_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.zip']);
stream=java.util.zip.ZipOutputStream(java.io.FileOutputStream(target)); guard=onCleanup(@() stream.close());
put(stream,'summary.txt',strjoin(lines,newline));
put(stream,'instant.csv',['aQ_error,aL_error,equivalence_error,force_error,tension,full_s,force_s,accel_s' newline sprintf('%.16g,%.16g,%.16g,%.16g,%.16g,%.16g,%.16g,%.16g\n',[err tension timing].')]);
put(stream,'trajectory.csv',['t,full_x,full_y,full_z,M01_x,M01_y,M01_z,M02_x,M02_y,M02_z' newline sprintf('%.16g,%.16g,%.16g,%.16g,%.16g,%.16g,%.16g,%.16g,%.16g,%.16g\n',history.')]);
clear guard; disp(target); disp(lines');
end
function dx=equivalent(x,F,p)
[~,y]=PM_DYNAMICS(2,x,F,p); dx=PM_DYNAMICS(1,x,y.aQ,p);
end
function put(stream,name,s)
stream.putNextEntry(java.util.zip.ZipEntry(name)); bytes=typecast(unicode2native(s,'UTF-8'),'int8'); stream.write(bytes,0,numel(bytes)); stream.closeEntry();
end
