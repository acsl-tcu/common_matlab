function [out,ctx]=ROMCBF_SIM_SHADOW(agent,hlc,ctx)
% Simのreference後、controller前の検証専用。実際の目標値は書き換えない。
% 本体への有効化は実物理閉包と実MATLAB同等性を確認後に行う。
out=struct('status',int32(0),'reason','','refOut',[],'uCheck',[]);
try
 [t,x,hx,P,g,r,e]=ROMCBF_snapshot(agent,hlc,ctx.certificate,ctx.policy);
 [O,n,known,changed]=ROMCBF_obstacles(agent.sensor.result.cbfObservedWorld,ctx.known);
 % Shadowでは前回入力は実適用されていないので、毎回新規所属を検査する。
 % 確認できていない履歴を使って安全認証を継続してはならない。
 [s,rr,u,~,~,d]=ROMCBF_step_mex(int32(3),t,x,e,t(12:13),O,int32(n),P,g,hx,r, ...
    zeros(4,1),zeros(4,1),x,int32(0),zeros(4,24),int32(0),ctx.graph,int32(ctx.nCell),zeros(195,1));
 out.diag=d;out.observationChanged=changed;
 out.status=s;out.refOut=rr;out.uCheck=u;ctx.known=known;
catch ex
 out.reason=ex.message;ctx.ready=false;
end
end
