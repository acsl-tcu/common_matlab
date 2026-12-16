function [hold,next,lpn,lvn]=CBF_REAL_JOINT_SD_SCHEDULE_KERNEL_SOURCE(pairs,lp,lv,ah,cap,H,proofCap,proofA)
%#codegen
% Same formulas as the independent scalar gate. Numeric arrays only.
hold=scheduleHold(pairs,lp-cap,lv,ah,H);
lpn=lp+H*lv+.5*H^2*ah;lvn=lv+H*ah;
next=scheduleReserve(pairs,lpn-proofCap,lvn,proofA);
end
function B=scheduleReserve(pairs,h,v,a)
% For each pair: near plane until the tail polynomial is safe forever.
% All quantities are lower bounds and use the same fixed certificate.
B=-Inf(size(pairs,1),1);
for k=1:size(pairs,1)
 t=pairs(k,1);n=pairs(k,2);b=brake(h(t),v(t),a(t));
 if t==n||b>=0,B(k)=b;continue;end
 te=permanentEntry(h(t),v(t),a(t));
 if isfinite(te),B(k)=quadraticMin(h(n),v(n),a(n),te);end
end
end
function B=scheduleHold(pairs,h,v,a,H)
% Sufficient union hold bound: full near, full tail, or certified switch
% to a tail polynomial which is nonnegative after its permanent entry.
B=zeros(size(pairs,1),1);
for k=1:size(pairs,1)
 t=pairs(k,1);n=pairs(k,2);bt=quadraticMin(h(t),v(t),a(t),H);
 if t==n,B(k)=bt;continue;end
 bn=quadraticMin(h(n),v(n),a(n),H);B(k)=max(bt,bn);
 te=permanentEntry(h(t),v(t),a(t));
 if isfinite(te)&&te<=H
  B(k)=max(B(k),min(0,quadraticMin(h(n),v(n),a(n),te)));
 end
end
end
function t=permanentEntry(h,v,a)
% Smallest time after which h+v*t+a*t^2/2 is nonnegative forever.
if brake(h,v,a)>=0,t=0;return;end
t=Inf;
if a>0
 d=v^2-2*a*h;if d<0,return;end
 if v>=0,t=-2*h/(v+sqrt(d));else,t=(-v+sqrt(d))/a;end
 t=max(0,t);
elseif a==0&&v>0,t=max(0,-h/v);
end
end
function B=brake(h,v,a)
B=h;ii=a>0;B(ii)=h(ii)-min(0,v(ii)).^2./(2*a(ii));B(a<0|(a==0&v<0))=-Inf;
end
function h=quadraticMin(h0,v,a,H)
h=min(h0,h0+H*v+.5*H^2*a);ii=a>0;t=min(H,max(0,-v(ii)./a(ii)));h(ii)=min(h(ii),h0(ii)+v(ii).*t+.5*a(ii).*t.^2);
end
