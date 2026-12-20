function report=CBF_ARPI_LOCAL_PREFLIGHT()
% Deterministic SIM qualification of local algebra (no real route or plant).
q=struct('dt',.25,'eps',.03,'renewMargin',.01,'valid',true,'interval',[.1;.3], ...
 'physical',[0;.5],'rate',.004,'H',.025,'N',10);
B=struct('Q',{{q}},'W',.02,'H',.025,'rate',.004,'physical',[0;.5],'band',[.12;.28],'localTransfer',true);
assert(CBF_ARPI_LOCAL_COVER(B,.16,.18,.01,100),'CBFARPI:LocalPreflight','Valid interval coverage rejected');
assert(~CBF_ARPI_LOCAL_COVER(B,.16,.18,.03,100),'CBFARPI:LocalPreflight','Invalid width accepted');
assert(~CBF_ARPI_LOCAL_COVER(B,.16,.18,.01,1000),'CBFARPI:LocalPreflight','Insufficient horizon accepted');
I=[.16;.18];n=CBF_ARPI_FLIGHT_HORIZON(B,I);
assert(n>=100&&n*B.H*B.rate<=min(I(1)-B.band(1),B.band(2)-I(2)),'CBFARPI:LocalPreflight','Invalid horizon');
B0=B;B0.localTransfer=false;assert(n>=CBF_ARPI_FLIGHT_HORIZON(B0,I));
M=eye(16);b=.2*ones(16,1);block=max(abs(M),[],1).';x=.1*ones(16,1);
[pass,margin]=CBF_ARPI_LOCAL_GATE(M,b,block,max(b),x,256);
assert(pass&&margin>=1e-7&&margin<=1-max(abs(M*x)+b));
x(1)=.9;[pass,~]=CBF_ARPI_LOCAL_GATE(M,b,block,max(b),x,256);assert(~pass);
report=struct('passed',true,'horizon',n,'checks',7);
fprintf('[ARPI Local Preflight] algebra checks passed. Actual closed loop still required.\n');
end
