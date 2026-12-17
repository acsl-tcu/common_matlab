function [A,idx]=CBF_ARPI_ADMIT_PREPARED(C,I,x,t,previous)
% Exactly the same highest-performance admitted group, tested in score order.
% The prior implementation performed FLIGHT_INIT twice for a winning group.
A=[];idx=0;p=x(8:10);v=x(11:13);a=zeros(3,1);
scores=cellfun(@(b)b.D.Amax*b.D.Jmax,C.banks);
[~,order]=sortrows([-scores(:),(1:numel(scores))'],[1 2]);
for kk=1:numel(order)
 k=order(kk);B=C.banks{k};
 if CBF_ARPI_FLIGHT_HORIZON(B,I)<C.minTicks||isempty(CBF_ARPI_FLIGHT_CELL(B,I)),continue;end
 D=B.D;D.center=mean(I);[z,~,valid]=CBF_ARPI_ERROR_STATE(x,p,v,a,D);
 if ~valid||max(abs(B.M*z)+B.ME)>1-1e-7,continue;end
 [candidate,ok]=CBF_ARPI_GUI_SESSION('tryinit',B,C.design,I,p,v,a,t,previous,true);
 if ok,A=candidate;idx=k;return;end
end
assert(~isempty(A),'CBFARPI:Admission','No generated tube admits the measured mass interval and current state.');
end
