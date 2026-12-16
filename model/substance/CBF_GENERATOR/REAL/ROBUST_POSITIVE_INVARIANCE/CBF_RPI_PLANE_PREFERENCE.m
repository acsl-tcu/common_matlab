function [des,guideRow]=CBF_RPI_PLANE_PREFERENCE(p,v,a,V,N,b,Y,D)
%#codegen
% Causal preference only. The original reference witness and gate remain
% mandatory; neither this lookahead nor its tangent is a safety certificate.
ref=Y(1:3);vel=Y(5:7);acc=Y(9:11);
target=vel+.45*(ref-p);
% Screen the current time-tagged target and short local extrapolation,
% using only the already-admitted observed separating rows.
look=ref+2*vel;
row=0;worst=Inf;
for j=1:size(N,1)
    n=N(j,:);
    gap=min(n*V-b(j));
    if gap<.35 && min(n*ref,n*look)<b(j) && n*target<0 && gap<worst
        row=j;worst=gap;
    end
end
guideRow=row;
if row>0
    n=N(row,:)';
    % Tangent of current limiting plane. Preserve useful target tangent,
    % otherwise choose a deterministic horizontal direction with velocity tie.
    tg=target-n*(n'*target); nt=norm(tg);
    if nt<.08
        tg=cross([0;0;1],n);
        if norm(tg)<1e-8,tg=cross([1;0;0],n);end
        if tg'*v<0,tg=-tg;end
        tg=.35*tg/norm(tg);
    else
        tg=tg*min(1,.35/nt);
    end
    % A small outward component frees space for subsequent plane reselection.
    target=tg+.08*n;
end
% Same preference caps and jerk cap as verified legacy STEP; all actual
% admissibility constraints remain in REFERENCE, region, and GATE.
target(1:2)=target(1:2)*min(1,.85/max(norm(target(1:2)),1e-15));
target(3)=min(.28,max(-.28,target(3)));
des=acc+.7*(target-v);des(3)=min(D.AZ,max(-D.AZ,des(3)));
des=des*min(1,D.Amax/max(norm(des),1e-15));
delta=des-a;des=a+delta*min(1,D.Jmax*D.H/max(norm(delta),1e-15));
end
