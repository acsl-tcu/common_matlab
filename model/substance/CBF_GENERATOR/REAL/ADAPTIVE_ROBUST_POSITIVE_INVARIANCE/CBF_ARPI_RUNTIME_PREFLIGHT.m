function report=CBF_ARPI_RUNTIME_PREFLIGHT(folder)
% Actual MATLAB MEX tests, run before flight, no obstacle or route data.
assert(strcmpi(strrep(which('CBF_ARPI_RUNTIME_KERNEL_MEX'),'\','/'),strrep(fullfile(folder,['CBF_ARPI_RUNTIME_KERNEL_MEX.',mexext]),'\','/')),'CBFARPI:RuntimePath','Runtime MEX path shadow.');
rs=RandStream('mt19937ar','Seed',921);maxMass=0;maxState=0;accepted=0;rejected=0;
for k=1:200
 H=.01+.03*rand(rs);m=.5+rand(rs);g=9.81;P=[0;1.4];I=[.1;.8];rate=.01*rand(rs);N=1+mod(k,20);mass=.1+.7*rand(rs);B=H*(m+mass)*g*ones(N,1);dv=0;if mod(k,7)==0,dv=10;end
 [J,st]=CBF_ARPI_ADAPTIVE_MASS_WINDOW(I,P,rate,H,m,g,dv,.01,B*.999,B*1.001);
 [sm,Jm]=CBF_ARPI_RUNTIME_KERNEL_MEX(2,I,P,rate,H,m,g,dv,.01,B*.999,B*1.001);
 assert(st==sm,'CBFARPI:MassParity','Mass status mismatch.');if st==1,maxMass=max(maxMass,norm(J-Jm,inf));assert(norm(J-Jm,inf)<1e-12,'CBFARPI:MassParity','Mass interval mismatch.');end
 p=randn(rs,3,1);v=randn(rs,3,1);a=.1*randn(rs,3,1);q=[1;.03*randn(rs,3,1)];q=q/norm(q);c=[.03*randn(rs,2,1);-1];c=c/norm(c);X=[q;randn(rs,3,1);p+.01*randn(rs,3,1);v+.01*randn(rs,3,1);c;randn(rs,3,1)];K=randn(rs,4,16);
 D=struct('g',g,'m',m,'center',mass);[z,tr,valid]=CBF_ARPI_ERROR_STATE(X,p,v,a,D);[sn,pr]=CBF_ARPI_RUNTIME_KERNEL_MEX(3,X,p,v,a,g,m,mass,K);
 assert(valid&&sn==1,'CBFARPI:ChartParity','Unexpected chart rejection.');delta=norm(pr-[z;tr;tr+K*z],inf);maxState=max(maxState,delta);assert(delta<1e-11,'CBFARPI:ChartParity','Chart/backup mismatch.');
 X(14:16)=-X(14:16);[sn,~]=CBF_ARPI_RUNTIME_KERNEL_MEX(3,X,p,v,a,g,m,mass,K);assert(sn~=1,'CBFARPI:ChartParity','Upward cable accepted.');
 nr=300+mod(k,17);gs=256;L=randn(rs,nr,16);U=randn(rs,nr,4);b=.01*rand(rs,nr,1);z=.02*randn(rs,16,1);dv=.02*randn(rs,4,1);
 if mod(k,3)==0,b(end)=1.1;end
 G=zeros(21,ceil(nr/gs));for j=1:size(G,2),ix=(j-1)*gs+1:min(j*gs,nr);G(:,j)=[max(abs(L(ix,:)),[],1)';max(abs(U(ix,:)),[],1)';max(b(ix))];end
 exact=1-max(abs(L*z+U*dv)+b);[ok,ed]=CBF_ARPI_RUNTIME_KERNEL_MEX(5,L',U',b,G,gs,z,dv);
 if ok==1,accepted=accepted+1;assert(exact>=1e-7&&ed(1)<=exact+1e-12&&sum(ed(2:3))==nr,'CBFARPI:EndpointParity','False acceptance.');else,rejected=rejected+1;assert(exact<1e-7+1e-8,'CBFARPI:EndpointParity','Unexpected rejection.');end
end
L=zeros(16,1);U=zeros(4,1);z=zeros(16,1);v=zeros(4,1);b=1-1e-7;[ok,~]=CBF_ARPI_RUNTIME_KERNEL_MEX(5,L,U,b,[zeros(20,1);b],256,z,v);assert(ok==0,'CBFARPI:EndpointBoundary','Ambiguous threshold accepted.');
M=zeros(2,16);M(1,1)=1;M(2,2)=1;beta=[.2;.2];B=max(abs(M),[],1).';G=zeros(16,4);G(1,1)=1;G(2,2)=1;Fz=[1.1;-1.1;zeros(14,1)];nom=zeros(4,1);lo=-ones(4,1);hi=-lo;
[code,u,bd]=CBF_ARPI_RUNTIME_KERNEL_MEX(6,M.',beta,B,max(beta),Fz,G,nom,lo,hi,ones(4,1),12);
assert(code==2&&max(abs(M*(Fz+G*u))+beta)<=1-1e-7&&all(u>=lo)&&all(u<=hi)&&bd(1)>=1e-7,'CBFARPI:BridgeParity','Bridge repair failed');
[code,~,~]=CBF_ARPI_RUNTIME_KERNEL_MEX(6,M.',beta,B,max(beta),Fz,G,nom,lo*0,hi*0,ones(4,1),12);
assert(code<=0,'CBFARPI:BridgeParity','Impossible bridge accepted');
report=struct('cases',200,'bridgeCases',2,'maxMassDifference',maxMass,'maxStateDifference',maxState,'accepted',accepted,'rejected',rejected,'passed',true);
end
