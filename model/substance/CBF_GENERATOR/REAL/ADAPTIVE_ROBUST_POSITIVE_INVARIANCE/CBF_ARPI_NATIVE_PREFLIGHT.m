function CBF_ARPI_NATIVE_PREFLIGHT(folder)
% Disposable numerical smoke tests; no route, sensed scene or flight state.
for name={'CBF_ARPI_INPUT_SELECTION_MEX','CBF_ARPI_TRAJECTORY_GUIDANCE_MEX'}
 assert(strcmpi(strrep(which(name{1}),'\','/'),strrep(fullfile(folder,[name{1},'.',mexext]),'\','/')), 'CBFARPI:NativePath','Native MEX path shadow.');
end
L=zeros(16,2);U=zeros(4,2);b=zeros(2,1);A=zeros(16);B=zeros(4,16);Q=zeros(256,9);h0=zeros(16,1);hh=ones(16,1);ct=ones(4,1);du=zeros(4,1);lo=-ones(4,1);hi=ones(4,1);z=zeros(16,1);tr=zeros(4,1);raw=.1*ones(4,1);bu=zeros(4,1);G=zeros(21,1);P=zeros(25,4);
for mode=1:2
 [u,k,~]=CBF_ARPI_INPUT_SELECTION_MEX(L,U,b,A,B,Q,h0,hh,0,ct,du,lo,hi,z,tr,raw,bu,G,256,bu,P,mode);
 assert(k==1&&isequal(u,raw),'CBFARPI:NativeSmoke','Direct input mismatch.');
 [u,k,~]=CBF_ARPI_INPUT_SELECTION_MEX(L,U,b,A,B,Q,h0,hh,0,ct,du,lo,hi,z,tr,2*ones(4,1),bu,G,256,bu,P,mode);
 assert(ismember(k,[2,3])&&all(isfinite(u))&&all(abs(u)<=1),'CBFARPI:NativeSmoke','Modified input mismatch.');
end
p=zeros(3,1);e=[1;0;0];d=[0;1;0];c=[2;0;0];Q=reshape(eye(3),9,1);parts=[0;0;0];par=[.1;.05;.1];
h=CBF_ARPI_TRAJECTORY_GUIDANCE_MEX(1,[e,-e,d,-d],c,Q,parts,par);
assert(max(abs(h-[3.15;-.85;1.15;1.15]))<1e-12,'CBFARPI:NativeSmoke','Support mismatch.');
ix=CBF_ARPI_TRAJECTORY_GUIDANCE_MEX(4,c,Q,parts,p,e,par);assert(ix==1,'CBFARPI:NativeSmoke','Relevance mismatch.');
r=CBF_ARPI_TRAJECTORY_GUIDANCE_MEX(3,h,[0;4;0;0;1;.025;.1;.5;.1;1]);assert(r(1)>0&&r(2)==4,'CBFARPI:NativeSmoke','Passage mismatch.');
r=CBF_ARPI_TRAJECTORY_GUIDANCE_MEX(2,d,[0;0;1],c,Q,parts,[par;.5;-10],p,p,p,zeros(3,0),zeros(0,1),p,0);assert(isfinite(r(1))&&r(1)<1e6&&abs(norm(r(5:7))-1)<1e-12,'CBFARPI:NativeSmoke','Direction mismatch.');
r=CBF_ARPI_TRAJECTORY_GUIDANCE_MEX(5,c,Q,parts,p,p,p,e,e,[.025;.1;.5;5;par]);assert(ismember(r(1),[0,1]),'CBFARPI:NativeSmoke','Corridor mismatch.');
r=CBF_ARPI_TRAJECTORY_GUIDANCE_MEX(6,p,p,p,p,e,d,e,d,[.025;.1;.5;.15;1;0]);assert(all(isfinite(r))&&norm(r(1:3))<=.1+1e-12,'CBFARPI:NativeSmoke','Quintic mismatch.');
end
