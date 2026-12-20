function packed=CBF_ARPI_PACK_INPUT_BANK(B)
% Offline-only, rebuild whenever the bank changes; no cached bank identity.
packed=cell(size(B.C));
for j=1:numel(B.C)
 c=B.C{j};g=B.gate{j};n=numel(g.b);gs=256;
 assert(n>0 && isequal(size(g.L),[n,16]) && isequal(size(g.U),[n,4]));
 Q=reshape(permute(c.Q,[2 1 3]),256,[]);
 hbase=c.E(:)+g.qerr(:)+c.tail*sum(g.derr(:))+g.rem(:);
 G=zeros(21,ceil(n/gs));
 for k=1:size(G,2)
  ix=(k-1)*gs+1:min(k*gs,n);
  G(:,k)=[max(abs(g.L(ix,:)),[],1)';max(abs(g.U(ix,:)),[],1)';max(g.b(ix))];
 end
 p={g.L',g.U',g.b(:),c.A',c.B',Q,hbase,c.h(:),c.tail,c.ct(:),c.DU(:),c.lo(:),c.hi(:)};
 assert(all(cellfun(@(x) isa(x,'double')&&isreal(x)&&~issparse(x)&&all(isfinite(x(:))),p)));
 assert(all(g.b>=0)&&c.tail>=0&&all(c.DU>=0)&&all(c.ct>=c.DU)&&all(c.hi>c.lo));
 assert(all(isfinite(G(:)))&&all(G(:)>=0));
 % Exercise endpoint MEX against the original full endpoint rows on a
 % disposable zero state, without assuming a flight route.
 [ok,ed]=CBF_ARPI_RUNTIME_KERNEL_MEX(5,p{1:3},G,gs,zeros(16,1),zeros(4,1));
 if ok==1,assert(ed(1)<=1-max(g.b)+1e-12&&sum(ed(2:3))==n,'CBFARPI:EndpointPreflight','Invalid endpoint bound.');end
 packed{j}=struct('args',{p},'groups',G,'gs',gs);
 % Warm scratch capacity for EVERY mass cell before flight, not on the
 % first mass-cell switch. This is a disposable numerical test only.
 z=zeros(16,1);trim=[(c.m+mean(B.Q{j}.interval))*c.g;0;0;0];
 for mode=1:2
  for raw=[trim,c.hi(:)]
   [u,kind,~]=CBF_ARPI_INPUT_SELECTION_MEX(p{:},z,trim,raw,trim,G,gs,trim,zeros(25,4),mode);
   assert(ismember(kind,[0,1,2,3]),'CBFARPI:NativeBank','Unexpected native candidate status.');
   if kind==1||kind==3
    [good,~]=CBF_ARPI_CHECK_INPUT_CANDIDATE(c,g,z,trim,u);
    assert(good,'CBFARPI:NativeBank','Native candidate fails independent bank preflight.');
   end
  end
 end
end
end
