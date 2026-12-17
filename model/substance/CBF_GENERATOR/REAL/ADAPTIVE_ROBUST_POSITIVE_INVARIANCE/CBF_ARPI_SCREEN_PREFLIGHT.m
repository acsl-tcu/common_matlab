function CBF_ARPI_SCREEN_PREFLIGHT(banks)
% Validate stored upper bounds against every actual row, including cache hit.
% No hard-coded row count, mass cell or physical parameter.
count=0;
for k=1:numel(banks)
 B=banks{k};
 for j=1:numel(B.gate)
  g=B.gate{j};n=size(g.L,1);ng=ceil(n/256);
  assert(n>0&&isequal(size(g.L),[n,16])&&isequal(size(g.U),[n,4])&&isequal(size(g.b),[n,1])&&all(isfinite([g.L(:);g.U(:);g.b]))&&all(g.b>=0),'CBFARPI:ScreenBank','Invalid endpoint bank.');
  assert(isequal(size(g.screenL),[ng,16])&&isequal(size(g.screenU),[ng,4])&&isequal(size(g.screenB),[ng,1])&&all(isfinite([g.screenL(:);g.screenU(:);g.screenB])),'CBFARPI:ScreenBank','Missing/invalid group upper bounds.');
  for i=1:ng
   ix=(i-1)*256+1:min(i*256,n);
   assert(all(g.screenL(i,:)>=max(abs(g.L(ix,:)),[],1))&&all(g.screenU(i,:)>=max(abs(g.U(ix,:)),[],1))&&g.screenB(i)>=max(g.b(ix)),'CBFARPI:ScreenBank','Group bound omits an endpoint row.');
  end
  count=count+1;
 end
end
fprintf('[ARPI Screen] %d cell-specific endpoint upper-bound tables checked.\n',count);
end
