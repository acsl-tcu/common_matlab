function F=CBF_ARPI_LOCAL_FAMILY(banks)
% Preflight only. No online matrix synthesis, no route/obstacle/true mass.
n=numel(banks);F=struct('banks',{banks},'target',{cell(n,1)},'pair',{cell(n,1)},'block',256);
for j=1:n
 B=banks{j};M=B.M;assert(all(isfinite(M(:)))&&all(isfinite(B.E)));
 T=struct('M',M.','block',zeros(16,ceil(size(M,1)/F.block)),'blockME',zeros(ceil(size(M,1)/F.block),1));
 for k=1:size(T.block,2),ix=(k-1)*F.block+1:min(k*F.block,size(M,1));T.block(:,k)=max(abs(M(ix,:)),[],1).';T.blockME(k)=max(B.ME(ix));end
 F.target{j}=T;
end
pairs=0;
for i=1:n
 B=banks{i};F.pair{i}=cell(numel(B.C),n);
 for s=1:numel(B.C)
  c=B.C{s};W=B.disturbance{s};
  for j=1:n
   T=banks{j};
   if max(B.band(1),T.band(1))>min(B.band(2),T.band(2))||max(c.interval(1),T.band(1))>min(c.interval(2),T.band(2)),continue;end
   assert(B.H==T.H&&B.D.g==T.D.g&&isequal(B.E,T.E),'CBFARPI:LocalChart','Incompatible local charts/error contracts');
   M=T.M;beta=zeros(size(M,1),1);amp0=abs(c.F)*c.E+sum(abs(W),2)+2*T.E;
   for k=1:4096:size(M,1)
    ix=k:min(k+4095,size(M,1));R=M(ix,:);
    beta(ix)=abs(R*c.F)*c.E+sum(abs(R*W),2)+2*(abs(R)*T.E)+128*eps*(1+abs(R)*amp0);
   end
   eb=zeros(size(F.target{j}.block,2),1);
   for k=1:numel(eb),ix=(k-1)*F.block+1:min(k*F.block,numel(beta));eb(k)=max(beta(ix));end
   assert(all(isfinite(beta))&&all(beta>=0));F.pair{i}{s,j}=struct('beta',beta,'blockBeta',eb);pairs=pairs+1;
  end
 end
end
fprintf('[ARPI Local] %d banks, %d source-cell/target pairs prepared before flight.\n',n,pairs);
end
