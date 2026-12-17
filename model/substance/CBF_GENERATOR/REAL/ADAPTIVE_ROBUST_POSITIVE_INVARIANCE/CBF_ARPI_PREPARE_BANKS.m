function [banks,audit]=CBF_ARPI_PREPARE_BANKS(J,C,cfg,rate)
% Generation-only: fully audit and compact each independent common tube.
% No group is claimed valid solely because its offline search returned it.
banks={};audit=cell(numel(J),1);
for k=1:numel(J)
 try
  t=J(k);ids=t.ids(:);Q=cell(numel(ids),1);W=0;
  for i=1:numel(ids)
   c=C(ids(i));c.Amax=t.Amax;c.AZ=t.AZ;c.Jmax=t.Jmax;c.h=t.hold(:,i);c.ct=t.ct(:,i);
   Q{i}=CBF_ARPI_MASS_CAPACITY_CONTRACT(c,rate,1);W=max(W,Q{i}.W);
  end
  lo=Q{1}.interval(1)+W/2+rate*Q{1}.dt+1e-7;
  hi=Q{end}.interval(2)-W/2-rate*Q{end}.dt-1e-7;
  assert(lo<hi,'CBFARPI:Group','Empty mass operating band.');
  mid=mean([lo,hi]);I=[mid;mid];
  [B,rep]=CBF_ARPI_FLIGHT_BANK(t,C,cfg,rate,I,zeros(16,1),1);
  assert(rep.found,'CBFARPI:Group','No audited common tube.');
  B.group=k;B.inputBackend='mex';banks{end+1}=B; %#ok<AGROW>
  audit{k}=struct('group',k,'passed',true,'band',B.band,'reason','audited');
 catch ME,audit{k}=struct('group',k,'passed',false,'reason',ME.message);end
 fprintf('[ARPI Generate] group %d/%d passed=%d\n',k,numel(J),audit{k}.passed);
end
end
