function cfg=CBF_ARPI_REFERENCE(cfg,ref,xd,phase,varargin)
cfg.arpiBase=xd(:);cfg.arpiIssued=xd(:);cfg.arpiGuidance=[];
if strcmp(phase,'f')&&isfield(ref,'cbfTraj')&&isfield(ref.cbfTraj,'before28')
 assert(~isempty(varargin)&&abs(ref.cbfTraj.time-double(varargin{1}.t))<=1e-8,'CBFARPI:StaleReference','Stale trajectory reference.');
 % Progress target and HLC target are distinct. Never feed CARRY back as progress.
 cfg.arpiBase=ref.cbfTraj.before28(:);cfg.arpiBase(4:4:28)=xd(4:4:28);
 if isfield(ref.cbfTraj,'arpiGuidance'),cfg.arpiGuidance=ref.cbfTraj.arpiGuidance;end
 if isfield(ref.cbfTraj,'arpiEscape')&&isstruct(ref.cbfTraj.arpiEscape)&&ref.cbfTraj.arpiEscape.active
  jet=reshape(xd(:),4,7);assert(isequal(jet(1:3,:),ref.cbfTraj.arpiEscape.jet)&&~isempty(cfg.arpiGuidance),'CBFARPI:EscapeJet','Invalid committed HLC jet or escape proposal.');
 end
end
end
