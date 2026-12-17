function packet=CBF_ARPI_HOLD_PACKET(cr,H,cfg)
packet=CBF_ARPI_TRAJECTORY_PACKET([],NaN);
if ~isstruct(cr)||~isfield(cr,'physicalApplicationCommitted')||~isequal(cr.physicalApplicationCommitted,true)||isempty(cfg.arpiSession),return;end
A=cfg.arpiSession;if isempty(A.lastHold)||abs(A.B.H-H)>1e-10,return;end
packet=CBF_ARPI_TRAJECTORY_PACKET(A,A.lastHold.end);
end
