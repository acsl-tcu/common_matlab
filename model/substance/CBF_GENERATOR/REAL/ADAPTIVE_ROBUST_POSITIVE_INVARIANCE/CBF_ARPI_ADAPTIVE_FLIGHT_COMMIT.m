function S=CBF_ARPI_ADAPTIVE_FLIGHT_COMMIT(next,report,commandApplied)
% This token represents the command actually held, not merely computed.
assert(report.ok&&isequal(commandApplied(:),report.proposed(:))&&~next.certified,'CBF:Commit','No committed certified hold');S=next;S.certified=true;
end
