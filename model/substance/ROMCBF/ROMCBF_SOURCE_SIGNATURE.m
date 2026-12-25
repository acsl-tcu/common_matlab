function sig=ROMCBF_SOURCE_SIGNATURE(here)
% 生成元コードだけの署名。機体定数・Flight証明には依存しない。
names={'ROMCBF_step.m','ROMCBF170.cpp','ROMCBF170.h','ROMCBF169.cpp','ROMCBF169.h','ROMCBF168.cpp','ROMCBF168.h','ROMCBF167.cpp','ROMCBF167.h','mean167.cpp','geometry167.cpp','hlc167.cpp', ...
    'ROMCBF_graph_init.m','certify_REV167.py','ldi_param_REV167.py','angular_structured_candidate_REV164.npz'};
sig=cell(size(names));
for i=1:numel(names),sig{i}=ROMCBF_FILE_HASH(fullfile(here,names{i}));end
end
