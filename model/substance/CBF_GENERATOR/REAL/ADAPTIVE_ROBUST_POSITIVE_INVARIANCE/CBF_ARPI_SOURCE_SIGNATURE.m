function sig=CBF_ARPI_SOURCE_SIGNATURE(here)
% Hash production algorithms and generators, not runtime settings or generated products.
% Init/design settings are read at runtime; their numerical output keys the bank cache.
a=dir(fullfile(here,'*.m'));a=a(~ismember({a.name},{'CBF_ARPI_INIT.m','CBF_ARPI_DESIGN_SETTINGS.m'}));b=dir(fullfile(here,'OFFLINE','*.py'));
cpp=dir(fullfile(here,'*.cpp'));hpp=dir(fullfile(here,'*.hpp'));
names=sort([string({a.name}),"OFFLINE/"+string({b.name}),string({cpp.name}),string({hpp.name})]);
sig=cell(numel(names),2);
for k=1:numel(names),sig{k,1}=char(names(k));sig{k,2}=CBF_ARPI_FILE_HASH(fullfile(here,names(k)));end
end
