function sig=CBF_RPI_SOURCE_SIGNATURE(folder)
% Include source and offline scripts. Do not include generated output.
m=dir(fullfile(folder,'*.m'));
% INIT is a runtime adapter, not compiled into STEP. A/D1 setting can change without MEX rebuild.
m(strcmp({m.name},'CBF_RPI_INIT.m'))=[];
p=dir(fullfile(folder,'OFFLINE','*.py'));
files=[string({m.name}),"OFFLINE/"+string({p.name})];files=sort(files);
sig=cell(numel(files),2);
for k=1:numel(files)
 sig{k,1}=char(files(k));sig{k,2}=CBF_RPI_FILE_HASH(fullfile(folder,files(k)));
end
end
