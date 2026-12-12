function result=generate_CBF_REAL_JOINT_ZOH_INVARIANCE()
% Generate scheme-local numeric evaluators from named analytic sources.
% Same source-template convention as REAL/HOCBF_D2T_OBSTACLE_3D.
sourceDirectory=fileparts(mfilename('fullpath'));generatedDirectory=fullfile(sourceDirectory,'GENERATED');if ~isfolder(generatedDirectory),mkdir(generatedDirectory);end
evaluatorNames={'CBF_REAL_JOINT_ZOH_FILTER','CBF_REAL_JOINT_ZOH_HLC_RESIDUAL_POLYNOMIAL'};
result=struct('files',{{}},'symbolicGeneration',false,'sourceTemplateGeneration',true,'matlabFlightValidated',false);
for k=1:numel(evaluatorNames)
 evaluatorName=evaluatorNames{k};sourceFile=fullfile(sourceDirectory,[evaluatorName '_SOURCE.m']);generatedFile=fullfile(generatedDirectory,[evaluatorName '.m']);
 sourceText=fileread(sourceFile);assert(contains(sourceText,[evaluatorName '_SOURCE(']),'CBFJointZOH:SourceSignature');
 sourceText=strrep(sourceText,[evaluatorName '_SOURCE'],evaluatorName);fileId=fopen(generatedFile,'w','n','UTF-8');assert(fileId>=0,'CBFJointZOH:Write');fileCleanup=onCleanup(@()fclose(fileId));fprintf(fileId,'%s',sourceText);clear fileCleanup
 assert(strcmp(strrep(fileread(generatedFile),char(13),''),strrep(sourceText,char(13),'')),'CBFJointZOH:GeneratedMismatch');
 result.files{end+1}=generatedFile;fprintf('[CBF JOINT ZOH GENERATE] %s\n',generatedFile);
end
rehash
end
