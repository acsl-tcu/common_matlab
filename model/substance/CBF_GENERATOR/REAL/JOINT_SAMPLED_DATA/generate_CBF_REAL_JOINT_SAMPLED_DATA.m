function result=generate_CBF_REAL_JOINT_SAMPLED_DATA()
% Generate the named analytic numerical evaluators from their source templates.
% The source templates are authoritative. Regenerate both evaluators after
% editing a template; do not edit GENERATED files directly.
sourceDirectory=fileparts(mfilename('fullpath'));
generatedDirectory=fullfile(sourceDirectory,'GENERATED');
names={'CBF_REAL_JOINT_SD_FILTER','CBF_REAL_JOINT_SD_HLC_RESIDUAL','CBF_REAL_JOINT_SD_HLC_COEFFICIENTS'};
result=struct('files',{{}},'sourceTemplateGeneration',true,'symbolicGeneration',false,'matlabFlightValidated',false);
% Read and validate every source before replacing any generated file.
generatedTexts=cell(size(names));
for k=1:numel(names)
    name=names{k};sourceFile=fullfile(sourceDirectory,[name '_SOURCE.m']);
    assert(isfile(sourceFile),'CBFJointSD:MissingSource','Missing generator source: %s',sourceFile);
    sourceText=fileread(sourceFile);
    assert(contains(sourceText,[name '_SOURCE(']),'CBFJointSD:SourceSignature','The generator source signature is missing: %s',sourceFile);
    generatedTexts{k}=strrep(sourceText,[name '_SOURCE'],name);
end
if ~isfolder(generatedDirectory),mkdir(generatedDirectory);end
for k=1:numel(names)
    destination=fullfile(generatedDirectory,[names{k} '.m']);
    % Write a temporary file first, verify it, then replace the old output.
    temporaryFile=[tempname(generatedDirectory) '.tmp'];
    cleanup=onCleanup(@()removeTemporaryFile(temporaryFile));
    writeGeneratedText(temporaryFile,generatedTexts{k});
    assert(strcmp(normalizeLineEndings(fileread(temporaryFile)),normalizeLineEndings(generatedTexts{k})), ...
        'CBFJointSD:GeneratedMismatch','The generated file differs from the source template: %s',destination);
    [ok,message]=movefile(temporaryFile,destination,'f');
    assert(ok,'CBFJointSD:Write','Cannot replace generated file %s: %s',destination,message);
    clear cleanup
    result.files{end+1}=destination;
    fprintf('[CBF JOINT SD GENERATE] %s\n',destination);
end
% Discard cached implementations and put this generator's output on the path.
clear CBF_REAL_JOINT_SD_FILTER CBF_REAL_JOINT_SD_HLC_RESIDUAL CBF_REAL_JOINT_SD_HLC_COEFFICIENTS
addpath(generatedDirectory,'-begin');
rehash
end

function writeGeneratedText(fileName,sourceText)
fileId=fopen(fileName,'w','n','UTF-8');
assert(fileId>=0,'CBFJointSD:Write','Cannot open the generated file for writing: %s',fileName);
cleanup=onCleanup(@()fclose(fileId));
fprintf(fileId,'%s',sourceText);
end

function text=normalizeLineEndings(text)
text=strrep(text,char(13),'');
end

function removeTemporaryFile(fileName)
if isfile(fileName),delete(fileName);end
end
