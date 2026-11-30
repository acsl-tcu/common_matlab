function result=generate_CBF_REAL_D2T_OBSTACLE()
% Recreate isolated generated evaluators ONLY under this scheme folder.
% Follows the original REAL/XY's source-to-GENERATED copying convention.
root=fileparts(mfilename('fullpath'));destDir=fullfile(root,'GENERATED');
if ~isfolder(destDir),mkdir(destDir);end
pairs={ ...
 'CBF_REAL_D2T_JET_SOURCE.m','CBF_REAL_D2T_JET.m'; ...
 'CBF_REAL_D2T_OBSTACLE_EVAL_SOURCE.m','CBF_REAL_D2T_OBSTACLE_EVAL.m'; ...
 'CBF_REAL_D2T_SAMPLED_EVAL_SOURCE.m','CBF_REAL_D2T_SAMPLED_EVAL.m'; ...
 'CBF_REAL_D2T_ALL_EVAL_SOURCE.m','CBF_REAL_D2T_ALL_EVAL.m'; ...
 'CBF_REAL_D2T_ANGLE_ROWS_SOURCE.m','CBF_REAL_D2T_ANGLE_ROWS.m'; ...
 'CBF_REAL_D2T_CABLE_ANGLE_ROWS_SOURCE.m','CBF_REAL_D2T_CABLE_ANGLE_ROWS.m'};
result=struct('sourceDir',root,'files',{{}},'order',4, ...
 'extendedStateDimension',21,'barrierMemoryDimensionPerObstacle',4, ...
 'controlledInputIndices',[1;2;3], ...
 'controlNames',{{'Delta2T_N','tauX','tauY'}}, ...
 'physicalStateDimension',19,'discreteThrustSecondDifference',true,'discreteBarrierStages',4, ...
 'groundConstraints',false, ...
 'bodyTiltConstraints',false,'cableTiltConstraints',false, ...
 'thrustIsZOH',true,'generatedDiscreteMap',true,'runtimeEvaluator','CBF_REAL_D2T_SAMPLED_EVAL', ...
 'fourGainsUsed',true,'objectiveNormalizedByInputRanges',true, ...
 'realTimeCertified',false,'intersampleCertified',false);
for k=1:size(pairs,1)
    src=fullfile(root,pairs{k,1});dest=fullfile(destDir,pairs{k,2});
    assert(isfile(src),'CBFD2T:MissingSource','Missing %s',src);
    txt=fileread(src);old=erase(pairs{k,1},'.m');new=erase(pairs{k,2},'.m');
    if isempty(regexp(txt,['(?m)^function\s+\w+\s*=\s*' old '\('],'once'))
        error('CBFD2T:Signature','Unexpected source signature %s',src);
    end
    txt=strrep(txt,old,new);
    f=fopen(dest,'w');
    if f<0,error('CBFD2T:Write','Cannot write %s',dest);end
    c=onCleanup(@()fclose(f));fprintf(f,'%s',txt);clear c
    result.files{end+1}=dest; %#ok<AGROW>
    fprintf('[CBF D2T GENERATE] %s\n',dest);
end
result.id3RuntimeEvaluator='CBF_REAL_D2T_ALL_EVAL';
result.id3PlaneMethods={'CENTER','SHAPE','PW','SELECTIVE','FIXED_SHAPE'};
% ID3 geometry revision: generated ALL_EVAL uses shared shape descriptors.
result.id3OptionalConstraints={'CABLE','DRONE_SPHERE','LOAD_SPHERE','LOAD_PROTECT_SPHERE','BODY_TILT','CABLE_TILT','GROUND_LOAD','GROUND_BODY','GROUND_CABLE','TENSION_MIN'};
result.id3LinkedGeometryGroundSwitches=true;
result.id3PayloadSphereOffsetSupported=true;
result.id3GeometryOutput='geometry';
result.id3GeometryRevision='REV91_SOURCE';
% Verify the emitted evaluator matches its source after function renaming.
src=fileread(fullfile(root,'CBF_REAL_D2T_ALL_EVAL_SOURCE.m'));
expected=strrep(src,'CBF_REAL_D2T_ALL_EVAL_SOURCE','CBF_REAL_D2T_ALL_EVAL');
actual=fileread(fullfile(destDir,'CBF_REAL_D2T_ALL_EVAL.m'));
assert(strcmp(strrep(expected,char(13),''),strrep(actual,char(13),'')), ...
    'CBFD2T:GeneratedMismatch','ALL_EVAL does not match its generation source.');
result.id3GeneratedSourceMatch=true;
src=fileread(fullfile(root,'CBF_REAL_D2T_ANGLE_ROWS_SOURCE.m'));
expected=strrep(src,'CBF_REAL_D2T_ANGLE_ROWS_SOURCE','CBF_REAL_D2T_ANGLE_ROWS');
actual=fileread(fullfile(destDir,'CBF_REAL_D2T_ANGLE_ROWS.m'));
assert(strcmp(strrep(expected,char(13),''),strrep(actual,char(13),'')), ...
    'CBFD2T:GeneratedMismatch','ANGLE_ROWS does not match its generation source.');
src=fileread(fullfile(root,'CBF_REAL_D2T_CABLE_ANGLE_ROWS_SOURCE.m'));
expected=strrep(src,'CBF_REAL_D2T_CABLE_ANGLE_ROWS_SOURCE','CBF_REAL_D2T_CABLE_ANGLE_ROWS');
actual=fileread(fullfile(destDir,'CBF_REAL_D2T_CABLE_ANGLE_ROWS.m'));
assert(strcmp(strrep(expected,char(13),''),strrep(actual,char(13),'')), ...
    'CBFD2T:GeneratedMismatch','CABLE_ANGLE_ROWS does not match its generation source.');
result.id3AngleRevision=125; % existing body-angle interface
result.id3CableAngleMethod='BERNSTEIN_HOLD_TERMINAL';
result.id3CableAngleSubintervals=1;
result.id3AngleHoldConditional=true;
result.id3ThrustIsQuadraticHold=true;
result.id3IntersampleCBFCertified=false;
rehash
end
