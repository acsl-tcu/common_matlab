function CBF_ARPI_BUILD_NATIVE_KERNELS(root,out)
% Build only before flight. Existing gate, D1 DAG and stop MEX stay separate.
if ispc,flag='COMPFLAGS=$COMPFLAGS /std:c++17';else,flag='CXXFLAGS=$CXXFLAGS -std=c++17';end
clear CBF_ARPI_INPUT_SELECTION_MEX CBF_ARPI_TRAJECTORY_GUIDANCE_MEX
names={'CBF_ARPI_INPUT_SELECTION_MEX.cpp','CBF_ARPI_INPUT_A.cpp','CBF_ARPI_INPUT_D1.cpp','CBF_ARPI_INPUT_RAW.cpp'};
files=cellfun(@(x)fullfile(root,x),names,'UniformOutput',false);
mex('-R2018a',flag,'-O','-outdir',out,files{:});
names={'CBF_ARPI_TRAJECTORY_GUIDANCE_MEX.cpp','CBF_ARPI_GUIDANCE_SUPPORT.cpp','CBF_ARPI_GUIDANCE_PASSAGE.cpp','CBF_ARPI_GUIDANCE_CORRIDOR.cpp','CBF_ARPI_GUIDANCE_RELEVANT.cpp','CBF_ARPI_GUIDANCE_QUINTIC.cpp'};
files=cellfun(@(x)fullfile(root,x),names,'UniformOutput',false);
mex('-R2018a',flag,'-O','-outdir',out,files{:});
end
