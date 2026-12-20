function CBF_ARPI_BUILD_RUNTIME_KERNEL(root,out)
% Called only from Generate, in its temporary staging folder.
if ispc,flag='COMPFLAGS=$COMPFLAGS /std:c++17 /fp:strict';else,flag='CXXFLAGS=$CXXFLAGS -std=c++17 -ffp-contract=off -fno-fast-math';end
clear CBF_ARPI_RUNTIME_KERNEL_MEX
names={'CBF_ARPI_RUNTIME_KERNEL_MEX.cpp','CBF_ARPI_RUNTIME_MASS.cpp','CBF_ARPI_RUNTIME_CHART.cpp','CBF_ARPI_RUNTIME_PREPARE.cpp','CBF_ARPI_LOCAL_BRIDGE.cpp'};
files=cellfun(@(x)fullfile(root,x),names,'UniformOutput',false);
mex('-R2017b',flag,'-O','-outdir',out,files{:});
end
