#include "mex.h"
#include "CBF_ARPI_D1_CORE.hpp"
#include <chrono>
static const double* vec(const mxArray* a, mwSize n) {
    if (!mxIsDouble(a)||mxIsComplex(a)||mxIsSparse(a)||mxGetNumberOfElements(a)!=n)
        mexErrMsgIdAndTxt("CBFARPI:D1Shape","Invalid D1 input shape/type.");
    const double* p=mxGetPr(a);
    return p;
}
void mexFunction(int nlhs,mxArray* plhs[],int nrhs,const mxArray* prhs[]) {
    auto t0=std::chrono::steady_clock::now();
    if(nrhs!=6||(nlhs!=1&&nlhs!=2)) mexErrMsgIdAndTxt("CBFARPI:D1Args","Expected one output, x, parameters, rr, F, F2, F4.");
    const double* x=vec(prhs[0],24); const double* p=vec(prhs[1],7);
    const double* rr=vec(prhs[2],28); const double* F=vec(prhs[3],2); const double* F2=vec(prhs[4],6); const double* F4=vec(prhs[5],2);
    plhs[0]=mxCreateDoubleMatrix(4,25,mxREAL);
    if(nlhs==2)plhs[1]=mxCreateDoubleMatrix(3,1,mxREAL);
    // Preserve the old nonfinite-coefficient fallback, not a new flight exception.
    const double* inputs[]={x,p,rr,F,F2,F4}; const int sizes[]={24,7,28,2,6,2};
    for(int j=0;j<6;++j) for(int i=0;i<sizes[j];++i) if(!std::isfinite(inputs[j][i])) {
        std::fill(mxGetPr(plhs[0]),mxGetPr(plhs[0])+100,mxGetNaN()); if(nlhs==2)std::fill(mxGetPr(plhs[1]),mxGetPr(plhs[1])+3,mxGetNaN());return;
    }
    auto t1=std::chrono::steady_clock::now();
    arpi_d1_coeff(x,p[0],p[1],p+2,p[5],p[6],rr,F,F2,F4,mxGetPr(plhs[0]));
    auto t2=std::chrono::steady_clock::now();if(nlhs==2){double*d=mxGetPr(plhs[1]);d[0]=std::chrono::duration<double,std::milli>(t1-t0).count();d[1]=std::chrono::duration<double,std::milli>(t2-t1).count();d[2]=std::chrono::duration<double,std::milli>(t2-t0).count();}
    // Nonfinite outputs are handled by the existing certified-backup selection.
}
