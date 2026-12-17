#include "mex.h"
#include "CBF_ARPI_GATE_CORE.hpp"
static const double* arg(const mxArray* x, mwSize m, mwSize n) {
 if(!mxIsDouble(x)||mxIsComplex(x)||mxIsSparse(x)||mxGetM(x)!=m||mxGetN(x)!=n)
  mexErrMsgIdAndTxt("CBF:RpiMexShape","Unexpected gate argument shape/type.");
 return mxGetPr(x);
}
void mexFunction(int nlhs,mxArray* plhs[],int nrhs,const mxArray* prhs[]){
 if(nrhs==5&&nlhs==1){
  const mwSize n=mxGetM(prhs[0]);if(!n)mexErrMsgIdAndTxt("CBF:RpiMexShape","Empty endpoint rows.");
  const double* lz=arg(prhs[0],n,1);const double* U=arg(prhs[1],n,4);
  const double* b=arg(prhs[2],n,1);const double* v0=arg(prhs[3],4,1);const double* dir=arg(prhs[4],4,1);
  plhs[0]=mxCreateDoubleScalar(rpi_ray_cap(lz,U,b,v0,dir,n));return;
 }
 if(nrhs!=10||nlhs!=1)mexErrMsgIdAndTxt("CBF:RpiMexArity","Expected ten arguments, one output.");
 const mwSize n=mxGetM(prhs[7]);if(!n)mexErrMsgIdAndTxt("CBF:RpiMexShape","Empty endpoint rows.");
 const double* v=arg(prhs[0],4,1);const double* az=arg(prhs[1],16,1);
 const double* B=arg(prhs[2],16,4);const double* h0=arg(prhs[3],16,1);
 const double* tail=arg(prhs[4],1,1);
 const mxArray* q=prhs[5];const mwSize* qs=mxGetDimensions(q);
 if(!mxIsDouble(q)||mxIsComplex(q)||mxIsSparse(q)||mxGetNumberOfDimensions(q)!=3||qs[0]!=16||qs[1]!=16||qs[2]!=9)
  mexErrMsgIdAndTxt("CBF:RpiMexShape","Expected Q(16,16,9).");
 const double* h=arg(prhs[6],16,1);const double* lz=arg(prhs[7],n,1);
 const double* U=arg(prhs[8],n,4);const double* b=arg(prhs[9],n,1);
 plhs[0]=mxCreateDoubleMatrix(2,1,mxREAL);
 rpi_gate_core(v,az,B,h0,tail,mxGetPr(q),h,lz,U,b,n,mxGetPr(plhs[0]));
}
