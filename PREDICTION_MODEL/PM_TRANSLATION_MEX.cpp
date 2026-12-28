#include "mex.h"
#include "PM_TRANSLATION_CORE.hpp"
void mexFunction(int nl,mxArray**out,int nr,const mxArray**in){
 if(nr!=4||nl!=2)mexErrMsgIdAndTxt("model:args","[dx,y]=PM_TRANSLATION_MEX(mode,x,u,p)");
 const int sizes[]={1,12,3,21};for(int i=0;i<4;i++)if(!mxIsDouble(in[i])||mxIsComplex(in[i])||mxIsSparse(in[i])||mxGetNumberOfElements(in[i])!=sizes[i])mexErrMsgIdAndTxt("model:shape","Invalid input");
 double mode=mxGetScalar(in[0]);if(mode!=1&&mode!=2)mexErrMsgIdAndTxt("model:mode","Invalid mode");
 out[0]=mxCreateDoubleMatrix(12,1,mxREAL);out[1]=mxCreateDoubleMatrix(28,1,mxREAL);translation(int(mode),mxGetPr(in[1]),mxGetPr(in[2]),mxGetPr(in[3]),mxGetPr(out[0]),mxGetPr(out[1]));
}
