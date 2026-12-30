#include "mex.h"
#include <cmath>
void mexFunction(int nl,mxArray** pl,int nr,const mxArray** pr){
 if(nr!=5||nl!=2) mexErrMsgIdAndTxt("Safety:args","Five inputs, two outputs required.");
 for(int i=0;i<5;++i) if(!mxIsDouble(pr[i])||mxIsComplex(pr[i])||mxIsSparse(pr[i])) mexErrMsgIdAndTxt("Safety:type","Real full double required.");
 mwSize n=mxGetNumberOfElements(pr[0]),m=mxGetN(pr[2]);
 if(mxGetNumberOfElements(pr[1])!=n||mxGetM(pr[2])!=n||mxGetNumberOfElements(pr[3])!=n||mxGetNumberOfElements(pr[4])!=1) mexErrMsgIdAndTxt("Safety:shape","Invalid dimensions.");
 pl[0]=mxCreateDoubleMatrix(n,m,mxREAL);pl[1]=mxCreateDoubleMatrix(n,1,mxREAL);
 const double *h=mxGetPr(pr[0]),*dh=mxGetPr(pr[1]),*C=mxGetPr(pr[2]),*d=mxGetPr(pr[3]);double k=mxGetScalar(pr[4]);
 double *A=mxGetPr(pl[0]),*b=mxGetPr(pl[1]);
 for(mwSize i=0;i<n;++i){double w=h[i]/(1+dh[i]*dh[i]);b[i]=-w*d[i]-(std::atan(dh[i])+std::acos(-1.0)/2)*(dh[i]+k*h[i]);for(mwSize j=0;j<m;++j)A[i+j*n]=w*C[i+j*n];}
}
