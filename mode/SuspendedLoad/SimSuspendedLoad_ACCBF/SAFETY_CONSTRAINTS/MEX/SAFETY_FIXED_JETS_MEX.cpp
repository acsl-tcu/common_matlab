#include "mex.h"
#include <cmath>
// Fixed-length sphere-pair Taylor geometry, MATLAB column-major order.
void mexFunction(int nl,mxArray** pl,int nr,const mxArray** pr){
 if(nr!=7 || nl!=1) mexErrMsgIdAndTxt("Safety:args","Expected seven inputs and one output.");
 for(int i=0;i<7;++i){if(!mxIsDouble(pr[i])||mxIsComplex(pr[i])||mxIsSparse(pr[i])) mexErrMsgIdAndTxt("Safety:type","Real full double required."); const double* a=mxGetPr(pr[i]);for(mwSize j=0;j<mxGetNumberOfElements(pr[i]);++j)if(!std::isfinite(a[j]))mexErrMsgIdAndTxt("Safety:finite","Nonfinite input.");}
 const mwSize N=mxGetNumberOfElements(pr[3]),M=mxGetNumberOfElements(pr[6]);
 if(mxGetM(pr[0])!=3||mxGetN(pr[0])!=5||mxGetM(pr[1])!=3||mxGetN(pr[1])!=5||mxGetNumberOfElements(pr[2])!=1||mxGetNumberOfElements(pr[4])!=N||mxGetM(pr[5])!=M||mxGetN(pr[5])!=3) mexErrMsgIdAndTxt("Safety:shape","Invalid dimensions.");
 const double *P=mxGetPr(pr[0]),*Q=mxGetPr(pr[1]),L=mxGetScalar(pr[2]),*lam=mxGetPr(pr[3]),*R=mxGetPr(pr[4]),*O=mxGetPr(pr[5]),*S=mxGetPr(pr[6]);
 if(L<=0)mexErrMsgIdAndTxt("Safety:length","Positive cable length required.");
 pl[0]=mxCreateDoubleMatrix(N*M,5,mxREAL);double* H=mxGetPr(pl[0]);const double fac[]={1,1,2,6,24};
 for(mwSize j=0;j<N;++j){double C[15];for(int k=0;k<15;++k)C[k]=P[k]+lam[j]*L*Q[k];
  for(mwSize i=0;i<M;++i){double D[15];for(int k=0;k<15;++k)D[k]=C[k];for(int k=0;k<3;++k)D[k]-=O[i+k*M];
   for(int n=0;n<5;++n){double v=0;for(int a=0;a<=n;++a){double dot=0;for(int k=0;k<3;++k)dot+=D[3*a+k]*D[3*(n-a)+k];v+=0.5*fac[n]*dot;}if(n==0)v-=0.5*(R[j]+S[i])*(R[j]+S[i]);H[j+i*N+n*N*M]=v;}
  }
 }
}
