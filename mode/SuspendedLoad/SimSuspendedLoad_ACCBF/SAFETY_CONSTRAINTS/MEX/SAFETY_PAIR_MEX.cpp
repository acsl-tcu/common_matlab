#include "mex.h"
#include <cmath>
void mexFunction(int nl,mxArray** pl,int nr,const mxArray** pr){
 if(nr!=8||nl!=4) mexErrMsgIdAndTxt("Safety:args","Eight inputs and four outputs required.");
 for(int k=0;k<8;++k){if(!mxIsDouble(pr[k])||mxIsComplex(pr[k])||mxIsSparse(pr[k])) mexErrMsgIdAndTxt("Safety:type","Full real double required.");}
 mwSize N=mxGetNumberOfElements(pr[3]), M=mxGetNumberOfElements(pr[7]);
 for(int k=0;k<3;++k) if(mxGetM(pr[k])!=N||mxGetN(pr[k])!=3) mexErrMsgIdAndTxt("Safety:shape","Invalid jet dimensions.");
 if(mxGetNumberOfElements(pr[4])!=N||mxGetNumberOfElements(pr[5])!=N||mxGetM(pr[6])!=M||mxGetN(pr[6])!=3) mexErrMsgIdAndTxt("Safety:shape","Invalid radius or obstacle dimensions.");
 const double *C=mxGetPr(pr[0]),*V=mxGetPr(pr[1]),*D=mxGetPr(pr[2]),*R=mxGetPr(pr[3]),*rd=mxGetPr(pr[4]),*rdd=mxGetPr(pr[5]),*O=mxGetPr(pr[6]),*S=mxGetPr(pr[7]);
 for(int k=0;k<4;++k)pl[k]=mxCreateDoubleMatrix(N*M,k==3?2:1,mxREAL);
 double *h=mxGetPr(pl[0]),*dh=mxGetPr(pl[1]),*ddh=mxGetPr(pl[2]),*pair=mxGetPr(pl[3]);
 for(mwSize i=0;i<M;++i)for(mwSize j=0;j<N;++j){mwSize l=j+i*N;double rr=R[j]+S[i],a=0,b=0,c=0;
 for(int k=0;k<3;++k){double e=C[j+k*N]-O[i+k*M],v=V[j+k*N];a+=e*e;b+=e*v;c+=v*v+e*D[j+k*N];}
 h[l]=0.5*(a-rr*rr);dh[l]=b-rr*rd[j];ddh[l]=c-rd[j]*rd[j]-rr*rdd[j];pair[l]=j+1;pair[l+N*M]=i+1;
 }
}
