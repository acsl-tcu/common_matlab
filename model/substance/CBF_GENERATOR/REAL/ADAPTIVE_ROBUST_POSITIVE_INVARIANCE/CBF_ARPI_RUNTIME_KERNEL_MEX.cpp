// SIM integration candidate: unchanged chart/mass and direct endpoint gate.
// MATLAB arrays column-major; local C kernels row-major where documented.
#include "mex.h"
#include <cmath>
#include <algorithm>
#include <climits>
#include <vector>
#include "CBF_ARPI_RUNTIME_ENDPOINT.hpp"
extern "C" int mass_window(const double*,const double*,double,double,double,double,double,double,const double*,const double*,int,double*);
extern "C" int input_prepare(const double*,const double*,const double*,const double*,double,double,double,const double*,double*);
extern "C" int bridge_candidate(const double*,const double*,const double*,const double*,int,int,const double*,const double*,const double*,const double*,const double*,const double*,double*,double*,int);
static void require(bool b,const char* msg){if(!b)mexErrMsgIdAndTxt("CBFARPI:RuntimeKernel","%s",msg);}
static const double* shape(const mxArray*x,mwSize r,mwSize c){require(mxIsDouble(x)&&!mxIsComplex(x)&&!mxIsSparse(x)&&mxGetNumberOfDimensions(x)==2&&mxGetM(x)==r&&mxGetN(x)==c,"Invalid argument shape/type");return mxGetPr(x);}
static const double* arr(const mxArray*x,mwSize r,mwSize c){require(mxIsDouble(x)&&!mxIsComplex(x)&&!mxIsSparse(x)&&mxGetNumberOfDimensions(x)==2&&mxGetM(x)==r&&mxGetN(x)==c,"Invalid argument shape/type");const double*p=mxGetPr(x);for(mwSize i=0;i<r*c;i++)require(std::isfinite(p[i]),"Nonfinite input");return p;}
static double scalar(const mxArray*x){return *arr(x,1,1);}
static void put(mxArray*&o,const double*p,mwSize r,mwSize c){o=mxCreateDoubleMatrix(r,c,mxREAL);std::copy(p,p+r*c,mxGetPr(o));}
static void rowmajor(const double*x,double*y,mwSize r,mwSize c){for(mwSize i=0;i<r;i++)for(mwSize j=0;j<c;j++)y[i*c+j]=x[i+r*j];}
void mexFunction(int nlhs,mxArray*o[],int nrhs,const mxArray*in[]){
 require(nrhs>=1,"Missing operation");double op=scalar(in[0]);
 if(op==2){ // [status,Inew]=MEX(2,I,P,rate,H,m,g,dv,ev,Blo,Bhi)
  require(nrhs==11&&nlhs==2,"Mass operation requires ten arguments and two outputs");mwSize n=mxGetM(in[9]);require(n>0&&n<=INT_MAX,"Invalid mass window count");double out[2]={};int s=mass_window(arr(in[1],2,1),arr(in[2],2,1),scalar(in[3]),scalar(in[4]),scalar(in[5]),scalar(in[6]),scalar(in[7]),scalar(in[8]),arr(in[9],n,1),arr(in[10],n,1),int(n),out);o[0]=mxCreateDoubleScalar(s);put(o[1],out,2,1);return;
 }
 if(op==3){ // [status,z_trim_backup]=MEX(3,X,p,v,a,g,vehicle,mass,K)
  require(nrhs==9&&nlhs==2,"Prepare operation requires eight arguments and two outputs");double K[64],out[24]={};rowmajor(arr(in[8],4,16),K,4,16);int s=input_prepare(arr(in[1],19,1),arr(in[2],3,1),arr(in[3],3,1),arr(in[4],3,1),scalar(in[5]),scalar(in[6]),scalar(in[7]),K,out);o[0]=mxCreateDoubleScalar(s);put(o[1],out,24,1);return;
 }
 if(op==5){ // [status,diag]=MEX(5,L',U',b,groups,gs,z,v)
  require(nrhs==8&&nlhs==2,"Endpoint operation requires seven arguments and two outputs");
  mwSize n=mxGetN(in[1]);require(n>0&&n<INT_MAX/32,"Invalid row count");
  double gs=scalar(in[5]);require(gs>=1&&gs<=INT_MAX/32&&gs==std::floor(gs),"Invalid block size");
  // Large static arrays were checked at bank pack, never scanned each tick.
  const double*L=shape(in[1],16,n),*U=shape(in[2],4,n),*b=shape(in[3],n,1);
  const double*G=shape(in[4],21,(n+mwSize(gs)-1)/mwSize(gs));
  double d[3];int ok=arpi_endpoint(L,U,b,int(n),G,int(gs),arr(in[6],16,1),arr(in[7],4,1),d);
  o[0]=mxCreateDoubleScalar(ok);put(o[1],d,3,1);return;
 }
 if(op==6){ // [code,du,diag]=MEX(6,M',beta,blockM,blockBeta,Fz,G,nom,lo,hi,scale,maxit)
  require(nrhs==12&&nlhs==3,"Bridge operation requires eleven arguments and three outputs");
  mwSize n=mxGetN(in[1]);require(n>0&&n<INT_MAX/32,"Invalid bridge row count");
  const int block=256;mwSize nb=(n+block-1)/block;
  const double*M=shape(in[1],16,n),*beta=shape(in[2],n,1),*B=shape(in[3],16,nb),*eb=shape(in[4],nb,1);
  double G[64],u[4]={},diag[3]={};rowmajor(arr(in[6],16,4),G,16,4);
  double it=scalar(in[11]);require(it>=0&&it<=12&&it==std::floor(it),"Invalid bridge iteration limit");
  int code=bridge_candidate(M,beta,B,eb,int(n),block,arr(in[5],16,1),G,arr(in[7],4,1),arr(in[8],4,1),arr(in[9],4,1),arr(in[10],4,1),u,diag,int(it));
  o[0]=mxCreateDoubleScalar(code);put(o[1],u,4,1);put(o[2],diag,3,1);return;
 }
 require(false,"Unknown operation");
}
