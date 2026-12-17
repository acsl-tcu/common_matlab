// Performance guidance only. CBF stop/plane/input witnesses remain in MATLAB.
#include "mex.h"
#include <cmath>
#include <algorithm>
#include <climits>
extern "C" int local_support(int,int,int,const double*,const double*,const double*,const double*,double,double,double,double*);
extern "C" int local_choose(int,int,int,const double*,const double*,const double*,const double*,const double*,double,double,double,const double*,const double*,const double*,const double*,const double*,const double*,int,double,double,double*);
extern "C" int passage_native(int,const double*,const double*,double*);
extern "C" int relevant_native(int,int,const double*,const double*,const double*,const double*,const double*,const double*,double*);
extern "C" int corridor_native(int,int,const double*,const double*,const double*,const double*,const double*,const double*,const double*,const double*,const double*,double*);
extern "C" int natural_guide(const double*,const double*,const double*,const double*,const double*,const double*,const double*,const double*,const double*,double*);
static void req(bool b){if(!b)mexErrMsgIdAndTxt("CBFARPI:TrajectoryGuidanceMex","Invalid guidance packet");}
static const double* mat(const mxArray* x,mwSize m,mwSize n){
 req(mxIsDouble(x)&&!mxIsComplex(x)&&!mxIsSparse(x)&&mxGetNumberOfDimensions(x)==2&&mxGetM(x)==m&&mxGetN(x)==n&&n<INT_MAX/32);
 auto p=mxGetPr(x);for(mwSize i=0;i<m*n;++i)req(std::isfinite(p[i]));return p;
}
static double* result(mxArray** out,mwSize m,mwSize n){out[0]=mxCreateDoubleMatrix(m,n,mxREAL);return mxGetPr(out[0]);}
static void geom(const double* parts,int np,double ep,double clear,double theta){req(np>0&&ep>=0&&clear>=0&&theta>=0&&theta<1.5707963267948966);for(int i=0;i<np;++i)req(parts[3*i]>=0&&parts[3*i+1]>=0&&parts[3*i+2]>=0);}
void mexFunction(int nlhs,mxArray*plhs[],int nrhs,const mxArray*prhs[]){
 req(nlhs==1&&nrhs>=2);double op=*mat(prhs[0],1,1);
 if(op==1){ // support: directions, centers, 9-by-N shapes, 3-by-P parts, parameters
  req(nrhs==6);int nd=int(mxGetN(prhs[1])),no=int(mxGetN(prhs[2])),np=int(mxGetN(prhs[4]));
  auto d=mat(prhs[1],3,nd),c=mat(prhs[2],3,no),Q=mat(prhs[3],9,no),p=mat(prhs[4],3,np),a=mat(prhs[5],3,1);geom(p,np,a[0],a[1],a[2]);
  req(local_support(nd,no,np,d,c,Q,p,a[0],a[1],a[2],result(plhs,nd,no))==0);
 }else if(op==2){ // bounded continuous-angle search
  req(nrhs==14);int no=int(mxGetN(prhs[3])),np=int(mxGetN(prhs[5])),nr=int(mxGetN(prhs[10]));
  auto q=mat(prhs[1],3,1),w=mat(prhs[2],3,1),c=mat(prhs[3],3,no),Q=mat(prhs[4],9,no),parts=mat(prhs[5],3,np),a=mat(prhs[6],5,1),p=mat(prhs[7],3,1),v=mat(prhs[8],3,1),ref=mat(prhs[9],3,1),N=mat(prhs[10],3,nr),b=mat(prhs[11],nr,1),prev=mat(prhs[12],3,1),use=mat(prhs[13],1,1);geom(parts,np,a[0],a[1],a[2]);req(*use==0||*use==1);
  req(local_choose(no,np,nr,q,w,c,Q,parts,a[0],a[1],a[2],p,v,ref,N,b,prev,int(*use),a[3],a[4],result(plhs,7,1))==0);
 }else if(op==3){ // passage support rows
  req(nrhs==3);int n=int(mxGetN(prhs[1]));auto h=mat(prhs[1],4,n),s=mat(prhs[2],10,1);req(passage_native(n,h,s,result(plhs,7,1))==0);
 }else if(op==4){ // relevant obstacle selection
  req(nrhs==7);int no=int(mxGetN(prhs[1])),np=int(mxGetN(prhs[3]));auto c=mat(prhs[1],3,no),Q=mat(prhs[2],9,no),parts=mat(prhs[3],3,np),p=mat(prhs[4],3,1),e=mat(prhs[5],3,1),a=mat(prhs[6],3,1);geom(parts,np,a[0],a[1],a[2]);req(relevant_native(no,np,c,Q,parts,p,e,a,result(plhs,no,1))==0);
 }else if(op==5){ // local return corridor
  req(nrhs==10);int no=int(mxGetN(prhs[1])),np=int(mxGetN(prhs[3]));auto c=mat(prhs[1],3,no),Q=mat(prhs[2],9,no),parts=mat(prhs[3],3,np),p=mat(prhs[4],3,1),v=mat(prhs[5],3,1),ref=mat(prhs[6],3,1),vel=mat(prhs[7],3,1),e=mat(prhs[8],3,1),a=mat(prhs[9],7,1);geom(parts,np,a[4],a[5],a[6]);auto r=result(plhs,2,1);int k=corridor_native(no,np,c,Q,parts,p,v,ref,vel,e,a,r+1);req(k>=0);r[0]=k;
 }else if(op==6){ // quintic lateral jet and bounded next jerk
  req(nrhs==10);auto p=mat(prhs[1],3,1),v=mat(prhs[2],3,1),a=mat(prhs[3],3,1),ref=mat(prhs[4],3,1),vel=mat(prhs[5],3,1),d=mat(prhs[6],3,1),e=mat(prhs[7],3,1),goal=mat(prhs[8],3,1),par=mat(prhs[9],6,1);req(natural_guide(p,v,a,ref,vel,d,e,goal,par,result(plhs,6,1))==0);
 }else req(false);
}
