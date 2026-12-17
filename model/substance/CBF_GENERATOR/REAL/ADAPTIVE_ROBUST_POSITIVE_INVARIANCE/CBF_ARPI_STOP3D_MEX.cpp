// MATLAB bridge for the independently tested native 3D stopping-plan kernel.
// Mode 9 native proposal. Independent MATLAB region gate is mandatory.
// Built by generate_CBF_REAL_ADAPTIVE_RPI.
#include "mex.h"
#include "CBF_ARPI_STOP3D_CORE.hpp"
#include <climits>
static const double* checked(const mxArray* a,mwSize rows,mwSize cols){
 if(!mxIsDouble(a)||mxIsComplex(a)||mxIsSparse(a)||mxGetM(a)!=rows||mxGetN(a)!=cols) mexErrMsgIdAndTxt("CBFARPI:Stop3DShape","Unexpected native stop3D argument shape.");
 const double*p=mxGetPr(a);for(mwSize i=0;i<rows*cols;++i)if(!std::isfinite(p[i]))mexErrMsgIdAndTxt("CBFARPI:Stop3DFinite","Nonfinite native stop3D argument.");return p;
}
void mexFunction(int nlhs,mxArray* plhs[],int nrhs,const mxArray* prhs[]){
 if(nrhs==3&&nlhs==1){
  mwSize k=mxGetN(prhs[0]);if(k>static_cast<mwSize>(INT_MAX))mexErrMsgIdAndTxt("CBFARPI:Normals","Too many normals.");
  const double*d=checked(prhs[0],3,k),*W=checked(prhs[1],3,3),*lam=checked(prhs[2],3,1);
  for(int j=0;j<3;++j)if(!(lam[j]>0))mexErrMsgIdAndTxt("CBFARPI:Normals","Nonpositive shape eigenvalue.");
  double Wr[9];for(int i=0;i<3;++i)for(int j=0;j<3;++j)Wr[3*i+j]=W[i+3*j];
  std::vector<double> dr(3*k);for(mwSize i=0;i<k;++i)for(int j=0;j<3;++j)dr[k*j+i]=d[3*i+j];
  plhs[0]=mxCreateDoubleMatrix(3,k,mxREAL);normals_native(dr.data(),lam,Wr,static_cast<int>(k),mxGetPr(plhs[0]));return;
 }
 // Performance-only intent hull: current p,v,a and design, no safety admission.
 if(nrhs==5&&nlhs==1){
  const double*p=checked(prhs[0],3,1),*v=checked(prhs[1],3,1),*a=checked(prhs[2],3,1),*d=checked(prhs[3],10,1),*parts=checked(prhs[4],3,3);
  if(!(d[0]>0&&d[1]>0&&d[2]>0&&d[3]>0&&d[4]>0&&d[5]>=0&&d[6]>=0&&d[6]<1.5707963267948966&&d[7]>=0&&d[8]>0))mexErrMsgIdAndTxt("CBFARPI:IntentParams","Invalid intent parameters.");
  double pr[9];for(int i=0;i<3;++i){for(int j=0;j<3;++j)pr[3*i+j]=parts[i+3*j];if(pr[3*i]<0||pr[3*i+1]<0||pr[3*i+2]<0)mexErrMsgIdAndTxt("CBFARPI:IntentParts","Invalid intent physical cover.");}
  Plan plan;if(!makeplan(read(v),read(a),d,true,plan)&&!makeplan(read(v),read(a),d,false,plan)){plhs[0]=mxCreateDoubleMatrix(3,0,mxREAL);return;}
  double verts[111],stats[2];reg(read(p),read(v),read(a),plan,d,pr,verts,stats);
  for(double x:verts)if(!std::isfinite(x)){plhs[0]=mxCreateDoubleMatrix(3,0,mxREAL);return;}
  plhs[0]=mxCreateDoubleMatrix(3,37,mxREAL);for(int i=0;i<37;++i)for(int j=0;j<3;++j)mxGetPr(plhs[0])[3*i+j]=verts[37*j+i];return;
 }
 if(nrhs!=11||nlhs!=5)mexErrMsgIdAndTxt("CBFARPI:Stop3DArgs","Expected p,v,a,n,e,des,N,b,parameters,parts,horizon and five outputs.");
 const double*p=checked(prhs[0],3,1),*v=checked(prhs[1],3,1),*a=checked(prhs[2],3,1),*nm=checked(prhs[3],4,1),*em=checked(prhs[4],3,4),*des=checked(prhs[5],3,1);
 mwSize m=mxGetM(prhs[6]);if(m>static_cast<mwSize>(INT_MAX)||m%3)mexErrMsgIdAndTxt("CBFARPI:Stop3DRows","Require three plane rows per detected cover part.");
 const double*N=checked(prhs[6],m,3),*b=checked(prhs[7],m,1),*d=checked(prhs[8],10,1),*parts=checked(prhs[9],3,3),*h=checked(prhs[10],1,1);
 if(!(d[0]>0&&d[1]>0&&d[2]>0&&d[3]>0&&d[4]>0&&d[5]>=0&&d[6]>=0&&d[6]<1.5707963267948966&&d[7]>=0&&d[8]>0&&*h>=0&&*h<=INT_MAX&&*h==std::floor(*h)))mexErrMsgIdAndTxt("CBFARPI:Stop3DParameters","Invalid native stop3D parameters.");
 int n[4],sum=0,no[4]={};double e[12],ep[12]={},pr[9],out[12]={},diag[18]={};
 for(int i=0;i<4;++i){if(nm[i]<0||nm[i]>4096||nm[i]!=std::floor(nm[i]))mexErrMsgIdAndTxt("CBFARPI:Stop3DPlan","Invalid stopping interval.");n[i]=static_cast<int>(nm[i]);sum+=n[i];for(int j=0;j<3;++j)e[4*j+i]=em[3*i+j];}
 if(sum>4096)mexErrMsgIdAndTxt("CBFARPI:Stop3DPlan","Stopping horizon exceeds model contract.");
 for(int i=0;i<3;++i){for(int j=0;j<3;++j)pr[3*i+j]=parts[i+3*j];if(pr[3*i]<0||pr[3*i+1]<0||pr[3*i+2]<0)mexErrMsgIdAndTxt("CBFARPI:Stop3DParts","Invalid physical cover.");}
 std::vector<double> rows(3*m);for(mwSize i=0;i<m;++i){double s=0;for(int j=0;j<3;++j){rows[3*i+j]=N[i+m*j];s+=rows[3*i+j]*rows[3*i+j];}if(std::abs(s-1)>1e-8)mexErrMsgIdAndTxt("CBFARPI:Stop3DNormal","Plane normal is not a unit vector.");}
 int r=fused_update(p,v,a,n,e,des,rows.data(),b,static_cast<int>(m),d,pr,static_cast<int>(*h),out,no,ep,diag);
 plhs[0]=mxCreateDoubleScalar(r);plhs[1]=mxCreateDoubleMatrix(12,1,mxREAL);plhs[2]=mxCreateDoubleMatrix(4,1,mxREAL);plhs[3]=mxCreateDoubleMatrix(3,4,mxREAL);plhs[4]=mxCreateDoubleMatrix(18,1,mxREAL);
 std::copy(out,out+12,mxGetPr(plhs[1]));for(int i=0;i<4;++i){mxGetPr(plhs[2])[i]=no[i];for(int j=0;j<3;++j)mxGetPr(plhs[3])[3*i+j]=ep[4*j+i];}std::copy(diag,diag+18,mxGetPr(plhs[4]));
}
