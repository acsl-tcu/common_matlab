#include <cmath>
#include <algorithm>
#include <limits>
// Inputs precomputed at setup: target retained rows, robust row offset and block bounds.
// This is bounded feasibility search, NOT a solver proving infeasibility or optimality.
extern "C" int bridge_candidate(const double* M,const double* b,const double* B,const double* eb,int n,int block,const double* Fz,const double* G,const double* nom,const double* lo,const double* hi,const double* scale,double* out,double* diag,int maxit){
  constexpr double limit=1.-1e-7-1e-9;
  if(n<=0||block<=0||maxit<0)return -1;
  for(int j=0;j<4;j++){if(!std::isfinite(nom[j])||!std::isfinite(lo[j])||!std::isfinite(hi[j])||lo[j]>hi[j]||!(scale[j]>0))return -1;out[j]=std::max(lo[j],std::min(hi[j],nom[j]));}
  int exact=0; double worst=0;
  for(int it=0;it<=maxit;it++){
    double x[16];for(int k=0;k<16;k++){x[k]=Fz[k];for(int j=0;j<4;j++)x[k]+=G[4*k+j]*out[j];if(!std::isfinite(x[k]))return -1;}
    worst=0.;int idx=-1;double sign=1.;
    for(int start=0,bl=0;start<n;start+=block,bl++){
      double ub=eb[bl];for(int k=0;k<16;k++)ub+=B[16*bl+k]*std::abs(x[k]);ub+=1e-12*(1+ub);
      if(!std::isfinite(ub))return -1;
      if(ub<=limit){worst=std::max(worst,ub);continue;}
      int end=std::min(start+block,n);exact+=end-start;
      for(int r=start;r<end;r++){double v=0.;for(int k=0;k<16;k++)v+=M[16*r+k]*x[k];double q=std::abs(v)+b[r]+1e-12*(1+ub);if(!std::isfinite(q))return -1;if(q>worst){worst=q;idx=r;sign=v>=0?1.:-1.;}}
    }
    diag[0]=1-worst;diag[1]=it;diag[2]=exact;
    if(worst<=limit)return it==0?1:2;
    if(idx<0||it==maxit)break;
    double a[4]={},den=0.;for(int j=0;j<4;j++){for(int k=0;k<16;k++)a[j]+=sign*M[16*idx+k]*G[4*k+j];den+=a[j]*a[j]*scale[j]*scale[j];}
    if(!(den>1e-30))break;
    // Slight interior slack avoids stalling exactly on one boundary.
    double step=(worst-limit+1e-8)/den;
    for(int j=0;j<4;j++)out[j]=std::max(lo[j],std::min(hi[j],out[j]-step*a[j]*scale[j]*scale[j]));
  }
  return 0;
}
// Target constraint cap on a segment from a feasible anchor toward an old source input.
extern "C" double bridge_segment_cap(const double* M,const double* b,const double* B,const double* eb,int n,int block,const double* Fz,const double* G,const double* anchor,const double* toward){
 constexpr double limit=1.-1e-7-2e-9;
 if(n<=0||block<=0)return 0.; double x[16],d[16];
 for(int k=0;k<16;k++){x[k]=Fz[k];d[k]=0.;for(int j=0;j<4;j++){x[k]+=G[4*k+j]*anchor[j];d[k]+=G[4*k+j]*(toward[j]-anchor[j]);}if(!std::isfinite(x[k])||!std::isfinite(d[k]))return 0.;}
 double cap=1.;
 for(int start=0,bl=0;start<n;start+=block,bl++){
  double ub=eb[bl];for(int k=0;k<16;k++)ub+=B[16*bl+k]*std::max(std::abs(x[k]),std::abs(x[k]+d[k]));
  if(!std::isfinite(ub))return 0.;if(ub+1e-12*(1+ub)<=limit)continue;
  for(int r=start;r<std::min(n,start+block);r++){
   double v=0.,s=0.;for(int k=0;k<16;k++){v+=M[16*r+k]*x[k];s+=M[16*r+k]*d[k];}
   double lim=limit-b[r]-1e-12*(1+std::abs(v)+std::abs(s)+b[r]);
   if(!std::isfinite(v)||!std::isfinite(s)||!std::isfinite(lim)||std::abs(v)>lim)return 0.;
   if(s>0.)cap=std::min(cap,(lim-v)/s);else if(s<0.)cap=std::min(cap,(-lim-v)/s);
  }
 }
 return std::clamp(cap,0.,1.);
}
