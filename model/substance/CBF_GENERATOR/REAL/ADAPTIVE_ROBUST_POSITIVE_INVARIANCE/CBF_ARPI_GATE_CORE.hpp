#pragma once
#include <cmath>
#include <algorithm>
#include <limits>
#include <cstddef>
// Column-major arrays, same hold and endpoint inequalities as MATLAB R2.
// No persistent state, no hardcoded plant parameter, no fast-math.
inline void rpi_gate_core(const double* v,const double* az,const double* B,
 const double* h0,const double* tail,const double* Q,const double* h,
 const double* lz,const double* U,const double* b,std::size_t n,double* d) {
 double f[16],hh[16],sf=0;
 for(int i=0;i<16;++i){double s=0;for(int j=0;j<4;++j)s+=B[i+16*j]*v[j];
 f[i]=az[i]+s;sf+=std::abs(f[i]);}
 for(int i=0;i<16;++i)hh[i]=h0[i]+tail[0]*sf;
 for(int l=0;l<9;++l)for(int i=0;i<16;++i){
 double s=0;for(int j=0;j<16;++j)s+=Q[i+16*j+256*l]*f[j];hh[i]+=std::abs(s);}
 d[0]=std::numeric_limits<double>::infinity();
 d[1]=-std::numeric_limits<double>::infinity();
 for(int i=0;i<16;++i){double x=h[i]-hh[i];if(!std::isfinite(x)){d[0]=-std::numeric_limits<double>::infinity();return;}d[0]=std::min(d[0],x);}
 if(d[0]<1e-10)return;
 double m=-std::numeric_limits<double>::infinity();
 for(std::size_t i=0;i<n;++i){double s=0;for(int j=0;j<4;++j)s+=U[i+n*j]*v[j];
 double x=std::abs(lz[i]+s)+b[i];if(!std::isfinite(x))return;m=std::max(m,x);}
 d[1]=1-m;
}

// Endpoint interval along v0 + alpha*d. Only used from a feasible anchor.
// A complete gate checks the adjacent grid points independently.
inline double rpi_ray_cap(const double* lz,const double* U,const double* b,
 const double* v0,const double* dir,std::size_t n){
 double cap=1.0;
 for(std::size_t i=0;i<n;++i){
  double a=0,s=0;
  for(int j=0;j<4;++j){a+=U[i+n*j]*v0[j];s+=U[i+n*j]*dir[j];}
  a+=lz[i];double r=1.0-1e-7-b[i];
  if(!std::isfinite(a)||!std::isfinite(s)||!std::isfinite(r)||std::abs(a)>r+1e-12)
   return std::numeric_limits<double>::quiet_NaN();
  if(s>0)cap=std::min(cap,(r-a)/s);
  else if(s<0)cap=std::min(cap,(-r-a)/s);
 }
 return std::max(0.0,std::min(1.0,cap));
}
