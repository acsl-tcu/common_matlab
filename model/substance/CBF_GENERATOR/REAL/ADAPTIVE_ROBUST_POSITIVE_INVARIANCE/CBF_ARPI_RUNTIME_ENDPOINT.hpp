#pragma once
#include <cmath>
#include <algorithm>
#include <limits>
// Packed row-major L/U and certified block maxima. No dynamic allocation.
// Returned margin is a LOWER bound (not necessarily the exact minimum).
// Roundoff padding is tied to absolute term magnitudes. Ambiguous cases
// are never accepted here; caller uses the existing full gate.
inline int arpi_endpoint(const double* L,const double* U,const double* b,int n,
 const double* G,int gs,const double* z,const double* v,double* o){
 o[0]=-INFINITY;o[1]=o[2]=0;
 for(int j=0;j<16;j++)if(!std::isfinite(z[j]))return 0;
 for(int j=0;j<4;j++)if(!std::isfinite(v[j]))return 0;
 double upper=0;int skipped=0,exact=0;
 constexpr double limit=1.-1e-7-1e-9;
 for(int i=0,k=0;i<n;i+=gs,++k){
  int end=std::min(n,i+gs);const double* g=G+21*k;
  double bound=g[20];if(!std::isfinite(bound)||bound<0)return 0;
  for(int j=0;j<16;j++){if(!std::isfinite(g[j])||g[j]<0)return 0;bound+=g[j]*std::abs(z[j]);}
  for(int j=0;j<4;j++){if(!std::isfinite(g[16+j])||g[16+j]<0)return 0;bound+=g[16+j]*std::abs(v[j]);}
  if(!std::isfinite(bound))return 0;
  const double pad=1e-12*(1.+bound);double ub=bound+pad;
  if(!std::isfinite(ub))return 0;
  if(ub<=limit){upper=std::max(upper,ub);skipped+=end-i;continue;}
  for(int r=i;r<end;r++){
   double l=0,u=0;for(int j=0;j<16;j++)l+=L[16*r+j]*z[j];
   for(int j=0;j<4;j++)u+=U[4*r+j]*v[j];
   double x=std::abs(l+u)+b[r]+pad;
   if(!std::isfinite(x)||b[r]<0||x>limit)return 0;
   upper=std::max(upper,x);++exact;
  }
 }
 o[0]=1.-upper;o[1]=skipped;o[2]=exact;return 1;
}
