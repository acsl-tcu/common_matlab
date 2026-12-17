// Bounded-work raw-input gate; no allocations, same robust inequalities.
#include <cmath>
#include <algorithm>
#include <limits>
static double dot(const double*a,const double*b,int n){double s=0;for(int i=0;i<n;++i)s+=a[i]*b[i];return s;}
extern "C" int raw_fast(const double*L,const double*U,const double*b,int nr,const double*A,const double*B,const double*Q,int nq,const double*h0,const double*hh,double tail,const double*ct,const double*DU,const double*lo,const double*hi,const double*z,const double*trim,const double*u,const double*groups,int gs,double*out){
 double v[4],f[16],sf=0,margin=INFINITY;
 for(int i=0;i<4;++i){v[i]=u[i]-trim[i];double lb=std::max(lo[i]+DU[i],trim[i]-ct[i]+DU[i]),ub=std::min(hi[i]-DU[i],trim[i]+ct[i]-DU[i]);if(!std::isfinite(u[i])||!std::isfinite(v[i])||u[i]<lb||u[i]>ub)return 0;margin=std::min({margin,ct[i]-DU[i]-std::abs(v[i]),u[i]-lo[i]-DU[i],hi[i]-DU[i]-u[i]});}
 for(int i=0;i<16;++i){f[i]=dot(A+16*i,z,16)+dot(B+4*i,v,4);sf+=std::abs(f[i]);}double hold=INFINITY;
 for(int i=0;i<16;++i){double x=std::abs(z[i])+h0[i]+tail*sf;for(int j=0;j<nq;++j)x+=std::abs(dot(Q+256*j+16*i,f,16));double hm=hh[i]-x;if(!std::isfinite(hm)||hm<1e-10)return 0;hold=std::min(hold,hm);}
 double ep=INFINITY;int skipped=0;
 for(int start=0,k=0;start<nr;start+=gs,++k){int end=std::min(nr,start+gs);const double*g=groups+21*k;double bound=g[20];for(int i=0;i<16;++i)bound+=g[i]*std::abs(z[i]);for(int i=0;i<4;++i)bound+=g[16+i]*std::abs(v[i]);bound+=1e-12*(1+std::abs(bound));if(std::isfinite(bound)&&bound<=1-1e-7-1e-9){ep=std::min(ep,1-bound);skipped+=end-start;continue;}
  for(int i=start;i<end;++i){double x=std::abs(dot(L+16*i,z,16)+dot(U+4*i,v,4))+b[i];if(!std::isfinite(x)||x>1-1e-7)return 0;ep=std::min(ep,1-x);}}
 // Do not claim a more favorable exact margin than computed; near-edge
 // arithmetic is delegated to the original selector (performance only).
 if(std::min({hold,ep,margin})<1e-9)return 0;
 out[0]=std::min({hold,ep,margin})-1e-13;out[1]=skipped;out[2]=nr-skipped;return 1;
}
