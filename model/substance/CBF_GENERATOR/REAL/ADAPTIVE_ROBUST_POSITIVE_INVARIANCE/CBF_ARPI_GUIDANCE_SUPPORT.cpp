#include <cmath>
#include <algorithm>
#include <limits>
// Packed row-major arrays. Pure support math; no new safety assumptions.
extern "C" int local_support(int nd, int no, int np, const double* dirs,
 const double* centers,const double* shapes,const double* parts,
 double ep,double clear,double theta,double* out){
 if(nd<0||no<0||np<=0)return 1;
 const double dq=2*std::sin(theta/2), ss=std::sin(theta),cc=1-std::cos(theta);
 for(int i=0;i<nd;++i){
  const double* n=dirs+3*i; double nz=n[2],nxy=std::hypot(n[0],n[1]);
  double r=-std::numeric_limits<double>::infinity();
  for(int k=0;k<np;++k){
   double si=parts[3*k],base=parts[3*k+1],delta=parts[3*k+2],z=std::min(1.,std::abs(nz)+dq);
   double old=si*dq+std::sqrt(base+delta*z*z),rad=std::sqrt(base+delta),rh=std::sqrt(base+delta*ss*ss);
   double cable=si*(ss*nxy+cc*std::max(nz,0.));
   r=std::max(r,ep+clear+std::min(old,cable+std::min(rad,rh*nxy+rad*std::abs(nz)))-si*nz);
  }
  for(int j=0;j<no;++j){
   const double* c=centers+3*j;const double* Q=shapes+9*j; double dot=0.,quad=0.;
   for(int k=0;k<3;++k){dot+=n[k]*c[k];for(int l=0;l<3;++l)quad+=n[k]*Q[3*k+l]*n[l];}
   out[j*nd+i]=dot+std::sqrt(std::max(0.,quad))+r;
  }
 }
 return 0;
}
// Same 32 angular samples, four minima, twelve golden-section refinements.
// Basis, geometry and limits are supplied by caller, never inferred from map.
extern "C" int local_choose(int no,int np,int nr,const double* q,const double* w,
 const double* centers,const double* shapes,const double* parts,double ep,double clear,double theta,
 const double* p,const double* v,const double* ref,const double* N,const double* b,const double* prev,int useprev,
 double amax,double ground,double* out){
 if(no<=0||np<=0||nr<0||amax<=0)return 1;
 const double pi=std::acos(-1.), h=2*pi/32, gold=(std::sqrt(5.)-1)/2;
 const double dq=2*std::sin(theta/2),ss=std::sin(theta),cc=1-std::cos(theta);
 auto dot=[](const double* a,const double* b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];};
 auto cost=[&](double th,double* result){
  double d[3],g[3];for(int k=0;k<3;++k)d[k]=std::cos(th)*q[k]+std::sin(th)*w[k];
  double nz=d[2],nxy=std::hypot(d[0],d[1]),r=-std::numeric_limits<double>::infinity();
  for(int k=0;k<np;++k){double si=parts[3*k],base=parts[3*k+1],delta=parts[3*k+2],z=std::min(1.,std::abs(nz)+dq);double old=si*dq+std::sqrt(base+delta*z*z),rad=std::sqrt(base+delta),rh=std::sqrt(base+delta*ss*ss);double cable=si*(ss*nxy+cc*std::max(nz,0.));r=std::max(r,ep+clear+std::min(old,cable+std::min(rad,rh*nxy+rad*std::abs(nz)))-si*nz);}
  double off=-std::numeric_limits<double>::infinity();for(int j=0;j<no;++j){const double* Q=shapes+9*j;double quad=0.;for(int k=0;k<3;++k)for(int l=0;l<3;++l)quad+=d[k]*Q[k*3+l]*d[l];off=std::max(off,dot(d,centers+3*j)+std::sqrt(std::max(0.,quad))+r);}
  double dist=std::max(0.,off+.6*ep-dot(d,p));for(int k=0;k<3;++k)g[k]=p[k]+d[k]*dist;
  double vi=0.;for(int j=0;j<nr;++j)vi+=std::max(0.,b[j]-dot(N+3*j,g));double dv=std::max(0.,-dot(d,v));double f=dist+2*std::max(0.,off+.6*ep-dot(d,ref))+2*vi+dv*dv/(2*amax);if(useprev)f+=.65*(1-dot(d,prev));if(g[2]<ground||dist<1e-8)f=1e6;
  if(result){result[0]=f;for(int k=0;k<3;++k){result[1+k]=g[k];result[4+k]=d[k];}}return f;
 };
 double th[32],f[32];int ids[32],n=0,imin=0;for(int i=0;i<32;++i){th[i]=i*h-pi;f[i]=cost(th[i],nullptr);if(f[i]<f[imin])imin=i;}
 for(int i=0;i<32;++i)if(f[i]<=f[(i+31)%32]&&f[i]<=f[(i+1)%32])ids[n++]=i;
 if(!n)ids[n++]=imin;
 std::stable_sort(ids,ids+n,[&](int i,int j){return f[i]<f[j];});n=std::min(n,4);
 double lo[4],hi[4],tmp[7];for(int i=0;i<n;++i){lo[i]=th[ids[i]]-h;hi[i]=th[ids[i]]+h;}
 for(int k=0;k<12;++k)for(int i=0;i<n;++i){double x=hi[i]-gold*(hi[i]-lo[i]),y=lo[i]+gold*(hi[i]-lo[i]);if(cost(x,nullptr)<=cost(y,nullptr))hi[i]=y;else lo[i]=x;}
 out[0]=std::numeric_limits<double>::infinity();for(int j=0;j<2;++j)for(int i=0;i<n;++i){cost(j?(lo[i]+hi[i])/2:th[ids[i]],tmp);if(tmp[0]<out[0])std::copy(tmp,tmp+7,out);}return 0;
}
