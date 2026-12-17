#include <cmath>
#include <algorithm>
#include <limits>
#include <cmath>
#include <algorithm>
#include <limits>
extern "C" int local_support(int,int,int,const double*,const double*,const double*,const double*,double,double,double,double*);
static double dot3(const double*a,const double*b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
// Return 1 if proposal is separated, 0 if not, -1 on invalid inputs.
// Performance proposal only; not an input safety certificate.
extern "C" int corridor_native(int no,int np,const double* centers,const double* shapes,const double* parts,
 const double* p,const double* v,const double* ref,const double* vel,const double* e,const double* par,double* out){
 const double H=par[0],J=par[1],A=par[2],R=par[3],ep=par[4],clear=par[5],theta=par[6];
 if(no<0||np<=0||!(H>0&&J>0&&A>0&&R>=0&&ep>=0)||std::abs(dot3(e,e)-1)>1e-8)return -1;
 double off[3],seg[3],goal[3];for(int i=0;i<3;i++)off[i]=ref[i]-p[i];double along=dot3(e,off);for(int i=0;i<3;i++)off[i]-=along*e[i];
 double dist=std::sqrt(dot3(off,off));double T=std::max({H,std::cbrt(60*dist/(.9*J)),std::sqrt((10/std::sqrt(3.))*dist/A)});
 double reach=std::min(R,std::max({0.,dot3(e,v),dot3(e,vel)})*T);for(int i=0;i<3;i++){goal[i]=p[i]+off[i]+e[i]*reach;seg[i]=goal[i]-p[i];}
 double ss=dot3(seg,seg),margin=std::numeric_limits<double>::infinity();
 for(int j=0;j<no;j++){const double*c=centers+3*j;double n[3];for(int i=0;i<3;i++)n[i]=c[i]-p[i];double t=std::clamp(dot3(seg,n)/std::max(ss,1e-30),0.,1.);for(int i=0;i<3;i++)n[i]=p[i]+t*seg[i]-c[i];double nn=std::sqrt(dot3(n,n));if(nn<1e-12){out[0]=-std::numeric_limits<double>::infinity();return 0;}for(double& x:n)x/=nn;double h;if(local_support(1,1,np,n,c,shapes+9*j,parts,ep,clear,theta,&h))return -1;double m=std::min(dot3(n,p),dot3(n,goal))-h-.6*ep;if(!std::isfinite(m))return -1;margin=std::min(margin,m);}
 out[0]=margin;return margin>0?1:0;
}
