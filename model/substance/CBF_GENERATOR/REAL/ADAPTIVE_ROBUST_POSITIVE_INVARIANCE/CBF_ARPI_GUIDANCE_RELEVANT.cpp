#include <cmath>
#include <algorithm>
#include <limits>
extern "C" int local_support(int,int,int,const double*,const double*,const double*,const double*,double,double,double,double*);
static double dot3(const double*a,const double*b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
extern "C" int relevant_native(int no,int np,const double* c,const double* Q,const double* parts,const double* p,const double* e,const double* par,double* out){
 if(no<0||np<=0||std::abs(dot3(e,e)-1)>1e-8)return -1;
 for(int i=0;i<no;i++){const double* ci=c+3*i;const double* qi=Q+9*i;double h;
 if(local_support(1,1,np,e,ci,qi,parts,par[0],par[1],par[2],&h))return -1;
 out[i]=0;if(h<=dot3(e,p))continue;
 double r[3];for(int j=0;j<3;j++)r[j]=p[j]-ci[j];double l=dot3(e,r);for(int j=0;j<3;j++)r[j]-=l*e[j];double n=std::sqrt(dot3(r,r));
 if(n>1e-8){for(double& a:r)a/=n;if(local_support(1,1,np,r,ci,qi,parts,par[0],par[1],par[2],&h))return -1;if(dot3(r,p)>h+par[0])continue;}out[i]=1;
 }return 0;
}
