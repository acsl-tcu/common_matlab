#include <cmath>
#include <algorithm>
static double dot(const double*a,const double*b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
static void cross(const double*a,const double*b,double*c){c[0]=a[1]*b[2]-a[2]*b[1];c[1]=a[2]*b[0]-a[0]*b[2];c[2]=a[0]*b[1]-a[1]*b[0];}
// This is the existing Python 16-state chart, not a new control law.
extern "C" int chart_native(const double*X,const double*p,const double*v,const double*a,double g,double*z){
 if(!(g>0))return -1;for(int i=0;i<19;i++)if(!std::isfinite(X[i]))return -1;for(int i=0;i<3;i++)if(!std::isfinite(p[i])||!std::isfinite(v[i])||!std::isfinite(a[i]))return -1;
 double qnorm=X[0]*X[0]+dot(X+1,X+1),cnorm=dot(X+13,X+13);
 if(std::abs(qnorm-1)>1e-8||std::abs(cnorm-1)>1e-8)return -2;
 double s[3]={a[0],a[1],a[2]+g};double q[4]={std::sqrt(dot(s,s))+s[2],-s[1],s[0],0};double l=std::sqrt(q[0]*q[0]+dot(q+1,q+1));if(l<=1e-14)return -1;for(double& x:q)x/=l;
 double w=q[0],x=q[1],y=q[2],h=q[3],r0=w*w-dot(q+1,q+1);double R[9]={r0+2*x*x,2*x*y-2*w*h,2*x*h+2*w*y,2*y*x+2*w*h,r0+2*y*y,2*y*h-2*w*x,2*h*x-2*w*y,2*h*y+2*w*x,r0+2*h*h};
 double neg[3]={-x,-y,-h},cr[3];cross(neg,X+1,cr);double scalar=w*X[0]-dot(neg,X+1),sgn=scalar<0?-1:1;
 // Same chart branch as CBF_ARPI_ERROR_STATE.m: no false alias of upward cable.
 double c3=R[2]*X[13]+R[5]*X[14]+R[8]*X[15];
 if(!(std::abs(scalar)>.5&&c3<-.5))return -3;
 double dp[3],dv[3],cd[3];for(int i=0;i<3;i++){dp[i]=X[7+i]-p[i];dv[i]=X[10+i]-v[i];z[6+i]=2*sgn*(w*X[1+i]+X[0]*neg[i]+cr[i]);z[9+i]=X[4+i];}cross(X+16,X+13,cd);
 for(int i=0;i<3;i++){z[i]=z[3+i]=0;for(int j=0;j<3;j++){z[i]+=R[3*j+i]*dp[j];z[3+i]+=R[3*j+i]*dv[j];}if(i<2){z[12+i]=z[14+i]=0;for(int j=0;j<3;j++){z[12+i]+=R[3*j+i]*X[13+j];z[14+i]+=R[3*j+i]*cd[j];}}}
 return 0;
}
