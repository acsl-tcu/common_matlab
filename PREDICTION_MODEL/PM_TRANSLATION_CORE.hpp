#pragma once
#include <cmath>
inline double pm_translation_dot3(const double*a,const double*b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline void translation(int mode,const double*x,const double*u,const double*p,double*d,double*y){
 const double *q=x+6,*w=x+9; double m=p[0],ml=p[19],L=p[20],g[3]={0,0,-p[8]},a[3],F[3],v[3]; double s=pm_translation_dot3(w,w),T;
 if(mode==1){for(int i=0;i<3;i++)a[i]=u[i];}else{double A=pm_translation_dot3(q,u);for(int i=0;i<3;i++)a[i]=g[i]+(u[i]-q[i]*A)/m+q[i]*(A+ml*L*s)/(m+ml);}
 for(int i=0;i<3;i++)v[i]=g[i]-a[i]; double h=pm_translation_dot3(q,v);T=ml*(h+L*s);
 for(int i=0;i<3;i++){F[i]=mode==1?m*(a[i]-g[i])-T*q[i]:u[i];d[i]=x[i+3];d[i+3]=a[i];d[i+6]=w[i];d[i+9]=-s*q[i]+(v[i]-q[i]*h)/L;
 y[i]=x[i];y[3+i]=x[3+i];y[6+i]=a[i];y[9+i]=x[i]+L*q[i];y[12+i]=x[3+i]+L*w[i];y[15+i]=a[i]+L*d[9+i];y[18+i]=q[i];y[21+i]=w[i];y[24+i]=F[i];}y[27]=T;
}
