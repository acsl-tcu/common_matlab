#pragma once
#include "PM_TRANSLATION_CORE.hpp"
#include <algorithm>
inline bool pm_hlc_models(int mode,const double*x,const double*r,const double*p,const double*k,double h,double*d,double*y){
 const double m=p[0],ml=p[19],L=p[20],g=p[8]; const double fac[]={1,1,2,6,24};
 double e[2]={r[2]-(mode==4?x[12]:x[2]+L*x[8]),r[6]-(mode==4?x[13]:x[5]+L*x[11])},z[5];
 for(int n=0;n<5;n++){double v=k[0]*e[0]+k[1]*e[1];z[n]=(r[10+4*n]+v+(n==0?g:0))/fac[n];double a=e[0]+(mode==4?0:h*e[1]-h*h*v/2),b=e[1]-h*v;if(mode==4){a=e[1];b=-v;}e[0]=a;e[1]=b;}
 if(mode==4){for(int i=0;i<10;i++)d[i]=x[i+2];for(int i=0;i<2;i++){d[10+i]=r[24+i];for(int j=0;j<6;j++)d[10+i]+=k[2+6*i+j]*(r[4*j+i]-x[2*j+i]);}d[12]=x[13];d[13]=z[0]-g;
 double s[3]={-x[4],-x[5],-z[0]},sd[3]={-x[6],-x[7],-z[1]},sdd[3]={-x[8],-x[9],-2*z[2]},n=std::sqrt(pm_translation_dot3(s,s));if(!(n>0))return false;double q[3],w[3],a[3],xx[12];for(int i=0;i<3;i++)q[i]=s[i]/n;double nd=pm_translation_dot3(q,sd);for(int i=0;i<3;i++)w[i]=(sd[i]-q[i]*nd)/n;double ndd=pm_translation_dot3(w,sd)+pm_translation_dot3(q,sdd);for(int i=0;i<3;i++){double b=(sdd[i]-q[i]*ndd-2*w[i]*nd)/n;xx[i]=(i==2?x[12]:x[i])-L*q[i];xx[i+3]=(i==2?x[13]:x[i+2])-L*w[i];xx[i+6]=q[i];xx[i+9]=w[i];a[i]=(i==2?z[0]-g:x[i+4])-L*b;}double tmp[12];translation(1,xx,a,p,tmp,y);return true;}
 const double *q=x+6,*b=x+12,*w=x+15;double den=pm_translation_dot3(q,b);if(q[2]==0||den==0||z[0]==0)return false;
 double Q[5][3]={},B[3][3]={},al[5][3]={},F[3]={},Z[3]={},rad[3];for(int i=0;i<3;i++){Q[0][i]=q[i];Q[1][i]=x[9+i];B[0][i]=b[i];B[1][i]=w[i];rad[i]=-pm_translation_dot3(w,w)*b[i];B[2][i]=rad[i]/2;}
 for(int n=0;n<5;n++){for(int i=0;i<3;i++){for(int j=0;j<=n;j++)al[n][i]+=z[j]*Q[n-j][i];for(int j=1;j<=n;j++)al[n][i]-=Q[j][2]*al[n-j][i];al[n][i]/=q[2];}if(n>2)continue;double s=0;for(int j=0;j<=n;j++)s+=(j+1)*(n-j+1)*pm_translation_dot3(Q[j+1],Q[n-j+1]);Z[n]=z[n];for(int j=1;j<=n;j++)Z[n]-=Q[j][2]*Z[n-j];Z[n]/=q[2];double num=(m+ml)*Z[n]+m*L*s;for(int j=1;j<=n;j++){double a=0;for(int l=0;l<=j;l++)a+=pm_translation_dot3(Q[l],B[j-l]);num-=a*F[n-j];}F[n]=num/den;for(int i=0;i<3;i++){double c=0;for(int j=0;j<=n;j++)c+=F[j]*B[n-j][i];Q[n+2][i]=((m+ml)*al[n][i]-c)/(m*L*(n+1)*(n+2));}}
 if(F[0]==0)return false;double rhs[2];for(int i=0;i<2;i++){double v=r[24+i]-24*al[4][i];for(int j=0;j<6;j++){double a=j==0?x[i]+L*q[i]:j==1?x[i+3]+L*x[i+9]:al[j-2][i]*fac[j-2];v+=k[2+6*i+j]*(r[4*j+i]-a);}rhs[i]=v;}
 // Invert the two tangent-plane isomorphisms directly.
 double c[3]={rhs[0],rhs[1],0},a[3],u[3],scale=-m*L*q[2]/(z[0]*F[0]);double qc=pm_translation_dot3(q,c);for(int i=0;i<3;i++)a[i]=scale*(c[i]-q[i]*qc);double ba=pm_translation_dot3(b,a);for(int i=0;i<3;i++)u[i]=F[0]*b[i];translation(2,x,u,p,d,y);for(int i=0;i<3;i++){d[12+i]=w[i];d[15+i]=rad[i]+a[i]-b[i]*ba;}return true;
}
