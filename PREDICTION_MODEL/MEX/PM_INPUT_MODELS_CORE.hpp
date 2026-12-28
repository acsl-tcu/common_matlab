#pragma once
#include "PM_TRANSLATION_CORE.hpp"
inline void pm_input_models(int mode,const double*x,const double*u,const double*p,const double*k,double*d,double*y){
 double F[3];
 if(mode==3){const double*b=x+12,*w=x+15;for(int i=0;i<3;i++)F[i]=u[0]*b[i];translation(2,x,F,p,d,y);double h=pm_translation_dot3(b,u+1),s=pm_translation_dot3(w,w);for(int i=0;i<3;i++){d[12+i]=w[i];d[15+i]=u[1+i]-b[i]*(h+s);} }
 else if(mode==5){const double*q=x+6,*w=x+9;double L=p[20],az=u[10]+k[0]*(u[2]-x[2]-L*q[2])+k[1]*(u[6]-x[5]-L*w[2]);double A=(p[0]+p[19])*(az+p[8])/q[2]+p[0]*L*pm_translation_dot3(w,w);double h=pm_translation_dot3(q,u+28);for(int i=0;i<3;i++)F[i]=u[28+i]+q[i]*(A-h);translation(2,x,F,p,d,y);}
 else translation(mode,x,u,p,d,y);
}
