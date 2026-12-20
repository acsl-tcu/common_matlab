
#include <cmath>
extern "C" int chart_native(const double*,const double*,const double*,const double*,double,double*);
extern "C" int input_prepare(const double* X,const double* p,const double* v,const double* a,double g,double vehicle,double mass,const double* K,double* out){
 if(!std::isfinite(g)||g<=0||!std::isfinite(vehicle)||vehicle<=0||!std::isfinite(mass)||mass<0)return 0;
 if(chart_native(X,p,v,a,g,out)!=0)return 0;
 double az=a[2]+g;
 out[16]=(vehicle+mass)*std::sqrt(a[0]*a[0]+a[1]*a[1]+az*az);
 for(int i=1;i<4;i++)out[16+i]=0;
 for(int i=0;i<4;i++){double t=0;for(int j=0;j<16;j++)t+=K[16*i+j]*out[j];out[20+i]=out[16+i]+t;}
 for(int i=0;i<24;i++)if(!std::isfinite(out[i]))return 0;
 return 1;
}
