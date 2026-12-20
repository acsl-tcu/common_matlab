#include <algorithm>
#include <cmath>
// C ABI research kernel, arrays of N completed hold force integrals.
extern "C" int mass_window(const double* I,const double* P,double rate,double H,double m,double g,double dv,double ev,const double* Blo,const double* Bhi,int N,double* out){
 if(!I||!P||!Blo||!Bhi||!out||N<1||!std::isfinite(rate)||!std::isfinite(H)||!std::isfinite(m)||!std::isfinite(g)||!std::isfinite(dv)||!std::isfinite(ev)||rate<0||H<=0||m<=0||g<=0||ev<0)return -2;
 if(!std::isfinite(I[0])||!std::isfinite(I[1])||!std::isfinite(P[0])||!std::isfinite(P[1])||P[0]<0||P[1]<P[0]||I[0]<P[0]||I[1]>P[1]||I[0]>I[1])return -2;
 double sum=0;for(int i=0;i<N;i++){if(!std::isfinite(Blo[i])||!std::isfinite(Bhi[i])||Blo[i]<0||Bhi[i]<Blo[i])return -2;sum+=Bhi[i];}
 const double dt=N*H,yl=dv+g*dt-ev,yu=dv+g*dt+ev,tol=1e-12*(1+std::abs(yl)+std::abs(yu)+sum/m);
 double L=std::max(P[0],I[0]-rate*dt),U=std::min(P[1],I[1]+rate*dt);
 auto lower=[&](double x){double s=0;for(int i=0;i<N;i++)s+=Blo[i]/(m+std::min(P[1],x+rate*H*(N-i)));return s;};
 auto upper=[&](double x){double s=0;for(int i=0;i<N;i++)s+=Bhi[i]/(m+std::max(P[0],x-rate*H*(N-i)));return s;};
 if(lower(U)>yu+tol||upper(L)<yl-tol)return -1;
 if(lower(L)>yu+tol){double a=L,b=U;for(int i=0;i<48;i++){double x=(a+b)/2;if(lower(x)>yu+tol)a=x;else b=x;}L=a;}
 if(upper(U)<yl-tol){double a=L,b=U;for(int i=0;i<48;i++){double x=(a+b)/2;if(upper(x)<yl-tol)b=x;else a=x;}U=b;}
 if(L>U)return -1;out[0]=L;out[1]=U;return 1;
}
