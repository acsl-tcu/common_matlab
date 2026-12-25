// C ABI, C++17, fixed-size polynomial operations, no external dependencies.
#include <cmath>
#include <algorithm>
#include <cstring>
constexpr int N=12;
namespace mean167 {
struct V {double a[3]{};};
struct M {double a[9]{};};
V add(V a,V b){for(int i=0;i<3;i++)a.a[i]+=b.a[i];return a;}
V mul(V a,double s){for(double&v:a.a)v*=s;return a;}
M add(M a,M b){for(int i=0;i<9;i++)a.a[i]+=b.a[i];return a;}
M mul(M a,double s){for(double&v:a.a)v*=s;return a;}
double norm(V a){double z=0;for(double v:a.a)z+=v*v;return std::sqrt(z);}
double norm(M a){double z=0;for(double v:a.a)z+=v*v;return std::sqrt(z);}
M skew(V w){double x=w.a[0],y=w.a[1],z=w.a[2];return M{{0,-z,y,z,0,-x,-y,x,0}};}
M prod(M a,M b){M c;for(int i=0;i<3;i++)for(int j=0;j<3;j++)for(int k=0;k<3;k++)c.a[3*i+j]+=a.a[3*i+k]*b.a[3*k+j];return c;}
V prod(M a,V b){V c;for(int i=0;i<3;i++)for(int k=0;k<3;k++)c.a[i]+=a.a[3*i+k]*b.a[k];return c;}
V gyro(V c,V x,V y){V a;for(int i=0;i<3;i++)a.a[i]=c.a[i]*x.a[(i+1)%3]*y.a[(i+2)%3];return a;}
extern "C" double mean_zoh(const double* R,const double* w,const double* tau,const double* j,double H,double* out,int validate){
    M rs[N+1]; V ws[N+1],c,td;
    std::memcpy(rs[0].a,R,9*sizeof(double));std::memcpy(ws[0].a,w,3*sizeof(double));
    double jmin=j[0],jmax=j[0],cmax=0;
    for(int i=0;i<3;i++){c.a[i]=(j[(i+1)%3]-j[(i+2)%3])/j[i];td.a[i]=tau[i]/j[i];cmax=std::max(cmax,std::abs(c.a[i]));jmin=std::min(jmin,j[i]);jmax=std::max(jmax,j[i]);}
    for(int n=0;n<N;n++){
        V g;M gr;
        for(int i=0;i<=n;i++){g=add(g,gyro(c,ws[i],ws[n-i]));gr=add(gr,prod(rs[i],skew(ws[n-i])));}
        ws[n+1]=mul(add(g,n==0?td:V{}),H/(n+1));rs[n+1]=mul(gr,H/(n+1));
    }
    V wh;M rh;double wp=0;
    for(int i=0;i<=N;i++){wh=add(wh,ws[i]);rh=add(rh,rs[i]);wp+=norm(ws[i]);}
    V bd0=prod(rs[0],V{{w[1],-w[0],0}}),bd1=prod(rh,V{{wh.a[1],-wh.a[0],0}});
    for(int i=0;i<2;i++)out[i]=(bd1.a[i]-bd0.a[i])/H;
    if(!validate)return 0;
    double dw=0,dr=0;
    for(int n=0;n<=2*N;n++){
        V g;M gr;
        for(int i=std::max(0,n-N);i<=std::min(n,N);i++){g=add(g,gyro(c,ws[i],ws[n-i]));gr=add(gr,prod(rs[i],skew(ws[n-i])));}
        if(n==0)g=add(g,td);
        V e=add(n<N?mul(ws[n+1],n+1):V{},mul(g,-H));
        M er=add(n<N?mul(rs[n+1],n+1):M{},mul(gr,-H));
        dw+=norm(e);dr+=norm(er);
    }
    double energy=0,power=0;for(int i=0;i<3;i++){energy+=j[i]*w[i]*w[i];power+=tau[i]*tau[i]/j[i];}
    double W=std::max(wp,(std::sqrt(energy)+H*std::sqrt(power))/std::sqrt(jmin));
    double ew=std::exp(H*std::sqrt(2.)*cmax*W)*dw;
    double eR=H*ew+dr;
    return (ew+eR*norm(wh))/H;
}
// Bound iteration count. No dynamic allocation or nonlinear root retry.
extern "C" int solve_mean166(const double* R,const double* w,const double* j,double H,const double* uc,double tz,int count,double* out,double* residual){
 const double cy=(j[2]-j[0])/j[1],cx=(j[1]-j[2])/j[0];
 const double G[4]={-R[1],R[0],-R[4],R[3]};
 double det=G[0]*G[3]-G[1]*G[2];if(std::abs(det)<1e-12)return 0;
 const double gi[4]={G[3]/det,-G[1]/det,-G[2]/det,G[0]/det};
 double v[2];
 for(int i=0;i<2;i++)v[i]=R[3*i]*(1+cy)*w[2]*w[0]+R[3*i+1]*(1-cx)*w[2]*w[1]-R[3*i+2]*(w[0]*w[0]+w[1]*w[1]);
 double a[2]={gi[0]*(uc[0]-v[0])+gi[1]*(uc[1]-v[1]),gi[2]*(uc[0]-v[0])+gi[3]*(uc[1]-v[1])};
 double mu[2],tau[3]={0,0,tz}; int it=0;
 for(;it<count;it++){
   tau[0]=a[0]*j[0];tau[1]=a[1]*j[1];mean_zoh(R,w,tau,j,H,mu,0);
   double d0=uc[0]-mu[0],d1=uc[1]-mu[1];
   if(std::hypot(d0,d1)<=5e-9)break;
   a[0]+=gi[0]*d0+gi[1]*d1;a[1]+=gi[2]*d0+gi[3]*d1;
 }
 tau[0]=a[0]*j[0];tau[1]=a[1]*j[1];
 if(!std::isfinite(tau[0])||!std::isfinite(tau[1])||std::abs(tau[0])>1||std::abs(tau[1])>1)return 0;
 double e=mean_zoh(R,w,tau,j,H,mu,1);
 *residual=std::hypot(uc[0]-mu[0],uc[1]-mu[1])+e;
 std::memcpy(out,tau,3*sizeof(double));
 return std::min(count,it+1);
}
}
