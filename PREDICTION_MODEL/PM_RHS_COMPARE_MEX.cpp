#ifdef MATLAB_MEX_FILE
#include "mex.h"
#endif
#include <array>
#include <random>
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <stdexcept>
#include <cstdint>
struct F { static constexpr int64_t p=1000000007; int64_t v; F(int64_t x=0):v((x%p+p)%p){} F operator-()const{return F(-v);} friend F operator+(F a,F b){return F(a.v+b.v);} friend F operator-(F a,F b){return F(a.v-b.v);} friend F operator*(F a,F b){return F(a.v*b.v);} friend F operator/(F a,F b){if(!b.v)throw std::runtime_error("pole"); F r=1;for(int64_t n=p-2;n;n>>=1,b=b*b)if(n&1)r=r*b;return a*r;} };
template<class T>T pw(T a,int n){T r=1;while(n--)r=r*a;return r;}
#include "original.hpp"
template<class T>using V=std::array<T,3>;
template<class T>V<T> add(V<T>a,V<T>b){return {a[0]+b[0],a[1]+b[1],a[2]+b[2]};}
template<class T>V<T> mul(T k,V<T>a){return {k*a[0],k*a[1],k*a[2]};}
template<class T>T dot(V<T>a,V<T>b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
template<class T>V<T> cross(V<T>a,V<T>b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
template<class T>void eval(const T*x,T*out,T*ref){V<T>a={x[0],x[1],x[2]},e={0,0,1}; T d=1+dot(a,a),Q0=(1-dot(a,a))/d; V<T> Q=mul(T(2)/d,a); T S=x[3],U=x[4],den=1+S*S+U*U; V<T> q={2*S/den,2*U/den,(S*S+U*U-1)/den}; V<T> W={x[5],x[6],-(q[0]*x[5]+q[1]*x[6])/q[2]},o={x[7],x[8],x[9]},J={x[13],x[14],x[15]};T m=x[10],ml=x[11],L=x[12];auto rot=[&](V<T>v){return add(add(mul(Q0*Q0-dot(Q,Q),v),mul(T(2)*dot(Q,v),Q)),mul(T(2)*Q0,cross(Q,v)));}; V<T> jo={J[0]*o[0],J[1]*o[1],J[2]*o[2]},c=cross(o,jo);for(int i=0;i<3;i++)c[i]=-c[i]/J[i]; V<T> B[3]={rot(e),rot(cross(o,e)),mul(T(1)/T(2),rot(add(cross(c,e),cross(o,cross(o,e)))))}; V<T>C[5]={q,cross(W,q)},al[5]={};T Z[5]={},f[3]={};int fac[]={1,1,2,6,24};for(int n=0;n<5;n++){Z[n]=x[16+n]/T(fac[n]);for(int j=1;j<=n;j++)Z[n]=Z[n]-C[j][2]*Z[n-j];Z[n]=Z[n]/q[2];for(int j=0;j<=n;j++)al[n]=add(al[n],mul(Z[j],C[n-j]));if(n>2)continue;T ss=0;for(int j=0;j<=n;j++)ss=ss+T((j+1)*(n-j+1))*dot(C[j+1],C[n-j+1]);T num=(m+ml)*Z[n]+m*L*ss;for(int j=1;j<=n;j++)for(int k=0;k<=j;k++)num=num-dot(C[k],B[j-k])*f[n-j];f[n]=num/dot(q,B[0]);V<T> force={};for(int j=0;j<=n;j++)force=add(force,mul(f[j],B[n-j]));C[n+2]=mul(T(1)/(m*L*T((n+1)*(n+2))),add(mul(m+ml,al[n]),mul(T(-1),force)));}T h[19]={Q0,Q[0],Q[1],Q[2],o[0],o[1],o[2],0,0,0,0,0,0,q[0],q[1],q[2],W[0],W[1],W[2]},r[28]={},vf[6]={},vs[3]={},p[9]={m,J[0],J[1],J[2],x[21],ml,L,0,0};for(int i=0;i<5;i++){r[10+4*i]=x[22+i];vf[i]=x[16+i]-r[10+4*i]-(i==0?p[4]:T(0));}r[24]=x[27];r[25]=x[28];vs[0]=x[29];vs[1]=x[30];original(h,r,vf,vs,p,out);for(int i=0;i<2;i++)ref[i]=r[24+i]+vs[i]-T(24)*al[4][i];}
void run(int n){std::mt19937_64 rng(20261228);int good=0,poles=0,bad=0,ng=0;double err=0;for(int k=0;k<n;k++){F x[31],a[2],b[2];for(auto &v:x)v=F(rng()%F::p);try{eval(x,a,b);good++;if(a[0].v!=b[0].v||a[1].v!=b[1].v)bad++;}catch(const std::runtime_error&){poles++;}double y[31],c[2],d[2];for(auto &v:y)v=double(rng()%10001)/50000.-.1; y[10]=.8;y[11]=.14;y[12]=2;y[13]=.02;y[14]=.03;y[15]=.04;y[16]=9.81;y[21]=9.81;eval(y,c,d);if(std::isfinite(c[0])&&std::isfinite(c[1])&&std::isfinite(d[0])&&std::isfinite(d[1])){ng++;for(int i=0;i<2;i++)err=std::max(err,std::abs(c[i]-d[i])/(1+std::abs(d[i])));}} 
#ifdef MATLAB_MEX_FILE
 mexPrintf("Finite field: valid=%d poles=%d mismatch=%d; double valid=%d max scaled error=%.17g\n",good,poles,bad,ng,err);
#else
 std::printf("Finite field: valid=%d poles=%d mismatch=%d; double valid=%d max scaled error=%.17g\n",good,poles,bad,ng,err);
#endif
}
#ifdef MATLAB_MEX_FILE
void mexFunction(int nl,mxArray**,int nr,const mxArray**pr){if(nl||nr>1||(nr&&(!mxIsDouble(pr[0])||mxGetNumberOfElements(pr[0])!=1)))mexErrMsgIdAndTxt("PM:args","Use PM_RHS_COMPARE_MEX(N)");double n=nr?mxGetScalar(pr[0]):10000;if(!std::isfinite(n)||n<1||n>10000000||std::floor(n)!=n)mexErrMsgIdAndTxt("PM:N","Invalid N");run(int(n));}
#else
int main(){run(10000);}
#endif
