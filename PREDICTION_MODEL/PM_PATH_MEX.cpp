#include "mex.h"
#include <array>
#include <cmath>
#include <vector>
using V=std::array<double,3>; using X=std::vector<double>;
V operator+(V a,V b){for(int i=0;i<3;i++)a[i]+=b[i];return a;} V operator-(V a,V b){for(int i=0;i<3;i++)a[i]-=b[i];return a;} V operator*(double s,V a){for(auto &v:a)v*=s;return a;}
double dot(V a,V b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];} double norm(V a){return std::sqrt(dot(a,a));} V unit(V a){double n=norm(a);if(!(n>0))mexErrMsgIdAndTxt("PM:direction","Zero direction");return (1/n)*a;} V get(const X& x,int i){return {x[i],x[i+1],x[i+2]};} void put(X& x,int i,V a){for(int j=0;j<3;j++)x[i+j]=a[j];}
V proj(V q,V a){return a-dot(q,a)*q;}
X shift(const X&r,double t){X s(28,0);for(int i=0;i<7;i++){double f=1;for(int j=i;j<7;j++){if(j>i)f*=t/(j-i);for(int k=0;k<4;k++)s[4*i+k]+=f*r[4*j+k];}}return s;}
V force(const X&r,const X&x,const X&p,const X&pd){double L=p[20],kp=pd[0],kv=pd[1];V g={0,0,-p[8]},ep=get(r,0)-get(x,0)-L*get(x,6),ev=get(r,4)-get(x,3)-L*get(x,9);V ea=(-kp)*ep-kv*ev,ej=(-kp)*ev-kv*ea;V a=get(r,8)-ea,j=get(r,12)-ej,snap=get(r,16)+kp*ea+kv*ej;V s=g-a,sd=(-1)*j,sdd=(-1)*snap;double n=norm(s);if(n<1e-8)mexErrMsgIdAndTxt("PM:singular","Tension direction singularity");V q=(1/n)*s;double nd=dot(q,sd);V w=(1/n)*(sd-nd*q);double ndd=dot(w,sd)+dot(q,sdd);V b=(1/n)*(sdd-ndd*q-2*nd*w);return p[0]*(a-L*b-g)-p[19]*n*q;}
X rhs(int mode,const X&x,const X&u,const X&p,const X&k,double tb,const X&pd){double m=p[0],ml=p[19],L=p[20];V q=get(x,6),w=get(x,9),g={0,0,-p[8]},a,F,b,bd;bool lag=mode==3||mode==6;if(mode==1)a=get(u,0);else{if(mode==2)F=get(u,0);if(mode==5)F=force(u,x,p,pd);if(lag){b=unit(get(x,12));double f;if(mode==3){f=u[0];bd=unit(get(u,1));}else{bd=unit(force(u,x,p,pd));double az=u[10]+k[0]*(u[2]-x[2]-L*q[2])+k[1]*(u[6]-x[5]-L*w[2]);double den=q[2]*dot(q,b);if(std::abs(den)<=1e-8)mexErrMsgIdAndTxt("PM:singular","Vertical singularity");f=((m+ml)*(az+p[8])+m*L*q[2]*dot(w,w))/den;}F=f*b;}a=g+(1/m)*proj(q,F)+(dot(q,F)/(m+ml))*q+(ml*L/(m+ml)*dot(w,w))*q;}X d(x.size());put(d,0,get(x,3));put(d,3,a);put(d,6,w);put(d,9,(-dot(w,w))*q+(1/L)*proj(q,g-a));if(lag)put(d,12,(1/tb)*proj(b,bd));return d;}
X add(X x,const X&k,double h){for(size_t i=0;i<x.size();i++)x[i]+=h*k[i];return x;}
X read(const mxArray*a,size_t n){if(!mxIsDouble(a)||mxIsComplex(a)||mxIsSparse(a)||mxGetNumberOfElements(a)!=n)mexErrMsgIdAndTxt("PM:input","Invalid input size/type");const double*d=mxGetPr(a);X x(d,d+n);for(double v:x)if(!std::isfinite(v))mexErrMsgIdAndTxt("PM:input","Nonfinite input");return x;}
void mexFunction(int nl,mxArray**out,int nr,const mxArray**in){
 if(nr!=9||nl!=1)mexErrMsgIdAndTxt("PM:args","Nine inputs and one output required");
 double md=read(in[0],1)[0]; if(md!=1&&md!=2)mexErrMsgIdAndTxt("PM:mode","M01/M02 only"); int mode=(int)md;
 X x=read(in[1],12),u=read(in[2],3),p=read(in[3],mxGetNumberOfElements(in[3])),k=read(in[4],2),pd=read(in[6],2);
 double tb=read(in[5],1)[0],h=read(in[7],1)[0],nn=read(in[8],1)[0];
 if(p.size()<21||p[0]<=0||p[19]<=0||p[20]<=0||tb<=0||h<=0||nn<1||nn!=std::floor(nn)||nn>1000000)mexErrMsgIdAndTxt("PM:param","Invalid parameters");
 size_t N=(size_t)nn; out[0]=mxCreateDoubleMatrix(12,N+1,mxREAL); double* dst=mxGetPr(out[0]);
 for(size_t i=0;i<12;i++)dst[i]=x[i]; double dt=h/5;
 for(size_t n=1;n<=N;n++){for(int j=0;j<5;j++){
 X k1=rhs(mode,x,u,p,k,tb,pd),k2=rhs(mode,add(x,k1,dt/2),u,p,k,tb,pd),k3=rhs(mode,add(x,k2,dt/2),u,p,k,tb,pd),k4=rhs(mode,add(x,k3,dt),u,p,k,tb,pd);
 for(size_t i=0;i<12;i++)x[i]+=dt*(k1[i]+2*k2[i]+2*k3[i]+k4[i])/6;
 }for(size_t i=0;i<12;i++)dst[12*n+i]=x[i];}
}
