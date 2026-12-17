#include <array>
#include <cmath>
#include <algorithm>
#include <limits>
using V=std::array<double,3>;
V add(V a,V b){return {a[0]+b[0],a[1]+b[1],a[2]+b[2]};}
V sub(V a,V b){return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};}
V mul(V a,double s){return {a[0]*s,a[1]*s,a[2]*s};}
double len(V a){return std::sqrt(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);}
V read(const double *a){return {a[0],a[1],a[2]};}
void ctrl(V c0,V c1,V c2,V c3,double k,V* P){V pn=add(c0,mul(add(c1,mul(add(c2,mul(c3,k)),k)),k)); V dn=add(add(c1,mul(c2,2*k)),mul(c3,3*k*k));P[0]=c0;P[1]=add(c0,mul(c1,k/3));P[2]=sub(pn,mul(dn,k/3));P[3]=pn;}
extern "C" void region_native(const double* p0,const double* v0,const double* a0,const int* n,const double* e,const double* d,const double* parts,double* out,double* stats){
 double H=d[0],J=d[1],A=d[2],AZ=d[3],L=d[4],ep=d[5],theta=d[6],clear=d[7],sensor=d[8],ground=d[9];
 V p=read(p0),v=read(v0),a=read(a0),P[37];for(auto &x:P)x=p;double bv=0,ba=0,bz=0,bj=0;
 for(int i=0;i<4;++i){int q=n[i];if(!q)continue;V a1={e[i],e[4+i],e[8+i]},da=mul(sub(a1,a),1./q);
 V c0=p,c1=add(mul(v,H),mul(da,H*H/12)),c2=mul(sub(mul(a,.5),mul(da,.25)),H*H),c3=mul(da,H*H/6);
 V b0=v,b1=mul(sub(a,mul(da,.5)),H),b2=mul(da,H*.5);
 ctrl(c0,c1,c2,c3,q,P+8*i);ctrl(add(c0,mul(b0,H*.5)),add(c1,mul(b1,H*.5)),add(c2,mul(b2,H*.5)),c3,q-1,P+8*i+4);
 V v1=add(add(b0,mul(b1,q)),mul(b2,double(q)*q));bv=std::max({bv,len(b0),len(add(b0,mul(b1,q*.5))),len(v1)});ba=std::max({ba,len(a),len(a1)});bz=std::max({bz,std::abs(a[2]),std::abs(a1[2])});bj=std::max(bj,len(da)/H);p=P[8*i+3];v=v1;a=a1;}
 double lam=.22,rr=1-H*lam,lam2=(1-rr*rr)/H,C1=(1-H*lam/2)/lam,C2=(1-H*lam2/2)/lam2;
 V w=mul(add(a,mul(v,lam2)),1/(lam2-lam)),zz=sub(v,w),pi=add(add(p,mul(w,C1)),mul(zz,C2));P[32]=pi;P[33]=sub(pi,mul(w,C1/2));P[34]=p;P[35]=sub(pi,mul(w,(C1-H/2)/2));P[36]=add(p,mul(v,H/2));bv=std::max({bv,len(w)/2,len(v)});ba=std::max({ba,lam*len(w)/2,len(a)});bz=std::max({bz,lam*std::abs(w[2])/2,std::abs(a[2])});bj=std::max({bj,lam*lam*len(w)/2,len(add(mul(w,lam*lam),mul(zz,lam2*lam2)))});
 double xy2=0,zmin=P[0][2],zmax=zmin;for(int i=0;i<37;++i){zmin=std::min(zmin,P[i][2]);zmax=std::max(zmax,P[i][2]);for(int j=0;j<i;++j){double x=P[i][0]-P[j][0],y=P[i][1]-P[j][1];xy2=std::max(xy2,x*x+y*y);}for(int j=0;j<3;++j)out[37*j+i]=P[i][j];}
 double dq=2*std::sin(theta/2),ss=std::sin(theta),cc=1-std::cos(theta),zspan=zmax-zmin,need=0.;for(int k=0;k<3;++k){double si=parts[3*k],base=parts[3*k+1],delta=parts[3*k+2],rad=std::sqrt(base+delta),rh=std::sqrt(base+delta*ss*ss),x=std::sqrt(xy2)+(L+si)*ss,z=zspan+std::abs(si-L)+std::max(si,L)*cc;double old=std::sqrt(xy2+std::pow(zspan+std::abs(si-L),2))+(L+si)*dq+rad,ball=std::sqrt(x*x+z*z)+rad,cylinder=std::sqrt(std::pow(x+rh,2)+std::pow(z+rad,2));need=std::max(need,std::min({old,ball,cylinder})+2*ep+clear);}
 need+=H*1.8+.5*H*H*A+1e-6;stats[0]=std::min({1.8-bv,A-ba,AZ-bz,J-bj,sensor-need,zmin-ground});stats[1]=need;
}
extern "C" void normals_native(const double* d,const double* lam,const double* W,int m,double* out){
 for(int i=0;i<m;++i){V di={d[i],d[m+i],d[2*m+i]},z{};for(int j=0;j<3;++j)for(int k=0;k<3;++k)z[j]+=W[3*k+j]*di[k];
 double sum=0;for(int j=0;j<3;++j)sum+=z[j]*z[j]/lam[j];V q{};if(sum<=1){for(int j=0;j<3;++j)q[j]=z[j]/lam[j];}else{double lo=0,hi=len(di)*std::sqrt(std::max({lam[0],lam[1],lam[2]}));for(int k=0;k<35;++k){double md=(lo+hi)/2,s=0;for(int j=0;j<3;++j)s+=lam[j]*z[j]*z[j]/((lam[j]+md)*(lam[j]+md));if(s>1)lo=md;else hi=md;}double t=(lo+hi)/2;for(int j=0;j<3;++j)q[j]=t*z[j]/(lam[j]+t);}
 V w{};for(int j=0;j<3;++j)for(int k=0;k<3;++k)w[j]+=W[3*j+k]*q[k];double l=std::max(len(w),1e-300);for(int j=0;j<3;++j)out[3*i+j]=w[j]/l;}
}
