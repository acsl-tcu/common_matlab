// Experimental A reduced convex projection, port of CBF_ARPI_FLIGHT_INPUT/projectA.
// Return 0 -> original complete A selector (not a command). All arrays row-major.
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
using V=std::array<double,4>;
static double dot(const double*a,const double*b,int n){double s=0;for(int i=0;i<n;i++)s+=a[i]*b[i];return s;}
static double norm(V a){return std::sqrt(dot(a.data(),a.data(),4));}
static double sign(double a){return (a>0)-(a<0);}
struct Cut {V c;double b;};
static bool small(V y0,Cut* C,int n,V anchor,V&y){
 Cut R[392];int nr=0;for(int i=0;i<n;i++){double l=norm(C[i].c);if(l<1e-14){if(C[i].b<0)return false;continue;}R[nr]=C[i];for(double &x:R[nr].c)x/=l;R[nr++].b/=l;}
 y=anchor;int W[4],nw=0;for(int i=0;i<nr;i++)if(dot(R[i].c.data(),y.data(),4)-R[i].b>1e-9)return false;
 for(int k=0;k<80;k++){V g,d;for(int i=0;i<4;i++){g[i]=y[i]-y0[i];d[i]=-g[i];}double lam[4]={};
 if(nw){double a[4][5]={},inv[4][4]={};for(int i=0;i<nw;i++){for(int j=0;j<nw;j++)a[i][j]=dot(R[W[i]].c.data(),R[W[j]].c.data(),4);a[i][nw]=-dot(R[W[i]].c.data(),g.data(),4);inv[i][i]=1;}
 double an=0;for(int j=0;j<nw;j++){double s=0;for(int i=0;i<nw;i++)s+=std::abs(a[i][j]);an=std::max(an,s);}
 for(int j=0;j<nw;j++){int p=j;for(int i=j+1;i<nw;i++)if(std::abs(a[i][j])>std::abs(a[p][j]))p=i;if(std::abs(a[p][j])<1e-14)return false;for(int h=0;h<=nw;h++)std::swap(a[p][h],a[j][h]);for(int h=0;h<nw;h++)std::swap(inv[p][h],inv[j][h]);double x=a[j][j];for(int h=0;h<=nw;h++)a[j][h]/=x;for(int h=0;h<nw;h++)inv[j][h]/=x;for(int i=0;i<nw;i++)if(i!=j){x=a[i][j];for(int h=0;h<=nw;h++)a[i][h]-=x*a[j][h];for(int h=0;h<nw;h++)inv[i][h]-=x*inv[j][h];}}
 double in=0;for(int j=0;j<nw;j++){double s=0;for(int i=0;i<nw;i++)s+=std::abs(inv[i][j]);in=std::max(in,s);}if(an*in>1e12)return false;
 for(int j=0;j<nw;j++){lam[j]=a[j][nw];for(int i=0;i<4;i++)d[i]-=R[W[j]].c[i]*lam[j];}}
 double dn=norm(d),gn=std::max(1.,norm(g));if(dn<=1e-10*gn){int j=-1;for(int i=0;i<nw;i++)if(lam[i]<-1e-9&&(j<0||lam[i]<lam[j]))j=i;if(j>=0){for(int i=j;i<nw-1;i++)W[i]=W[i+1];nw--;continue;}for(int i=0;i<nr;i++)if(dot(R[i].c.data(),y.data(),4)-R[i].b>1e-8)return false;return dn<=1e-8*gn;}
 double alpha=1;int j=-1;for(int i=0;i<nr;i++){bool in=false;for(int w=0;w<nw;w++)if(W[w]==i)in=true;if(in)continue;double cd=dot(R[i].c.data(),d.data(),4);if(cd<=1e-12*std::max(1.,dn))continue;double r=std::max(0.,R[i].b-dot(R[i].c.data(),y.data(),4))/cd;if(r<alpha){alpha=r;j=i;}}
 if(alpha>=1-1e-12){alpha=1;j=-1;}for(int i=0;i<4;i++)y[i]+=alpha*d[i];if(j>=0){if(nw>=4)return false;W[nw++]=j;}
 }return false;
}
extern "C" int select_a(const double*L,const double*U,const double*b,int n,const double*A,const double*B,const double*Q,int nq,const double*hbase,const double*hh,double tail,const double*ct,const double*DU,const double*lo,const double*hi,const double*z,const double*trim,const double*raw,const double*backup,const double*groups,int gs,double*lz,double*active,double*out,double*diag){
 if(nq<1||nq>64||gs<1||n<1)return 0;V low,high,scale,y0,anchor,y,vm;double az[16],h0[16],BB[16][4],qa[64][16],QB[64][16][4];int scanned=0;double sm=INFINITY;
 for(int i=0;i<4;i++){scale[i]=(hi[i]-lo[i])/2; if(!(scale[i]>0)||!std::isfinite(raw[i])||!std::isfinite(backup[i])||!std::isfinite(trim[i]))return 0;low[i]=(std::max(lo[i]+DU[i],trim[i]-ct[i]+DU[i])-trim[i])/scale[i];high[i]=(std::min(hi[i]-DU[i],trim[i]+ct[i]-DU[i])-trim[i])/scale[i];if(low[i]>high[i])return 0;y0[i]=(raw[i]-trim[i])/scale[i];anchor[i]=(backup[i]-trim[i])/scale[i];if(anchor[i]<low[i]||anchor[i]>high[i])return 0;y[i]=std::clamp(y0[i],low[i],high[i]);vm[i]=scale[i]*std::max(std::abs(low[i]),std::abs(high[i]));}
 for(int i=0;i<16;i++){if(!std::isfinite(z[i]))return 0;az[i]=dot(A+16*i,z,16);h0[i]=std::abs(z[i])+hbase[i];for(int j=0;j<4;j++)BB[i][j]=B[4*i+j]*scale[j];}
 for(int s=0,k=0;s<n;s+=gs,k++){int end=std::min(n,s+gs);const double*g=groups+21*k;double bd=g[20];for(int i=0;i<16;i++)bd+=g[i]*std::abs(z[i]);for(int i=0;i<4;i++)bd+=g[16+i]*vm[i];bd+=1e-12*(1+std::abs(bd));active[k]=!(std::isfinite(bd)&&bd<=1-1e-7-1e-9);if(active[k]){for(int i=s;i<end;i++)lz[i]=dot(L+16*i,z,16);scanned+=end-s;}else sm=std::min(sm,1-bd);}
 for(int k=0;k<nq;k++)for(int i=0;i<16;i++){const double*q=Q+256*k+16*i;qa[k][i]=dot(q,az,16);for(int j=0;j<4;j++){double v=0;for(int a=0;a<16;a++)v+=q[a]*BB[a][j];QB[k][i][j]=v;}}
 auto eval=[&](V u,double*f,double qf[64][16],double*hs)->double{double sf=0;for(int i=0;i<16;i++){f[i]=az[i]+dot(BB[i],u.data(),4);sf+=std::abs(f[i]);}double hm=INFINITY;for(int i=0;i<16;i++){double t=h0[i]+tail*sf;for(int k=0;k<nq;k++){qf[k][i]=qa[k][i]+dot(QB[k][i],u.data(),4);t+=std::abs(qf[k][i]);}hs[i]=hh[i]-t;if(!std::isfinite(hs[i]))return -INFINITY;hm=std::min(hm,hs[i]);}return hm;};
 auto ep=[&](V yy,int*idx,double*es)->double{for(int j=0;j<8;j++){idx[j]=-1;es[j]=INFINITY;}V v;for(int j=0;j<4;j++)v[j]=yy[j]*scale[j];double em=sm;for(int s=0,k=0;s<n;s+=gs,k++)if(active[k])for(int i=s;i<std::min(n,s+gs);i++){double a=1-std::abs(lz[i]+dot(U+4*i,v.data(),4))-b[i];if(!std::isfinite(a))return -INFINITY;em=std::min(em,a);if(a<1e-7&&a<es[7]){int j=7;while(j>0&&a<es[j-1]){es[j]=es[j-1];idx[j]=idx[j-1];j--;}es[j]=a;idx[j]=i;}}return em;};
 double f[16],qf[64][16],hs[16],es[8];int ix[8];if(eval(anchor,f,qf,hs)<1e-10||ep(anchor,ix,es)<1e-7)return 0;
 Cut C[392];int nc=0;for(int i=0;i<4;i++){V a{};a[i]=1;C[nc++]={a,high[i]};}for(int i=0;i<4;i++){V a{};a[i]=-1;C[nc++]={a,-low[i]};}
 for(int k=0;k<16;k++){double hm=eval(y,f,qf,hs),em=ep(y,ix,es);if(!std::isfinite(hm)||std::isnan(em))return 0;if(hm>=1e-10&&em>=1e-7){double cost=0,bc=0,im=INFINITY;for(int j=0;j<4;j++){out[j]=trim[j]+scale[j]*y[j];cost+=std::pow(y[j]-y0[j],2);bc+=std::pow(anchor[j]-y0[j],2);im=std::min(im,scale[j]*std::min(y[j]-low[j],high[j]-y[j]));if(y[j]<low[j]-1e-12||y[j]>high[j]+1e-12)return 0;}if(cost>bc+1e-12*std::max(1.,bc))return 0;diag[0]=std::min({hm,em,im})-1e-13;diag[1]=k+1;diag[2]=scanned;diag[3]=nc;return 3;}
 for(int i=0;i<16;i++)if(hs[i]<1e-10){V co{};double cs=0;for(int a=0;a<16;a++){double sg=tail*sign(f[a]);cs+=sg*az[a];for(int j=0;j<4;j++)co[j]+=sg*BB[a][j];}for(int l=0;l<nq;l++){double sg=sign(qf[l][i]);cs+=sg*qa[l][i];for(int j=0;j<4;j++)co[j]+=sg*QB[l][i][j];}C[nc++]={co,hh[i]-h0[i]-cs-2e-10};}
 V v;for(int j=0;j<4;j++)v[j]=scale[j]*y[j];for(int i:ix)if(i>=0){double sg=sign(lz[i]+dot(U+4*i,v.data(),4));V co;for(int j=0;j<4;j++)co[j]=sg*U[4*i+j]*scale[j];C[nc++]={co,1-b[i]-sg*lz[i]-1.001e-7};}if(!small(y0,C,nc,anchor,y))return 0;
 }return 0;
}
