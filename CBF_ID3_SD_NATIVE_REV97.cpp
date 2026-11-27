#define NOMINMAX
#include "mex.h"
// Embedded original REV97 core (packaging fix only).
#include <array>
#include <utility>
#include <vector>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <algorithm>
#include <cfenv>
namespace sd97 {
struct I {double l,h; I(double x=0):l(x),h(x){} I(double a,double b):l(a),h(b){}};
inline void ck(bool b,const char* msg){if(!b)throw std::runtime_error(msg);}
inline double dn(double x){return std::nextafter(x,-INFINITY);}
inline double up(double x){return std::nextafter(x,INFINITY);}
inline I out(double a,double b){ck(std::isfinite(a)&&std::isfinite(b)&&a<=b,"invalid interval");I r(dn(a),up(b));ck(std::isfinite(r.l)&&std::isfinite(r.h),"overflow");return r;}
inline bool zero(I a){return a.l==0&&a.h==0;}
inline I operator+(I a,I b){if(zero(a))return b;if(zero(b))return a;return out(a.l+b.l,a.h+b.h);}
inline I operator-(I a){return I(-a.h,-a.l);}
inline I operator-(I a,I b){return a+(-b);}
inline I operator*(I a,I b){if(zero(a)||zero(b))return I(0);if(a.l==1&&a.h==1)return b;if(b.l==1&&b.h==1)return a;double p=a.l*b.l,q=a.l*b.h,r=a.h*b.l,s=a.h*b.h;return out(std::min({p,q,r,s}),std::max({p,q,r,s}));}
inline I operator/(I a,I b){ck(b.l>0||b.h<0,"division by zero enclosure");return a*out(1/b.h,1/b.l);}
inline I sq(I a){double p=a.l*a.l,q=a.h*a.h;I v=out(a.l<=0&&a.h>=0?0:std::min(p,q),std::max(p,q));v.l=std::max(0.,v.l);return v;}
inline I rt(I a){ck(a.l>=0,"negative sqrt enclosure");I v=out(std::sqrt(a.l),std::sqrt(a.h));v.l=std::max(0.,v.l);return v;}
inline I hull(I a,I b){return I(std::min(a.l,b.l),std::max(a.h,b.h));}
inline I inflate(I a){double r=.1*(a.h-a.l)+1e-12*(1+std::max(std::abs(a.l),std::abs(a.h)));return out(a.l-r,a.h+r);}
using J=std::array<I,6>; using V=std::array<J,3>; using X=std::array<I,21>; using C=std::array<J,21>;
inline J add(const J&a,const J&b,int n){J c{};for(int k=0;k<=n;k++)c[k]=a[k]+b[k];return c;}
inline J sub(const J&a,const J&b,int n){J c{};for(int k=0;k<=n;k++)c[k]=a[k]-b[k];return c;}
inline J scale(const J&a,I b,int n){J c{};for(int k=0;k<=n;k++)c[k]=a[k]*b;return c;}
inline J mul(const J&a,const J&b,int n){J c{};for(int k=0;k<=n;k++)for(int j=0;j<=k;j++)c[k]=c[k]+a[j]*b[k-j];return c;}
inline J normsq(const J&a,int n){J c=mul(a,a,n);c[0]=sq(a[0]);return c;}
inline J dot(const V&a,const V&b,int n){J c{};for(int k=0;k<3;k++)c=add(c,mul(a[k],b[k],n),n);return c;}
inline J normsq(const V&a,int n){J c{};for(int k=0;k<3;k++)c=add(c,normsq(a[k],n),n);c[0].l=std::max(0.,c[0].l);return c;}
inline V cross(const V&a,const V&b,int n){V c{};for(int k=0;k<3;k++)c[k]=sub(mul(a[(k+1)%3],b[(k+2)%3],n),mul(a[(k+2)%3],b[(k+1)%3],n),n);return c;}
inline V get(const C&c,int k){return {c[k],c[k+1],c[k+2]};}
inline J sqrtj(const J&a,int n){J c{};c[0]=rt(a[0]);ck(c[0].l>0,"support singularity");for(int k=1;k<=n;k++){I v=a[k];for(int j=1;j<k;j++)v=v-c[j]*c[k-j];c[k]=v/(I(2)*c[0]);}return c;}
inline J invj(const J&a,int n){J c{};c[0]=I(1)/a[0];for(int k=1;k<=n;k++){I v;for(int j=1;j<=k;j++)v=v+a[j]*c[k-j];c[k]=-v/a[0];}return c;}
struct P {double m,ml,j[3],g,len,dx,dy,tz,sh,lg,frac,bd,cd,gz;};
struct O {double kind,c[3],axes[3],R[9];};
inline I cosdeg(double d){ck(d>=0&&d<=90,"angle range");I pi(3.141592653589793,up(3.141592653589793)),x=I(d)*pi/I(180),xx=sq(x),r(1),t(1);for(int k=1;k<=14;k++){t=(-t)*xx/I((2*k-1)*(2*k));r=r+t;}t=(-t)*xx/I(29*30);double b=std::max(std::abs(t.l),std::abs(t.h));return r+I(-b,b);}
inline X rhs(const C&c,const P&p,const std::array<I,3>&u,int n){
 X f{}; V q=get(c,1),w=get(c,4),pl=get(c,13),wl=get(c,16);J q0=c[0];V qdw=cross(q,w,n),jw{},b{},pd=cross(wl,pl,n);
 f[0]=(-dot(q,w,n)[n])*I(.5);for(int j=0;j<3;j++){f[j+1]=(mul(q0,w[j],n)[n]+qdw[j][n])*I(.5);jw[j]=scale(w[j],I(p.j[j]),n);f[7+j]=c[10+j][n];f[13+j]=pd[j][n];}
 V wx=cross(w,jw,n);for(int j=0;j<3;j++){f[4+j]=(-wx[j][n])/I(p.j[j]);if(n==0)f[4+j]=f[4+j]+(j<2?u[j+1]:I(p.tz))/I(p.j[j]);}
 b[0]=scale(add(mul(q[0],q[2],n),mul(q0,q[1],n),n),I(2),n);
 b[1]=scale(sub(mul(q[1],q[2],n),mul(q0,q[0],n),n),I(2),n);
 b[2]=add(sub(sub(mul(q0,q0,n),mul(q[0],q[0],n),n),mul(q[1],q[1],n),n),mul(q[2],q[2],n),n);
 I ml=I(p.m)*I(p.len),M=I(p.m)+I(p.ml);J sig=scale(sub(mul(c[19],dot(pl,b,n),n),scale(normsq(pd,n),ml,n),n),I(1)/M,n);V px=cross(pl,b,n);
 for(int j=0;j<3;j++){f[10+j]=mul(sig,pl[j],n)[n];if(n==0)f[10+j]=f[10+j]+I(j==0?p.dx:j==1?p.dy:-p.g);f[16+j]=mul(c[19],px[j],n)[n]*(I(-1)/ml);}
 f[19]=c[20][n];f[20]=n==0?u[0]:I(0);return f;
}
inline C jet(const X&x,const P&p,const std::array<I,3>&u,int n){C c{};for(int i=0;i<21;i++)c[i][0]=x[i];for(int k=0;k<n;k++){X f=rhs(c,p,u,k);for(int i=0;i<21;i++)c[i][k+1]=f[i]/I(k+1);}return c;}
struct Stage {std::array<I,5> v{};I slope;int r;};
inline Stage stage(J h,const double* l,int r){Stage s{};s.r=r;s.v[0]=h[0];for(int j=0;j<r;j++){for(int k=0;k<5-j;k++)h[k]=I(k+1)*h[k+1]+I(l[j])*h[k];s.v[j+1]=h[0];}s.slope=h[1];return s;}
inline std::vector<Stage> stages(const C&c,const P&p,const std::vector<O>&obs,const double*lam){
 const int n=5;V pl=get(c,13),ce=get(c,7);I bs=sq(I(p.sh)),del=sq(I(p.lg))-bs;for(int j=0;j<3;j++)ce[j]=sub(ce[j],scale(pl[j],I(p.frac)*I(p.len),n),n);
 std::vector<Stage> r;r.reserve(obs.size()+3);
 for(const O&o:obs){V d=ce;for(int j=0;j<3;j++)d[j][0]=d[j][0]-I(o.c[j]);J d2=normsq(d,n),dist=sqrtj(d2,n),pd=dot(pl,d,n),sc=sqrtj(add(scale(d2,bs,n),scale(normsq(pd,n),del,n),n),n),so{};
 if(o.kind==0)so=scale(dist,I(o.axes[0]),n);else{V dr{};for(int j=0;j<3;j++){for(int k=0;k<3;k++)dr[j]=add(dr[j],scale(d[k],I(o.R[j*3+k]),n),n);dr[j]=scale(dr[j],I(o.axes[j]),n);}so=sqrtj(normsq(dr,n),n);}r.push_back(stage(sub(dist,mul(add(sc,so,n),invj(dist,n),n),n),lam,4));}
 J h=add(sub(sub(normsq(c[0],n),normsq(c[1],n),n),normsq(c[2],n),n),normsq(c[3],n),n);h[0]=h[0]-cosdeg(p.bd);r.push_back(stage(h,lam+4,2));
 h=scale(pl[2],I(-1),n);h[0]=h[0]-cosdeg(p.cd);r.push_back(stage(h,lam+8,4));
 J z{};z[0]=bs;h=sub(ce[2],sqrtj(add(z,scale(normsq(pl[2],n),del,n),n),n),n);h[0]=h[0]-I(p.gz);r.push_back(stage(h,lam+12,4));return r;
}
struct Result {std::vector<Stage> init;std::vector<I> slope;int iterations=0;};
inline Result bound(const double*y,const double*lo,const double*hi,const P&p,const std::vector<O>&obs,const double*lam,double H,int slabs){
 ck(std::fegetround()==FE_TONEAREST,"rounding mode");ck(std::numeric_limits<double>::is_iec559&&std::numeric_limits<double>::has_denorm==std::denorm_present,"binary64 required");volatile double tiny=std::numeric_limits<double>::denorm_min();volatile double one=1.;ck(tiny*one!=0,"subnormal flush");
 ck(H>0&&std::isfinite(H)&&(slabs==0||slabs==1||slabs==2||slabs==4||slabs==8||slabs==16),"slabs");X x{};for(int j=0;j<21;j++){ck(std::isfinite(y[j]),"state");x[j]=I(y[j]);}for(auto v:{std::pair<int,int>(0,4),std::pair<int,int>(13,16)}){I s;for(int j=v.first;j<v.second;j++)s=s+sq(x[j]);s.l=std::max(0.,s.l);s=rt(s);for(int j=v.first;j<v.second;j++)x[j]=x[j]/s;}
 std::array<I,3> u{};for(int j=0;j<3;j++){ck(std::isfinite(lo[j])&&std::isfinite(hi[j])&&lo[j]<=hi[j],"input box");u[j]=I(lo[j],hi[j]);}Result R;R.init=stages(jet(x,p,u,5),p,obs,lam);for(auto&s:R.init)R.slope.push_back(s.slope);if(!slabs)return R;
 X f=rhs(jet(x,p,u,0),p,u,0),z{},v{};I t(0,H);for(int j=0;j<21;j++)z[j]=inflate(hull(x[j],x[j]+t*f[j]));bool good=false;
 for(int k=1;k<=24;k++){f=rhs(jet(z,p,u,0),p,u,0);good=true;for(int j=0;j<21;j++){v[j]=hull(x[j],x[j]+t*f[j]);good=good&&v[j].l>z[j].l&&v[j].h<z[j].h;}if(good){R.iterations=k;break;}for(int j=0;j<21;j++)z[j]=inflate(v[j]);}ck(good,"Picard inclusion failed");
 C c=jet(x,p,u,3),rem=jet(z,p,u,4);for(auto&s:R.slope)s=I(INFINITY,-INFINITY);
 for(int j=0;j<slabs;j++){I ta=I(H)*I(double(j)/slabs),tb=I(H)*I(double(j+1)/slabs),tt(std::max(0.,ta.l),std::min(H,tb.h));X yy{};for(int k=0;k<21;k++){I a=rem[k][4];for(int i=3;i>=0;i--)a=c[k][i]+tt*a;yy[k]=I(std::max(a.l,z[k].l),std::min(a.h,z[k].h));ck(yy[k].l<=yy[k].h,"empty tube intersection");}auto ss=stages(jet(yy,p,u,5),p,obs,lam);for(size_t k=0;k<ss.size();k++){R.slope[k].l=std::min(R.slope[k].l,ss[k].slope.l);R.slope[k].h=std::max(R.slope[k].h,ss[k].slope.h);}}
 return R;
}
inline void run(const double*y,const double*lo,const double*hi,const double*par,const double*ob,int nobs,const double*lam,double H,int slabs,double*sl,double*ini,int*iter){P p{par[0],par[1],{par[2],par[3],par[4]},par[5],par[6],par[7],par[8],par[9],par[10],par[11],par[12],par[13],par[14],par[15]};std::vector<O> o(nobs);for(int i=0;i<nobs;i++){const double*q=ob+16*i;o[i].kind=q[0];for(int j=0;j<3;j++){o[i].c[j]=q[1+j];o[i].axes[j]=q[4+j];}for(int j=0;j<9;j++)o[i].R[j]=q[7+j];}Result r=bound(y,lo,hi,p,o,lam,H,slabs);int nr=nobs+3;*iter=r.iterations;for(int j=0;j<nr;j++){sl[j]=r.slope[j].l;sl[j+nr]=r.slope[j].h;for(int k=0;k<5;k++){ini[k+10*j]=k<=r.init[j].r?r.init[j].v[k].l:NAN;ini[k+5+10*j]=k<=r.init[j].r?r.init[j].v[k].h:NAN;}}}
}

void mexFunction(int nlhs,mxArray*plhs[],int nrhs,const mxArray*prhs[]){
 try{
 sd97::ck(nrhs==8&&nlhs==3,"expected eight inputs and three outputs");
 for(int i=0;i<8;i++)sd97::ck(mxIsDouble(prhs[i])&&!mxIsComplex(prhs[i])&&!mxIsSparse(prhs[i]),"real full double arrays required");
 const mwSize sizes[]={21,3,3,16,0,16,1,1};for(int i=0;i<8;i++)if(i!=4)sd97::ck(mxGetNumberOfElements(prhs[i])==sizes[i],"input length");
 sd97::ck(mxGetM(prhs[4])==16&&mxGetN(prhs[4])>=1,"obstacles must be 16 x N");
 int n=int(mxGetN(prhs[4])),nr=n+3;double H=mxGetScalar(prhs[6]),ns=mxGetScalar(prhs[7]);sd97::ck(std::isfinite(ns)&&ns>=0&&ns<=16&&ns==std::floor(ns),"slab number");
 const double* p=mxGetPr(prhs[3]);const double*ob=mxGetPr(prhs[4]);const double*lam=mxGetPr(prhs[5]);
 for(int i=0;i<16;i++){sd97::ck(std::isfinite(p[i])&&std::isfinite(lam[i]),"parameters/gains");}for(int i=0;i<16*n;i++)sd97::ck(std::isfinite(ob[i]),"obstacle data");
 sd97::ck(p[0]>0&&p[1]>0&&p[2]>0&&p[3]>0&&p[4]>0&&p[6]>0&&p[10]>0&&p[11]>=p[10]&&p[7]==0&&p[8]==0,"nominal model scope");
 for(int j=0;j<n;j++)sd97::ck(ob[16*j]==0||ob[16*j]==1,"obstacle kind");
 plhs[0]=mxCreateDoubleMatrix(nr,2,mxREAL);mwSize dim[]={5,2,mwSize(nr)};plhs[1]=mxCreateNumericArray(3,dim,mxDOUBLE_CLASS,mxREAL);int it=0;
 sd97::run(mxGetPr(prhs[0]),mxGetPr(prhs[1]),mxGetPr(prhs[2]),p,ob,n,lam,H,int(ns),mxGetPr(plhs[0]),mxGetPr(plhs[1]),&it);plhs[2]=mxCreateDoubleScalar(it);
 }catch(const std::exception&e){mexErrMsgIdAndTxt("REV97:NativeBound","%s",e.what());}
}
