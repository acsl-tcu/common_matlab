#include "ROMCBF167.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <chrono>
static inline double clip167(double a,double l,double h){return std::max(l,std::min(h,a));}
constexpr int MAXO=64, MAXP=3*(MAXO+1), MAXPRE=24;
using Clock=std::chrono::steady_clock;
extern "C" int geometry167(const double*,const double*,const double*,int,double,const double*,double*,double*);
extern "C" void project167(const double*,const double*,int,const double*,const double*,double*);
extern "C" int solve_mean166(const double*,const double*,const double*,double,const double*,double,int,double*,double*);
extern "C" double mean_zoh(const double*,const double*,const double*,const double*,double,double*,int);
static double dot(const double*a,const double*b,int n=3){double v=0;for(int i=0;i<n;i++)v+=a[i]*b[i];return v;}
static double nr(const double*a,int n=3){return std::sqrt(dot(a,a,n));}
static double sq(double a){return a*a;}
static bool finite(const double*a,int n){for(int i=0;i<n;i++)if(!std::isfinite(a[i]))return false;return true;}
// ROM状態とHLC状態は同一観測から構成されなければならない。
static bool consistent(const double*x,const double*h){
 const double tol=1e-7;
 if(std::abs(nr(h,4)-1)>tol||std::abs(nr(x+6)-1)>tol||std::abs(dot(x+6,x+9))>tol)return false;
 for(int i=0;i<3;i++)if(std::abs(h[4+i]-x[21+i])>tol||std::abs(h[7+i]-x[i])>tol||std::abs(h[10+i]-x[3+i])>tol||std::abs(h[13+i]-x[6+i])>tol||std::abs(h[16+i]-(x[6+(i+1)%3]*x[9+(i+2)%3]-x[6+(i+2)%3]*x[9+(i+1)%3]))>tol)return false;
 double a=h[0],b=h[1],c=h[2],d=h[3],R[9]={1-2*(c*c+d*d),2*(b*c-a*d),2*(b*d+a*c),2*(b*c+a*d),1-2*(b*b+d*d),2*(c*d-a*b),2*(b*d-a*c),2*(c*d+a*b),1-2*(b*b+c*c)};
 for(int i=0;i<9;i++)if(std::abs(R[i]-x[12+i])>tol)return false;
 return true;
}
static double minquad(double a,double b,double c,double h){double v=std::min(a,a+b*h+c*h*h);if(c>0){double t=clip167(-b/(2*c),0.,h);v=std::min(v,a+b*t+c*t*t);}return v;}
static void mul4(const double*a,const double*b,double*c){for(int i=0;i<4;i++)for(int j=0;j<4;j++){c[i*4+j]=0;for(int k=0;k<4;k++)c[i*4+j]+=a[i*4+k]*b[k*4+j];}}
static void transform(const double*t,const double*a,double*out){double tmp[16];mul4(t+41,a,tmp);mul4(tmp,t+57,out);}
// 4x4スペクトルノルムの上界: 対称Jacobi回転後Gershgorin。反復固定、丸め余裕付。
static double op4(const double*a){
 double g[16];for(int i=0;i<4;i++)for(int j=0;j<4;j++){g[4*i+j]=0;for(int k=0;k<4;k++)g[4*i+j]+=a[4*k+i]*a[4*k+j];}
 for(int w=0;w<8;w++)for(int i=0;i<4;i++)for(int j=i+1;j<4;j++){
  double b=g[4*i+j];if(std::abs(b)<1e-15)continue;double phi=.5*std::atan2(2*b,g[4*j+j]-g[4*i+i]),c=std::cos(phi),s=std::sin(phi);
  for(int k=0;k<4;k++){double x=g[4*k+i],y=g[4*k+j];g[4*k+i]=c*x-s*y;g[4*k+j]=s*x+c*y;}
  for(int k=0;k<4;k++){double x=g[4*i+k],y=g[4*j+k];g[4*i+k]=c*x-s*y;g[4*j+k]=s*x+c*y;}
 }
 double r=0;for(int i=0;i<4;i++){double a0=g[4*i+i];for(int j=0;j<4;j++)if(i!=j)a0+=std::abs(g[4*i+j]);r=std::max(r,a0);}return std::sqrt(r+1e-12);
}
static void chart(const double*x,double*z){for(int j=0;j<2;j++){z[j]=x[6+j];z[2+j]=x[9+j]/3;z[4+j]=x[14+3*j];z[6+j]=(x[12+3*j]*x[22]-x[13+3*j]*x[21])/5;}}
static double zn(const double*t,const double*z){double y[8]={};for(int i=0;i<4;i++)for(int j=0;j<2;j++)for(int k=0;k<4;k++)y[2*i+j]+=t[41+4*i+k]*z[2*k+j];return nr(y,8);}
static double ce(const double*t,double W){double v=0,sc[4]={1,1./3,1,1./5},e[4]={t[19],t[20],t[21],t[22]+t[21]*W};for(int j=0;j<4;j++){double q=0;for(int i=0;i<4;i++)q+=sq(t[41+4*i+j]);v+=sqrt(q)*sc[j]*e[j];}return v;}
static bool admit(const double*t,const double*x){double z[8];chart(x,z);return x[8]+t[19]<0&&x[20]-t[21]>0&&std::abs(x[23])+t[22]<=t[35]&&zn(t,z)+ce(t,nr(x+21)+t[22])<=1;}
static void bounds(const double*t,double f,double&lo,double&hi){lo=-t[4]+f*t[31]/(t[0]+t[12]);hi=-t[4]+(f+t[0]*t[5]*sq(t[32]))/(t[0]+t[11]);}
static bool inband(const double*b,double p0,double p1,double v0,double v1,double up,double dn){return v0>=-b[2]&&v1<=b[2]&&p0-b[0]>=sq(std::min(v0,0.))/(2*up)&&b[1]-p1>=sq(std::max(v1,0.))/(2*dn);}
static bool bandparams(const double*t,const double*b,double&up,double&dn,double&um,double&dm){double a;bounds(t,t[24],up,um);bounds(t,t[23],a,dn);dn=-dn;dm=-a;return up>0&&dn>0&&b[2]>t[6]*(um+dm)+2*t[18]&&b[1]-b[0]>2*t[17]+2*t[6]*t[18]+.5*(um+dm)*sq(t[6])+sq(b[2])/(2*up)+sq(b[2])/(2*dn);}
static bool bandok(const double*t,const double*x,const double*b,double f,double up,double dn,double um,double dm){
 double l=std::max(b[0],x[2]-t[17]),h=std::min(b[1],x[2]+t[17]),a=std::max(-b[2],x[5]-t[18]),v=std::min(b[2],x[5]+t[18]),H=t[6],al,ah;bounds(t,f,al,ah);
 if(l>h||a>v)return false;
 if(f==t[24]&&v+H*um<=b[2]&&(v+H*um<=0||h+H*v+.5*um*H*H+sq(std::max(v+H*um,0.))/(2*dn)<=b[1]))return true;
 if(f==t[23]&&a-H*dm>=-b[2]&&(a-H*dm>=0||l+H*a-.5*dm*H*H-sq(std::min(a-H*dm,0.))/(2*up)>=b[0]))return true;
 if(std::min(a,a+H*al)<-b[2]||std::max(v,v+H*ah)>b[2])return false;
 double ta=al?clip167(-a/al,0.,H):0,tv=ah?clip167(-v/ah,0.,H):0;
 for(double d:{0.,H,ta})if(l+d*a+.5*al*d*d-b[0]<sq(std::min(a+d*al,0.))/(2*up))return false;
 for(double d:{0.,H,tv})if(b[1]-h-d*v-.5*ah*d*d<sq(std::max(v+d*ah,0.))/(2*dn))return false;
 return true;
}
// 指定した帯が全水平位置で障害物から分離するか確認する。
static bool seedband(const double*t,const double*O,int n,const double*b){
 if(b[0]<std::max(t[14],t[16]))return false;
 for(int i=0;i<n;i++){const double*o=O+12*i;double r=nr(o+9);double l=o[2]-r-t[5]-std::max(t[15],t[16]),h=o[2]+r+std::max(t[14],t[16]);if(b[0]<h&&b[1]>l)return false;}return true;
}
struct Planes{double nn[MAXP*3],sup[MAXP],c[MAXP*3],ell[MAXP][2],rad[MAXP],gap[MAXP];int N;};
static bool makeplanes(const double*t,const double*x,const double*O,int n,Planes&p){
 double c[MAXO*3],S[MAXO*9];for(int i=0;i<n;i++){std::copy(O+12*i,O+12*i+3,c+3*i);std::copy(O+12*i+3,O+12*i+12,S+9*i);}
 if(n&&!geometry167(x,c,S,n,t[5],t+14,p.nn,p.sup))return false;
 p.N=3*(n+1);for(int i=0;i<p.N;i++){int b=i%3,j=i/3;double*nn=p.nn+3*i;if(j==n){nn[0]=0;nn[1]=0;nn[2]=1;p.sup[i]=0;std::fill(p.c+3*i,p.c+3*i+3,0.);}else std::copy(c+3*j,c+3*j+3,p.c+3*i);
  p.ell[i][0]=b==1?t[5]:0;p.ell[i][1]=b==0?0:t[5];p.rad[i]=t[14+b];
  double d=dot(nn,x)-dot(nn,p.c+3*i)-p.sup[i]-p.rad[i]-t[17],q=dot(nn,x+6)+t[19];p.gap[i]=d-std::max(p.ell[i][0]*q,p.ell[i][1]*q);
 }return true;
}
static double cycle(const double*t,const double*x,const Planes&p,double f,double h,double lmass,double umass){
 double gap=1e300,Q=sq(t[32])+f/(t[0]*t[5]),Cmin=f*t[30]/(t[0]+umass),Cmax=(f+t[0]*t[5]*sq(t[32]))/(t[0]+lmass);
 for(int i=0;i<p.N;i++){const double*n=p.nn+3*i;double nq=dot(n,x+6),nd=dot(n,x+9);
  double qhi=std::min(1.,nq+t[19]+h*(std::abs(nd)+t[20])+.5*Q*h*h);
  // cone support tightens the projected q bound, also for multi-cycle Pre.
  double ang=std::acos(clip167(-n[2],-1.,1.));qhi=std::min(qhi,std::cos(std::max(0.,ang-t[34])));
  double an=-t[4]*n[2]-std::max(Cmin*qhi,Cmax*qhi);
  for(double ell:p.ell[i]){double a=dot(n,x)-dot(n,p.c+3*i)-p.sup[i]-p.rad[i]-ell*nq-t[17]-ell*t[19],b=dot(n,x+3)-ell*nd-t[18]-ell*t[20];
   gap=std::min(gap,minquad(a,b,.5*(an-ell*Q),h));}
 }return gap;
}
static bool solve3(const double*A,const double*b,double*x){double a[3][4];for(int i=0;i<3;i++){for(int j=0;j<3;j++)a[i][j]=A[3*i+j];a[i][3]=b[i];}
 for(int i=0;i<3;i++){int pivot=i;for(int k=i+1;k<3;k++)if(std::abs(a[k][i])>std::abs(a[pivot][i]))pivot=k;if(!std::isfinite(a[pivot][i])||std::abs(a[pivot][i])<1e-12)return false;for(int j=i;j<4;j++)std::swap(a[i][j],a[pivot][j]);for(int k=i+1;k<3;k++){double c=a[k][i]/a[i][i];for(int j=i;j<4;j++)a[k][j]-=c*a[i][j];}}
 for(int i=2;i>=0;i--){x[i]=a[i][3];for(int j=i+1;j<3;j++)x[i]-=a[i][j]*x[j];x[i]/=a[i][i];}return finite(x,3);}
static void raw(const double*t,const double*P,const double*g,const double*hx,const double*r,double*out){hlc_eval167(hx,r,P,g,g+2,g+8,g+14,t[6],out);}
static bool realize(const double*t,const double*P,const double*g,const double*x,const double*hx,const double*r,double f,const double*tau,double*rr,double*u){
 std::copy(r,r+28,rr);const double*R=x+12,*w=x+21;double D=sq(R[0])+sq(R[3]);if(D<1e-10||x[8]>=0||R[8]<=0)return false;
 rr[3]=std::atan2(R[3],R[0]);double hd0=R[1]*w[2]-R[2]*w[1],hd1=R[4]*w[2]-R[5]*w[1];rr[7]=(R[0]*hd1-R[3]*hd0)/D;
 double qb=x[6]*R[2]+x[7]*R[5]+x[8]*R[8];if(qb>=0)return false;
 double o[13];raw(t,P,g,hx,rr,o);rr[10]+=(f-o[0])*x[8]*qb/(P[0]+P[5]);raw(t,P,g,hx,rr,o);
 int ix[3]={24,25,11};for(int i=0;i<3;i++)rr[ix[i]]+=dot(o+1+3*i,tau)-o[10+i];
 raw(t,P,g,hx,rr,o);u[0]=o[0];if(!solve3(o+1,o+10,u+1)||!finite(rr,28)||!finite(u,4)||std::abs(u[0]-f)>1e-8||u[0]<=0||u[0]>t[7])return false;
 for(int i=0;i<3;i++)if(std::abs(u[i+1]-tau[i])>1e-8||std::abs(u[i+1])>t[8+i])return false;return true;
}
static void corecmd(const double*t,const double*x,double f,double*uc){double z[8];chart(x,z);double v=(f/(t[0]*t[5])-t[25])/(t[26]-t[25]);for(int j=0;j<2;j++){uc[j]=0;for(int i=0;i<4;i++)uc[j]+=((1-v)*t[73+i]+v*t[77+i])*z[2*i+j];}}
static bool witness(const double*t,const double*P,const double*g,const double*x,const double*hx,const double*r,double f,const double*uc,bool core,double*rr,double*u,int&it){
 double tau[3],res,tz=clip167(-t[3]*t[36]*x[23],-t[10],t[10]);it=solve_mean166(x+12,x+21,t+1,t[6],uc,tz,11,tau,&res);
 if(!it||!std::isfinite(res)||res>9e-8||(core&&std::hypot(tau[0]/t[1],tau[1]/t[2])>t[37]))return false;
 for(int i=0;i<3;i++)if(std::abs(tau[i])>t[8+i])return false;return realize(t,P,g,x,hx,r,f,tau,rr,u);
}
static void acmat(double k,double a,double*A){double v[16]={0,3,0,0,(-k+a)/3,0,-k/3,0,0,0,0,5,0,0,0,0};std::copy(v,v+16,A);}
static bool angle(const double*t,const double*x,const double*u){
 double H=t[6],k=u[0]/(t[0]*t[5]);if(k<t[25]-1e-12||k>t[26]+1e-12)return false;
 double jmin=std::min({t[1],t[2],t[3]}),jmax=std::max({t[1],t[2],t[3]}),gmax=0,energy=0,power=0,an=0;
 for(int i=0;i<3;i++){gmax=std::max(gmax,std::abs((t[1+(i+1)%3]-t[1+(i+2)%3])/t[1+i]));energy+=t[1+i]*sq(x[21+i]);power+=sq(u[1+i])/t[1+i];an+=sq(u[1+i]/t[1+i]);}
 double W=(sqrt(energy)+sqrt(jmax)*t[22]+H*sqrt(power))/sqrt(jmin);
 double spinW=W;for(int i=0;i<2;i++)W=std::min(W,nr(x+21)+t[22]+H*(sqrt(an)+gmax/std::sqrt(3.)*W*W));
 double cz=std::abs((t[1]-t[2])/t[3]),d=cz*spinW*spinW/2,lo=std::max(-t[35],x[23]-t[22]),hi=std::min(t[35],x[23]+t[22]);
 if(lo>hi||lo+H*(u[3]/t[3]-d)<-t[35]||hi+H*(u[3]/t[3]+d)>t[35])return false;
 double A0=nr(u+1)/jmin+gmax/std::sqrt(3.)*W*W,Lg=std::sqrt(2.)*gmax*W,G2=W*W+A0,B3=W*W*W+3*W*A0+Lg*A0;
 double ew=t[22]*std::exp(H*Lg),e0=(t[21]+H*ew)*G2+(2*W+Lg)*ew+1e-7,mean[2];e0+=mean_zoh(x+12,x+21,u+1,t+1,H,mean,1);
 double alpha=(t[27]+k*t[28])/2,arad=(k*t[28]-t[27])/2,w2=k-alpha;if(w2<=0)return false;
 double w=sqrt(w2),c=cos(w*H),sn=sin(w*H),r=k/w2,Ad[16]={c,3*sn/w,r*(c-1),5*r*(sn/w-H),-w*sn/3,c,-r*w*sn/3,5*r*(c-1)/3,0,0,1,5*H,0,0,0,1},Bd[4]={r*((1-c)/w2-H*H/2),r*(sn/w-H)/3,H*H/2,H/5};
 double AA[16],At[16],As[16],bt[4],M=0,AB=0,Lc=0,D[16]={},Dt[16],B0[4];D[4]=1./3;transform(t,D,Dt);double dn=op4(Dt);
 for(int i=0;i<4;i++){B0[i]=t[41+4*i+3]/5;bt[i]=dot(t+41+4*i,Bd,4);}
 for(double a:{t[27],k*t[28]}){acmat(k,a,AA);transform(t,AA,At);M=std::max(M,op4(At));mul4(At,At,As);Lc=std::max(Lc,op4(As));double v[4];for(int i=0;i<4;i++)v[i]=dot(At+4*i,B0,4);AB=std::max(AB,nr(v,4));}
 Lc+=k*(3*t[32]+t[33])*std::sqrt(2*(1-t[30]))*dn;
 double z[8],end[8];chart(x,z);for(int i=0;i<4;i++)for(int j=0;j<2;j++){end[2*i+j]=Bd[i]*mean[j];for(int q=0;q<4;q++)end[2*i+j]+=Ad[4*i+q]*z[2*q+j];}
 transform(t,Ad,At);double alpha_co=H*std::exp(H*M)*arad*dn;
 double endpoint=zn(t,end)+op4(At)*ce(t,W)+alpha_co*t[29]+nr(bt,4)*e0+std::exp(H*M)*AB*H*H*H*B3/12;
 double Cc=AB*(nr(mean,2)+e0+H*B3/2)+nr(B0,4)*B3;
 double den=1-H*H*Lc/8;if(den<=0)return false;
 return endpoint<=1&&(1+H*H*Cc/8)/den<t[29]&&alpha_co+H*H*Lc/8<1;
}
static void velcmd(const double*t,const double*x,const double*P,double f,const double*v,double*u){
 double k=f/(t[0]*t[5]),qb=x[6]*x[14]+x[7]*x[17]+x[8]*x[20],C=(f*std::max(.5,-qb)+t[0]*t[5]*sq(nr(x+9)))/(t[0]+P[5]);
 // 既存REV165候補の極配置は候補生成のみ。安全性は別途全状態認証。
 double a[6]={1,0,0,0,0,0};int n=0;for(double pole:{2.,2.2,2.4,2.6,2.8}){for(int j=n+1;j>0;j--)a[j]+=pole*a[j-1];n++;}
 double Kbd=-a[1],Kb=k-a[2],Kd=a[3]/k+Kbd,Kq=a[4]/k+Kb,Kv=-a[5]/(C*k),z[8];chart(x,z);
 for(int i=0;i<2;i++)u[i]=Kv*(x[3+i]-v[i])+Kq*z[i]+Kd*3*z[2+i]+Kb*z[4+i]+Kbd*5*z[6+i];
}
extern "C" int romcbf167(const double*t,const double*P,const double*g,const double*x,const double*hx,const double*r,const double*e,const double*mass,const double*O,int n,const double*b,const double*mem,const double*prev,const double*px,int confirmed,int mode,double*rr,double*u,double*mo,double*nm,double*diag){
 auto ts=Clock::now();auto stage=[&](int i){auto now=Clock::now();diag[i]=std::chrono::duration<double,std::micro>(now-ts).count();ts=now;};
 // status 0: UNKNOWN, -1: 設定不一致, -2: 観測契約不成立。参照は採用不可。
 std::fill(diag,diag+8,0.);std::fill(rr,rr+28,0.);std::fill(u,u+4,0.);std::fill(nm,nm+4,0.);
 if(n<0||n>MAXO||mode<0||mode>1||!finite(t,81)||!finite(P,9)||!finite(g,16)||!finite(x,24)||!finite(hx,19)||!finite(r,28)||!finite(e,6)||!finite(O,12*n)||!finite(b,3)||!finite(mem,4)||!finite(mass,2)||t[38]>=1||t[39]>=t[29]||!(t[6]>0&&t[11]>0&&t[12]>=t[11]))return -1;
 if(!consistent(x,hx))return -2;
 int ip[6]={0,1,2,3,4,6};for(int i=0;i<6;i++)if(std::abs(P[ip[i]]-t[i])>1e-12)return -1;
 if(P[5]<0||P[7]!=0||P[8]!=0)return -1;
 for(int i=0;i<6;i++)if(e[i]<0||e[i]>t[17+i])return -2;
 double up,dn,um,dm;if(!bandparams(t,b,up,dn,um,dm))return 0;
 if(mode==1&&!seedband(t,O,n,b))return 0;
 // mem: [前回角認証,帯所属,Pre残り周期,Pre推力]。
 // confirmed は前回入力の実適用、時刻・障害物集合/帯の一致を外部で照合済みのフラグ。
 bool chain=confirmed&&mem[0]==1;
 if(!chain&&!admit(t,x))return 0;
 bool inside=chain&&mem[1]==1;
 if(!inside)inside=inband(b,x[2]-t[17],x[2]+t[17],x[5]-t[18],x[5]+t[18],up,dn);
 // 真質量の初期全域と予測→観測交差。観測矛盾時はUNKNOWN。
 double H=t[6],rate=t[13];mo[0]=t[11];mo[1]=t[12];
 if(chain){if(!finite(prev,4)||!finite(px,24)||mass[0]<t[11]||mass[1]>t[12]||mass[0]>mass[1])return -2;
  mo[0]=std::max(t[11],mass[0]-rate*H);mo[1]=std::min(t[12],mass[1]+rate*H);
  double f=prev[0],F=(x[5]-px[5])/H+t[4],E=2*t[18]/H;
  double Nlo=f*t[31],Nhi=f+t[0]*t[5]*sq(t[32]);
  // 局所方向相関を使用。REV166と同じ物理包含。
  double sq0=-px[8],del=t[19]+H*(std::abs(px[11])+t[20])+.5*(sq(t[32])+f/(t[0]*t[5]))*H*H;
  double zl=std::max(std::cos(t[34]),sq0-del),zh=std::min(1.,sq0+del),dv[3]={px[6]+px[14],px[7]+px[17],px[8]+px[20]},rel=nr(dv),er=t[19]+t[21]+H*(t[32]+t[33]);
  double clo=std::max(t[30],1-.5*sq(rel+er)),chi=std::min(1.,1-.5*sq(std::max(0.,rel-er))),dlo=std::max(0.,nr(px+9)-t[20]-H*f/(t[0]*t[5])),dhi=std::min(t[32],nr(px+9)+t[20]+H*f/(t[0]*t[5]));
  Nlo=std::max(Nlo,zl*(f*clo+t[0]*t[5]*sq(dlo)));Nhi=std::min(Nhi,zh*(f*chi+t[0]*t[5]*sq(dhi)));
  if(F+E<=0||Nlo>Nhi)return -2;mo[0]=std::max(mo[0],Nlo/(F+E)-t[0]-rate*H);if(F-E>0)mo[1]=std::min(mo[1],Nhi/(F-E)-t[0]+rate*H);if(mo[0]>mo[1])return -2;
 }
 double ml=std::max(t[11],mo[0]-rate*H),mh=std::min(t[12],mo[1]+rate*H);stage(0);
 Planes pl;if(!makeplanes(t,x,O,n,pl))return 0;stage(1);
 double ref[28];std::copy(r,r+28,ref);for(int i=0;i<3;i++)ref[i]=x[i];double vd[3];project167(pl.nn,pl.gap,pl.N,x+3,r+4,vd);std::copy(vd,vd+3,ref+4);
 double o[13];raw(t,P,g,hx,ref,o);double fn=clip167(o[0],t[23],t[24]);if(!std::isfinite(fn))return 0;stage(2);
 int it=0;double uc[2];auto success=[&](int stat,double gap,int count,double ff){nm[0]=1;nm[1]=inside||count==0;nm[2]=count;nm[3]=ff;diag[5]=gap;diag[6]=it;diag[7]=stat;stage(4);return stat;};
 // Pre: 固定推力列を証人として保存。後続角入力は毎周期K(k)で再計算。
 if(mode==1&&!inside){
  if(chain&&mem[2]>=1&&mem[2]<=MAXPRE&&mem[3]>=t[23]&&mem[3]<=t[24]){double f=mem[3];corecmd(t,x,f,uc);if(witness(t,P,g,x,hx,ref,f,uc,true,rr,u,it))return success(3,0,int(mem[2])-1,f);return 0;}
  double fs[4]={t[24],t[23],fn,(t[23]+t[24])/.2e1};
  for(int count=1;count<=MAXPRE;count++)for(double f:fs){
   double h=count*H,al,ah;bounds(t,f,al,ah);
   if(!inband(b,x[2]-t[17]+h*(x[5]-t[18])+.5*al*h*h,x[2]+t[17]+h*(x[5]+t[18])+.5*ah*h*h,x[5]-t[18]+h*al,x[5]+t[18]+h*ah,up,dn))continue;
   double gap=cycle(t,x,pl,f,h,t[11],t[12]);if(gap<0)continue;corecmd(t,x,f,uc);if(witness(t,P,g,x,hx,ref,f,uc,true,rr,u,it))return success(3,gap,count-1,f);
  }return 0;
 }
 if(!inside)return 0;
 // 追従候補・前回入力は必ず共同一周期認証。閉包内なら失敗時K0証人。
 double fs[5]={fn,t[23],t[24],chain?prev[0]:fn,(t[23]+t[24])/2};
 for(double f:fs){
  if(f<t[23]||f>t[24]||!bandok(t,x,b,f,up,dn,um,dm))continue;
  double gap=cycle(t,x,pl,f,H,ml,mh);if(gap<0&&mode==0)continue;if(mode==1)gap=std::max(0.,gap);
  velcmd(t,x,P,f,vd,uc);if(witness(t,P,g,x,hx,ref,f,uc,false,rr,u,it)&&angle(t,x,u)){stage(3);return success(1,gap,0,f);}
  corecmd(t,x,f,uc);if(witness(t,P,g,x,hx,ref,f,uc,true,rr,u,it)){stage(3);return success(2,gap,0,f);}
 }
 if(chain&&prev[0]>=t[23]&&prev[0]<=t[24]&&bandok(t,x,b,prev[0],up,dn,um,dm)){
  double gap=cycle(t,x,pl,prev[0],H,ml,mh);if((gap>=0||mode==1)&&realize(t,P,g,x,hx,ref,prev[0],prev+1,rr,u)&&angle(t,x,u))return success(4,mode==1?std::max(0.,gap):gap,0,prev[0]);
 }
 return 0;
}
