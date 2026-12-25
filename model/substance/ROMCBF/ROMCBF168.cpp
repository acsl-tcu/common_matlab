#include "ROMCBF167.cpp"
#include "ROMCBF168.h"
// REV168: 鉛直帯を要求しない一周期共同フィルタ。
// mem=[角認証済,0,0,0]。これは有限周期認証であり、閉包認証とは区別する。
extern "C" int romcbf168(const double*t,const double*P,const double*g,const double*x,const double*hx,const double*r,const double*e,const double*mass,const double*O,int n,const double*mem,const double*prev,const double*px,int confirmed,double*rr,double*u,double*mo,double*nm,double*diag){
 auto ts=Clock::now();auto stage=[&](int i){auto now=Clock::now();diag[i]=std::chrono::duration<double,std::micro>(now-ts).count();ts=now;};
 std::fill(diag,diag+8,0.);std::fill(rr,rr+28,0.);std::fill(u,u+4,0.);std::fill(nm,nm+4,0.);
 if(n<0||n>MAXO||!finite(t,81)||!finite(P,9)||!finite(g,16)||!finite(x,24)||!finite(hx,19)||!finite(r,28)||!finite(e,6)||!finite(O,12*n)||!finite(mem,4)||!finite(mass,2)||t[38]>=1||t[39]>=t[29]||!(t[6]>0&&t[11]>0&&t[12]>=t[11]))return -1;
 if(!consistent(x,hx))return -2;
 int ip[6]={0,1,2,3,4,6};for(int i=0;i<6;i++)if(std::abs(P[ip[i]]-t[i])>1e-12)return -1;
 if(P[5]<0||P[7]!=0||P[8]!=0)return -1;
 for(int i=0;i<6;i++)if(e[i]<0||e[i]>t[17+i])return -2;
 bool chain=confirmed&&mem[0]==1;
 if(!chain&&!admit(t,x))return 0;
 double H=t[6],rate=t[13];mo[0]=t[11];mo[1]=t[12];
 if(chain){if(!finite(prev,4)||!finite(px,24)||mass[0]<t[11]||mass[1]>t[12]||mass[0]>mass[1])return -2;
  mo[0]=std::max(t[11],mass[0]-rate*H);mo[1]=std::min(t[12],mass[1]+rate*H);
  double f=prev[0],F=(x[5]-px[5])/H+t[4],E=2*t[18]/H;
  double Nlo=f*t[31],Nhi=f+t[0]*t[5]*sq(t[32]);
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
 int it=0;double uc[2];auto success=[&](int stat,double gap){nm[0]=1;diag[5]=gap;diag[6]=it;diag[7]=stat;stage(3);return stat;};
 double fs[5]={fn,chain?prev[0]:fn,t[23],t[24],(t[23]+t[24])/2};
 for(int i=0;i<5;i++){double f=fs[i];bool duplicate=false;for(int j=0;j<i;j++)if(f==fs[j])duplicate=true;if(duplicate||f<t[23]||f>t[24])continue;
  double gap=cycle(t,x,pl,f,H,ml,mh);if(gap<1e-9)continue;
  velcmd(t,x,P,f,vd,uc);if(witness(t,P,g,x,hx,ref,f,uc,false,rr,u,it)&&angle(t,x,u))return success(1,gap);
  corecmd(t,x,f,uc);if(witness(t,P,g,x,hx,ref,f,uc,true,rr,u,it))return success(2,gap);
 }
 if(chain&&prev[0]>=t[23]&&prev[0]<=t[24]){
  double gap=cycle(t,x,pl,prev[0],H,ml,mh);if(gap>=1e-9&&realize(t,P,g,x,hx,ref,prev[0],prev+1,rr,u)&&angle(t,x,u))return success(4,gap);
 }
 stage(3);return 0;
}
static void cr(const double*a,const double*b,double*c){for(int i=0;i<3;i++)c[i]=a[(i+1)%3]*b[(i+2)%3]-a[(i+2)%3]*b[(i+1)%3];}
static bool unit3(double*a){double d=nr(a);if(d<1e-10||!std::isfinite(d))return false;for(int i=0;i<3;i++)a[i]/=d;return true;}
static bool normalize(double*x,double*rad){
 double q[3],d[3];std::copy(x+6,x+9,q);std::copy(x+9,x+12,d);if(!unit3(x+6))return false;
 double v=dot(x+6,x+9);for(int i=0;i<3;i++)x[9+i]-=v*x[6+i];
 for(int i=0;i<3;i++){q[i]-=x[6+i];d[i]-=x[9+i];}
 rad[2]+=nr(q);rad[3]+=nr(d);
 double R[9],b[3]={x[14],x[17],x[20]},a[3]={x[12],x[15],x[18]},c[3];std::copy(x+12,x+21,R);
 if(!unit3(b))return false;v=dot(a,b);for(int i=0;i<3;i++)a[i]-=v*b[i];if(!unit3(a))return false;cr(b,a,c);
 for(int i=0;i<3;i++){x[12+3*i]=a[i];x[13+3*i]=c[i];x[14+3*i]=b[i];}
 for(int i=0;i<9;i++)R[i]-=x[12+i];rad[4]+=nr(R,9);return true;
}
// 固定実入力の連続Taylor包絡。中心正規化の誤差も包含する。
// 位置・速度・索・姿勢・角速度の6ブロック球、Mは周期全体の質量範囲。
static bool propagate(const double*t,const double*x,const double*e,const double*u,double ml,double mh,const Planes&p,double*y,double*er,double&gap){
 double H=t[6],f=u[0],mu=t[0]*t[5],k=f/mu,M=t[0]+ml,Mmid=t[0]+.5*(ml+mh);
 const double*q=x+6,*d=x+9,*w=x+21;double b[3]={x[14],x[17],x[20]};
 double jmin=std::min({t[1],t[2],t[3]}),jmax=std::max({t[1],t[2],t[3]}),gamma=0,energy=0,power=0,an=0;
 for(int i=0;i<3;i++){gamma=std::max(gamma,std::abs((t[1+(i+1)%3]-t[1+(i+2)%3])/t[1+i]));energy+=t[1+i]*sq(w[i]);power+=sq(u[1+i])/t[1+i];an+=sq(u[1+i]/t[1+i]);}
 double W=(sqrt(energy)+sqrt(jmax)*e[5]+H*sqrt(power))/sqrt(jmin),D=nr(d)+e[3]+k*H;
 for(int i=0;i<2;i++)W=std::min(W,nr(w)+e[5]+H*(sqrt(an)+gamma/std::sqrt(3.)*W*W));
 double A=sqrt(an)+gamma/std::sqrt(3.)*W*W,Lg=sqrt(2.)*gamma*W;
 double qb=dot(q,b),N=f*qb-mu*sq(nr(d)),EN=f*(e[2]+e[4])+mu*(2*nr(d)+e[3])*e[3];
 double EA=std::max(std::abs(N/M-N/Mmid),std::abs(N/(t[0]+mh)-N/Mmid))+(EN+std::abs(N)*e[2])/M;
 double U=f+mu*D*D,C=(f*(D+W)+2*mu*D*k+U*D)/M+U*t[13]/(M*M);
 double Edd=D*D*e[2]+(2*nr(d)+e[3])*e[3]+k*(e[4]+2*e[2]),Jq=D*D*D+4*k*D+k*W;
 double acc[3],dd[3],wd[3],jw[3],crossw[3];
 for(int i=0;i<3;i++){acc[i]=N/Mmid*q[i]-(i==2?t[4]:0.);dd[i]=-sq(nr(d))*q[i]-k*(b[i]-qb*q[i]);jw[i]=t[1+i]*w[i];}
 cr(w,jw,crossw);for(int i=0;i<3;i++)wd[i]=(u[1+i]-crossw[i])/t[1+i];
 gap=1e300;for(int i=0;i<p.N;i++){const double*n=p.nn+3*i;for(double ell:p.ell[i]){
  double a=dot(n,x)-dot(n,p.c+3*i)-p.sup[i]-p.rad[i]-ell*dot(n,q)-e[0]-ell*e[2];
  double bv=dot(n,x+3)-ell*dot(n,d)-e[1]-ell*e[3];
  double cv=.5*(dot(n,acc)-EA-ell*(dot(n,dd)+Edd)-(C+ell*Jq)*H/3);
  gap=std::min(gap,minquad(a,bv,cv,H));}}
 for(int i=0;i<3;i++){y[i]=x[i]+H*x[3+i]+.5*H*H*acc[i];y[3+i]=x[3+i]+H*acc[i];y[6+i]=q[i]+H*d[i]+.5*H*H*dd[i];y[9+i]=d[i]+H*dd[i];y[21+i]=w[i]+H*wd[i];}
 for(int i=0;i<3;i++){double row[3];cr(x+12+3*i,w,row);for(int j=0;j<3;j++)y[12+3*i+j]=x[12+3*i+j]+H*row[j];}
 er[0]=e[0]+H*e[1]+.5*H*H*EA+C*H*H*H/6;
 er[1]=e[1]+H*EA+.5*C*H*H;
 er[2]=e[2]+H*e[3]+.5*H*H*Edd+Jq*H*H*H/6;
 er[3]=e[3]+H*Edd+.5*Jq*H*H;
 er[4]=e[4]+H*(e[4]*nr(w)+e[5])+.5*H*H*(W*W+A);
 er[5]=e[5]+H*Lg*e[5]+.5*Lg*A*H*H;
 return normalize(y,er)&&finite(er,6)&&gap>=1e-9;
}
// 任意の長さ24以下の入力列。法線は周期ごとに独立に選ぶ。
// 各期の実入力を固定し、全観測に対してHLC参照に逆変換する。
extern "C" int plan168(const double*t,const double*x,const double*rad,const double*mass,const double*O,int n,const double*actions,int N,double*end,double*endrad,double*gaps,double*tubes){
 if(N<1||N>24||n<0||n>MAXO||!finite(t,81)||!finite(x,24)||!finite(rad,6)||!finite(mass,2)||!finite(O,n*12)||!finite(actions,N*4)||mass[0]<t[11]||mass[1]>t[12]||mass[0]>mass[1])return -1;
 double c[24],e[6],T[81];std::copy(x,x+24,c);std::copy(rad,rad+6,e);std::copy(t,t+81,T);
 if(std::abs(nr(c+6)-1)>1e-8||std::abs(dot(c+6,c+9))>1e-8)return -1;
 for(int i=0;i<3;i++)for(int j=0;j<3;j++)if(std::abs(dot(c+12+3*i,c+12+3*j)-(i==j?1.:0.))>1e-8)return -1;
 double Rcross[3];cr(c+12,c+15,Rcross);if(dot(Rcross,c+18)<0.99999999)return -1;
 for(int j=0;j<6;j++){if(rad[j]<0)return -1;T[17+j]=rad[j];}
 if(!admit(T,c))return 0;
 for(int i=0;i<N;i++){
  const double*u=actions+4*i; if(u[0]<t[23]||u[0]>t[24])return 0;
  for(int j=0;j<3;j++)if(std::abs(u[j+1])>t[8+j])return 0;
  double b[3]={c[14],c[17],c[20]};
  // 全後続観測でのHLC正則性（実状態球＋観測誤差）。
  if(-c[8]<=e[2]+t[19]||c[20]<=e[4]+t[21]||-dot(c+6,b)<=e[2]+e[4]+t[19]+t[21])return 0;
  for(int j=0;j<6;j++)T[17+j]=e[j];
  if(!angle(T,c,u))return 0;
  Planes pl;if(!makeplanes(t,c,O,n,pl))return 0;
  double ml=std::max(t[11],mass[0]-(i+1)*t[13]*t[6]),mh=std::min(t[12],mass[1]+(i+1)*t[13]*t[6]);
  double y[24],er[6],gap;if(!propagate(t,c,e,u,ml,mh,pl,y,er,gap))return 0;
  gaps[i]=gap;std::copy(y,y+24,tubes+i*30);std::copy(er,er+6,tubes+i*30+24);
  std::copy(y,y+24,c);std::copy(er,er+6,e);
 }
 std::copy(c,c+24,end);std::copy(e,e+6,endrad);return 1;
}
// 入力を直接適用せず、実HLCの参照値として実現・検査。
extern "C" int realize168(const double*t,const double*P,const double*g,const double*x,const double*hx,const double*r,const double*a,double*rr,double*u){
 if(!consistent(x,hx)||!finite(a,4)||a[0]<t[23]||a[0]>t[24])return 0;
 return realize(t,P,g,x,hx,r,a[0],a+1,rr,u)?1:0;
}
// 証明済み閉包のみをオンライン参照生成に使う。graphDataはFlight初期化の
// 全セル/全後続被覆認証から作成。証明データの自己申告を許すAPIではない。
// graphData列: 下限24、上限24、入力4、active1。容量256。
extern "C" int graphstep168(const double*t,const double*P,const double*g,const double*x,const double*hx,const double*r,const double*eps,const double*graph,int nc,const double*previous,const double*mass,const double*px,int confirmed,double*rr,double*u,double*mo,double*diag){
 // 全質量域で証明した閉包に対し、オンライン包含区間は観測で更新。
 mo[0]=t[11];mo[1]=t[12];
 std::fill(rr,rr+28,0.);std::fill(u,u+4,0.);std::fill(diag,diag+8,0.);
 if(nc<1||nc>256||!finite(t,81)||!finite(P,9)||!finite(g,16)||!finite(x,24)||!finite(hx,19)||!finite(r,28)||!finite(eps,6)||!consistent(x,hx))return -1;
 int ip[6]={0,1,2,3,4,6};for(int i=0;i<6;i++)if(std::abs(P[ip[i]]-t[i])>1e-12)return -1;
 if(P[5]<0||P[7]!=0||P[8]!=0)return -1;
 for(int i=0;i<6;i++)if(eps[i]<0||eps[i]>t[17+i])return -2;
 if(confirmed){
  if(!finite(previous,4)||!finite(px,24)||!finite(mass,2)||mass[0]<t[11]||mass[1]>t[12]||mass[0]>mass[1]||previous[0]<t[23]||previous[0]>t[24])return -2;
  double H=t[6],rate=t[13],f=previous[0],F=(x[5]-px[5])/H+t[4],E=2*t[18]/H;
  mo[0]=std::max(t[11],mass[0]-rate*H);mo[1]=std::min(t[12],mass[1]+rate*H);
  double Nlo=f*t[31],Nhi=f+t[0]*t[5]*sq(t[32]);
  double sq0=-px[8],del=t[19]+H*(std::abs(px[11])+t[20])+.5*(sq(t[32])+f/(t[0]*t[5]))*H*H;
  double zl=std::max(std::cos(t[34]),sq0-del),zh=std::min(1.,sq0+del),dv[3]={px[6]+px[14],px[7]+px[17],px[8]+px[20]},rel=nr(dv),er=t[19]+t[21]+H*(t[32]+t[33]);
  double clo=std::max(t[30],1-.5*sq(rel+er)),chi=std::min(1.,1-.5*sq(std::max(0.,rel-er))),dlo=std::max(0.,nr(px+9)-t[20]-H*f/(t[0]*t[5])),dhi=std::min(t[32],nr(px+9)+t[20]+H*f/(t[0]*t[5]));
  Nlo=std::max(Nlo,zl*(f*clo+t[0]*t[5]*sq(dlo)));Nhi=std::min(Nhi,zh*(f*chi+t[0]*t[5]*sq(dhi)));
  if(F+E<=0||Nlo>Nhi)return -2;
  mo[0]=std::max(mo[0],Nlo/(F+E)-t[0]-rate*H);if(F-E>0)mo[1]=std::min(mo[1],Nhi/(F-E)-t[0]+rate*H);
  if(mo[0]>mo[1])return -2;
 }
 double rawout[13],nom[4];raw(t,P,g,hx,r,rawout);nom[0]=rawout[0];
 if(!solve3(rawout+1,rawout+10,nom+1))std::copy(previous,previous+4,nom);
 int best=-1;double cost=1e300;
 for(int j=0;j<nc;j++){const double*c=graph+53*j;if(c[52]!=1||!finite(c,53))continue;
  bool in=true;for(int i=0;i<24;i++)if(x[i]<c[i]||x[i]>c[24+i])in=false;if(!in)continue;
  double v=0;for(int i=0;i<4;i++)v+=sq((c[48+i]-nom[i])/(i==0?t[7]:t[7+i]));
  if(v<cost){best=j;cost=v;}}
 if(best<0)return 0;
 const double*a=graph+53*best;
 if(a[48]<t[23]||a[48]>t[24])return -1;
 if(!realize(t,P,g,x,hx,r,a[48],a+49,rr,u))return 0;
 diag[5]=cost;diag[7]=best+1;return 5; // 閉包所属＋認証済み入力
}
