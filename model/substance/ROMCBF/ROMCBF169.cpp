#include "ROMCBF168.cpp"
#include "ROMCBF169.h"
// 各障害物の独立3D支持面。運動方向ではなく安全領域を定義する。
static bool support169(const double*t,const double*o,const double*n,double&b,double&a){
 if(!finite(n,3)||std::abs(nr(n)-1)>1e-8)return false;
 double s=n[2]*cos(t[34])-hypot(n[0],n[1])*sin(t[34]);
 a=-t[4]*n[2]+t[24]*t[30]*s/(t[0]+t[12]);
 if(!(s>0&&a>1e-8))return false;
 b=std::max({t[14],t[16],t[15]-t[5]*s});
 if(o){double v[3]={};for(int j=0;j<3;j++)for(int i=0;i<3;i++)v[j]+=o[3+3*i+j]*n[i];b+=dot(o,n)+nr(v);}
 return std::isfinite(b);
}
static double h169(const double*t,const double*x,const double*n,double b,double a){
 return dot(x,n)-t[17]-b-sq(std::min(0.,dot(x+3,n)-t[18]))/(2*a);
}
// 下側位置・速度包絡からhの周期内最小値を厳密な区分二次式で評価。
static double path169(const double*t,const double*x,const double*n,double b,double a,double f,double mh){
 double s=n[2]*cos(t[34])-hypot(n[0],n[1])*sin(t[34]);
 double d=-t[4]*n[2]+f*t[30]*s/(t[0]+mh),H=t[6];
 double p=dot(x,n)-t[17]-b,v=dot(x+3,n)-t[18];
 double cuts[3]={0,H,H};int N=2;
 if(d!=0&&-v/d>0&&-v/d<H){cuts[1]=-v/d;cuts[2]=H;N=3;}
 double out=1e300;
 for(int i=0;i<N-1;i++){
  double l=cuts[i],r=cuts[i+1],p0=p+v*l+.5*d*l*l,v0=v+d*l;
  bool neg=v+d*(l+r)*.5<0;
  double c0=p0,c1=v0,c2=.5*d;
  if(neg){c0-=v0*v0/(2*a);c1-=v0*d/a;c2-=d*d/(2*a);}
  out=std::min(out,minquad(c0,c1,c2,r-l));
 }
 return out;
}
extern "C" int seed169(const double*t,const double*x,const double*O,int n,const double*old,int keep,double*planes,double*gaps){
 if(n<0||n>MAXO||!finite(t,81)||!finite(x,24)||!finite(O,n*12)||!admit(t,x)&&!keep)return 0;
 std::fill(planes,planes+3*(MAXO+1),0.);
 for(int i=0;i<=n;i++){
  const double*o=i<n?O+12*i:nullptr;double best=-1e300,nn[3]={0,0,1};
  if(keep){std::copy(old+3*i,old+3*i+3,nn);double b,a;if(!support169(t,o,nn,b,a))return 0;best=h169(t,x,nn,b,a);}
  else {
   // 初期化時だけ法線探索。非認証の方向を強制せずUNKNOWNにする。
   for(int j=0;j<=12;j++)for(int k=0;k<(j&&o?16:1);k++){
    if(!o&&j)continue;double ang=j*0.04,phase=2*3.141592653589793*k/16;
    double z[3]={sin(ang)*cos(phase),sin(ang)*sin(phase),cos(ang)},b,a;
    if(!support169(t,o,z,b,a))continue;double h=h169(t,x,z,b,a);
    if(h>best){best=h;std::copy(z,z+3,nn);}
   }
   if(best<1e-8)return 0;
  }
  std::copy(nn,nn+3,planes+3*i);gaps[i]=best;
 }
 return 1;
}
// confirmed: 同一環境・同一法線・前入力実適用を外部で照合した場合のみ。
// 履歴を使うが、前の入力を無条件に再利用しない。
extern "C" int romcbf169(const double*t,const double*P,const double*g,const double*x,const double*hx,const double*r,const double*e,const double*mass,const double*O,int n,const double*mem,const double*prev,const double*px,int confirmed,const double*old,double*planes,double*rr,double*u,double*mo,double*nm,double*diag){
 std::fill(diag,diag+8,0.);std::fill(nm,nm+4,0.);std::fill(rr,rr+28,0.);std::fill(u,u+4,0.);
 struct Timer{double*d;Clock::time_point start;~Timer(){d[3]=std::chrono::duration<double,std::micro>(Clock::now()-start).count();}} timer{diag,Clock::now()};
 if(n<0||n>MAXO||!finite(mem,4)||!finite(t,81)||!finite(e,6)||!finite(x,24)||!finite(O,n*12))return -1;
 bool chain=confirmed&&mem[0]==1&&mem[1]==1;
 if(chain&&!finite(old,3*(n+1)))return -1;
 double gap[MAXO+1];if(!seed169(t,x,O,n,old,chain,planes,gap))return 0;
 int st=romcbf168(t,P,g,x,hx,r,e,mass,O,n,mem,prev,px,chain,rr,u,mo,nm,diag);
 if(st<0)return st;
 auto valid=[&](double f){double minv=1e300;for(int i=0;i<=n;i++){double a,b;const double*nn=planes+3*i;if(!support169(t,i<n?O+12*i:nullptr,nn,b,a))return false;minv=std::min(minv,path169(t,x,nn,b,a,f,std::min(t[12],mo[1]+t[13]*t[6])));}diag[4]=minv;return minv>=1e-9;};
 if(st>0&&valid(u[0])){nm[1]=1;diag[7]=6;return 6;}
 // 共通バックアップ：支持面すべてでh非減少。角運動は既存coreの認証条件。
 // 数値逆変換が失敗した場合はUNKNOWNであり、安全入力とは扱わない。
 double uc[2];int it=0;corecmd(t,x,t[24],uc);
 if(!witness(t,P,g,x,hx,r,t[24],uc,true,rr,u,it))return 0;
 nm[0]=nm[1]=1;diag[6]=it;diag[7]=7;return 7;
}

// 任意入力列によるPre。終端の実状態包絡全体が新しい種集合に入る場合のみ認証。
extern "C" int pre169(const double*t,const double*x,const double*rad,const double*mass,const double*O,int n,const double*actions,int N,double*end,double*er,double*gaps,double*tubes,double*planes){
 int s=plan168(t,x,rad,mass,O,n,actions,N,end,er,gaps,tubes);if(s!=1)return s;
 double T[81],old[195]={},gg[65];std::copy(t,t+81,T);for(int i=0;i<6;i++)T[17+i]=er[i];
 return seed169(T,end,O,n,old,0,planes,gg);
}
