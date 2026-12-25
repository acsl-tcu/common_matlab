#include "ROMCBF169.cpp"
#include "ROMCBF170.h"
// 候補生成のみ：目標位置誤差も速度指令へ戻す。安全判定と分離する。
// 各部位支持面から接線を選ぶ。純粋な法線射影による正面停止を回避。
static void desired170(const double*t,const double*x,const double*r,const double*O,int n,const Planes&pl,double*v){
 double v0=nr(r+4),delta[3];
 for(int i=0;i<3;i++){delta[i]=r[i]-x[i];v[i]=r[4+i]+.65*delta[i];}
 // 速度上限は候補生成のスケールのみ。安全集合への速度上限追加ではない。
 double cap=std::max(v0,.6),len=nr(v);
 if(len>cap)for(int i=0;i<3;i++)v[i]*=cap/len;
 double nominal[3];std::copy(v,v+3,nominal);
 // 避ける方向を全3Dから選ぶ。正面では楕円体の支持幅と地面を比較する。
 for(int i=0;i<n;i++){
  int j=3*i;for(int k=1;k<3;k++)if(pl.gap[3*i+k]<pl.gap[j])j=3*i+k;
  const double*normal=pl.nn+3*j;double approach=-dot(normal,v);
  double gap=pl.gap[j],reach=1.0+4.0*std::max(.3,nr(v));
  if(approach<=0||gap>=reach)continue;
  double tangent[3];for(int k=0;k<3;k++)tangent[k]=v[k]+approach*normal[k];
  if(nr(tangent)<.25*std::max(.2,nr(v))){
   double best=-1e300,dir[3]={};
   for(int a=0;a<3;a++)for(double sign:{-1.,1.}){
    double q[3]={};q[a]=sign;double d=dot(q,normal);for(int k=0;k<3;k++)q[k]-=d*normal[k];
    double qn=nr(q);if(qn<1e-6)continue;for(int k=0;k<3;k++)q[k]/=qn;
    const double*o=O+12*i;double sv[3]={};for(int k=0;k<3;k++)for(int h=0;h<3;h++)sv[k]+=o[3+3*h+k]*q[h];
    // 形状の支持幅、入力済み速度、地面までの空間によって選択。
    double ground=x[2]-std::max(t[14],t[16])-t[17];
    double score=dot(q,nominal)+.35*dot(q,x+3)-.3*nr(sv)-.08*std::abs(q[2])*t[5];
    if(q[2]<0)score-=std::max(0.,-q[2]*reach-ground)*2;
    if(score>best){best=score;std::copy(q,q+3,dir);}
   }
   for(int k=0;k<3;k++)tangent[k]=dir[k]*std::max(.2,nr(v));
  }
  double weight=clip167((reach-gap)/std::max(.1,.5*reach),0.,1.),tn=nr(tangent);
  if(tn>1e-9)for(int k=0;k<3;k++)v[k]+=weight*(approach*normal[k]+1.35*cap*tangent[k]/tn);
 }
 double candidate[3];std::copy(v,v+3,candidate);len=nr(candidate);if(len>cap)for(double &u:candidate)u*=cap/len;
 project167(pl.nn,pl.gap,pl.N,x+3,candidate,v);
}
// 観測交差は証明済み時のみ。矛盾のときは縮小区間を破棄し全物理域へ戻す。
// return: 1=交差成立、0=初回/全域、-1=観測矛盾（全域リセット）。
static int mass170(const double*t,const double*x,const double*px,const double*prev,const double*m,int confirmed,double*out){
 out[0]=t[11];out[1]=t[12];if(!confirmed)return 0;
 if(!finite(px,24)||!finite(prev,4)||!finite(m,2)||m[0]<t[11]||m[1]>t[12]||m[0]>m[1]||prev[0]<t[23]||prev[0]>t[24])return -1;
 double H=t[6],rate=t[13],f=prev[0],F=(x[5]-px[5])/H+t[4],E=2*t[18]/H;
 double Nlo=f*t[31],Nhi=f+t[0]*t[5]*sq(t[32]);
 double sq0=-px[8],del=t[19]+H*(std::abs(px[11])+t[20])+.5*(sq(t[32])+f/(t[0]*t[5]))*H*H;
 double zl=std::max(std::cos(t[34]),sq0-del),zh=std::min(1.,sq0+del),dv[3]={px[6]+px[14],px[7]+px[17],px[8]+px[20]},rel=nr(dv),er=t[19]+t[21]+H*(t[32]+t[33]);
 double clo=std::max(t[30],1-.5*sq(rel+er)),chi=std::min(1.,1-.5*sq(std::max(0.,rel-er))),dlo=std::max(0.,nr(px+9)-t[20]-H*f/(t[0]*t[5])),dhi=std::min(t[32],nr(px+9)+t[20]+H*f/(t[0]*t[5]));
 Nlo=std::max(Nlo,zl*(f*clo+t[0]*t[5]*sq(dlo)));Nhi=std::min(Nhi,zh*(f*chi+t[0]*t[5]*sq(dhi)));
 if(F+E<=0||Nlo>Nhi)return -1;
 double lo=std::max({t[11],m[0]-rate*H,Nlo/(F+E)-t[0]-rate*H});
 double hi=std::min(t[12],m[1]+rate*H);if(F-E>0)hi=std::min(hi,Nhi/(F-E)-t[0]+rate*H);
 if(lo>hi)return -1;out[0]=lo;out[1]=hi;return 1;
}
// mode5: Sim検証専用。6/7=REV169共同閉包、8=一周期共同認証のみ。
// 共同閉包がない横方向環境でも候補を検証し、その保証範囲を明示する。
extern "C" int romcbf170(const double*t,const double*P,const double*g,const double*x,const double*hx,const double*r,const double*e,const double*mass,const double*O,int n,const double*mem,const double*prev,const double*px,int confirmed,const double*old,double*planes,double*rr,double*u,double*mo,double*nm,double*diag){
 auto start=Clock::now();struct Timer{double*d;Clock::time_point s;~Timer(){d[3]=std::chrono::duration<double,std::micro>(Clock::now()-s).count();}}timer{diag,start};
 std::fill(diag,diag+8,0.);std::fill(nm,nm+4,0.);std::fill(rr,rr+28,0.);std::fill(u,u+4,0.);std::fill(planes,planes+195,0.);
 if(n<0||n>MAXO||!finite(t,81)||!finite(P,9)||!finite(g,16)||!finite(x,24)||!finite(hx,19)||!finite(r,28)||!finite(e,6)||!finite(O,n*12)||!finite(mem,4)||t[38]>=1||t[39]>=t[29]||!(t[6]>0&&t[11]>0&&t[12]>=t[11]))return -1;
 if(!consistent(x,hx)){diag[0]=-21;return -2;}
 int ip[6]={0,1,2,3,4,6};for(int i=0;i<6;i++)if(std::abs(P[ip[i]]-t[i])>1e-12)return -1;
 if(P[5]<0||P[7]!=0||P[8]!=0)return -1;
 for(int i=0;i<6;i++)if(e[i]<0||e[i]>t[17+i]+1e-14){diag[0]=-22;return -2;}
 bool chain=confirmed&&mem[0]==1;
 int mi=mass170(t,x,px,prev,mass,chain,mo);diag[0]=mi;
 if(mi<0)chain=false; // 観測の矛盾を隠さず、独立に再所属する。
 if(!chain&&!admit(t,x)){diag[1]=-31;return 0;}
 double gaps[MAXO+1];bool joint=seed169(t,x,O,n,old,chain&&mem[1]==1,planes,gaps);
 // 旧種集合以外の幾何については有限周期のみ。閉包状態を偽装しない。
 if(!joint)std::fill(planes,planes+195,0.);
 Planes pl;if(!makeplanes(t,x,O,n,pl)){diag[1]=-32;return 0;}
 double vd[3];desired170(t,x,r,O,n,pl,vd);
 double ref[28];std::copy(r,r+28,ref);for(int i=0;i<3;i++)ref[i]=x[i];std::copy(vd,vd+3,ref+4);
 double nom[13];raw(t,P,g,hx,ref,nom);if(!finite(nom,13)){diag[1]=-33;return 0;}
 // HLC推力は最新EKF質量を使って実現するが、候補推力は保証区間中心
 // と実索方向から荷の鉛直加速度を逆算する。EKF初期質量の偏差を補償。
 double mm=mi==1?.5*(mo[0]+mo[1]):clip167(P[5],mo[0],mo[1]);
 double qb=x[6]*x[14]+x[7]*x[17]+x[8]*x[20];
 if(qb>=0||x[8]>=0){diag[1]=-33;return 0;}
 double az=2.4*(vd[2]-x[5])+r[10];
 double fn=clip167(((t[0]+mm)*(t[4]+az)/(-x[8])-t[0]*t[5]*sq(nr(x+9)))/(-qb),t[23],t[24]),H=t[6],ml=std::max(t[11],mo[0]-t[13]*H),mh=std::min(t[12],mo[1]+t[13]*H);
 double fs[5]={fn,chain?prev[0]:fn,t[23],t[24],(t[23]+t[24])*.5};
 auto validjoint=[&](double f){if(!joint)return false;for(int i=0;i<=n;i++){double a,b;const double*nn=planes+3*i;if(!support169(t,i<n?O+12*i:nullptr,nn,b,a)||path169(t,x,nn,b,a,f,mh)<1e-9)return false;}return true;};
 auto finish=[&](int s,double gap,double scale){nm[0]=1;nm[1]=(s==6||s==7);diag[5]=gap;diag[6]=scale;diag[7]=s;return s;};
 // まず運動候補の強さを段階的に調整。角認証と全障害物認証は変更しない。
 for(int k=0;k<5;k++){double f=fs[k];bool dup=false;for(int j=0;j<k;j++)if(f==fs[j])dup=true;if(dup||f<t[23]||f>t[24])continue;
  double gap=cycle(t,x,pl,f,H,ml,mh);if(gap<1e-9)continue;
  if(joint&&!validjoint(f))continue;
  double a[2],b[2];velcmd(t,x,P,f,vd,a);corecmd(t,x,f,b);
  for(double scale:{1.,.5,.25,.125}){
   double cmd[2]={b[0]+scale*(a[0]-b[0]),b[1]+scale*(a[1]-b[1])};int it;
   if(witness(t,P,g,x,hx,ref,f,cmd,false,rr,u,it)&&angle(t,x,u))return finish(joint?6:8,gap,scale);
  }
  int it;if(witness(t,P,g,x,hx,ref,f,b,true,rr,u,it))return finish(joint?6:8,gap,0);
 }
 if(joint){
  double cmd[2];int it;corecmd(t,x,t[24],cmd);
  if(witness(t,P,g,x,hx,ref,t[24],cmd,true,rr,u,it))return finish(7,0,0);
 }
 diag[1]=-34;return 0;
}
