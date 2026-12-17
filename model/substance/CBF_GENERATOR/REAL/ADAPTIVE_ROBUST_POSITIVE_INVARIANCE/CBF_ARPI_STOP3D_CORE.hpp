#include "CBF_ARPI_STOP3D_REGION.hpp"
#include "CBF_ARPI_STOP3D_PROJECT.hpp"
#include <vector>
#include <chrono>
struct Plan {std::array<int,4> n{}; std::array<double,12> e{};};
struct Result {V a; Plan p; double m,need; bool blocked;};
static V endpoint(const Plan& p,int i){return {p.e[i],p.e[4+i],p.e[8+i]};}
static void set(Plan& p,int i,V a){for(int j=0;j<3;++j)p.e[4*j+i]=a[j];}
static int count(const Plan&p){int s=0;for(int k:p.n)s+=k;return s;}
static double dotv(V a,V b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
static bool makeplan(V v,V a,const double*d,bool direct,Plan& p){
 p=Plan{};double H=d[0],J=.98*d[1],A=d[2],AZ=d[3],s=len(v);
 if(direct){if(s<1e-9)return false;V u=mul(v,1/s);double ap=dotv(u,a),b=std::min({A,AZ/std::max(std::abs(u[2]),1e-15),std::sqrt(J*s+.5*ap*ap)});if(b<1e-12||ap+b<0)return false;
 int r=std::max(1,(int)std::ceil(len(add(a,mul(u,b)))/(J*H))),f=std::max(1,(int)std::ceil(b/(J*H)));double h=(s/H+(r+1)*ap/2)/b-(r+f)/2.;if(h>4096)return false;int hold=std::max(0,(int)std::ceil(h));
 for(double scale:{1.,1.03,1.08,1.15}){int n1=std::ceil(r*scale),n3=std::ceil(f*scale);if(n1+hold+n3>4096)continue;V q=mul(add(mul(v,1/H),mul(a,(n1+1)/2.)),1/((n1+n3)/2.+hold));if(len(q)>A||std::abs(q[2])>AZ||len(add(q,a))>J*H*n1||len(q)>J*H*n3)continue;p.n={n1,hold,n3,0};set(p,0,mul(q,-1));set(p,1,mul(q,-1));return true;}return false;}
 if(s>1.8||len(a)>A||std::abs(a[2])>AZ)return false;
 p.n[0]=std::ceil(len(a)/(J*H));V w=add(v,mul(a,p.n[0]>0?H*(p.n[0]+1)/2:0));s=len(w);if(s<=1e-13)return true;V u=mul(w,1/s);A=std::min(A,AZ/std::max(std::abs(u[2]),1e-15));int nr=std::ceil(A/(J*H));auto cap=[&](int N){int r=std::min(N/2,nr);return H*std::min(J*H*r,A)*(N-r);};if(cap(4096)<s)return false;int N=std::max(2,(int)std::ceil(2*std::sqrt(s/(J*H*H)))),lo,hi;if(N<=4096&&cap(N)>=s){lo=2;hi=N;}else{lo=std::max(2,std::min(N,4096));hi=4096;}while(lo<hi){int m=(lo+hi)/2;if(cap(m)>=s)hi=m;else lo=m+1;}N=lo;int r=std::min(N/2,nr);p.n[1]=r;p.n[2]=N-2*r;p.n[3]=r;V q=mul(u,-s/(H*(N-r)));set(p,1,q);set(p,2,q);return count(p)<=4096;
}
static double geom(const double*Vv,const double*N,const double*b,int m){double g=INFINITY;for(int i=0;i<m;++i)for(int j=0;j<37;++j)g=std::min(g,N[3*i]*Vv[j]+N[3*i+1]*Vv[37+j]+N[3*i+2]*Vv[74+j]-b[i]);return g;}
static void reg(V p,V v,V a,const Plan& pl,const double*d,const double*parts,double*verts,double*stats){region_native(p.data(),v.data(),a.data(),pl.n.data(),pl.e.data(),d,parts,verts,stats);}
extern "C" int fused_update(const double*pp,const double*vv,const double*aa,const int*nn,const double*ee,const double*dd,const double*N,const double*b,int m,const double*d,const double*parts,int horizon,double*out,int*no,double*eo,double*diag){
 auto start=std::chrono::steady_clock::now();int evals=0,projs=0; V p=read(pp),v=read(vv),a=read(aa),des=read(dd);double H=d[0],sc=d[1]*H;V pn=add(add(p,mul(v,H)),mul(a,.5*H*H)),vn=add(v,mul(a,H));Plan prev;std::copy(nn,nn+4,prev.n.begin());std::copy(ee,ee+12,prev.e.begin());Plan shift=prev;V aw{};bool found=false;
 for(int i=0;i<4;++i)if(prev.n[i]>0){V end=endpoint(prev,i);aw=add(a,mul(sub(end,a),1./prev.n[i]));--shift.n[i];if(!shift.n[i])aw=end;found=true;break;}
 if(!found){double l=.22,l2=(1-(1-H*l)*(1-H*l))/H;V w=mul(add(a,mul(v,l2)),1/(l2-l));aw=sub(mul(w,-l*(1-H*l)),mul(sub(v,w),l2*(1-H*l2)));}
 double verts[111],stats[2];bool bl=false;auto evaluate=[&](V x,const Plan&pl,bool&blocked)->double{++evals;reg(pn,vn,x,pl,d,parts,verts,stats);if(count(pl)>horizon)return -INFINITY;double k=std::min(stats[0],sc-len(sub(x,a))),g=geom(verts,N,b,m);blocked=(k>=1e-8&&g<1e-8);return std::min(k,g);};
 double margin=evaluate(aw,shift,bl);if(!std::isfinite(margin)||margin< -1e-10)return -1;Result base{aw,shift,margin,stats[1],false};V dv=sub(des,a);V target=add(a,mul(dv,std::min(1.,std::max(0.,sc-1e-9)/std::max(len(dv),1e-15))));bool blocked=false,done=false;int i=0;
 for(double step:{1.,.75,.5,.25,.125}){V x=add(aw,mul(sub(target,aw),step));for(bool dir:{true,false}){Plan pl;if(!makeplan(vn,x,d,dir,pl))continue;double mm=evaluate(x,pl,bl);blocked|=bl;if(mm>=1e-8){base={x,pl,mm,stats[1],blocked&&i>0};done=true;break;}}if(done)break;++i;}if(!done)base.blocked=blocked;
 Result best=base;V delta=sub(base.a,target);double cost0=dotv(delta,delta),bestcost=cost0;int accepted=0;diag[0]=cost0;
 if(m&&cost0>=1e-16){std::vector<std::array<int,4>> seeds;for(V z:{target,base.a}){Plan q;if(makeplan(vn,z,d,false,q)){for(int j:{0,1,3})q.n[j]=std::max(1,q.n[j]);if(std::find(seeds.begin(),seeds.end(),q.n)==seeds.end())seeds.push_back(q.n);}}
 for(auto ns:seeds){for(int j:{0,1,3})++ns[j];Plan pl;pl.n=ns;if(count(pl)>std::min(4096,horizon))continue;int n0=ns[0],n1=ns[1],n2=ns[2],n3=ns[3];double den=(n1+n3)/2.+n2,k=(n0+1)/2./den;if(k<=0)continue;V q0=add(mul(vn,1/(H*den)),mul(a,k));set(pl,1,mul(q0,-1));set(pl,2,mul(q0,-1));double V0[111],sv[111];reg(pn,vn,a,pl,d,parts,V0,stats);Plan dp;dp.n=ns;V ax={sc,0,0};set(dp,1,mul(ax,-k));set(dp,2,mul(ax,-k));reg(V{},V{},ax,dp,d,parts,sv,stats);
 std::vector<double> G,B;bool feasible=true;auto append=[&](V g,double b0){for(double x:g)G.push_back(x);B.push_back(b0);};for(int j=0;j<=m;++j){V g=j<m?read(N+3*j):V{0,0,1};double bj=j<m?b[j]:d[9];double lo=-INFINITY,hi=INFINITY;for(int l=0;l<37;++l){double val=g[0]*V0[l]+g[1]*V0[37+l]+g[2]*V0[74+l]-bj;if(sv[l]>1e-12)lo=std::max(lo,(1.05e-8-val)/sv[l]);else if(sv[l]<-1e-12)hi=std::min(hi,(1.05e-8-val)/sv[l]);else if(val<1e-8){feasible=false;break;}}if(!feasible)break;if(lo>-1)append(g,-lo);if(hi<1)append(mul(g,-1),hi);}if(!feasible)continue;
 double lim[8]={sc,d[2],d[3],d[2],d[3],n0*sc,n1*sc,n3*sc};for(auto&l:lim)l-=2e-8;double C[9]={0,0,0,-a[0]/sc,-a[1]/sc,-a[2]/sc,-q0[0]/(k*sc),-q0[1]/(k*sc),-q0[2]/(k*sc)};double R[3]={lim[0]/sc,std::min(lim[1],lim[5])/sc,std::min({lim[3],lim[6],lim[7]})/(k*sc)};double lo=std::max((-lim[2]-a[2])/sc,(-lim[4]-q0[2])/(k*sc)),hi=std::min((lim[2]-a[2])/sc,(lim[4]-q0[2])/(k*sc));if(lo>hi||std::min({R[0],R[1],R[2]})<=0)continue;append({0,0,1},-lo);append({0,0,-1},hi);V xt=mul(sub(target,a),1/sc),x;++projs;if(!project3(xt.data(),C,R,3,G.data(),B.data(),B.size(),x.data()))continue;
 V an=add(a,mul(x,sc)),q=add(mul(vn,1/(H*den)),mul(an,k));set(pl,1,mul(q,-1));set(pl,2,mul(q,-1));double mm=evaluate(an,pl,bl);double c=dotv(sub(an,target),sub(an,target));double lens[8]={len(mul(x,sc)),len(an),std::abs(an[2]),len(q),std::abs(q[2]),len(an),len(q),len(q)};bool ok=true;for(int j=0;j<8;++j)if(1-lens[j]*lens[j]/(lim[j]*lim[j])< -1e-10)ok=false;V terminal=add(vn,mul(sub(mul(an,(n0+1)/2.),mul(q,den)),H));if(mm>=1e-8&&ok&&len(terminal)<1e-9&&c<bestcost-1e-14){best={an,pl,mm,stats[1],true};bestcost=c;accepted=1;}if(bestcost<1e-15)break;
 }}
 for(int j=0;j<3;++j){out[j]=pn[j];out[3+j]=vn[j];out[6+j]=best.a[j];diag[6+j]=target[j];diag[9+j]=base.a[j];diag[12+j]=best.a[j];}out[9]=best.m;out[10]=best.need;out[11]=best.blocked;std::copy(best.p.n.begin(),best.p.n.end(),no);std::copy(best.p.e.begin(),best.p.e.end(),eo);diag[1]=bestcost;diag[2]=accepted;diag[3]=len(sub(best.a,base.a));diag[4]=best.m;diag[5]=0;diag[15]=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();diag[16]=evals;diag[17]=projs;return 1;
}
