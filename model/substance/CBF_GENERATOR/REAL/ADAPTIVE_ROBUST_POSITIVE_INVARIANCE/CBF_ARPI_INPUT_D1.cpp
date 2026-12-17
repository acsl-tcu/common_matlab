// Experimental bounded D1 selector, matching coupled.py (not production projectA).
// Workspace allocated by caller; all row bounds recomputed from preflight data.
#include <cmath>
#include <algorithm>
#include <limits>
#include <array>
using V=std::array<double,4>;
static double dot(const double*a,const double*b,int n){double s=0;for(int i=0;i<n;i++)s+=a[i]*b[i];return s;}
static void basis(const V&v,double*q){double t=v[0],a=v[1],b=v[2],c=v[3];double x[]={1,a,b,c,a*a,b*b,c*c,a*b,a*c,b*c};for(int i=0;i<10;i++){q[i]=x[i];q[10+i]=t*x[i];}for(int i=0;i<4;i++)q[20+i]=t*t*x[i];q[24]=t*t*t;}
extern "C" int select_d1(const double*L,const double*U,const double*b,int n,const double*A,const double*B,const double*Q,int nq,const double*hbase,const double*hh,double tail,const double*ct,const double*DU,const double*lo,const double*hi,const double*z,const double*trim,const double*raw,const double*backup,const double*prev,const double*P,const double*groups,int gs,double*lz,double*active,double*out,double*diag){
 V lb,ub,scale,r,bu,pr,box;double az[16],h0[16],vm[4],screen_margin=INFINITY;int checks=0,scanned=0;
 for(int i=0;i<4;i++){r[i]=raw[i];bu[i]=backup[i];pr[i]=prev[i];lb[i]=std::max(lo[i]+DU[i],trim[i]-ct[i]+DU[i]);ub[i]=std::min(hi[i]-DU[i],trim[i]+ct[i]-DU[i]);scale[i]=(hi[i]-lo[i])/2;if(!std::isfinite(r[i])||!std::isfinite(bu[i])||!std::isfinite(pr[i])||!(scale[i]>0)||lb[i]>ub[i])return 0;box[i]=std::clamp(r[i],lb[i],ub[i]);pr[i]=std::clamp(pr[i],lb[i],ub[i]);vm[i]=std::max({std::abs(lb[i]-trim[i]),std::abs(ub[i]-trim[i]),std::abs(bu[i]-trim[i])});}
 for(int i=0;i<16;i++){az[i]=dot(A+16*i,z,16);h0[i]=std::abs(z[i])+hbase[i];}
 for(int s=0,k=0;s<n;s+=gs,k++){int end=std::min(n,s+gs);const double*g=groups+21*k;double bd=g[20];for(int i=0;i<16;i++)bd+=g[i]*std::abs(z[i]);for(int i=0;i<4;i++)bd+=g[16+i]*vm[i];bd+=1e-12*(1+std::abs(bd));active[k]=!(std::isfinite(bd)&&bd<=1-1e-7-1e-9);if(active[k]){for(int i=s;i<end;i++)lz[i]=dot(L+16*i,z,16);scanned+=end-s;}else screen_margin=std::min(screen_margin,1-bd);}
 auto hold=[&](const V&v)->double{double f[16],sum=0,hm=INFINITY;for(int i=0;i<16;i++){f[i]=az[i]+dot(B+4*i,v.data(),4);sum+=std::abs(f[i]);}for(int i=0;i<16;i++){double a=h0[i]+tail*sum;for(int k=0;k<nq;k++)a+=std::abs(dot(Q+256*k+16*i,f,16));double m=hh[i]-a;if(!std::isfinite(m))return -INFINITY;hm=std::min(hm,m);}return hm;};
 auto delta=[&](const V&u){V v;for(int i=0;i<4;i++)v[i]=u[i]-trim[i];return v;};
 auto margin=[&](const V&u)->double{V v=delta(u);double m=hold(v),ep=screen_margin;for(int i=0;i<4;i++)m=std::min({m,ct[i]-DU[i]-std::abs(v[i]),u[i]-lo[i]-DU[i],hi[i]-DU[i]-u[i]});for(int s=0,k=0;s<n;s+=gs,k++)if(active[k])for(int i=s;i<std::min(n,s+gs);i++){double x=1-std::abs(lz[i]+dot(U+4*i,v.data(),4))-b[i];if(!std::isfinite(x))return -INFINITY;ep=std::min(ep,x);}return std::min(m,ep);};
 auto check=[&](const V&u){checks++;for(int i=0;i<4;i++)if(!std::isfinite(u[i])||u[i]<lb[i]||u[i]>ub[i])return false;V v=delta(u);if(hold(v)<1e-10)return false;for(int s=0,k=0;s<n;s+=gs,k++)if(active[k])for(int i=s;i<std::min(n,s+gs);i++){double x=std::abs(lz[i]+dot(U+4*i,v.data(),4))+b[i];if(!std::isfinite(x)||x>1-1e-7)return false;}return true;};
 auto finish=[&](const V&u,int kind){bool final_ok=check(u);--checks;if(!final_ok)return 0;double m=margin(u);if(!std::isfinite(m)||m< -1e-10)return 0;for(int i=0;i<4;i++)out[i]=u[i];diag[0]=m-1e-13;diag[1]=checks;diag[2]=scanned;diag[3]=n-scanned;return kind;};
 // raw may have failed a conservative precheck but still pass exact inequalities.
 if(check(r))return finish(r,1);
 double base[4],rs[4],q[25];basis(r,q);for(int i=0;i<4;i++)base[i]=dot(P+25*i,q,25);
 // Exact analytic basis Jacobian via product rule for monomials.
 const int ex[25][4]={{0,0,0,0},{0,1,0,0},{0,0,1,0},{0,0,0,1},{0,2,0,0},{0,0,2,0},{0,0,0,2},{0,1,1,0},{0,1,0,1},{0,0,1,1},{1,0,0,0},{1,1,0,0},{1,0,1,0},{1,0,0,1},{1,2,0,0},{1,0,2,0},{1,0,0,2},{1,1,1,0},{1,1,0,1},{1,0,1,1},{2,0,0,0},{2,1,0,0},{2,0,1,0},{2,0,0,1},{3,0,0,0}};
 double J[4][25];for(int j=0;j<4;j++)for(int k=0;k<25;k++){double x=ex[k][j];if(x!=0)for(int a=0;a<4;a++)for(int l=0;l<ex[k][a]-(a==j);l++)x*=box[a];J[j][k]=x;}
 for(int i=0;i<4;i++){double s=0;for(int j=0;j<4;j++){double x=dot(P+25*i,J[j],25)*scale[j];s+=x*x;}rs[i]=std::max({std::sqrt(s),std::abs(base[i]),1e-8});if(!std::isfinite(rs[i]))return 0;}
 auto cost=[&](const V&u){double q[25],s=0;basis(u,q);for(int i=0;i<4;i++){double x=(dot(P+25*i,q,25)-base[i])/rs[i],d=(u[i]-r[i])/scale[i];s+=x*x+1e-6*d*d;}return s;};
 V best=bu,v0=delta(bu);double bestc=cost(best);bool anchor=check(bu);if(!std::isfinite(bestc))return 0;
 auto consider=[&](V*vs,int count,int top){double cs[24];int order[24];for(int i=0;i<count;i++){cs[i]=cost(vs[i]);order[i]=i;} // stable insertion sort, fixed size
 for(int i=1;i<count;i++){int a=order[i],j=i;while(j>0&&cs[a]<cs[order[j-1]]){order[j]=order[j-1];j--;}order[j]=a;}
 for(int k=0;k<std::min(top,count);k++){int i=order[k];if(cs[i]>=bestc-1e-12*std::max(1.,std::abs(bestc)))break;if(check(vs[i])){best=vs[i];bestc=cs[i];break;}}};
 for(V tgt:{box,pr}){V d;double dn=0;for(int i=0;i<4;i++){d[i]=tgt[i]-bu[i];dn+=std::pow(d[i]/scale[i],2);}if(dn<1e-24)continue;double alpha=1;if(!check(tgt)&&anchor){double cap=1;for(int s=0,k=0;s<n;s+=gs,k++)if(active[k])for(int i=s;i<std::min(n,s+gs);i++){double a=lz[i]+dot(U+4*i,v0.data(),4),sl=dot(U+4*i,d.data(),4),lim=1-b[i]-1e-7;if(sl>0)cap=std::min(cap,(lim-a)/sl);else if(sl<0)cap=std::min(cap,(-lim-a)/sl);}int l=0,h=std::max(0,std::min(512,int(std::floor(cap*512+1e-10))));while(l<h){int mid=(l+h+1)/2;V v;for(int i=0;i<4;i++)v[i]=v0[i]+d[i]*(mid/512.);if(hold(v)>=1e-10)l=mid;else h=mid-1;}alpha=l/512.;}if(alpha<=0)continue;V vs[8];int count=anchor?8:5;double fs[]={1,.75,.5,.25,.125};for(int j=0;j<count;j++)for(int i=0;i<4;i++)vs[j][i]=bu[i]+d[i]*(anchor?alpha*(j+1)/8:fs[j]);consider(vs,count,count);}
 V vs[24];int k=0;for(int i=0;i<4;i++)for(double ed:{lb[i],ub[i]})for(double f:{.25,.5,1.}){vs[k]=best;vs[k++][i]=best[i]+f*(ed-best[i]);}consider(vs,24,4);return finish(best,best==bu?2:3);
}
