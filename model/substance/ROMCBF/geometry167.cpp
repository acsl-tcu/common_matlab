#include <cmath>
#include <algorithm>
static inline double clip167(double a,double l,double h){return std::max(l,std::min(h,a));}
namespace geom167 {
struct V{double x,y,z; V operator+(V b)const{return {x+b.x,y+b.y,z+b.z};} V operator-(V b)const{return {x-b.x,y-b.y,z-b.z};} V operator*(double s)const{return {x*s,y*s,z*s};}};
double dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
double norm(V a){return std::sqrt(dot(a,a));}
V cross(V a,V b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
V unit(V a){double n=norm(a);return n>1e-10?a*(1/n):V{0,0,1};}
V load(const double* p){return {p[0],p[1],p[2]};}
void store(double* p,V a){p[0]=a.x;p[1]=a.y;p[2]=a.z;}
V mat(const V* rows,V a){return {dot(rows[0],a),dot(rows[1],a),dot(rows[2],a)};}
V trans(const V* rows,V a){return rows[0]*a.x+rows[1]*a.y+rows[2]*a.z;}
double gap(V n,V p,V q,const V* S,double l,double h,double rad){double z=dot(n,q);return dot(n,p)-norm(trans(S,n))-std::max(l*z,h*z)-rad;}
extern "C" int geometry167(const double* x,const double* centers,const double* shapes,int N,double L,const double* radii,double* normals,double* supports){
 V p=load(x),q=load(x+6);
 for(int i=0;i<N;++i){
  V pc=p-load(centers+3*i),S[3];for(int k=0;k<3;++k)S[k]=load(shapes+9*i+3*k);
  V G[3];for(int k=0;k<3;++k)G[k]=mat(S,S[k]);
  double det=dot(G[0],cross(G[1],G[2]));if(!(det>0))return 0;
  for(int j=0;j<3;++j){
   double l=j==1?L:0.,h=j==0?0.:L,rad=radii[j];
   V cen=pc-q*((l+h)*.5);
   V ir=(cross(G[1],G[2])*cen.x+cross(G[2],G[0])*cen.y+cross(G[0],G[1])*cen.z)*(1./det);
   V cand[10]={cen,ir,pc-q*clip167(dot(pc,q),l,h),cen-q*dot(cen,q),{1,0,0},{0,1,0},{0,0,1},{-1,0,0},{0,-1,0},{0,0,-1}};
   V best{0,0,1};double bestg=-1e300;
   for(V n:cand){n=unit(n);double g=gap(n,pc,q,S,l,h,rad);
    for(int k=0;k<4;++k){
     double sup=norm(trans(S,n));if(!(sup>0))return 0;
     V grad=pc-mat(G,n)*(1./sup)-q*(dot(n,q)>0?h:l);
     grad=grad-n*dot(grad,n);
     V y=unit(n+grad*(.35/(1+norm(grad))));
     double g1=gap(y,pc,q,S,l,h,rad);if(g1>g){n=y;g=g1;}
    }
    if(g>bestg){bestg=g;best=n;}
   }
   store(normals+3*(3*i+j),best);supports[3*i+j]=norm(trans(S,best));
  }
 }
 return 1;
}
extern "C" void project167(const double* ns,const double* gs,int N,const double* vel,const double* desired,double* out){
 V v=load(desired),w=load(vel);
 for(int k=0;k<6;++k)for(int i=0;i<N;++i){V n=load(ns+3*i);
 double b=std::min(.65,-.55*(gs[i]-.48)+.25*std::max(0.,-dot(n,w)));
 v=v+n*std::max(0.,b-dot(n,v));}
 store(out,v);
}
}
