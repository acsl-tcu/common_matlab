#pragma once
#include <cmath>
#include <limits>
#include <algorithm>
#include <array>
#include <vector>
namespace proj3 {
using V=std::array<double,3>;
inline V add(V a,V b){return {a[0]+b[0],a[1]+b[1],a[2]+b[2]};}
inline V sub(V a,V b){return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};}
inline V mul(V a,double s){return {a[0]*s,a[1]*s,a[2]*s};}
inline double dot(V a,V b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline double norm2(V a){return dot(a,a);}
struct C{V v;double r;bool ball;};
inline bool feasible(V p,const std::vector<C>& c){for(const auto &s:c){if(s.ball){if(norm2(sub(p,s.v))>s.r*s.r+2e-10*std::max(1.,s.r*s.r))return false;}else if(dot(p,s.v)<s.r-2e-10)return false;}return true;}
inline bool project(V target,const std::vector<C>& c,V& result){
 if(feasible(target,c)){result=target;return true;}
 double best=std::numeric_limits<double>::infinity();
 auto consider=[&](V x){double f=norm2(sub(x,target));if(f<best&&feasible(x,c)){best=f;result=x;}};
 auto subset=[&](const int* idx,int count){
   V normals[3];double offsets[3];int k=0, sphere=-1;
   auto plane=[&](V n,double r){
     double s=std::sqrt(norm2(n)); if(s<1e-12)return false;n=mul(n,1/s);r/=s;
     for(int l=0;l<k;++l){double z=dot(n,normals[l]);n=sub(n,mul(normals[l],z));r-=z*offsets[l];}
     s=std::sqrt(norm2(n));if(s<1e-9)return false;
     normals[k]=mul(n,1/s);offsets[k]=r/s;++k;return true;};
   for(int l=0;l<count;++l){int i=idx[l];const auto &a=c[i];
    if(a.ball){if(sphere<0)sphere=i;else {const auto &b=c[sphere];if(!plane(sub(a.v,b.v),.5*(norm2(a.v)-norm2(b.v)+b.r*b.r-a.r*a.r)))return;}}
    else if(!plane(a.v,a.r))return;
   }
   auto affine=[&](V x){for(int l=0;l<k;++l)x=add(x,mul(normals[l],offsets[l]-dot(normals[l],x)));return x;};
   V q=affine(target);if(norm2(sub(q,target))>=best)return;
   if(sphere<0){consider(q);return;}
   const auto &s=c[sphere];V h=affine(s.v);double rad2=s.r*s.r-norm2(sub(h,s.v));if(rad2< -1e-9)return;rad2=std::max(0.,rad2);
   if(rad2==0){consider(h);return;}
   V u=sub(q,h);double un=std::sqrt(norm2(u));if(un<1e-12)return;u=mul(u,std::sqrt(rad2)/un);consider(add(h,u));if(k==2)consider(sub(h,u));
 };
 int N=(int)c.size();int ids[3];
 for(int i=0;i<N;++i){ids[0]=i;subset(ids,1);}
 for(int i=0;i<N;++i)for(int j=i+1;j<N;++j){ids[0]=i;ids[1]=j;subset(ids,2);}
 for(int i=0;i<N;++i)for(int j=i+1;j<N;++j)for(int l=j+1;l<N;++l){ids[0]=i;ids[1]=j;ids[2]=l;subset(ids,3);}
 return std::isfinite(best);
}
}
