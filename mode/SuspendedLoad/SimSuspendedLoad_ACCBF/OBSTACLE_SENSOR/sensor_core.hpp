#pragma once
#include <vector>
#include <algorithm>
#include <cmath>
struct Ball {double x,y,z,r; size_t id;};
struct Node {double lo[3],hi[3]; size_t a,b; int l=-1,h=-1;};
class Index {
 std::vector<Ball> v; std::vector<Node> nodes;
 static double coord(const Ball& b,int k){return k==0?b.x:k==1?b.y:b.z;}
 int build(size_t a,size_t b){Node n; n.a=a;n.b=b; for(int k=0;k<3;k++){n.lo[k]=INFINITY;n.hi[k]=-INFINITY;for(size_t i=a;i<b;i++){n.lo[k]=std::min(n.lo[k],coord(v[i],k)-v[i].r);n.hi[k]=std::max(n.hi[k],coord(v[i],k)+v[i].r);}} int j=nodes.size();nodes.push_back(n);if(b-a>16){int k=0;for(int t=1;t<3;t++)if(n.hi[t]-n.lo[t]>n.hi[k]-n.lo[k])k=t;size_t m=(a+b)/2;std::nth_element(v.begin()+a,v.begin()+m,v.begin()+b,[k](const Ball& x,const Ball& y){return coord(x,k)<coord(y,k);});int l=build(a,m),h=build(m,b);nodes[j].l=l;nodes[j].h=h;}return j;}
 void visit(int j,const double* p,double r,std::vector<size_t>& out)const{const auto& n=nodes[j];double d=0;for(int k=0;k<3;k++){double t=std::max({0.,n.lo[k]-p[k],p[k]-n.hi[k]});d+=t*t;}if(d>r*r)return;if(n.l>=0){visit(n.l,p,r,out);visit(n.h,p,r,out);}else for(size_t i=n.a;i<n.b;i++){auto& b=v[i];double x=b.x-p[0],y=b.y-p[1],z=b.z-p[2],s=r+b.r;if(x*x+y*y+z*z<=s*s)out.push_back(b.id);}}
 public: explicit Index(std::vector<Ball> b):v(std::move(b)){if(!v.empty())build(0,v.size());} std::vector<size_t> query(const double* p,double r)const{std::vector<size_t> o;if(!nodes.empty())visit(0,p,r,o);std::sort(o.begin(),o.end());return o;}
};
