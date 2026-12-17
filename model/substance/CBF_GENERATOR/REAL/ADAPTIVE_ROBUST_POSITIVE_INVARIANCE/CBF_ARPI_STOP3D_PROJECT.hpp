#include "CBF_ARPI_STOP3D_PROJECT_CORE.hpp"
extern "C" int project3(const double* target,const double* centers,const double* radii,int ns,const double* G,const double* B,int np,double* out){
 std::vector<proj3::C> all;for(int i=0;i<ns;++i)all.push_back({{centers[3*i],centers[3*i+1],centers[3*i+2]},radii[i],true});for(int i=0;i<np;++i)all.push_back({{G[3*i],G[3*i+1],G[3*i+2]},-B[i],false});
 std::vector<proj3::C> c(all.begin(),all.begin()+ns);std::vector<bool> included(np,false);proj3::V y,t={target[0],target[1],target[2]};
 for(int k=0;k<=np;++k){if(!proj3::project(t,c,y))return 0;int worst=-1;double violation=2e-10;for(int i=0;i<np;++i){auto &a=all[ns+i];double v=a.r-proj3::dot(y,a.v);if(v>violation&&!included[i]){worst=i;violation=v;}}
 if(worst<0){if(!proj3::feasible(y,all))return 0;for(int j=0;j<3;++j)out[j]=y[j];return 1;}included[worst]=true;c.push_back(all[ns+worst]);}
 return 0;
}
