#include "sensor_core.hpp"
extern "C" void* create(const double* c,const double* r,size_t n){std::vector<Ball> b;for(size_t i=0;i<n;i++)b.push_back({c[3*i],c[3*i+1],c[3*i+2],r[i],i});return new Index(std::move(b));}
extern "C" size_t query(void* h,const double* p,double r,size_t* out){auto v=static_cast<Index*>(h)->query(p,r);std::copy(v.begin(),v.end(),out);return v.size();}
extern "C" void destroy(void* h){delete static_cast<Index*>(h);}
