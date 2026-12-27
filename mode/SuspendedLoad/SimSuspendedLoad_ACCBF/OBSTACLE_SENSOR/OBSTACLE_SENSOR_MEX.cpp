#include "mex.h"
#include "sensor_core.hpp"
#include <string>
#include <memory>
#include <unordered_map>
#include <cstdint>
static std::unordered_map<uint64_t,std::unique_ptr<Index>> db; static uint64_t next=1;
static void check(bool b){if(!b)mexErrMsgIdAndTxt("ObstacleSensor:Input","Invalid input");}
static bool real(const mxArray* a){return mxIsDouble(a)&&!mxIsComplex(a)&&!mxIsSparse(a);}
void mexFunction(int nl,mxArray** pl,int nr,const mxArray** pr){check(nr>=1&&mxIsChar(pr[0]));char cmd[16];check(mxGetString(pr[0],cmd,16)==0);std::string s(cmd);
if(s=="init"){check(nr==3&&nl==1&&real(pr[1])&&real(pr[2])&&mxGetN(pr[1])==3);size_t n=mxGetM(pr[1]);check(mxGetNumberOfElements(pr[2])==n);auto c=mxGetPr(pr[1]),r=mxGetPr(pr[2]);std::vector<Ball> v;v.reserve(n);for(size_t i=0;i<n;i++){check(std::isfinite(c[i])&&std::isfinite(c[i+n])&&std::isfinite(c[i+2*n])&&std::isfinite(r[i])&&r[i]>=0);v.push_back({c[i],c[i+n],c[i+2*n],r[i],i+1});}auto id=next++;db.emplace(id,std::unique_ptr<Index>(new Index(std::move(v))));mexLock();pl[0]=mxCreateNumericMatrix(1,1,mxUINT64_CLASS,mxREAL);*static_cast<uint64_t*>(mxGetData(pl[0]))=id;return;}
check(nr>=2&&mxIsUint64(pr[1])&&mxGetNumberOfElements(pr[1])==1);auto id=*static_cast<uint64_t*>(mxGetData(pr[1]));auto it=db.find(id);check(it!=db.end());if(s=="free"){check(nr==2&&nl==0);db.erase(it);mexUnlock();return;}check(s=="query"&&nr==4&&nl==1&&real(pr[2])&&real(pr[3])&&mxGetNumberOfElements(pr[2])==3&&mxGetNumberOfElements(pr[3])==1);auto p=mxGetPr(pr[2]);double r=mxGetScalar(pr[3]);check(std::isfinite(p[0])&&std::isfinite(p[1])&&std::isfinite(p[2])&&std::isfinite(r)&&r>=0);auto o=it->second->query(p,r);pl[0]=mxCreateDoubleMatrix(o.size(),1,mxREAL);for(size_t i=0;i<o.size();i++)mxGetPr(pl[0])[i]=o[i];}
