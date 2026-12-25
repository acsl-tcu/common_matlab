#include "ROMCBF169.h"
#include <cstdio>
#include <vector>
#include <algorithm>
#include <chrono>
#if defined(__linux__)
#include <time.h>
static double cpu_ms(){timespec t{};clock_gettime(CLOCK_THREAD_CPUTIME_ID,&t);return 1000.*t.tv_sec+1e-6*t.tv_nsec;}
#else
static double cpu_ms(){return -1;}
#endif
int main(int argc,char**argv){
 if(argc!=2)return 1;FILE*f=std::fopen(argv[1],"rb");if(!f)return 2;
 double t[81];if(fread(t,sizeof(double),81,f)!=81)return 3;
 std::vector<double> ts;double a[392],planes[195],r[28],u[4],m[2],mem[4],d[8],stage[5]={};int fail=0,over=0,cpuover=0;double cpuMax=0,spikeCPU=0;
 while(fread(a,sizeof(double),392,f)==392){
  double c0=cpu_ms();auto start=std::chrono::steady_clock::now();
  int s=romcbf169(t,a,a+9,a+25,a+49,a+68,a+96,a+102,a+104,5,a+164,a+168,a+172,int(a[196]),a+197,planes,r,u,m,mem,d);
  double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
  double cpu=cpu_ms()-c0;cpuMax=std::max(cpuMax,cpu);if(cpu>7)cpuover++;ts.push_back(ms);if(ms>7){over++;spikeCPU=std::max(spikeCPU,cpu);}if(s<=0)fail++;for(int i=0;i<5;i++)stage[i]=std::max(stage[i],d[i]);
 }
 fclose(f);if(ts.empty())return 4;std::sort(ts.begin(),ts.end());
 printf("C++ replay cycles=%zu failures=%d over7=%d median=%.6f p95=%.6f max=%.6f ms\n",ts.size(),fail,over,ts[ts.size()/2],ts[size_t(.95*(ts.size()-1))],ts.back());
 printf("thread CPU max %.6f ms over7 %d; max CPU among wall spikes %.6f ms\n",cpuMax,cpuover,spikeCPU);printf("stage max us:");for(double x:stage)printf(" %.3f",x);puts("");return fail?5:0;
}
