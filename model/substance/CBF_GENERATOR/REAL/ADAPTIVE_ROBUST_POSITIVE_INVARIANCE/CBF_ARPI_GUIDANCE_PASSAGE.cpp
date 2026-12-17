#include <cmath>
#include <algorithm>
#include <limits>
// Sequential passage extension for fixed episode axes, performance only.
// Each support row is [h(e),h(-e),h(d),h(-d)].
extern "C" int passage_native(int n,const double* supports,const double* state,double* out){
 if(n<0)return -1;
 for(int k=0;k<10;++k)if(!std::isfinite(state[k]))return -1;
 double side=state[0],front=state[1],x=state[2],y=state[3],vf=state[4],H=state[5],J=state[6],A=state[7],ep=state[8];
 bool preview=state[9]!=0; if(!(H>0&&J>0&&A>0&&ep>=0&&vf>=0))return -1;
 int count=0,witness=-1;double pf=0,ps=0,leading=std::numeric_limits<double>::infinity();
 for(int i=0;i<n;++i){const double* h=supports+4*i;for(int k=0;k<4;++k)if(!std::isfinite(h[k]))return -1;
  double hi=h[0],lo=-h[1],dh=h[2],dl=-h[3]; leading=std::min(leading,lo);
  if(hi<=x)continue;
  if(lo>front+ep){if(!preview)continue;double delta=std::max(0.,dh+.6*ep-y);double T=std::max({H,std::pow(60*delta/(.9*J),1./3.),std::sqrt((10/std::sqrt(3.))*delta/A)});
   if(lo-x>vf*T)continue;
   if(dl<=side&&side<=dh+ep){pf=lo;ps=dh+.6*ep;++count;}
  }
  if(dl<=side&&side<=dh+ep){double next=std::max(side,dh+.6*ep);if(next>side)witness=i;side=next;front=std::max(front,hi);}
 }
 out[0]=side;out[1]=front;out[2]=count;out[3]=pf;out[4]=ps;out[5]=leading;out[6]=witness;return 0;
}
