#include <cmath>
#include <algorithm>
static double dot(const double*a,const double*b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
static double norm(const double*a){return std::sqrt(dot(a,a));}
extern "C" int natural_guide(const double*p,const double*v,const double*a,const double*ref,const double*vel,const double*d,const double*e,const double*goal,const double*par,double*out){
 for(auto x:{p,v,a,ref,vel,d,e,goal})for(int i=0;i<3;i++)if(!std::isfinite(x[i]))return -1;for(int i=0;i<6;i++)if(!std::isfinite(par[i]))return -1;
 double H=par[0],J=par[1],AM=par[2],AZ=par[3],L=par[4],T=std::max(4*H,par[5]);if(!(H>0&&J>0&&AM>0&&AZ>0&&L>0))return -1;
 double delta[3],tmp[3];for(int i=0;i<3;++i){delta[i]=goal[i]-p[i];tmp[i]=vel[i]+.65/3*(ref[i]-p[i]);}
 double rem=dot(d,delta),vd=dot(d,v),ad=dot(d,a),lam=std::min(.65,std::cbrt(J/L)),jd=lam*lam*lam*rem-3*lam*lam*vd-3*lam*ad;bool feasible=false;int steps=0;
 for(;steps<40;++steps){double c3=(10*rem-6*vd*T-1.5*ad*T*T)/(T*T*T),c4=(-15*rem+8*vd*T+1.5*ad*T*T)/(T*T*T*T),c5=(6*rem-3*vd*T-.5*ad*T*T)/(T*T*T*T*T);
 double A=60*c5*T*T,B=24*c4*T,C=6*c3,jm=std::max(std::abs(C),std::abs(A+B+C)),am=std::max(std::abs(ad),std::abs(ad+T*(C+B/2+A/3)));
 auto acc=[&](double r){if(r>0&&r<1)am=std::max(am,std::abs(ad+T*r*(C+r*(B/2+r*A/3))));};
 if(std::abs(A)>1e-18){double r=-B/(2*A);if(r>0&&r<1)jm=std::max(jm,std::abs((A*r+B)*r+C));double disc=B*B-4*A*C;if(disc>=0){double q=-.5*(B+std::copysign(std::sqrt(disc),B));if(std::abs(q)>1e-30){acc(q/A);acc(C/q);}else acc(-B/(2*A));}}else if(std::abs(B)>1e-18)acc(-C/B);
 if(std::isfinite(jm)&&std::isfinite(am)&&jm<=.9*J&&am<=AM){feasible=true;jd=C;break;}T*=1.25;}
 jd=std::max(-J,std::min(J,jd));double f=std::max(0.,std::min(1.,1-std::max(0.,rem)/L)),beta=f*f*(3-2*f),fw=std::max(0.,dot(e,tmp));double jo[3];for(int i=0;i<3;++i)jo[i]=3*.65*.65*(e[i]*(beta*std::min(1.8,fw))-v[i])-3*.65*a[i];double dp=dot(d,jo);for(int i=0;i<3;++i)jo[i]-=d[i]*dp;
 double scale=std::min(1.,std::sqrt(std::max(0.,J*J-jd*jd))/std::max(norm(jo),1e-15));double des[3];for(int i=0;i<3;++i)des[i]=a[i]+H*(d[i]*jd+scale*jo[i]);des[2]=std::max(-AZ,std::min(AZ,des[2]));scale=std::min(1.,AM/std::max(norm(des),1e-15));for(int i=0;i<3;++i)tmp[i]=des[i]*scale-a[i];scale=std::min(1.,std::max(0.,J*H-1e-9)/std::max(norm(tmp),1e-15));for(int i=0;i<3;++i)out[i]=tmp[i]*scale/H;out[3]=feasible?std::max(4*H,T-H):0;out[4]=feasible?1:0;out[5]=std::min(40,steps+1);return 0;
}
