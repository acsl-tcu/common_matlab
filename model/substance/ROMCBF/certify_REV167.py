"""Offline certificate for runtime theta; no mutation of REV166. Ordinary FP."""
import numpy as np
from pathlib import Path
from ldi_param_REV167 import *
from dataclasses import dataclass
from scipy.io import savemat
import argparse,json
BASE=Path(__file__).parent
@dataclass(frozen=True)
class Physical:
    m:float; J:tuple; g:float; L:float; H:float; fmax:float; taumax:tuple
    mmin:float; utilization:float; rate:float; radii:tuple; e:tuple
    @property
    def mhi(self):return self.utilization*self.fmax/self.g-self.m

def certify_parameters(p,seed_file,spin=1.4,beta=.5,amax=14.2,extra=0.):
    assert p.m>0 and min(p.J)>0 and p.g>0 and p.L>0 and p.H>0
    assert 0<p.mmin<p.mhi and 0<p.utilization<1 and p.rate>=0 and min(p.radii)>=0 and min(p.e)>=0
    d=np.load(seed_file);X=d['X'];K=d['K'];k0,k1,amin,cmax=[float(d[n]) for n in ('k0','k1','amin','cmax')]
    H=p.H;j=np.asarray(p.J);e=np.asarray(p.e);RT=1.025
    flow=k0*p.m*p.L;fhigh=min(k1*p.m*p.L,np.nextafter(p.fmax,0.))
    assert flow<fhigh
    # Restrict existing feedback schedule to physically realizable k; not change X.
    ku=fhigh/(p.m*p.L);K=np.vstack([K[0],K[0]+(ku-k0)/(k1-k0)*(K[1]-K[0])]);k1=ku
    g0=correlated_geometry(X,1.);gt=correlated_geometry(X,RT)
    T=np.linalg.cholesky(np.linalg.inv(X)).T;Ti=np.linalg.inv(T)
    gy=(np.roll(j,-1)-np.roll(j,-2))/j;cx,cy,cz=gy;CXY=max(abs(gy[:2]));CMAX=max(abs(gy));NU=max(abs(1+cy),abs(1-cx))
    B0=g0['bdotmax'];W0=np.hypot(B0,spin)
    er=np.array([e[2],e[3],e[4],e[5]+e[4]*W0]);BZ=np.sqrt(1-(np.sqrt(X[2,2])+e[4])**2)
    lam=(B0+e[5])**2
    vmax=max(np.sqrt(g@X@g.T)+np.sum(abs(g@S)*er) for k in K for l in (0,lam) for g in [k+l*np.eye(4)[2]])
    seed=(vmax+extra)/BZ+NU*(spin+e[5])*(B0+e[5])
    # derive simultaneous first-exit bounds, no fixed flight restriction
    B=B0+e[5];s=spin+e[5]
    for _ in range(80):
        Bn=B0+e[5]+H*(amax+CXY*B*s)+1e-6
        sn=spin+e[5]+H*(beta*(spin+e[5])+abs(cz)*B*B/2)+1e-6
        B,s=Bn,sn
    B+=1e-4;s+=1e-4
    A=amax+CXY*B*s;sd=beta*(spin+e[5])+abs(cz)*B*B/2
    assert B>B0+e[5]+H*A and s>spin+e[5]+H*sd
    W=np.hypot(B,s);Lg=np.sqrt(2)*CMAX*W;G2=np.hypot(amax+NU*s*B,B*B);L2=np.hypot(NU*W,2*B)
    eta=max(abs(-1+2*cx+cx*cy),abs(1+2*cy-cx*cy))
    B3=np.hypot(B**3+eta*s*s*B+(2+CXY)*s*amax+(1+CXY)*sd*B,3*B*A)
    contraction=(W*H/2+np.exp(H*Lg)*(L2*H/2+G2*H*H/6))/BZ
    # polynomial defect proof (scaled time)
    N=12;w=np.zeros(N+1);rr=np.zeros(N+1);w[0]=W0+e[5];rr[0]=1
    for n in range(N):
        w[n+1]=H/(n+1)*((np.hypot(amax,beta*(spin+e[5])) if n==0 else 0)+CMAX*sum(w[i]*w[n-i] for i in range(n+1)))
        rr[n+1]=H/(n+1)*sum(rr[i]*w[n-i] for i in range(n+1))
    dw=H*CMAX*sum(sum(w[i]*w[n-i] for i in range(max(0,n-N),min(N,n)+1)) for n in range(N,2*N+1))
    dr=H*sum(sum(rr[i]*w[n-i] for i in range(max(0,n-N),min(N,n)+1)) for n in range(N,2*N+1))
    ew=np.exp(H*np.sqrt(2)*CMAX*max(sum(w),W))*dw;epoly=(ew+(H*ew+dr)*sum(w))/H
    radius=(H*B3/2+epoly)/BZ
    assert seed+radius<amax and contraction<1
    assert np.all(j[:2]*amax<np.asarray(p.taumax[:2])) and j[2]*beta*(spin+e[5])<p.taumax[2]
    finalres=(1+contraction)*(contraction**11*radius+epoly/BZ/(1-contraction))+epoly
    assert finalres<9e-8
    e0=(e[4]+H*e[5]*np.exp(H*Lg))*G2+L2*e[5]*np.exp(H*Lg)+1e-7
    out=certify(X,K,k0,k1,amin,cmax,Rtube=RT,err=er,extra_u_error=e0+extra,H=H)
    Ar=[T@cont(k,a)[0]@Ti for k in (k0,k1) for a in (amin,k*cmax)]
    Bi=T@cont(k0,0)[1];An=max(np.linalg.norm(a,2) for a in Ar);AB=max(np.linalg.norm(a@Bi,2) for a in Ar)
    D=T@(cont(k0,1)[0]-cont(k0,0)[0])@Ti
    rho=out['upper']+np.exp(H*An)*AB*H**3*B3/12
    Lc=max(np.linalg.norm(a@a,2) for a in Ar)+out['alpha_dot']*np.linalg.norm(D,2)
    Cc=AB*(out['max_virtual_u']+H*B3/2)+np.linalg.norm(Bi,2)*B3
    chord=(1+H*H*Cc/8)/(1-H*H*Lc/8)
    for _ in range(2):
        A2=H*H*(Lc*chord+Cc)/2;t=np.clip((A2-(1-rho))/(2*A2),0,1)
        chord=min(chord,1-(1-rho)*t+A2*t*(1-t))
    margin=beta*(spin-e[5])-abs(cz)*B*B/2
    assert rho<1 and chord<RT and margin>0 and out['interval_ok'] and out['physical_vertical_contract']
    assert fhigh*gt['kappa']/(p.m+p.mhi)>p.g
    assert (flow+p.m*p.L*gt['dmax']**2)/(p.m+p.mmin)<p.g
    # Packed numeric row-major ABI; live physics is checked separately.
    th=np.r_[p.m,j,p.g,p.L,H,p.fmax,p.taumax,p.mmin,p.mhi,p.rate,p.radii,e,
             flow,fhigh,k0,k1,amin,cmax,RT,gt['coslo'],gt['kappa'],gt['dmax'],gt['bdotmax'],gt['rope'],
             spin,beta,amax,rho,chord,extra,T.ravel(),Ti.ravel(),K.ravel()]
    return th,dict(rho=rho,tube=chord,spin=spin,mean_iteration_contraction=contraction,
        required_a=seed+radius,B3=B3,mhi=p.mhi,flow=flow,fhigh=fhigh,geometry=gt,extra=extra)
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--seed',default=str(BASE/'angular_structured_candidate_REV164.npz'));ap.add_argument('--config',required=True);ap.add_argument('--out',required=True);args=ap.parse_args()
    p=Physical(**json.loads(Path(args.config).read_text()))
    th,c=certify_parameters(p,args.seed);print(c)
    savemat(args.out,{'certificate':th.reshape(-1,1)});np.save(str(Path(args.out).with_suffix('.npy')),th)
