"""Research screen for fixed common error coordinates and estimator-dependent trim.
No live bank; eps_mass is assumed, not inferred from EKF covariance.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import sys,json,copy,math
import numpy as np
from scipy.io import loadmat
P=Path(__file__).resolve().parent
sys.path.insert(0,str(P))
import rpi_set
EPS=0.006
# mhat is clipped to physical interval. Error relative to truth is assumed bounded.
def rem(z,ct,m,J,g,L,center,width,Amax,AZ):
 a=np.linalg.norm(z[6:9]);q=np.linalg.norm(z[12:14]);dd=np.linalg.norm(z[14:16]);mu=m*L
 if a>=1 or q>=1:raise ValueError('remainder chart bound exceeded')
 eta0=1/(m+center);etamax=1/(m+center-width/2)
 etad=max(abs(1/(m+center-width/2)-eta0),abs(1/(m+center+width/2)-eta0))
 ge=math.sqrt((g+AZ)**2+Amax**2);dg=max(ge-g,AZ);dt=ct[0];T0=(m+center+width/2)*ge;T=T0+dt
 q0=math.sqrt(1-a*a/4);qz=math.sqrt(1-q*q);qd=dd/qz;dotb=1-math.cos(min(math.pi,2*math.asin(a/2)+math.asin(q)))
 fdev=etamax*(EPS*ge+dt+T*dotb+mu*qd**2)+dg
 vert=etamax*EPS*ge+etad*dt+etamax*(T*dotb+mu*qd**2)+etamax*(T+mu*qd**2)*(1-qz)
 ac=z[6:9];wc=z[9:12];J=np.asarray(J);ix=[2,0,1];iy=[1,2,0]
 att=(1-q0)*wc+.5*(ac[ix]*wc[iy]+ac[iy]*wc[ix]);gy=abs(J[ix]-J[iy])/J*wc[ix]*wc[iy]
 bhe=(1-q0)*ac[[1,0]]+.5*ac[:2]*ac[2]
 qdd=qd**2*z[12:14]+T/mu*(bhe+dotb*z[12:14])+(dt+(m+center+width/2)*dg+width/2*g)/mu*(ac[[1,0]]+z[12:14])
 return np.r_[np.zeros(3),fdev*z[12:14],vert,att,gy,np.zeros(2),qdd]
if __name__=='__main__':
 cfg=json.loads((P/'example_design.json').read_text())
 gains=loadmat(P/'CBF_RPI_GAIN_SEED.mat',simplify_cells=True)['gains']
 rpi_set.rem_bound=rem
 root=Path(__file__).parent/'adaptive_results';root.mkdir(exist_ok=True)
 for lo,hi in [(.1,.2),(.01,.25),(.05,.20),(.12,.16)]:
  for eps in [.001,.003,.006]:
   EPS=eps;c=copy.deepcopy(cfg);c['massInterval']=[lo,hi];c['massErrorBound']=eps
   try:rpi_set.run(c,gains[2],root/f'{lo}_{hi}_eps{eps}')
   except Exception as e:print('FAILED',lo,hi,eps,str(e),flush=True)
