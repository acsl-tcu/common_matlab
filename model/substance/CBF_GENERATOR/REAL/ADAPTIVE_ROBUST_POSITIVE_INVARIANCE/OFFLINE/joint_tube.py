import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import numpy as np, math, sys,time,json
from scipy.io import loadmat,savemat
P=Path(__file__).resolve().parent
import adaptive_mass_screen as am
from rpi_model import jump_bound
C=None # explicit fresh cells supplied by generate_family.py
M=math
RATE=.004
# copied verbatim from prior research contract (only its function).
def contract(c,r=RATE):
 m,g,L,H,lo,hi,ct,eps=c['m'],c['g'],c['L'],c['H'],*c['interval'],c['ct'][0],c['eps']; a=np.linalg.norm(c['h'][6:9])+np.linalg.norm(c['E'][6:9]);q=np.linalg.norm(c['h'][12:14])+np.linalg.norm(c['E'][12:14]);qd=np.linalg.norm(c['h'][14:16])/M.sqrt(1-np.linalg.norm(c['h'][12:14])**2);wc=np.linalg.norm(c['h'][9:12]);ba=4*M.asin(min(1,np.linalg.norm(c['E'][6:9])/(4*M.sqrt(1-a*a/4))));bc=2*M.asin(min(1,np.linalg.norm(c['E'][12:14])/(2*M.sqrt(1-q*q))));dc=bc+H*qd;da=ba+bc+H*(qd+wc);cs=M.cos(c['cableLimit'])*M.cos(c['bodyLimit']+c['cableLimit']);diff=min(1-cs,2*M.sin(c['cableLimit'])*dc+2*M.sin(c['bodyLimit']+c['cableLimit'])*da);low=(m+lo)*(g-c['AZ'])-ct;high=(m+hi)*M.hypot(g+c['AZ'],c['Amax'])+ct;blo=low*cs;spread=diff*high+2*c['DU'][0]+m*L*qd**2;ev=np.linalg.norm(c['E'][3:6]);assert low>0 and high<c['hi'][0];# For a constant physical mass, intersection with the initial admitted
 # interval is itself invariant. The observer need not establish the
 # width independently: admission enforces it and every update is a subset.
 def width(k):
  w=min(hi-lo,2*r*k*H+(m+hi)**2/blo*(4*ev/(k*H)+spread/(m+lo)))
  if r==0: w=min(w,2*eps*(1-1e-3))
  return w
 best=min((width(k)/2+r*k*H,(-k if r==0 else k)) for k in range(1,int(math.floor(1/H+1e-12))+1))
 b,kneg=best;N=abs(kneg);dt=N*H;W=2*(b-r*dt)
 return dict(m=m,g=g,H=H,lo=lo,hi=hi,rate=r,physical=np.array([0,c['hi'][0]/g-m]),eps=eps,N=N,dt=dt,W=W,renew=eps-b,forceMin=blo,forceGap=spread,ev=ev,Tlo=low,Thi=high,ba=ba,bc=bc,dc=dc,da=da,qd=qd)


def build(ids,scale=1.,N=400,maxit=35,candidates=None,rate=RATE):
 if candidates is None: raise ValueError("explicit physical-parameter-bound candidate cells required")
 cells=[candidates[i-1] for i in ids];
 for c in cells:
  for key in ("m","J","g","L","H","E","DU","lo","hi","bodyLimit","cableLimit","parts","clearance"):
   if not np.array_equal(c[key],cells[0][key]): raise ValueError("mixed physical parameter: "+key)
 c0=cells[len(cells)//2];F0=c0['F']+c0['G']@c0['K'];Amax=min(c['Amax'] for c in cells)*scale;AZ=min(c['AZ'] for c in cells)*scale;Jmax=min(c['Jmax'] for c in cells)*scale
 B=np.vstack([np.eye(16),*[c['base'] for c in cells]])
 nr=len(B);D=np.empty((N,nr,16));T=B.copy()
 for k in range(N):D[k]=T;T=T@F0
 tail=abs(T);flat=D.reshape(-1,16);ad=abs(flat);Jc=ad.reshape(N,nr,16)
 dm=np.zeros_like(Jc)
 for c in cells:dm=np.maximum(dm,abs(flat@(c['F']+c['G']@c['K']-F0)).reshape(N,nr,16))
 Hmat=tail[:16]+dm[:,:16].sum(axis=0);rho=max(abs(np.linalg.eigvals(Hmat)))
 if rho>=1:return dict(ids=ids,scale=scale,status='difference_bound_not_contracting',rho=float(rho))
 dc=[];l=Jmax*c0['H']/(c0['g']-AZ)*math.sqrt(2/(1+(c0['g']-AZ)/math.hypot(c0['g']-AZ,Amax)))
 for c in cells:
  fixed=abs(flat@c['G']@c['K'])@c['E']+abs(flat@c['G'])@c['DU']+np.sum(abs(flat@c['Ls']),axis=1)*l
  cr=np.zeros_like(flat)
  for q in range(9):cr+=abs(flat@c['Q'][:,:,q])
  cr+=c['tail']*ad.sum(axis=1)[:,None]
  dc.append((fixed.reshape(N,nr),cr.reshape(N,nr,16)))
 r=np.zeros((len(cells),16));j=r.copy()
 for it in range(maxit):
  ds=np.zeros((N,nr))
  for k,(fixed,cr) in enumerate(dc):ds=np.maximum(ds,fixed+cr@r[k]+Jc@j[k])
  pad=1e-11*(1+ds.max(axis=0));h0=np.linalg.solve(np.eye(16)-Hmat,(ds[:,:16]+pad[:16]).sum(axis=0)+1e-9)
  if np.any(h0<=0) or np.any(~np.isfinite(h0)):return dict(ids=ids,scale=scale,status='invalid_box',rho=float(rho))
  dist=ds+pad+dm@h0;sup=dist.sum(axis=0)+tail@h0
  rr=[];jj=[];hh=[];cc=[];sl=[]
  for k,c in enumerate(cells):
   s=sup[16+180*k:16+180*(k+1)];K,A,Bm,Q=c['K'],c['A'],c['B'],c['Q'];E,DU=c['E'],c['DU'];m,g,L,J=c['m'],c['g'],c['L'],c['J'];iv=c['interval'];ct=s[16:20]+abs(K)@E+DU;fb=s[20:36]+abs(Bm)@(abs(K)@E+DU);eh=sum(abs(Q[:,:,q]@Bm@K)@E+abs(Q[:,:,q]@Bm)@DU for q in range(9));h=s[:16]+s[36:].reshape(9,16).sum(axis=0)+eh+c['tail']*fb.sum()+np.sum(abs(Q),axis=2)@r[k]+c['tail']*r[k].sum()
   if np.linalg.norm(h[6:9])>=.5 or np.linalg.norm(h[12:14])>=.5:return dict(ids=ids,scale=scale,status='hold_chart_too_large',rho=float(rho),it=it+1)
   am.EPS=c['eps'];rr.append(am.rem(h,ct,m,J,g,L,np.mean(iv),np.diff(iv)[0],Amax,AZ));jj.append(jump_bound(h,l));hh.append(h);cc.append(ct)
   inp=min(np.r_[np.array([(m+iv[0])*(g-AZ),0,0,0])-ct-c['lo'],c['hi']-np.array([(m+iv[1])*math.hypot(g+AZ,Amax),0,0,0])-ct]);body=c['bodyLimit']-math.atan2(Amax,g-AZ)-2*math.asin(np.linalg.norm(h[6:9])/2);cab=c['cableLimit']-math.atan2(Amax,g-AZ)-math.asin(np.linalg.norm(h[12:14]));sl.append([inp,body,cab])
  rr=np.array(rr);jj=np.array(jj);hh=np.array(hh);cc=np.array(cc);sl=np.array(sl)
  if np.all(rr<=r) and np.all(jj<=j):
   hs=np.cumsum(dist[::-1],axis=0)[::-1]+tail@h0
   rawdist=ds+dm@h0
   sm=min(np.min(hs[:-1]-hs[1:]-rawdist[:-1]),np.min(hs[-1]-tail@h0-rawdist[-1]),np.min(h0-sup[:16]))
   valid=sm>0 and np.min(sl)>0
   admit=max((ad@c0['E']).reshape(N,nr).ravel()/hs.ravel())
   result=dict(ids=ids,scale=scale,status='pass' if valid else 'physical_or_numerical_margin_failed',rho=float(rho),it=it+1,position=float(max(np.linalg.norm(hh[:,:3],axis=1))),input=float(min(sl[:,0])),body=float(min(sl[:,1])),cable=float(min(sl[:,2])),inclusion=float(sm),admit=float(admit),Amax=Amax,AZ=AZ,Jmax=Jmax)
   if valid:
    qc=[]
    for k,c in enumerate(cells):
     cnew=dict(c,h=hh[k],ct=cc[k],Amax=Amax,AZ=AZ,Jmax=Jmax);qc.append(contract(cnew,rate))
    width=max(q['W'] for q in qc);rad=[width/2+rate*q['dt'] for q in qc];cores=[[q['lo']+v,q['hi']-v] for q,v in zip(qc,rad)];gap=max([cores[k+1][0]-cores[k][1] for k in range(len(cores)-1)],default=-1.);renew=min(q['eps']-v for q,v in zip(qc,rad));result.update(width=width,renew=renew,massGap=gap,midpointLower=cores[0][0],midpointUpper=cores[-1][1]);valid=renew>0 and gap<=0 and all(a<=b for a,b in cores)
    if not valid:result['status']='observer_or_mass_cover_failed'
   if valid:result['certificate']=dict(ids=np.asarray(ids,dtype=np.float64),F0=F0,base=B,hs=hs.T,h0=h0,r=r.T,j=j.T,hold=hh.T,ct=cc.T,Amax=Amax,AZ=AZ,Jmax=Jmax,N=float(N))
   return result
  r=np.maximum(r,1.04*rr+1e-10);j=np.maximum(j,1.04*jj+1e-10)
 return dict(ids=ids,scale=scale,status='remainder_not_closed',rho=float(rho),it=maxit,position=float(max(np.linalg.norm(hh[:,:3],axis=1))),input=float(min(sl[:,0])),body=float(min(sl[:,1])),cable=float(min(sl[:,2])))

if __name__=='__main__':
 raise SystemExit('Use generate_family.py with an explicit physical configuration')
