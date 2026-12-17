"""Build finite-preimage candidate sets and independently audit their rows.
Uses only passed screens. No bank, no true mass and no global certificate.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import json, csv, math, argparse
import numpy as np
from scipy.io import loadmat,savemat
import adaptive_mass_screen as am
from rpi_model import jump_bound
P=Path(__file__).resolve().parent

def build(info_path,idx):
    info=json.loads(info_path.read_text());assert info['inputAndAngleScreenPassed'];c=info['configuration'];v=loadmat(info_path.parent/'MINKOWSKI_CANDIDATE_ONLY.mat',simplify_cells=True)
    m,g,H,L=c['m'],c['g'],c['H'],c['L'];J=np.array(c['J']);iv=np.array(c['massInterval']);E=np.array(c['localErrorComponentBounds']);DU=np.array(c['DU']);K,A,B,F,G,Q,Ls,tail,W,r,j=[v[k] for k in ('K','A','B','F','G','Q','Ls','tail','W_used','remainder_seed_used','jump_seed_used')];tail=float(tail);Ac=F+G@K;ge=math.hypot(g+c['AZ'],c['Amax']);s=c['Jmax']*H/(g-c['AZ'])*math.sqrt(2/(1+(g-c['AZ'])/math.hypot(g-c['AZ'],c['Amax'])));l=np.full(3,s)
    base=np.vstack([np.eye(16),K,A+B@K,*[Q[:,:,k]@(A+B@K) for k in range(9)]])
    n=400;T=base.copy();ds=[]
    for k in range(n):ds.append(np.sum(abs(T@W),axis=1));T=T@Ac
    ds=np.array(ds);dd=ds+1e-12*(1+ds.max(axis=0));h0=np.linalg.solve(np.eye(16)-abs(T[:16]),dd[:,:16].sum(axis=0)+1e-11);hs=np.cumsum(dd[::-1],axis=0)[::-1]+abs(T)@h0
    sup=hs[0];ct=sup[16:20]+abs(K)@E+DU;f=sup[20:36]+abs(B)@(abs(K)@E+DU);eh=sum(abs(Q[:,:,k]@B@K)@E+abs(Q[:,:,k]@B)@DU for k in range(9));h=sup[:16]+sup[36:].reshape(9,16).sum(axis=0)+eh+tail*np.sum(f)+np.sum(abs(Q),axis=2)@r+tail*np.sum(r)
    am.EPS=c['massErrorBound'];rr=am.rem(h,ct,m,J,g,L,np.mean(iv),np.diff(iv)[0],c['Amax'],c['AZ']);jj=jump_bound(h,s)
    Wcheck=np.column_stack([G@K@np.diag(E),G@np.diag(DU),*[Q[:,:,k]@np.diag(r) for k in range(9)],np.eye(16)*tail*np.sum(r),Ls@np.diag(l),np.diag(j)])
    stats=[np.min(h0-sup[:16]),np.min(hs[:-1]-hs[1:]-ds[:-1]),np.min(hs[-1]-abs(T)@h0-ds[-1]),np.min(r-rr),np.min(j-jj),min(np.r_[np.array([(m+iv[0])*(g-c['AZ']),0,0,0])-ct-c['lo'],np.array(c['hi'])-np.array([(m+iv[1])*ge,0,0,0])-ct]),c['thetaBodyLimit']-math.atan2(c['Amax'],g-c['AZ'])-2*math.asin(np.linalg.norm(h[6:9])/2),c['thetaCableLimit']-math.atan2(c['Amax'],g-c['AZ'])-math.asin(np.linalg.norm(h[12:14]))]
    if np.max(abs(Wcheck-W))>=1e-12 or min(stats)<=0:raise ValueError(f'finite preimage audit rejected {stats}')
    d=dict(id=idx,interval=iv,eps=c['massErrorBound'],m=m,J=J,g=g,L=L,H=H,E=E,DU=DU,K=K,A=A,B=B,F=F,G=G,Q=Q,Ls=Ls,tail=tail,r=r,j=j,l=l,h=h,ct=ct,Amax=c['Amax'],AZ=c['AZ'],Jmax=c['Jmax'],lo=c['lo'],hi=c['hi'],bodyLimit=c['thetaBodyLimit'],cableLimit=c['thetaCableLimit'],base=base,W=W,hs=hs.T,h0=h0,parts=c['parts'],clearance=c['clearance'],sensorRadius=c['sensorRadius'])
    return d,stats

def main():
    q=argparse.ArgumentParser();q.add_argument('--root',type=Path,default=P/'observer_candidates');q.add_argument('--out',type=Path,default=P.parent/'MASS_CAPACITY_CANDIDATES.mat');a=q.parse_args();cells=[];rows=[]
    with open(a.root/'CAPACITY_DESIGN_SCREEN.csv') as f:
      for r in csv.DictReader(f):
        if r['pass']!='1':continue
        p=a.root/f"f{float(r['massFraction']):.2f}_s{float(r['scale']):.2f}"/'MINKOWSKI_REPORT.json'
        try:
          d,s=build(p,len(cells)+1);cells.append(d);rows.append([d['id'],r['massFraction'],*d['interval'],r['scale'],d['eps'],np.linalg.norm(d['h'][:3]),*s]);print('PASS',rows[-1],flush=True)
        except Exception as ex:print('REJECT',p,str(ex),flush=True)
    assert cells
    st=np.empty((1,len(cells)),dtype=[(k,'O') for k in cells[0]])
    for i,d in enumerate(cells):
      for k,v in d.items():
        v=np.asarray(v,dtype=float);st[k][0,i]=v.reshape(-1,1) if v.ndim==1 else v
    savemat(a.out,{'cells':st,'deployable':False},do_compression=True)
    with open(a.out.with_suffix('.csv'),'w') as f:
      w=csv.writer(f);w.writerow(['id','massFraction','lower','upper','scale','eps','positionEnvelope','coordinateSlack','shiftSlack','terminalSlack','remainderSlack','jumpSlack','inputSlack','bodySlackRad','cableSlackRad']);w.writerows(rows)
if __name__=='__main__':main()
