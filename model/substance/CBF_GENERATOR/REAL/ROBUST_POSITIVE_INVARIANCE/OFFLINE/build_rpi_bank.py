"""Offline numeric RPI synthesis. No live/strict interval certification.
Inputs: explicit physical/geometry/error contract. Outputs a bank only after
candidate, polytope, input, angle and observation screens pass.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
from pathlib import Path
import argparse,json,math
import numpy as np
from scipy.io import loadmat,savemat
from rpi_set import run
from rpi_generators import group_generators
from rpi_admission_data import make_design
from rpi_model import rem_bound,jump_bound

def build_proof(d,v):
 i=1;W=v['W_used'];Ac=d['F']+d['G']@d['K'];A=d['A'];B=d['B'];K=d['K'];Q=d['Q'];E=d['E'];DU=d['DU'];n=400
 Wcheck=np.column_stack([d['G']@K@np.diag(E),d['G']@np.diag(DU),*[Q[:,:,k]@np.diag(d['r']) for k in range(9)],np.eye(16)*d['tail']*sum(d['r']),d['Ls']@np.diag(d['l']),np.diag(d['j'])]);assert np.max(abs(Wcheck-W))<1e-12
 rows=np.vstack([np.eye(16),K,A+B@K,*[Q[:,:,k]@(A+B@K) for k in range(9)]])
 P=rows.copy();Ps=[];ds=[]
 for k in range(n):
  Ps.append(P.copy());ds.append(np.sum(abs(P@W),axis=1));P=P@Ac
 Ps=np.array(Ps);ds=np.array(ds);eps=1e-13*(1+ds.max(axis=0));dd=ds+eps;T=abs(P[:16]);h0=np.linalg.solve(np.eye(16)-T,dd[:,:16].sum(axis=0)+1e-12);hs=np.cumsum(dd[::-1],axis=0)[::-1]+abs(P)@h0
 sup=hs[0];ct=sup[16:20]+abs(K)@E+DU;fbound=sup[20:36]+abs(B)@(abs(K)@E+DU)
 eh=sum(abs(Q[:,:,k]@B@K)@E+abs(Q[:,:,k]@B)@DU for k in range(9));h=sup[:16]+sup[36:].reshape(9,16).sum(axis=0)+eh+d['tail']*sum(fbound)+d['Qabs']@d['r']+d['tail']*sum(d['r']);r=rem_bound(h,ct,d['m'],d['J'],d['g'],d['L'],d['center'],d['width'],d['Amax'],d['AZ']);j=jump_bound(h,d['l'][0]);
 row=dict(bank=i,rows=n*len(rows),coordinateSlack=float(min(h0-sup[:16])),holdSlack=float(min(d['h']-h)),controlSlack=float(min(d['ct']-ct)),remSlack=float(min(d['r']-r)),jumpSlack=float(min(d['j']-j)),innerSlack=float(np.min(hs-np.sum(abs(Ps@d['C']),axis=-1))),shiftSlack=float(np.min(hs[:-1]-hs[1:]-ds[:-1])),terminalSlack=float(min(hs[-1]-abs(P)@h0-ds[-1])),generatorResidual=float(np.max(abs(Wcheck-W))))
 assert min(row[k] for k in ['coordinateSlack','holdSlack','controlSlack','remSlack','jumpSlack','innerSlack','shiftSlack','terminalSlack'])>0,row
 proof=dict(base=rows,W=W,h0=h0,hs=hs.T,Ac=Ac,holdBound=h,controlBound=ct)
 U=d['G']@np.diag(DU);Us=U/d['scale'][:,None];Ierr=np.eye(16)-d['Cs']@d['Rs'];d=dict(d,duReserve=np.sum(abs(d['R']@U),axis=1)+d['repairRow']*np.sum(np.max(abs(Ierr@Us),axis=0)),BDUinf=np.linalg.norm(abs(B)@DU,np.inf),QBDU=np.column_stack([abs(Q[:,:,k]@B)@DU for k in range(9)]))
 return d,proof,row

def struct(ds):
 st=np.empty((1,len(ds)),dtype=[(k,'O') for k in ds[0]])
 for i,d in enumerate(ds):
  for k,v in d.items():
   a=np.asarray(v,dtype=float);st[k][0,i]=a.reshape(-1,1) if a.ndim==1 else a
 return st

def main():
 p=argparse.ArgumentParser()
 p.add_argument('--config',type=Path,required=True)
 p.add_argument('--output',type=Path,required=True)
 p.add_argument('--work',type=Path,required=True)
 a=p.parse_args(); cfg=json.loads(a.config.read_text(encoding='utf-8'))
 assert (cfg['H'],cfg['Amax'],cfg['AZ'],cfg['Jmax'])==(.025,.5,.15,.1),'fixed reference dynamics contract'
 assert cfg['lo']==[0,-1,-1,-1] and cfg['hi']==[20,1,1,1],'physical input box mismatch'
 assert np.asarray(cfg['parts']).shape==(3,3)
 assert np.allclose(np.array(cfg['parts'])[:,0],[cfg['L'],cfg['L']/2,0],rtol=0,atol=1e-12),'geometry center offsets'
 assert np.all(np.array(cfg['parts'])[:,1]>0),'cover widths'
 # Every cover must be explicitly provided, not inferred from inertia.
 assert cfg['massInterval'][0]<cfg['massInterval'][1]
 assert cfg['positionEnvelope']>0
 gains=loadmat(Path(__file__).resolve().parent.parent/'DESIGN_DATA/CBF_RPI_GAIN_SEED.mat',simplify_cells=True)['gains']
 # Gain template is only an offline candidate; recompute and audit all sets.
 template=gains[int(cfg.get('gainTemplateIndex',3))-1]
 a.work.mkdir(parents=True,exist_ok=True)
 run(cfg,template,a.work)
 status=json.loads((a.work/'MINKOWSKI_REPORT.json').read_text())
 assert status['inputAndAngleScreenPassed'],status['status']
 v=loadmat(a.work/'MINKOWSKI_CANDIDATE_ONLY.mat',simplify_cells=True)
 C=group_generators(v['W_used'],v['F']+v['G']@v['K'],int(v['horizon']))
 R=np.linalg.solve(C@C.T,C).T
 d=make_design(v,{'G_inner':C,'R_inner':R},cfg)
 d,proof,audit=build_proof(d,v)
 ep=cfg['positionEnvelope'];tb=cfg['thetaBodyLimit'];tc=cfg['thetaCableLimit']
 parts=np.array(cfg['parts']);clear=cfg['clearance'];dq=2*math.sin(tc/2)
 th0=math.atan2(d['Amax'],d['g']-d['AZ'])
 assert ep>=np.linalg.norm(d['h'][:3])
 assert tb>=th0+2*math.asin(np.linalg.norm(d['h'][6:9])/2)
 assert tc>=th0+math.asin(np.linalg.norm(d['h'][12:14]))
 ground=max(ep+np.sqrt(parts[:,1]+parts[:,2])+clear-parts[:,0]*math.cos(tc))+1e-8
 # Hover minimum of the finite-stop spherical envelope; all motion is screened online.
 sensor=max(abs(d['L']-parts[:,0])+2*ep+(d['L']+parts[:,0])*dq+np.sqrt(parts[:,1]+parts[:,2])+clear)+d['H']*1.8+.5*d['H']**2*d['Amax']+1e-6
 assert cfg['sensorRadius']>sensor,'sensor geometry contract'
 geom={k:d[k] for k in ['m','J','g','L','H','center','width','Amax','AZ','Jmax']}
 geom.update(ep=ep,theta_body=tb,theta_cable=tc,parts=parts,clear=clear,ground=ground,sensor_radius=cfg['sensorRadius'],lo=d['lo'],hi=d['hi'])
 savemat(a.output,dict(designs=struct([d]),proofs=struct([proof]),geometry=struct([geom]),limits=np.array([[tb,tc,clear]]),deployable=False),do_compression=True)
 print('Numeric candidate built; MATLAB independent audit is still required.')
if __name__=='__main__':main()
