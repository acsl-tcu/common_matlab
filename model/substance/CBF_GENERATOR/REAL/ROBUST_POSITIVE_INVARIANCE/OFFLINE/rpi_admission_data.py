"""Generate research-only, fixed-shape admission data and run independent numeric replay.
No candidate is a live bank. All operations use float64; no outward rounding claim.
"""
from pathlib import Path
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import sys,json,csv,time
import numpy as np
from scipy.io import loadmat,savemat
from scipy.optimize import linprog
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE/'offline_bank'))
from rpi_generators import trim,qmul,group_generators
from rpi_model import rem_bound,jump_bound

def make_design(v,inn,cfg):
    C=inn['G_inner'];R=inn['R_inner'];n=C.shape[1]; assert n<=64
    C=np.pad(C,((0,0),(0,64-n)));R=np.pad(R,((0,64-n),(0,0)))
    scale=np.maximum(np.sum(abs(C),axis=1),1e-12);Cs=C/scale[:,None];Rs=R*scale[None,:]
    Ierr=np.eye(16)-Cs@Rs;en=np.linalg.norm(Ierr,np.inf);assert en<1e-10
    repair=np.sum(abs(Rs),axis=1)/(1-en)
    def mapped(U):
        # Reserve for any independent signed generator coefficient. The residual
        # correction uses R_s (C_s R_s)^-1, not an assumed exact numeric inverse.
        Us=U/scale[:,None]
        return np.sum(abs(R@U),axis=1)+repair*np.sum(np.max(abs(Ierr@Us),axis=0))
    E=np.array(cfg['localErrorComponentBounds']);A,B,F,G,Q,Ls,tail=[v[k] for k in ['A','B','F','G','Q','Ls','tail']]
    r=v['remainder_seed_used']; j=v['jump_seed_used']; h=v['hold_box_candidate'];ct=v['control_bound_candidate'];m=cfg['m'];width=np.diff(cfg['massInterval'])[0];center=np.mean(cfg['massInterval']);g=cfg['g'];L=cfg['L'];H=cfg['H'];Amax=cfg['Amax'];AZ=cfg['AZ'];Jmax=cfg['Jmax'];l=np.full(3,Jmax*H/(g-AZ)*np.sqrt(2/(1+(g-AZ)/np.sqrt((g-AZ)**2+Amax**2))))
    # Includes componentwise estimate uncertainty and independent remainder terms.
    # Taylor tail bound uses an infinity norm, with l1 remainder as conservative upper bound.
    tailMap=mapped(tail*np.eye(16));resMap=np.column_stack([sum(mapped(Q[:,i:i+1,k]) for k in range(9))+tailMap for i in range(16)])
    jumpMap=np.column_stack([mapped(np.eye(16)[:,i:i+1]) for i in range(16)])
    D=dict(A=A,B=B,F=F,G=G,Q=Q,Ls=Ls,tail=tail,r=r,j=j,h=h,ct=ct,E=E,Amax=Amax,AZ=AZ,Jmax=Jmax,l=l,m=m,g=g,L=L,H=H,center=center,width=width,mu=m*L,J=np.array(cfg['J']),lo=np.array(cfg['lo']),hi=np.array(cfg['hi']),C=C,R=R,Cs=Cs,Rs=Rs,scale=scale,repairRow=repair,Qabs=np.sum(abs(Q),axis=2),AEinf=np.linalg.norm(abs(A)@E,np.inf),QAE=np.column_stack([abs(Q[:,:,k]@A)@E for k in range(9)]),currentReserve=mapped(np.diag(E)),errReserve=mapped(F@np.diag(E)),resMap=resMap,jumpMap=jumpMap,K=v['K'],DU=np.array(cfg['DU']),invResidual=en,activeGenerators=float(n))
    return D

