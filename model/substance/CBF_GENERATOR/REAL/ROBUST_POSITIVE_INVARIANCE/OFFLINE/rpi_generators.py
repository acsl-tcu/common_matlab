"""Research-only inner admission certificate for the new Minkowski RPI set.
Grouping uses identical signed coefficients in the finite zonotope generators,
so G_inner [-1,1] is a subset of that zonotope, and hence of the actual RPI set.
The inner admission polytope is NOT itself claimed invariant. No runtime bank.
"""
from pathlib import Path
import json,csv,numpy as np
from scipy.io import loadmat,savemat
HERE=Path(__file__).resolve().parent; OUT=HERE/'OFFLINE_RESULTS'
blocks=[[0,3,7,10,12,14],[1,4,6,9,13,15],[2,5],[8,11]]

def group_generators(W,Ac,N):
    gs=[];D=W.copy()
    for _ in range(N):gs.append(D);D=Ac@D
    G=np.hstack(gs);cols=[]
    # Exact decoupled generator support is required; no discarded cross-axis terms.
    assigned=np.zeros(G.shape[1],bool)
    for block in blocks:
        b=G[block];mask=np.any(b!=0,axis=0);assigned|=mask
        other=[i for i in range(16) if i not in block];assert not np.any(G[other][:,mask]!=0)
        B=b[:,mask];
        # PCA rotation is a preference for grouping, not a safety approximation.
        v,U=np.linalg.eigh(B@B.T);signs=U.T@B;group={}
        for i,g in enumerate(B.T):
            s=signs[:,i];nz=np.flatnonzero(s!=0);sgn=1 if not len(nz) or s[nz[0]]>=0 else -1
            key=tuple(sgn*s>=0);group[key]=group.get(key,np.zeros(len(block)))+sgn*g
        for a in group.values():
            if np.linalg.norm(a)>1e-14:
                col=np.zeros(16);col[block]=a;cols.append(col)
    assert np.all(assigned|np.all(G==0,axis=0));return np.column_stack(cols)

def verify_terminal(v):
    A=v['F']+v['G']@v['K'];W=v['W_used'];h=np.asarray(v['h_terminal']);h0=np.ravel(v['h0']);M=v['M_terminal'];P=np.eye(16);d=[];max_err=0
    for i in range(len(h)):
        d.append(np.sum(abs(P@W),axis=1));max_err=max(max_err,float(np.max(abs(M[16*i:16*(i+1)]-P/h[i,:,None]))));P=P@A
    d=np.array(d);sh=float(np.min(h[:-1]-h[1:]-d[:-1]));term=float(np.min(h[-1]-abs(P)@h0-d[-1]));return max_err,sh,term

def trim(a,g):
    s=a+np.array([0.,0.,g]);ge=np.linalg.norm(s);q=np.array([ge+s[2],-s[1],s[0],0.]);return ge,q/np.linalg.norm(q)

def qmul(a,b):return np.r_[a[0]*b[0]-a[1:]@b[1:],a[0]*b[1:]+b[0]*a[1:]+np.cross(a[1:],b[1:])]

