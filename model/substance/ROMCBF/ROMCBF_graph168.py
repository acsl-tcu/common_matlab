"""Flight-init certificate of arbitrary finite hypergraph; no vertical terminal required.
A cell is the intersection of a 24D box with the physical state manifold.
Continuous reach is certified in C++, terminal union is checked here.
No numeric graph is compiled into the runtime module.
"""
import numpy as np
from dataclasses import dataclass

@dataclass
class Cell:
    center: np.ndarray
    lower: np.ndarray
    upper: np.ndarray
    actions: np.ndarray   # candidate one-period actual inputs, shape n×4

def union_covers(lo,hi,low,high,budget=50000):
    """Sufficient exact box-union cover in real arithmetic, bounded search.
    Split at box faces. False means not certified, not necessarily unsafe.
    """
    stack=[(lo.copy(),hi.copy())];used=0
    while stack:
        a,b=stack.pop();used+=1
        if used>budget:return False
        ids=np.flatnonzero(np.all(high>=a,axis=1)&np.all(low<=b,axis=1))
        if not len(ids):return False
        if np.any(np.all(low[ids]<=a,axis=1)&np.all(high[ids]>=b,axis=1)):continue
        cuts=[]
        for j in range(len(a)):
            vals=np.r_[low[ids,j],high[ids,j]]
            for v in vals[(vals>a[j])&(vals<b[j])]:
                cuts.append((min(v-a[j],b[j]-v)/(b[j]-a[j]),j,v))
        if not cuts:return False
        _,j,v=max(cuts);aa=a.copy();bb=b.copy();aa[j]=v;bb[j]=v
        stack.append((a,bb));stack.append((aa,b))
    return True

def block_radius(center,lo,hi):
    d=np.maximum(center-lo,hi-center)
    return np.array([np.linalg.norm(d[j:j+3]) for j in (0,3,6,9)]+[np.linalg.norm(d[12:21]),np.linalg.norm(d[21:])])
def expand(r):
    return np.repeat(r,[3,3,3,3,9,3])

def build(cells,theta,obstacles,plan_function):
    """plan_function(center, true_radius, full_mass, obstacles, actions).
    The source box includes estimator states. Same global true mass and true
    error are used for every edge; endpoint is padded by the next measurement error.
    """
    C=len(cells)
    if not 0<C<=256:raise ValueError('unsupported cell count')
    lo=np.array([x.lower for x in cells]);hi=np.array([x.upper for x in cells])
    if lo.shape!=(C,24) or hi.shape!=(C,24) or not np.all(np.isfinite([lo,hi])) or np.any(lo>hi):raise ValueError('boxes')
    e=theta[17:23];mass=theta[11:13];edges=[]
    for i,x in enumerate(cells):
        if not np.all(x.lower<=x.center) or not np.all(x.center<=x.upper):raise ValueError('center')
        a=np.asarray(x.actions)
        if a.ndim!=2 or a.shape[1]!=4 or len(a)>16:raise ValueError('candidate capacity')
        rad=block_radius(x.center,x.lower,x.upper)+e
        for u in a:
            s,y,er,_,_=plan_function(x.center,rad,mass,obstacles,[u])
            if s==1:
                rr=expand(er+e)+1e-10
                edges.append((i,u.copy(),y-rr,y+rr))
    active=np.ones(C,dtype=bool);rounds=0
    while True:
        rounds+=1;choice={}
        for i,u,a,b in edges:
            if active[i] and i not in choice and union_covers(a,b,lo[active],hi[active]):choice[i]=u
        new=np.array([i in choice for i in range(C)])
        if np.array_equal(new,active):
            return active,choice,dict(cells=C,physical_edges=len(edges),closed_cells=int(active.sum()),rounds=rounds)
        active=new
