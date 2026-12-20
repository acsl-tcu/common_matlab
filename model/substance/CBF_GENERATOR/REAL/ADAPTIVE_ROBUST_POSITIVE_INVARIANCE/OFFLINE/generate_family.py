"""Parameter-driven offline research generation, never writes live bank.
Full grid by default; --sample selects grid indices for regression only.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import argparse, copy, json, math, contextlib, io
from pathlib import Path
import numpy as np
from scipy.io import savemat
import adaptive_mass_screen as am
import rpi_set, build_cells, joint_tube

def save_struct(path,key,items):
    if not items:return
    v=np.empty((1,len(items)),dtype=[(k,'O') for k in items[0]])
    for i,d in enumerate(items):
        for k,x in d.items():
            x=np.asarray(x,dtype=np.float64)
            v[k][0,i]=x.reshape(-1,1) if x.ndim==1 else x
    savemat(path,{key:v,'deployable':False},do_compression=True)

def run(cfg,out,eps=.018,rate=.004,sample=None,mass_range=None,cover_range=None,local_cover_range=None):
    out.mkdir(parents=True,exist_ok=True)
    J=np.array(cfg['J']);m,g,H,L=map(float,[cfg['m'],cfg['g'],cfg['H'],cfg['L']]);top=float(cfg['hi'][0])/g-m
    if not (J.shape==(3,) and np.all(J>0) and min(m,g,H,L,top,eps)>0 and rate>=0):raise ValueError('requires positive diagonal principal inertia, positive mass capacity, and declared error bounds')
    cfg=copy.deepcopy(cfg);cfg['useTemplateGain']=False;cfg.pop('massInterval',None)
    parts=np.asarray(cfg['parts'],float)
    if parts.shape!=(3,3) or not np.all(np.isfinite(parts)) or not np.all(parts>=0) or np.any(parts[:,0]>L+1e-12):raise ValueError('geometry must be specified for the current cable length')
    savemat(out/'PARAMETERS.mat',{'cfg':cfg,'massRate':float(rate)},do_compression=True)
    half=min(2*eps,top/2);n=max(2,math.ceil(max(0,top-2*half)/half)+1);centers=np.linspace(half,top-half,n)
    selected=list(range(n)) if sample is None else [k for k in sample if 0<=k<n]
    if mass_range is not None:
        a,b=map(float,mass_range)
        if not 0<=a<b<=top: raise ValueError('mass design range outside physical domain')
        pad=half if local_cover_range is not None else 0.
        selected=[k for k in selected if centers[k]+half>=a-pad and centers[k]-half<=b+pad]
        if len(selected)<2: raise ValueError('need at least two grid cells')
    cells=[];joint=[];records=[];cell_grid=[]
    for idx in selected:
        mid=centers[idx];iv=[max(0.,mid-half),min(top,mid+half)]
        for scale in [1,.75,.5,.375,.25,.125]:
            c=copy.deepcopy(cfg);c['massInterval']=iv;c['massErrorBound']=eps
            for k in ['Amax','AZ','Jmax']:c[k]=cfg[k]*scale
            p=out/'raw'/f'cell{idx:04d}_s{scale:.4f}';am.EPS=eps;rpi_set.rem_bound=am.rem
            try:
                with contextlib.redirect_stdout(io.StringIO()):rpi_set.run(c,None,p)
                d,stats=build_cells.build(p/'MINKOWSKI_REPORT.json',len(cells)+1)
                obs=joint_tube.contract(d,rate)
                if obs['renew']<=0:raise ValueError('observer renewal failed')
                cells.append(d);cell_grid.append(idx);records.append(dict(kind='cell',grid=idx,scale=scale,passed=True,interval=iv));print('CELL',idx,iv,scale,'PASS',flush=True);break
            except Exception as ex:
                records.append(dict(kind='cell',grid=idx,scale=scale,passed=False,interval=iv,reason=str(ex) or type(ex).__name__));print('CELL',idx,scale,'REJECT',str(ex) or type(ex).__name__,flush=True)
    save_struct(out/'CELLS.mat','cells',cells)
    for i in range(len(cells)-1):
        if cell_grid[i+1]!=cell_grid[i]+1:continue
        for scale in [1,.75,.5,.25]:
            ids=[i+1,i+2]
            try:
                s=joint_tube.build(ids,scale,candidates=cells,rate=rate);c=s.pop('certificate',None);records.append(dict(kind='joint',**s));print('JOINT',ids,scale,s['status'],flush=True)
                if c is not None:joint.append(c);break
            except Exception as ex:records.append(dict(kind='joint',ids=ids,scale=scale,status='rejected',reason=str(ex)))
    # Local auxiliary tubes: all contiguous triples that can overlap the
    # declared range. No trajectory or obstacle data, no claim of switching.
    if local_cover_range is not None:
        a,b=map(float,local_cover_range)
        if not 0<=a<b<=top: raise ValueError('declared mass range outside physical domain')
        for i in range(len(cells)-2):
            if cell_grid[i+2]-cell_grid[i]!=2:continue
            if cells[i]['interval'][0]>b or cells[i+2]['interval'][1]<a:continue
            ids=list(range(i+1,i+4))
            for scale in [1,.75,.5,.25]:
                try:
                    s=joint_tube.build(ids,scale,candidates=cells,rate=rate)
                    cert=s.pop('certificate',None);records.append(dict(kind='joint_local_aux',**s))
                    print('JOINT LOCAL AUX',ids,scale,s['status'],flush=True)
                    if cert is not None:joint.append(cert);break
                except Exception as ex:records.append(dict(kind='joint_local_aux',ids=ids,scale=scale,status='rejected',reason=str(ex)))
    # For a declared physical mass range, a single common tube must cover
    # that complete range. Try larger contiguous groups only if necessary.
    # No switch between separately certified tubes is assumed.
    if cover_range is not None:
        a,b=map(float,cover_range)
        if not 0<=a<b<=top: raise ValueError('declared mass range outside physical domain')
        def covers(s):
            return s.get('status')=='pass' and s.get('midpointLower',math.inf)+1e-7<=a and s.get('midpointUpper',-math.inf)-1e-7>=b
        found=any(covers(r) for r in records)
        for size in range(3,len(cells)+1):
            if found:break
            for i in range(len(cells)-size+1):
                j=i+size-1
                if cell_grid[j]-cell_grid[i]!=size-1:continue
                if cells[i]['interval'][0]>=a or cells[j]['interval'][1]<=b:continue
                ids=list(range(i+1,j+2))
                for scale in [1,.75,.5,.25]:
                    try:
                        s=joint_tube.build(ids,scale,candidates=cells,rate=rate)
                        cert=s.pop('certificate',None);records.append(dict(kind='joint',**s))
                        print('JOINT COVER',ids,scale,s['status'],flush=True)
                        if cert is not None and covers(s):
                            joint.append(cert);found=True;break
                    except Exception as ex:
                        records.append(dict(kind='joint',ids=ids,scale=scale,status='rejected',reason=str(ex)))
                if found:break
        if not found:
            print('NO COMMON TUBE COVERS THE DECLARED PHYSICAL MASS RANGE',flush=True)
    save_struct(out/'JOINT.mat','joint',joint)
    report=dict(physicalPrior=[0,top],robustHoverUpper=(cfg['hi'][0]-2*cfg['DU'][0])/g-m,configuration=cfg,compensationError=eps,massRate=rate,plannedGrid=centers.tolist(),sampleOnly=sample is not None,requestedMassRange=mass_range,declaredCoverRange=cover_range,declaredLocalCoverRange=local_cover_range,selectedGrid=selected,cellGrid=cell_grid,records=records,cellCount=len(cells),jointCount=len(joint),allTransitionsCertified=False,readyForLive=False)
    (out/'GENERATION_REPORT.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--config',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--eps',type=float,default=.018);p.add_argument('--rate',type=float,default=.004);p.add_argument('--sample',type=int,nargs='+');p.add_argument('--mass-range',type=float,nargs=2);p.add_argument('--cover-range',type=float,nargs=2);p.add_argument('--local-cover-range',type=float,nargs=2);a=p.parse_args();run(json.loads(a.config.read_text()),a.out,a.eps,a.rate,a.sample,a.mass_range,a.cover_range,a.local_cover_range)
