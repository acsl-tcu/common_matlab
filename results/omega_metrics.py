from pathlib import Path
import csv
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

base = Path(__file__).parent
def norm(x):
    return np.linalg.norm(x,axis=-1)

def derivative(R,dt):
    dR = (R[2:]-R[:-2])/(2*dt)
    a = R[1:-1].transpose(0,2,1) @ dR
    a = (a-a.transpose(0,2,1))/2
    return a[:,[2,0,1],[1,2,0]]

def unit(v):
    return v / norm(v)[:,None]

def metrics(err):
    return [norm(err).max(),np.sqrt(np.mean(norm(err)**2))]

rows=[]
saved=[]; flat=[]; smooth=[]; curves=[]
for path in sorted(base.glob('omega_[0-9][0-9].csv')):
    seed=int(path.stem[-2:])
    data=np.loadtxt(path,delimiter=',')
    t=data[:,0]-data[0,0]
    dt=.025
    assert np.allclose(np.diff(t),dt) and not data[:,1].any()
    xd,q,w=data[:,2:22],data[:,22:25],data[:,25:28]
    assert np.isfinite(data[:,:28]).all()
    assert np.all(xd[:,3::4]==0) and np.all(q[:,:2]==0)
    Rq=Rotation.from_euler('xyz',q).as_matrix()
    z=unit(xd[:,8:11]+[0,0,9.81])
    x=unit(np.cross([0,1,0],z))
    Rf=np.stack((x,np.cross(z,x),z),axis=-1)
    dq,df=derivative(Rq,dt),derivative(Rf,dt)
    e1=w[1:-1]-dq
    e2=w[1:-1]-df
    knots=norm(np.diff(xd[:,12:15],axis=0))>1e-10
    keep=~(knots[1:]|knots[:-1])
    delta=norm(np.diff(w,axis=0))
    yawstep=np.abs(np.diff(np.unwrap(q[:,2])))
    assert np.allclose(np.unwrap(q[:,2]),np.unwrap(np.arctan2(xd[:,5],xd[:,4])))
    dq_log=np.gradient(np.unwrap(q[:,2]),dt)[1:-1]
    log_error=w[1:-1].copy()
    log_error[:,2]-=dq_log
    rows.append([seed,len(t),len(dq),sum(keep),*metrics(e1),*metrics(e2),*metrics(e2[keep]),
        norm(w).max(),delta.max(),delta[~knots].max(),norm(dq).max(),yawstep.max(),
        sum(np.abs(np.diff(q[:,2]))>np.pi),sum(knots),norm(xd[:,4:6]).min(), t[1:-1][norm(e1).argmax()],
        *metrics(log_error),norm(xd[:,4:6])[1:-1][norm(e1).argmax()]])
    saved.append(e1);flat.append(e2);smooth.append(e2[keep])
    curves.append((t,w,dq,df,e2,keep))
    if seed==1:
        np.savetxt(base/'comparison_seed1.csv',np.column_stack((t[1:-1],w[1:-1],dq,df,keep)),delimiter=',',
            header='flight_s,offline_x,offline_y,offline_z,logged_q_fd_x,logged_q_fd_y,logged_q_fd_z,flat_fd_x,flat_fd_y,flat_fd_z,smooth',comments='')
header='seed,nFlight,nInterior,nSmooth,qMax,qRMS,flatMax,flatRMS,smoothMax,smoothRMS,wMax,stepMax,stepSmoothMax,qRateMax,yawStepMax,wraps,jerkChanges,minSpeedXY,qErrorTime,unwrapMax,unwrapRMS,speedAtPeak'.split(',')
with open(base/'omega_summary.csv','w',newline='') as f:
    writer=csv.writer(f);writer.writerow(header);writer.writerows(rows)
for a in (saved,flat,smooth):
    b=np.vstack(a)
    print(len(b),metrics(b))
for name,col in zip(header,np.array(rows).T):
    print(name,col.min(),col.max(),col.argmax()+1,col.sum())
print(rows[0])
print('unwrap RMS',np.sqrt(np.mean(np.array(rows)[:,-2]**2)))
plt.rcParams.update({'font.family':'Meiryo','font.size':10,'axes.spines.top':False,'axes.spines.right':False})
fig,axs=plt.subplots(4,1,figsize=(11,9),layout='constrained',height_ratios=[1,1,1,1.2])
t,w,dq,df,e,keep=curves[0]
fig.suptitle('gen_ref_random   |   実ログでは角速度 w が全点欠落　・　以下は保存値からの事後比較',fontsize=14,weight='bold')
for i,ax in enumerate(axs[:3]):
    ax.grid(alpha=.18)
    ax.set_xlim(0,40)
    ax.set_ylabel('ω'+ 'xyz'[i]+'   [rad/s]')
    ax.plot(t[1:-1],dq[:,i],color='#c95628',label='保存姿勢 q の数値微分')
    ax.plot(t,w[:,i],color='#124a87',lw=2.4,label='xd に既存の ref.w を事後適用')
    ax.plot(t[1:-1],df[:,i],color='#22b899',ls='--',label='xd から復元した姿勢の数値微分')
    if i==0: ax.legend(ncol=3,fontsize=9,loc='upper center',bbox_to_anchor=(.5,1.26))
    if i==2: ax.set_xlabel('シード 1　飛行開始からの時間 [s]')
ax=axs[3]
for k,label,color in [(5,'保存姿勢 q との比較','#c95628'),(7,'復元姿勢との比較（内点全体）','#124a87'),(9,'復元姿勢との比較（jerk 変化をまたぐ差分を除外）','#168468')]:
    ax.semilogy(np.array(rows)[:,0],np.array(rows)[:,k],'o-',label=label,color=color)
ax.grid(alpha=.2)
ax.set_xticks(range(1,len(rows)+1));ax.set_xlabel('シード'); ax.set_ylabel('角速度の RMS 誤差 [rad/s]')
ax.legend(loc='upper center',bbox_to_anchor=(.5,-.25),fontsize=9,ncol=3)
fig.savefig(base/'omega_comparison.png',dpi=155)
