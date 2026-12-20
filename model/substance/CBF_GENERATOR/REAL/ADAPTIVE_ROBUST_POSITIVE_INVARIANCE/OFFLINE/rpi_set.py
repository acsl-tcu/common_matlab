"""Tighter offline RPI candidate, NOT a runtime bank.
If P0 is RPI for W, Z_N = sum_{i=0}^{N-1} Acl^i W + Acl^N P0 is also RPI.
Support is bounded by exact finite zonotope support and a terminal box.
This avoids using an uncertified outer approximation as a membership set.
"""
from pathlib import Path
import json, math, argparse, csv
import numpy as np
from scipy.io import loadmat, savemat
from scipy.linalg import solve_discrete_are
from rpi_model import linear_model,synthesize,rem_bound,jump_bound
HERE=Path(__file__).resolve().parent

def run(cfg,template,out):
 m=cfg['m'];J=np.array(cfg['J']);g=cfg['g'];L=cfg['L'];H=cfg['H'];iv=np.array(cfg['massInterval']);center=np.mean(iv);width=iv[1]-iv[0];E=np.array(cfg['localErrorComponentBounds']);DU=np.array(cfg['DU']);Amax=cfg['Amax'];AZ=cfg['AZ'];Jmax=cfg['Jmax'];lo=np.array(cfg['lo']);hi=np.array(cfg['hi']);
 assert np.all(np.isfinite(np.r_[m,J,g,L,H,iv,E,DU,lo,hi,Amax,AZ,Jmax,cfg['thetaBodyLimit'],cfg['thetaCableLimit'],cfg['clearance'],cfg['sensorRadius']])) and J.shape==(3,) and E.shape==(16,) and DU.shape==lo.shape==hi.shape==(4,) and iv.shape==(2,) and min(m,g,L,H,*J)>0 and iv[0]>=0 and width>=0 and np.all(E>=0) and np.all(DU>=0) and np.all(lo<hi) and 0<=AZ<g and Amax>=AZ and Jmax>0
 assert np.array(cfg['parts']).shape==(3,3) and np.all(np.isfinite(cfg['parts'])) and np.all(np.array(cfg['parts'])>=0) and cfg['clearance']>=0 and cfg['sensorRadius']>0 and 0<cfg['thetaBodyLimit']<math.pi/2 and 0<cfg['thetaCableLimit']<math.pi/2
 A,B,F,G,Q,Ls,tail=linear_model(m,J,g,L,center,H);Qabs=np.sum(abs(Q),axis=2)
 Ql=np.diag(cfg.get("lqrQ",[4,4,4,1,1,1,1,1,1,.2,.2,.2,4,4,1,1]));Rl=np.diag(cfg.get("lqrR",[.1,.01,.01,.01]));P=solve_discrete_are(F,G,Ql,Rl);K=-np.linalg.solve(Rl+G.T@P@G,G.T@P@F)
 if cfg.get('useTemplateGain',False):K=template['K'].copy()
 keep=np.zeros_like(K,dtype=bool);keep[0,[2,5]]=True;keep[1,[1,4,6,9,13,15]]=True;keep[2,[0,3,7,10,12,14]]=True;keep[3,[8,11]]=True;K=np.where(keep,K,0.)
 Ac=F+G@K;s=Jmax*H/(g-AZ)*math.sqrt(2/(1+(g-AZ)/math.sqrt((g-AZ)**2+Amax**2)));l=np.full(3,s)
 r=np.zeros(16);j=r.copy();hist=[];status='ITERATION_LIMIT';result={};
 # No LP in the expensive support loop; the exact P0 is retained, its box
 # used ONLY for a conservative support upper bound on the small terminal term.
 for it in range(40):
  W=np.column_stack([G@K@np.diag(E),G@np.diag(DU),*[Q[:,:,k]@np.diag(r) for k in range(9)],np.eye(16)*tail*np.sum(r),Ls@np.diag(l),np.diag(j)])
  try:
   M,C,h0,n,rho,alpha,terminal,hs,shift=synthesize(Ac,W)
   rows=np.vstack([np.eye(16),K,A+B@K,*[Q[:,:,k]@(A+B@K) for k in range(9)]])
   D=rows.copy();sup=np.zeros(len(rows));N=400
   for k in range(N):sup+=np.sum(abs(D@W),axis=1);D=D@Ac
   sup+=abs(D)@h0+1e-10
   ct=sup[16:20]+abs(K)@E+DU;fbound=sup[20:36]+abs(B)@(abs(K)@E+DU)
   eh=sum(np.sum(abs(Q[:,:,k]@B@K@np.diag(E)),axis=1)+np.sum(abs(Q[:,:,k]@B@np.diag(DU)),axis=1) for k in range(9))
   z=sup[:16]+np.sum(sup[36:].reshape(9,16),axis=0)+eh+tail*np.sum(fbound)+Qabs@r+tail*np.sum(r)
   result=dict(A=A,B=B,F=F,G=G,K=K,Q=Q,Ls=Ls,tail=tail,W_used=W,M_terminal=M,h_terminal=hs,h0=h0[:,None],horizon=N,hold_box_candidate=z[:,None],control_bound_candidate=ct[:,None],remainder_seed_used=r[:,None],jump_seed_used=j[:,None],deployable=False)
   rr=rem_bound(z,ct,m,J,g,L,center,width,Amax,AZ);jj=jump_bound(z,s)
   inputSlack=min(np.r_[np.array([(m+center)*(g-AZ),0,0,0])-ct-lo,hi-np.array([(m+center)*math.sqrt((g+AZ)**2+Amax**2),0,0,0])-ct])
   trimAngle=math.atan2(Amax,g-AZ);bodyAngle=trimAngle+2*math.asin(np.linalg.norm(z[6:9])/2);cableAngle=trimAngle+math.asin(np.linalg.norm(z[12:14]));
   # Limits are inputs, not increased to make the candidate pass.
   bodySlack=float(cfg['thetaBodyLimit']-bodyAngle); cableSlack=float(cfg['thetaCableLimit']-cableAngle)
   ep=float(np.linalg.norm(z[:3]));parts=np.array(cfg['parts']);clear=float(cfg['clearance']);dq=2*math.sin(cableAngle/2)
   rad=ep+parts[:,0]*dq+np.sqrt(parts[:,1]+parts[:,2])+clear
   ground=float(max(ep+np.sqrt(parts[:,1]+parts[:,2])+clear-parts[:,0]*math.cos(cableAngle)))
   # Geometry inflation for a candidate, not proof of observation admission.
   result.update(ep=ep,body_angle_bound=bodyAngle,cable_angle_bound=cableAngle,rad_candidate=rad[:,None],ground_candidate=ground,body_angle_limit=cfg['thetaBodyLimit'],cable_angle_limit=cfg['thetaCableLimit'],parts=parts)
   hist.append(dict(iteration=it+1,max_hold=float(max(z)),max_r=float(max(rr)),input_slack=float(inputSlack),body_angle_deg=math.degrees(bodyAngle),cable_angle_deg=math.degrees(cableAngle),body_slack_deg=math.degrees(bodySlack),cable_slack_deg=math.degrees(cableSlack),terminal_margin=terminal,ground_candidate=ground,remainder_min_slack=float(min(r-rr)),jump_min_slack=float(min(j-jj))))
   if np.all(rr<=r) and np.all(jj<=j):
    status='NUMERICAL_CLOSURE_AND_LIMITS' if min(inputSlack,bodySlack,cableSlack)>=0 else 'NUMERICAL_CLOSURE_LIMIT_FAILED';break
   r=np.maximum(r,1.02*rr+1e-13);j=np.maximum(j,1.02*jj+1e-13)
  except (ValueError,np.linalg.LinAlgError) as ex:status='REJECTED: '+str(ex);break
 out.mkdir(parents=True,exist_ok=True);savemat(out/'MINKOWSKI_CANDIDATE_ONLY.mat',result)
 info={'status':status,'nonlinearClosureNumerical':status.startswith('NUMERICAL_CLOSURE'),'inputAndAngleScreenPassed':status=='NUMERICAL_CLOSURE_AND_LIMITS','deployable':False,'globalRobustCertified':False,'configuration':cfg,'history':hist,'scope':'Exact-arithmetic linear RPI construction with numerical nonlinear envelope screening; no runtime membership implementation, full geometry or proof of error assumptions.'};(out/'MINKOWSKI_REPORT.json').write_text(json.dumps(info,indent=2,allow_nan=False));print(out.name,status,'iterations',len(hist),hist[-1] if hist else '',flush=True)
