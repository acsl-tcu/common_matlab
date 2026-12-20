"""Offline research candidate synthesis, NEVER writes an online bank.
Requires Python 3, NumPy, SciPy. No obstacle/trajectory data.
A new polytope construction; does not recover the missing original generator.
"""
import argparse, json, math, csv
from pathlib import Path
import numpy as np
from scipy.io import loadmat, savemat
from scipy.linalg import expm, solve_discrete_are, solve_discrete_lyapunov, cholesky
from scipy.optimize import linprog

N=16

def linear_model(m,J,g,L,center,H):
    A=np.zeros((16,16)); B=np.zeros((16,4)); Ls=np.zeros((16,3))
    A[:3,3:6]=np.eye(3); A[3:5,12:14]=-g*np.eye(2)
    A[6:9,9:12]=np.eye(3); A[12:14,14:16]=np.eye(2)
    k=(m+center)*g/(m*L)
    A[14,7]=-k; A[15,6]=k; A[14:16,12:14]=-k*np.eye(2)
    B[5,0]=1/(m+center); B[9:12,1:4]=np.diag(1/np.asarray(J))
    Ls[6:9,:]=np.eye(3); Ls[12,1]=-1; Ls[13,0]=1
    Z=expm(H*np.block([[A,B],[np.zeros((4,20))]]));F=Z[:16,:16];G=Z[:16,16:]
    Q=np.stack([np.linalg.matrix_power(A,i)*H**(i+1)/math.factorial(i+1) for i in range(9)],axis=2)
    # Integral of exp(A*s), absolute induced-infinity norm Taylor tail.
    a=H*np.linalg.norm(A,np.inf)
    # Terms j>=9 of H sum a^j/(j+1)!; ratio <=a/11 thereafter.
    if a>=11: raise ValueError('Taylor tail bound requires H*||A||inf<11')
    tail=H*a**9/math.factorial(10)/(1-a/11)
    return A,B,F,G,Q,Ls,tail

def synthesize(Acl,W,max_steps=172):
    """P = {|C Acl^i x| <= h_i, i=0..n-1}. Zonotope W[-1,1]^q.
    P invariant for x+ = Acl x + d, d in W[-1,1]^q, in exact arithmetic
    if shift and terminal inequalities pass. Numerical checks are not
    interval/roundoff proofs. No use of previous M/K required.
    """
    rho=max(abs(np.linalg.eigvals(Acl)))
    if not rho<1: raise ValueError('unstable discrete closed loop')
    # Use physical error coordinates and finite-horizon preimage constraints.
    C=np.eye(N);Ci=np.eye(N)
    D=C.copy(); stack=[]; ds=[]; alpha_rows=None
    for n in range(1,max_steps+1):
        stack.append(D.copy());ds.append(np.sum(abs(D@W),axis=1)); D=D@Acl
        T=abs(D@Ci);alpha_rows=np.sum(T,axis=1)
        if n==max_steps:break
    if max(abs(np.linalg.eigvals(T)))>=1:raise ValueError('no finite-step contraction within row budget')
    ds=np.asarray(ds); ds=ds+1e-12*(1+np.max(ds,axis=0)) # positive numerical shift buffer
    wsum=np.sum(ds,axis=0)
    h0=1.005*np.linalg.solve(np.eye(N)-T,wsum+1e-12)
    if min(h0)<=0:raise ValueError('nonpositive vector radius')
    before=np.vstack([np.zeros(N),np.cumsum(np.array(ds),axis=0)[:-1]])
    hs=h0-before
    if np.min(hs)<=0:raise ValueError('nonpositive halfwidth')
    shift=hs[:-1]-hs[1:]-np.array(ds[:-1]);terminal=hs[-1]-T@h0-ds[-1]
    M=(np.array(stack)/hs[:,:,None]).reshape(-1,N)
    if np.min(terminal)<-1e-12 or (shift.size and np.min(shift)<-1e-12):raise ValueError('inclusion residual')
    return M,C,h0,n,float(rho),float(np.max(alpha_rows)),float(np.min(terminal)),hs,float(np.min(shift)) if shift.size else 0.0

def support_rows(M,rows,C,h0):
    """Numerical LP plus dual residual correction using |C x|<=h0.
    An upper bound in exact arithmetic for each computed nonnegative dual.
    Roundoff is not formally enclosed. No certification flag emitted.
    """
    blocks=[[0,3,7,10,12,14],[1,4,6,9,13,15],[2,5],[8,11]]
    if any(np.any(np.count_nonzero(M[:,block],axis=1)>0) and np.any(M[np.any(M[:,block]!=0,axis=1)][:,[i for i in range(N) if i not in block]]!=0) for block in blocks):
        blocks=[list(range(N))]
    box=abs(np.linalg.solve(C,np.eye(N)))@h0;ans=np.zeros(len(rows))
    for block in blocks:
        aM=M[np.any(M[:,block]!=0,axis=1)][:,block]; H=np.vstack([aM,-aM]); bs=np.ones(len(H));
        for i,a in enumerate(rows[:,block]):
            if not np.any(a):continue
            sol=linprog(-a,A_ub=H,b_ub=bs,bounds=[(None,None)]*len(block),method='highs')
            if not sol.success:raise ValueError('LP: '+sol.message)
            y=np.maximum(0,-sol.ineqlin.marginals)
            upper=np.sum(y)+abs(a-H.T@y)@box[block]
            ans[i]+=max(0,float(upper))+1e-10*(1+abs(upper))
    return ans

def rem_bound(z,ct,m,J,g,L,center,width,Amax,AZ):
    # Existing GATE remFixed equations, with conservative ge/dg over
    # the complete acceleration limits, rather than an observed state.
    a=np.linalg.norm(z[6:9]); q=np.linalg.norm(z[12:14]); dd=np.linalg.norm(z[14:16]); mu=m*L
    if a>=1 or q>=1:raise ValueError('remainder chart bound exceeded')
    eta0=1/(m+center); etamax=1/(m+center-width/2)
    etad=max(abs(1/(m+center-width/2)-eta0),abs(1/(m+center+width/2)-eta0))
    ge=math.sqrt((g+AZ)**2+Amax**2); dg=max(ge-g,AZ); dt=ct[0]; T0=(m+center)*ge; T=T0+dt
    q0=math.sqrt(1-a*a/4); qz=math.sqrt(1-q*q); qd=dd/qz
    dotb=1-math.cos(min(math.pi,2*math.asin(a/2)+math.asin(q)))
    fdev=etad*T0+etamax*(dt+T*dotb+mu*qd**2)+dg
    vert=etad*T+etamax*(T*dotb+mu*qd**2)+etamax*(T+mu*qd**2)*(1-qz)
    ac=z[6:9];wc=z[9:12]; J=np.asarray(J); ix=[2,0,1];iy=[1,2,0]
    att=(1-q0)*wc+.5*(ac[ix]*wc[iy]+ac[iy]*wc[ix]);gy=abs(J[ix]-J[iy])/J*wc[ix]*wc[iy]
    bhe=(1-q0)*ac[[1,0]]+.5*ac[:2]*ac[2]
    qdd=qd**2*z[12:14]+T/mu*(bhe+dotb*z[12:14])+(dt+(m+center)*dg)/mu*(ac[[1,0]]+z[12:14])
    return np.r_[np.zeros(3),fdev*z[12:14],vert,att,gy,np.zeros(2),qdd]

def jump_bound(z,s):
    q=np.linalg.norm(z[12:14]);a=np.linalg.norm(z[6:9]);
    if q>=1 or a>=1 or s>=2:raise ValueError('jump chart bound exceeded')
    qd=np.linalg.norm(z[14:16])/math.sqrt(1-q*q);delta=2*math.asin(s/2);q0=math.sqrt(1-a*a/4);qz=math.sqrt(1-q*q)
    atterr=(1-math.cos(delta/2))*a+(1-q0)*s+.5*s*a
    qerr=(1-math.cos(delta/2))*s+.5*s*s+s*math.sqrt(q*q+(1-qz)**2)
    return np.r_[np.full(3,s*np.linalg.norm(z[:3])),np.full(3,s*np.linalg.norm(z[3:6])),np.full(3,atterr),np.zeros(3),np.full(2,qerr),np.full(2,s*qd)]

def design(cfg, template, out):
    m=float(cfg['m']);J=np.asarray(cfg['J'],float);g=float(cfg['g']);L=float(cfg['L']);H=float(cfg['H']);iv=np.asarray(cfg['massInterval'],float);center=float(np.mean(iv));width=float(np.diff(iv)[0]);
    E=np.asarray(cfg['localErrorComponentBounds'],float);DU=np.asarray(cfg['DU'],float);lo=np.asarray(cfg['lo'],float);hi=np.asarray(cfg['hi'],float)
    Amax=float(cfg['Amax']);AZ=float(cfg['AZ']);Jmax=float(cfg['Jmax']);
    assert J.shape==(3,) and E.shape==(16,) and DU.shape==lo.shape==hi.shape==(4,) and iv.shape==(2,)
    assert np.all(np.isfinite(np.r_[m,J,g,L,H,iv,E,DU,lo,hi,Amax,AZ,Jmax])) and min(m,g,L,H,*J)>0 and iv[0]>=0 and width>=0 and np.all(E>=0) and np.all(DU>=0) and np.all(lo<hi) and 0<=AZ<g and Amax>=AZ and Jmax>0
    A,B,F,G,Q,Ls,tail=linear_model(m,J,g,L,center,H);Qabs=np.sum(abs(Q),axis=2)
    qweights=np.asarray(cfg.get('lqrQ',[4,4,4,1,1,1,1,1,1,.2,.2,.2,4,4,1,1]),float);rweights=np.asarray(cfg.get('lqrR',[.1,.01,.01,.01]),float)
    P=solve_discrete_are(F,G,np.diag(qweights),np.diag(rweights));K=-np.linalg.solve(np.diag(rweights)+G.T@P@G,G.T@P@F)
    if cfg.get('useTemplateGain',False): K=template['K'].copy() # only preference, never certificate transfer
    # Enforce exact physical decoupling, not floating-point cross-axis terms.
    keep=np.zeros_like(K,dtype=bool);keep[0,[2,5]]=True;keep[1,[1,4,6,9,13,15]]=True;keep[2,[0,3,7,10,12,14]]=True;keep[3,[8,11]]=True;K=np.where(keep,K,0.)
    Acl=F+G@K; s=(Jmax*H/(g-AZ))*math.sqrt(2/(1+(g-AZ)/math.sqrt((g-AZ)**2+Amax**2))); l=np.full(3,s)
    # User supplies local coordinate error bounds explicitly; mapping from EKF is separate.
    # r,j seed are only numerical starting estimates, recomputed below; no inherited proof.
    r=np.zeros(N);j=np.zeros(N); steps=[]; success=False; M=np.empty((0,N));z=np.full(N,np.nan);ct=np.full(4,np.nan)
    status='NOT_RUN';r_used=r.copy();j_used=j.copy();W_used=np.empty((N,0));hs_used=np.empty((0,N));h0_used=np.empty(0);linear_checked=False;
    for it in range(int(cfg.get('maxIterations',8))):
        W=np.column_stack([G@K@np.diag(E),G@np.diag(DU),*[Q[:,:,i]@np.diag(r) for i in range(9)],np.eye(N)*tail*np.sum(r),Ls@np.diag(l),np.diag(j)])
        try:
            M,C,h0,n,rho,alpha,terminal,hs,shift=synthesize(Acl,W)
            r_used=r.copy();j_used=j.copy();W_used=W.copy();hs_used=hs.copy();h0_used=h0.copy();linear_checked=True
            # Max 16*n<=2752 to fit the existing MEX row size after padding, but
            # we do not export D or claim compatibility of the whole bank.
            sup=support_rows(M,np.vstack([np.eye(N),K,A+B@K,*[Q[:,:,i]@(A+B@K) for i in range(9)]]),C,h0)
            xbound=sup[:N];ct=sup[N:N+4]+abs(K)@E+DU
            fbound=sup[N+4:N+4+N]+abs(B)@(abs(K)@E+DU)
            # Retain correlation in each Taylor term, rather than abs(Q)*sup(Acl_cont).
            terms=sup[N+4+N:].reshape(9,N)
            eh=sum(np.sum(abs(Q[:,:,i]@B@K@np.diag(E)),axis=1)+np.sum(abs(Q[:,:,i]@B@np.diag(DU)),axis=1) for i in range(9))
            z=xbound+np.sum(terms,axis=0)+eh+tail*np.sum(fbound)+Qabs@r+tail*np.sum(r)
            rr=rem_bound(z,ct,m,J,g,L,center,width,Amax,AZ);jj=jump_bound(z,s)
            input_slack=np.min(np.r_[np.array([(m+center)*(g-AZ),0,0,0])-ct-lo,hi-np.array([(m+center)*math.sqrt((g+AZ)**2+Amax**2),0,0,0])-ct])
            steps.append(dict(iteration=it+1,rows=len(M),rho=rho,alpha=alpha,terminal_margin=terminal,shift_margin=shift,max_hold=float(max(z)),max_remainder=float(max(rr)),max_jump=float(max(jj)),input_slack=float(input_slack)))
            if np.all(rr<=r) and np.all(jj<=j):
                success=True;status='NUMERICAL_REMAINDER_CLOSURE' if input_slack>=0 else 'INPUT_LIMIT_FAILED';break
            r=np.maximum(r,1.02*rr+1e-13);j=np.maximum(j,1.02*jj+1e-13)
            status='REMAINDER_ITERATION_NOT_CLOSED'
            print('iteration',it+1,'hold',max(z),'input slack',input_slack,flush=True)
        except (ValueError,np.linalg.LinAlgError) as ex:
            status='REJECTED: '+str(ex);break
    # The finite-step theorem is for the stated additive zonotope. Last candidate
    # can fail nonlinear closure; NEVER name it bank or feed it to STEP.
    out.mkdir(parents=True,exist_ok=True)
    savemat(out/'CANDIDATE_ONLY.mat',{'A':A,'B':B,'F':F,'G':G,'Q':Q,'Ls':Ls,'K':K,'M_candidate':M,'remainder_seed_used':r_used,'jump_seed_used':j_used,'W_used':W_used,'h0':h0_used[:,None],'halfwidths':hs_used,'hold_box_candidate':z,'control_bound_candidate':ct,'tail':tail,'m':m,'J':J[:,None],'g':g,'L':L,'H':H,'massInterval':iv[:,None],'deployable':False})
    info={'status':status,'linearInclusionScreenPassed':linear_checked,'nonlinearRemainderClosureNumerical':success,'deployable':False,'globalRobustCertified':False,'iterations':steps,'configuration':cfg,'limitations':['local coordinate error mapping not certified','continuous time remainder formula inherited from GATE; independent model proof and outward rounding not completed','geometry, ground, angle and sensor admission constraints not yet regenerated','runtime GATE/box theorem and full source/MEX integration not certified','candidate shape is not the original design and must not be substituted for bank']}
    (out/'CANDIDATE_REPORT.json').write_text(json.dumps(info,indent=2,allow_nan=False),encoding='utf-8');return info

