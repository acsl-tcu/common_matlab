"""REV164 structured rope nonlinearity certificate (virtual b_h'' held).
Actual ZOH body-torque interface remains a separate lifting condition.
All analytic bounds use ordinary floating-point arithmetic, not directed rounding."""
from pathlib import Path
import numpy as np
from scipy.linalg import expm
from scipy.optimize import minimize_scalar
H=.025;S=np.diag([1.,1/3,1.,1/5]);Si=np.linalg.inv(S)
ERR=np.array([.002,.004,.002,.0052])
def cont(k,a):
    A=np.array([[0,1,0,0],[-k+a,0,-k,0],[0,0,0,1],[0,0,0,0.]])
    B=np.array([[0,0,0,1.]]).T
    return S@A@Si,S@B
def disc(k,a,t=H):
    A,B=cont(k,a);Z=np.zeros((5,5));Z[:4,:4]=A;Z[:4,4:]=B
    F=expm(t*Z);return F[:4,:4],F[:4,4:]
def support_bound(F,d):
    """For two repeated spatial axes, ||Z||_F<=1, ||delta||<=1.
    Square completion gives a valid upper for any lambda>max eig(F'F)."""
    eig,U=np.linalg.eigh(F.T@F);c=U.T@F.T@d
    lo=eig[-1]+1e-11
    def val(lam):return lam+d@d+np.sum(c*c/(lam-eig))
    opt=minimize_scalar(val,bounds=(lo,max(lo+1,2.)),method='bounded',options={'xatol':1e-13})
    return np.sqrt(val(opt.x))
def correlated_geometry(X,R=1.,N=600):
    """Interval Gram bounds (all continuum boxes, not sample points).
    X is covariance of the scaled chart; R may include intersample inflation."""
    Y=np.linalg.inv(X[np.ix_([0,2],[0,2])])
    assert Y[0,1]>0
    q=np.linspace(0,R*R*X[0,0],N+1);b=np.linspace(0,R*R*X[2,2],N+1)
    Q0,Q1=q[:-1,None],q[1:,None];B0,B1=b[None,:-1],b[None,1:]
    assert q[-1]<1 and b[-1]<1
    Umax=np.minimum(np.sqrt(Q1*B1),(R*R-Y[0,0]*Q0-Y[1,1]*B0)/(2*Y[0,1]))
    valid=Umax>=-np.sqrt(Q1*B1)
    coslo=np.min((np.sqrt((1-Q1)*(1-B1))-Umax)[valid])
    kaplo=np.min(((1-Q1)*np.sqrt(1-B1)-np.where(Umax>=0,np.sqrt(1-Q0)*Umax,np.sqrt(1-Q1)*Umax))[valid])
    def tangent_max(j,scale,q,basis):
        C=np.diag([1.,scale])@X[np.ix_([basis,j],[basis,j])]@np.diag([1.,scale])
        Y=np.linalg.inv(C);dd=np.linspace(0,R*R*C[1,1],N+1)
        Q0,Q1=q[:-1,None],q[1:,None];D0,D1=dd[None,:-1],dd[None,1:]
        Um=np.sqrt(Q1*D1)
        valid=Y[0,0]*Q0+Y[1,1]*D0-2*abs(Y[0,1])*Um<=R*R
        return np.sqrt(np.max((D1/(1-Q1))[valid]))
    dm=tangent_max(1,3,q,0); bm=tangent_max(3,5,b,2)
    return dict(coslo=coslo,kappa=kaplo,dmax=dm,bdotmax=bm,rope=np.arcsin(np.sqrt(q[-1])),body=np.arcsin(np.sqrt(b[-1])))

def certify(X,K,k0,k1,amin,cmax,Rtube=1.025,Nk=101,Ns=31,err=ERR,extra_u_error=0.,H=.025):
    """Proof for nonlinear q_h'' with held virtual b_h'' = K(k)zhat,
    optional additional CONSTANT virtual input error <= extra_u_error.
    k fixed per period, alpha(t) not fixed. alpha ∈ [amin,k*cmax].
    Need physical b_h'' tracking separately. All margins are sufficient."""
    T=np.linalg.cholesky(np.linalg.inv(X)).T;Ti=np.linalg.inv(T)
    geom=correlated_geometry(X,Rtube)
    La=k1*(3*geom['dmax']+geom['bdotmax'])*np.sqrt(2*(1-geom['coslo']))
    # actual derivative identity alpha' = k*(3*qdot+bdot)'(q+b),
    # so the Lipschitz bound applies until first exit from R_tube.
    wmax=max(np.sum(abs(K[i:i+1]@S)*err) for i in (0,1))+extra_u_error
    kp=max(np.linalg.norm(K[i:i+1]@Ti,2) for i in (0,1))
    dk=np.linalg.norm((K[1:]-K[:1])@Ti,2)/(k1-k0)
    dw=np.sum(abs((K[1:]-K[:1])@S)*err)/(k1-k0)
    corners=[(k,a) for k in (k0,k1) for a in (amin,k*cmax)]
    # exp sensitivity + commutator in weighted augmented held-input coords.
    best=None
    for gamma in np.geomspace(.005,.4,100):
        def A5(k,a):
            A,B=cont(k,a);Z=np.zeros((5,5));Z[:4,:4]=T@A@Ti;Z[:4,4:]=T@B/gamma;return Z
        D=A5(k0,1)-A5(k0,0)
        M=max(np.linalg.norm(A5(k,a),2) for k,a in corners)
        Dk=max(np.linalg.norm(A5(k1,a1)-A5(k0,a0),2)/(k1-k0)
               for a0,a1 in [(amin,amin),(k0*cmax,k1*cmax)])
        Ds=(k1*cmax-amin)*np.linalg.norm(D,2)
        co=max(np.linalg.norm(D@A5(k,0)-A5(k,0)@D,2) for k in (k0,k1))
        J0=np.sqrt(1+gamma**2*(kp+wmax)**2);Jk=gamma*(dk+dw)
        ex=np.exp(H*M)
        ik=ex*(H*H*Dk*Dk*J0+2*H*Dk*Jk)*((k1-k0)/(Nk-1))**2/8
        is_=ex*H*H*Ds*Ds*J0/(Ns-1)**2/8
        # derivative of exp(integral A) via commutator:
        # arbitrary alpha range bound, and smaller Lipschitz bound if physical.
        vary=ex*co*J0*min(H*H*(k1*cmax-amin)/4,H**3*La/12)
        rec=(ik+is_+vary,ik,is_,vary,gamma,M,co)
        if best is None or rec[0]<best[0]:best=rec
    # w(k)=sum |K(k)S|err is convex. On each k cell use the linear
    # interpolation of endpoint w's (upper); at mesh vertices identical.
    # k,s bilinear A5 yields affine dependence on each separately.
    maxnorm=0.;nom=0.
    for k in np.linspace(k0,k1,Nk):
        t=(k-k0)/(k1-k0);KK=(1-t)*K[:1]+t*K[1:];w=np.sum(abs(KK@S)*err)+extra_u_error
        for s in np.linspace(0,1,Ns):
            a=(1-s)*amin+s*k*cmax
            A,B=disc(k,a,H);F=T@(A+B@KK)@Ti;d=(T@B*w).ravel()
            maxnorm=max(maxnorm,support_bound(F,d));nom=max(nom,np.linalg.norm(F,2))
    # Intersample chord deviation. z'' = (A² + alpha_dot D)z + A B u.
    # A² affine here (all param changes in second row, zero second col).
    # AB affine too. Therefore corner norms bound the full trapezoid.
    Ar=[T@cont(k,a)[0]@Ti for k,a in corners]
    B=T@cont(k0,0)[1]
    DD=T@(cont(k0,1)[0]-cont(k0,0)[0])@Ti
    dd=max(np.linalg.norm(A@A,2) for A in Ar)*Rtube+max(np.linalg.norm(A@B,2) for A in Ar)*(kp+wmax)+La*np.linalg.norm(DD,2)*Rtube
    Rchord=1+H*H/8*dd
    # If both sample endpoints are within 1, this implies tube membership.
    # First-exit argument: extend alpha constantly after first tube exit;
    # compare to virtual system with extended admissible alpha.
    # For chord inequality bound z'' without assuming tube AFTER exit use
    # a priori Gronwall bound on extended trajectory (see refined bound below).
    M0=max(np.linalg.norm(A,2) for A in Ar)
    # Better self-contained curvature bound using endpoint-chord estimate:
    # For extended trajectory let Ractual=max ||z|| on [0,H].
    # Ractual <= 1 + H²/8 * (L*Ractual + C); solve scalar inequality.
    L=max(np.linalg.norm(A@A,2) for A in Ar)+La*np.linalg.norm(DD,2)
    C=max(np.linalg.norm(A@B,2) for A in Ar)*(kp+wmax)
    chord=(1+H*H*C/8)/(1-H*H*L/8) if 1-H*H*L/8>0 else np.inf
    return dict(geometry=geom,alpha_lower=-geom['dmax']**2,alpha_factor=1-geom['coslo'],alpha_dot=La,
        frozen=maxnorm,nominal=nom,interpolation_k=best[1],interpolation_s=best[2],time_varying=best[3],
        upper=maxnorm+best[0],tube_bound=chord,tube_target=Rtube,max_virtual_u=kp+wmax,
        interval_ok=(-geom['dmax']**2>=amin and 1-geom['coslo']<=cmax),
        physical_vertical_contract=(geom['kappa']>=.9 and geom['dmax']<=.6 and geom['rope']<=np.pi/6 and geom['body']<=np.pi/4))
if __name__=='__main__':
    p=Path(__file__).with_name('angular_structured_candidate_REV164.npz')
    d=np.load(p)
    print(certify(d['X'],d['K'],float(d['k0']),float(d['k1']),float(d['amin']),float(d['cmax'])))
