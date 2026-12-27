import ctypes as c, numpy as np, time, subprocess, pathlib, tempfile
from scipy.spatial import cKDTree
root=pathlib.Path(__file__).resolve().parent
with tempfile.TemporaryDirectory() as tmp:
 so=pathlib.Path(tmp)/'bench.so'; subprocess.run(['g++','-O3','-std=c++17','-shared','-fPIC',str(root/'benchmark_bridge.cpp'),'-o',str(so)],check=True)
 lib=c.CDLL(str(so)); ptr=c.c_void_p; lib.create.argtypes=[ptr,ptr,c.c_size_t];lib.create.restype=ptr;lib.query.argtypes=[ptr,ptr,c.c_double,ptr];lib.query.restype=c.c_size_t;lib.destroy.argtypes=[ptr]
 rng=np.random.default_rng(42)
 print('N,NumPy median ms,KDTree median ms,C++ BVH median ms,C++ p99 ms,C++ build ms')
 for n in [100,1000,10000,100000,1000000]:
  C=rng.uniform(0,1000,(n,3));r=rng.uniform(.1,2.1,n);P=rng.uniform(0,1000,(100,3));P[:20]=C[:20];out=np.empty(n,dtype=np.uintp);t=time.perf_counter();h=lib.create(C.ctypes.data,r.ctypes.data,n);build=(time.perf_counter()-t)*1000;tree=cKDTree(C);rmax=r.max();a=[];b=[];d=[]
  for p in P:
   t=time.perf_counter_ns();q=np.flatnonzero(np.sum((C-p)**2,axis=1)<=(8+r)**2);a.append(time.perf_counter_ns()-t)
   t=time.perf_counter_ns();k=np.asarray(tree.query_ball_point(p,8+rmax),dtype=int);k=np.sort(k[np.sum((C[k]-p)**2,axis=1)<=(8+r[k])**2]);b.append(time.perf_counter_ns()-t)
   t=time.perf_counter_ns();m=lib.query(h,p.ctypes.data,8,out.ctypes.data);d.append(time.perf_counter_ns()-t);assert np.array_equal(q,k) and np.array_equal(q,out[:m])
  lib.destroy(h);print(f'{n},{np.median(a)/1e6:.6f},{np.median(b)/1e6:.6f},{np.median(d)/1e6:.6f},{np.percentile(d,99)/1e6:.6f},{build:.3f}')
