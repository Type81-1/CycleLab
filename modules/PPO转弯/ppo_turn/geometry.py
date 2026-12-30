import numpy as np,sys
from scipy.ndimage import gaussian_filter1d
from scipy.interpolate import CubicSpline
def build(mode):
    u=np.linspace(0,8*np.pi,50001)
    if mode=='circle': z=10*np.sin(u)+10j*(1-np.cos(u))
    elif mode=="right": z=12*np.sin(u)-12j*(1-np.cos(u))
    elif mode=='s': z=36*u/(2*np.pi)+3j*np.sin(u)
    elif mode=='eight': z=20*np.sin(u)+10j*np.sin(2*u)
    else: raise ValueError(mode)
    a=np.r_[0,np.cumsum(abs(np.diff(z)))]
    f=CubicSpline(a,z)
    rot=np.exp(-1j*np.angle(f(0,1)))
    s=np.arange(0,140,.02)
    q=np.maximum(s-12,0)
    p=12+rot*f(q)+np.minimum(s-12,0)
    h=np.unwrap(np.angle(f(q,1)*rot))
    k=np.gradient(h,.02)
    return np.column_stack((p.real,p.imag,h,k)),a[12500]

def inputs(k,ds):
    # Smooth curvature at three lookahead distances. No route labels or time.
    z=gaussian_filter1d(k,.85/ds,axis=0,mode='nearest')
    def ahead(s):
        n=round(s/ds)
        return np.concatenate([z[n:],np.repeat(z[-1:],n,axis=0)])
    near=ahead(.60)
    far=ahead(1.2)
    return np.stack([5*near,12*(far-z),25*(far+z-2*near),50*near**3],axis=-1)

if __name__=='__main__':
    d,length=build(sys.argv[1])
    w=np.loadtxt(sys.argv[3])
    np.savetxt(sys.argv[2],np.column_stack((d,inputs(d[:,3],.02)@w)),fmt='%.12g')
