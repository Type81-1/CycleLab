import numpy as np,sys
from scipy.linalg import solve_continuous_are
# States: roll, roll rate, steering angle and rate, heading, lateral offset.
# Small angle model: h*roll_dd = g*roll + (v^2*delta+b*v*delta_dot)/L
def gain(v):
    h,b,L,J=.64,.535,1.,.05
    A=np.zeros((6,6))
    A[0,1]=A[2,3]=1.
    A[1]=[9.81/h,0,v*v/(h*L),b*v/(h*L),0,0]
    A[3,2:4]=[-85/J,-5/J]
    A[4,2]=v/L
    A[5,2]=b*v/L
    A[5,4]=v
    B=np.zeros((6,1)); B[3]=85/J
    Q=np.diag([32,1,.12,.0001,1,.18])
    R=np.array([[1.]])
    P=solve_continuous_are(A,B,Q,R)
    return (B.T@P).ravel()
if __name__=='__main__':
    print(*sys.argv[1:])
    for v in np.arange(1.,6.1,.1): print(v,*gain(v))
