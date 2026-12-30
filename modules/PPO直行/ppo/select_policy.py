from train import bicycle,features
import numpy as np
def test():
    w=np.loadtxt("logs/steer.csv",delimiter=",",skiprows=1)[:,4:]@features(np.eye(6),False).T
    score=np.zeros(len(w))
    worst=np.zeros(len(w))
    for v in (3.,3.5,4.,4.5):
        F=bicycle(v)
        M=F[:6]+w[:,:,None]*F[6]
        rho=abs(np.linalg.eigvals(M)).max(axis=1)
        worst=np.maximum(worst,rho)
        x=np.zeros((len(w),6));x[:,1]=.2
        for i in range(350):
            x=np.clip(np.einsum('ij,ijk->ik',x,M),-20,20)
            score+=(x*x)@np.array([180,2,.2,.0001,10,2])
    score[worst>=1]=np.inf
    ids=np.argsort(score)
    print('stable',sum(worst<1),'best',ids[:5],score[ids[:5]],w[ids[0]],'last',worst[-1])
    np.savetxt("candidates.txt",np.c_[score,worst,w])
    np.savetxt('policy.txt',np.r_[w[ids[0]],np.loadtxt('motor.txt')*[6,.35]])
    np.savetxt('start.txt',np.r_[np.loadtxt('initial.txt')@features(np.eye(6),False).T,np.loadtxt('motor.txt')*[6,.35]])
if __name__=='__main__':test()
