import numpy as np
import sys
def read(name):
    return np.genfromtxt('logs/'+name+'.csv',names=True,delimiter=',').view(np.recarray)
def metrics(d):
    r=abs(np.degrees(d.roll))
    def settle(mask):
        if mask[-1]:return np.nan
        return d.t[np.where(mask)[0][-1]+1] if mask.any() else 0
    return [d.t[-1],d.x[-1],np.mean(d.v[-500:]),max(d.v),settle(abs(d.v-4)>.08),max(r),max(abs(d.y)),d.y[-1],max(0,settle(r>.2)-5.15) if r[-1]<.2 else np.nan, np.mean(d.y[d.t>=5]**2)**.5]
if __name__=='__main__':
    for name in sys.argv[1:]: print(name,np.round(metrics(read(name)),5))
