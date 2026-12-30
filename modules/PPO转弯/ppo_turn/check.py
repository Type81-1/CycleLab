import numpy as np,sys
from geometry import build
for n in sys.argv[1:]:
 d=np.genfromtxt('logs/'+n+'.csv',delimiter=',',names=True).view(np.recarray)
 print(n,'t,s,max,rms,roll,speed,final',np.round([d.t[-1],d.s[-1],max(abs(d.ey)),np.mean(d.ey**2)**.5,max(abs(np.degrees(d.roll))),max(abs(d.v[d.t>3]-4)),d.ey[-1]],5))
 print('s,k,ey,epsi')
 print(np.round(np.array([d.s,d.kappa,d.ey,d.epsi]).T[400::150],4))
