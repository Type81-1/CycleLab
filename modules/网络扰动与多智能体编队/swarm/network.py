import numpy as np
# independent downstream channels. Delays in milliseconds.
profiles=dict(clean=(0,0),loss=(.3,0),jitter=(0,150),mixed=(.3,150),stress=(.45,180))
seeds=[17,41,73]
def trace(tag,seed,wing):
 rng=np.random.default_rng([seed,wing])
 rate,jitter=profiles[tag]
 seq=np.arange(1800);sent=seq*20+1
 drop=rng.random(len(seq))<rate
 lag=300+rng.integers(-jitter,jitter+1,len(seq))
 if tag=='stress':
  for center in (3200,11800,16800,24600):
   a=center+rng.integers(-280,280)
   drop|=(sent>=a)&(sent<a+rng.integers(440,761))
 arrival=np.where(drop,-1,sent+lag)
 latest=np.full(7201,-1)
 good=(arrival>=0)&(arrival<=36000)
 np.maximum.at(latest,(arrival[good]+4)//5,seq[good])
 return np.maximum.accumulate(latest),np.c_[sent,lag,arrival]
