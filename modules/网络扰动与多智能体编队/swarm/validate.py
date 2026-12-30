"""Compare deterministic actions using a disjoint simulated speed-change test."""
from pathlib import Path
exec(Path('swarm/train.py').read_text().split('best=evaluate()')[0])
checkpoint=T.load(root/'best.pt',map_location='cpu',weights_only=True)
rows=[]
for seed in [91813,91814,91815]:
 with T.no_grad():
  actor.weight.zero_()
  baseline=rollout(seed,192,std=0)[1]
  actor.load_state_dict(checkpoint['actor'])
  assert np.allclose(actor.weight.detach().numpy(),np.loadtxt(root/'actor.txt'))
  test=rollout(seed,192,std=0)[1]
  rows.append([seed,baseline,test])
np.savetxt(root/'report'/'简化模型独立测试.csv',rows,delimiter=',',header='seed,baseline_cm,MAPPO_cm',comments='')
print(checkpoint['iteration'],rows)
