"""Summarize the long test, separating boundary skew and interior gaps."""
import json
from pathlib import Path
import numpy as np

p=Path('docs/evidence/park600')
d=json.loads((p/'metrics.json').read_text())
s=np.load(p/'timestamps.npz')
stats=np.loadtxt(p/'resources.csv',delimiter=',',skiprows=1)
audit={}
for label,i in [('cpu',1),('rss',2),('available',3),('gpu',4),('vram',5)]:
    v=stats[:,i]
    audit[label]=dict(mean=v.mean(),minimum=v.min(),peak=v.max(),p95=np.percentile(v,95))
for a,b in [('infra1','infra2'),('color','depth'),('depth','aligned_depth_to_color'),
            ('gt','gt_imu')]+[(x,x+'_info') for x in ['color','depth','infra1','infra2','aligned_depth_to_color']]:
    l,r=s[a],s[b]
    lo,hi=max(l[0],r[0]),min(l[-1],r[-1])
    misses=np.setxor1d(l,r)
    audit[a+'_'+b]=[int(len(misses)),int(sum((misses>=lo)&(misses<=hi)))]
for name,v in d['topics'].items():
    print(name,v['n'],round(v['sim_hz'],4),round(v['wall_hz'],4),v['gaps'],v['nonpositive'],v['max_ms'])
print(d['wall'],d['sim'],d['rtf'])
print(json.dumps(audit,indent=2))
(p/'audit.json').write_text(json.dumps(audit,indent=2))
assert d['wall']>=600 and d['sim']>=600
