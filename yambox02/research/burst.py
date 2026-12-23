from yambox02.observe import *
from yambox02.fast_rua import Observations
d=HERE/'local'/'bread'
d.mkdir(mode=0o700,exist_ok=True)
ident=check(current())["calibration_id"]
batch=d/str(time.time_ns())
batch.mkdir(mode=0o700)
last=None
for attempt in range(24):
 m,_=unpack(fetch()); cl=list(m["cameras"].values())
 if all(c.get("clock")=="global_time" for c in cl) and np.ptp([c["rgb_ms"] for c in cl])<40 and min(c["rgb_n"] for c in cl)>40:break
 time.sleep(.12)
else:raise ValueError("no stable stream")
for i in range(16):
 packet,n=fresh(18749,last)
 m,obs=decode(packet,ident)
 if m['source']!="rgbd" or len(obs)!=3 or not all(a.info['valid'] for a in obs.values()): raise ValueError("missing or preview")
 if any(abs(a.info['rgb_ms']-a.info['depth_ms'])>5 for a in obs.values()):raise ValueError("unpaired")
 if any(a.info['clock']!='global_time' for a in obs.values()) or np.ptp([a.info['rgb_ms'] for a in obs.values()])>50: raise ValueError("unsuitable timing")
 (batch/f'{i:02d}.rgbd').write_bytes(packet)
 last=packet
 time.sleep(.08)
print(batch)
o=Observations(last)
for name in ['head','right_wrist','left_wrist']:
 cv2.imwrite(str(batch/(name+'.png')),cv2.cvtColor(o.image(name),cv2.COLOR_RGB2BGR))
