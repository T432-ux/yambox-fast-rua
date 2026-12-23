from dryplant import *
import sys,hashlib
def batch(s,name):
 w=survey(s)
 seq,commands=profile(s,w)
 frames=[]
 for n in list(w)[1:]:
  z=commands[seq==n]
  k=np.where((np.abs(z[:,:6]-z[-1,:6])>1e-11).any(axis=1))[0][-1]+1
  # Reconstruct fixed cosine ramps on the station and verify their endpoints.
  frames.append(dict(label=n,to=w[n].tolist(),steps=int(k)))
  qq=z[:k+1,:6];u=np.linspace(0,1,k+1);x=np.minimum(u,1-u);r=.1
  e=np.where(x<r,(x-r/np.pi*np.sin(np.pi*x/r))/(2*(1-r)),(x-r/2)/(1-r))
  rr=qq[0]+np.where(u<.5,e,1-e)[:,None]*(qq[-1]-qq[0])
  assert np.max(abs(rr-qq))<1e-8
 assert np.max(abs(np.diff(commands[:,:6],axis=0)))<.0025
 assert np.max(abs(np.diff(commands[:,:6],n=2,axis=0)))<.00006
 return dict(name=s+'-'+name,side=s,kind='survey',speed=.235,apron=w['above'][:6].tolist(),approved=np.round(w['above'][:6],7).tolist(),reference=ref(s).tolist(),reference_raw=start[s]['xout'],station_limits=GR[s],way=frames,station_states={k:v['pos'] for k,v in start.items()},used_session='1797842130')
if __name__=='__main__':
 b=batch(*sys.argv[1:3])
 s=b['side']
 b['base_pose']=bases[s].tolist()
 b['joint_transforms']=[(mounts[k].tolist(),axes[k].tolist()) for k in [s+'_joint'+str(i) for i in range(1,7)]]
 b['tip_offset']=tcp[:3,3].tolist()
 print([(z['label'],z['steps']) for z in b['way']])
 (p/(b['name']+'.json')).write_text(json.dumps(b,allow_nan=False))
