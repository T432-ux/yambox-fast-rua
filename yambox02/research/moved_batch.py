from moved_pick import *
import hashlib,sys
def prepare(s,tag,log,previous,air):
 ss=disabled(log)
 frozen={}
 for side in GR:
  init=actual(side,ss)
  frame=pose(side,init)
  assert np.max(abs(init[:6]-ref(side)[:6]))<.025
  assert norm(frame[:3,3]-pose(side,ref(side))[:3,3])<.009
  if previous[side]:
   f=p/'task'/(previous[side]+'.log')
   rows=[json.loads(t[4:]) for t in f.read_text().splitlines() if t.startswith('YAM ')]
   assert rows[-1]['phase']=='parked_disabled' and rows[-2]['phase']=='disabled' and rows[-2]['acknowledged']==7
   assert max(abs(np.array(rows[-1]['status'])-ss[side]['pos']))<.003
   assert max(abs(np.array(rows[-1]['xout'])-ss[side]['xout']))<.006
   frozen[side]=dict(log=f.name,sha=hashlib.sha256(f.read_bytes()).hexdigest())
  else:assert np.max(abs(init-ref(side)))<.004
 way=trace(s,ss,air)
 labels,c=profile4(s,way)
 assert np.max(abs(np.diff(c[:,:6],axis=0)))<.0025 and np.max(abs(np.diff(c[:,:6],n=2,axis=0)))<.00006
 assert max(abs(c[-1,:6]-ref(s)[:6]))<1e-9
 assert max(abs(c[0,:6]-actual(s,ss)[:6]))<1e-9
 assert all(np.all((c[:,i]>b[0]+1e-4)&(c[:,i]<b[1]-1e-4)) for i,b in enumerate(angles))
 path=[dict(label=k,to=way[k].tolist(),steps=int(np.sum(labels==k))-1) for k in list(way)[1:]]
 plan=dict(name=s+'-'+tag,side=s,kind='survey' if air else 'pickup',speed=.235,apron=way['above'][:6].tolist(),approved=np.round(way['above'][:6],7).tolist(),reference=actual(s,ss).tolist(),reference_raw=ss[s]['xout'],station_limits=GR[s],way=path,station_states={k:v['pos'] for k,v in ss.items()},used_session='1797842130',history=frozen,original={k:ref(k).tolist() for k in GR},original_raw={k:v['pos'] for k,v in start.items()},route='via_bowl')
 plan['base_pose']=bases[s].tolist()
 plan['joint_transforms']=[(mounts[k].tolist(),axes[k].tolist()) for k in [s+'_joint'+str(i) for i in range(1,7)]]
 plan['tip_offset']=tcp[:3,3].tolist()
 plan['wrist']=mounts[s+'_camera_joint'].tolist()
 plan['all_limits']=GR
 plan['plane']=[.01067,-.00864,.00565]
 plan['alternates']={}
 for origin,target in ([] if air else [('look','high'),('preclose','clear')]):
  w2=trace(s,ss,origin)
  labels2,a2=profile4(s,w2)
  assert np.max(abs(np.diff(a2[:,:6],axis=0)))<.0025 and np.max(abs(np.diff(a2[:,:6],n=2,axis=0)))<.00006
  assert all(np.max(abs(q-way[k]))<1e-8 for k,q in w2.items())
  plan['alternates'][origin]=dict(label=target,to=w2[target].tolist(),steps=int(np.sum(labels2==target))-1)
 print([(z['label'],z['steps']) for z in plan['way']])
 (p/(plan['name']+'.json')).write_text(json.dumps(plan,allow_nan=False))
 return plan
if __name__=='__main__':
 prepare('left',sys.argv[1],'survey-1797845399.log',{'right':'right-bread9','left':'left-reach1'},False)
