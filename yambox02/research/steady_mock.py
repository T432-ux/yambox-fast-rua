"""Workstation-only closed loop tests, no device driver import, no network or device files."""
from pathlib import Path
import time,json,math,tempfile,sys
import numpy as np
from types import SimpleNamespace as NS
here=Path(__file__).resolve().parent
exec((here/'fast_control.py').read_text())
exec((here/'trajectory_session.py').read_text())
exec((here/'steady_pick.py').read_text())
def need(c,r):
 if not c:raise RuntimeError(r)
def station_profile(s):return np.ones(7),np.ones(7)
def mono():return stamps[0]
def wait(sec):stamps[0]+=max(sec,1e-9)+.00001
time=NS(sleep=wait,time=mono)
class WatchMock:
 def check(self):pass
 @property
 def latest(self):return (int(mono()*15),b'fixture')
class CameraMock:
 def __init__(self,*args):self.align=np.array([[x,y,.147] for x in (-.052,.052) for y in (-.0085,.0085)])
 def plane(self,*args):
  phase=worker.phase
  if stop==phase:raise ValueError('unsupported plane')
  if worker.side=='left':
   h={'look':.139,'preclose':.099,'grip':.055,'proof':.077,'closing':.055}[phase]
   top=.097 if phase=='proof' and stop!='slip' else .075
   return dict(height=top,count=1440,edges=[58,96],pads=([-.018,.018] if stop=='mismatch' else [-.046*worker.q[6],.046*worker.q[6]]) if phase=='closing' else [-.031,.031],spread=[-.032,.032],low=h-.007,tcp=h,at=545,correction=.0002,residual=.001,cos=.999)
  if phase=='closing':
   return dict(height=.041,count=1850,pads=[-.024,.023] if stop=='mismatch' else [-.046*worker.q[6],.046*worker.q[6]],low=.013,tcp=.021,at=680,correction=.0002,residual=.001,cos=.999)
  if phase=='proof':
   return dict(height=.041 if stop=='slip' else .062,count=2100,pads=[-.02,.023],low=.034,tcp=.043,at=545,correction=.0002,residual=.001,cos=.999)
  return dict(height=.04,count=1180,spread=[-.034,.027],pads=[-.029,.03],low={'look':.078,'preclose':.036,'grip':.013}[phase],tcp={'look':.085,'grip':.021,'preclose':.047}[phase],at=730,correction=.0001,residual=.001,cos=.999)
 def between(self,*args):return (265,.139) if worker.phase!=stop and worker.cmd[-1]<.92 else (22,.14)
Wrist=CameraMock
def event(k,**kw):events.append((k,kw))
class Publisher:
 def __init__(self,robots):self.r=list(robots.values())[0]
 def command(self,q,*args):
  self.r.target=list(q.values())[0].copy()
 def clear(self,*args):pass
def single_publisher(s):return Publisher
def energize(*args):
 return NS(motor_chain=NS(motor_offset=np.zeros(7),state=[]),use_gravity_comp=True,gravity_comp_factor=[1.,1.1,1.1,1.2,1.,1.,1.],update_kp_kd=lambda *v:None,_gripper_force_limiter=NS(_is_clogged=False),target=worker.ref.copy(),pos=worker.ref.copy())
def disable(r):event('disabled',acknowledged=7)
def feedback(r):
 q=r.target.copy()
 if worker.phase in ['preclose','grip','closing','opening','proof','clear','high','drop']:
  q[:6]+=np.array([-.004,-.018,-.001,-.006,-.001,.012])
 eg=r.pos[6]-q[6];q[6]=r.pos[6]-np.sign(eg)*max(0.,abs(eg)-.0016)*.65
 if stop in ('soft','slip','mismatch','relax'):
  if worker.phase=='closing' and r.target[6]<.62:
   q[6]=r.target[6]+.00220
   if stop=='relax' and 'sustained_resistance' in dict(events):
    first=dict(events)['sustained_resistance']['opening']-.00220
    q[6]=min(q[6],first+.00108)
 elif stop!='empty':q[6]=max(.63,q[6])
 e=np.zeros(7);e[6]=(q[6]-r.target[6])*104.
 r.pos=q.copy()
 return q,np.zeros(7),e,30,.001
orig=Assisted.inspect
def inspect(self,*a,**kw):
 self.r.motor_chain.state=[NS(id=i+1,error_code='0x1') for i in range(7)]
 orig(self,*a,**kw)
Assisted.inspect=inspect
def fault(self):raise RuntimeError('unexpected stop in mock')
Assisted.protect=fault
for stop in sys.argv[2:] or ['look','preclose','grip','empty','clear','high','success']:
 events=[];stamps=[0.]
 with tempfile.TemporaryDirectory() as path:
  plan=json.loads((here/(sys.argv[1]+'.json')).read_text())
  worker=Assisted(plan,Path(path),WatchMock(),np.array(plan['reference']),np.array(plan['station_limits']))
  worker.run()
  ev=dict(events)
  if stop=='relax':assert ev['settled_resistance']['stable'] and ev['settled_resistance']['opening']<ev['sustained_resistance']['opening']
  if stop=='soft':assert 'sustained_resistance' in ev and ev['contact']['soft_stop'] and abs(ev['contact']['requested']-.515)>.001
  if stop=='mismatch':assert ev['contact']['soft_stop'] and not ev['contact']['accepted']
  assert ev['transfer']['with_evidence']==(stop in ('success','soft','relax')) and ev['disabled']['acknowledged']==7 and worker.safe_parked() and ev['start']
  print(stop,worker.n,round(mono(),2),'s',events[-1][0],flush=True)
