"""No robot, no SSH. Exercise state transitions, pinches, misses and exit branches."""
import json,math
from pathlib import Path
import numpy as np
from types import SimpleNamespace as NS
from wrist_evidence import Wrist
t=[0.]
def mono():return t[0]
def sleep(dt):t[0]+=dt
time=NS(sleep=sleep)
events=[]
def event(k,**kw):events.append({'k':k,**kw})
def need(condition,reason):
 if not condition:raise RuntimeError(reason)
class LocalRun:pass
def purge():
 global events
 events=[];t[0]=0
base=Path(__file__).resolve().parent
exec((base/'trajectory_session.py').read_text())
exec((base/'one_object.py').read_text())
class Fake(Assisted):
 def __init__(self,side,scenario,lim=.64,friction=.14):
  self.plan=json.loads((base/(side+'-bread6.json')).read_text())
  self.side=side
  self.wrist=NS(align=np.array([[x,y,.147] for x in (-.052,.052) for y in (-.0085,.0085)]))
  self.cmd=self.ref=np.array(self.plan['reference'])
  self.home=np.array(self.plan['original'][side]);self.q=self.cmd.copy()
  self.e=np.zeros(7);self.v=np.zeros(7);self.phase='start'
  self.r=NS(_gripper_force_limiter=NS(_is_clogged=False));self.pub=NS(command=lambda *a:None,clear=lambda *a:None)
  self.jaws=None;self.steps={z['label']:z for z in self.plan['way']}
  self.kin=frame_axes(self.plan['joint_transforms']);self.base_tf=np.array(self.plan['base_pose'])
  self.tip=np.array(self.plan['tip_offset'])
  a,b,c=self.plan['plane'];u=np.array([-a,-b,1.]);self.table_normal=u/np.linalg.norm(u);self.table_offset=-c*self.table_normal[2]
  self.scenario=scenario;self.lim=lim;self.friction=friction;self.worst=0;self.maxg=0
 def inspect(self):
  e=self.q[6]-self.cmd[6]
  self.q[:6]=self.cmd[:6]
  f=self.friction/104.
  self.q[6]-=np.sign(e)*max(0.,abs(e)-f)*.65
  if self.scenario!='empty':self.q[6]=max(self.lim,self.q[6])
  self.e[6]=(self.q[6]-self.cmd[6])*104.
  self.worst=max(self.worst,abs(self.e[6]))
  need(self.worst<.56,'force')
 def rest(self,sec,**kw):
  for j in range(int(sec*100)):time.sleep(.01);self.inspect()
 def report(self,label):return None
 def measure(self,tag):
  if tag==self.scenario:return None
  return dict(height=.04,count=1200,spread=[-.034,.027],pads=[-.029,.030],low={'look':.072,'grip':.013,'preclose':.036}[tag],tcp={'look':.08,'grip':.021,'preclose':.044}[tag],at=730,correction=.0002)
 def presence(self,tag):
  if tag=='after_release':return False
  return self.scenario!=tag
 def segment(self,z):
  self.phase=z['label'];start=self.cmd.copy()
  if self.phase=='drop':self.maxg=self.cmd[6]
  x=np.array(z['to']);x[-1]=self.cmd[-1]
  for f in np.linspace(0,1,z['steps']+1):
   u=start+(x-start)*ramp(f)
   self.send(u)
  self.rest(.5)
def check(name,friction=.14,lim=.64):
 purge()
 m=Fake('right',name,lim,friction)
 m.pickup()
 need(m.safe_parked() and m.q[6]>.965,'park')
 print(name,friction,lim,'peak',round(m.worst,3),'transfer',round(m.maxg,3),'time',round(mono(),1),events)
if __name__=='__main__':
 for k in ['look','preclose','grip','empty','lifted','before_transfer','normal']:check(k)
 for f in [.21,.27,.3]:check('normal',f,.59)
