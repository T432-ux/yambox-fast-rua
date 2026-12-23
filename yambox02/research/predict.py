from survey2 import *
import mujoco
from clearance_dev import *
mm=mujoco.MjModel.from_xml_path(str(p/'dynamic/onboard.xml'))
dd=mujoco.MjData(mm)
factor=np.array([1,1.1,1.1,1.2,1,1])
hw_kp=np.array([80,80,180,50,45,10])
hw_kd=np.array([5,5,5,1.5,1.5,1.5])
def gravity(q):
 dd.qpos[:6]=q[:6]
 dd.qpos[6:]=0
 dd.qvel[:]=0
 mujoco.mj_forward(mm,dd)
 return dd.qfrc_bias[:6].copy()*factor
def labels(n,q):
 return n+' '+' '.join(map(str,np.round(q,3)))+' : '+' '.join(map(str,gravity(q)[1:4].round(2)))
if __name__=='__main__':
 print('check gravity',gravity([.19741,.08717,.05474,-.12493,-.02651,.01469]))
 for s,(x,y,z,yaw) in [('right',(.426,-.744,.043,.93)),('left',(.373,-.099,.032,.14))]:
  print(s)
  for h in [.13,z]:
   for tilt in [0,10,20,30,40,50]:
    g=aim(s,[x,y,h],yaw,tilt)
    try:q=ik(s,g)
    except:continue
    print(labels(f'{h} {tilt}',q))
  for tilt in [30,35,40,48,55]:
   try:q=ik(s,aim(s,[.394,-.47 if s=='right' else -.432,.155],None,tilt))
   except:continue
   print(labels('bowl'+str(tilt),q))
