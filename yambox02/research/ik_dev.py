from geometry_dev import *
from scipy.optimize import least_squares
from scipy.interpolate import PchipInterpolator
def rot(heading=0, tilt=0, twist=0):
 # Tool Z along approach, X across gripper pads. Tilt away from vertical in heading direction.
 return R.from_euler('ZYYZ',[heading,0,np.pi/2-tilt,twist]).as_matrix() if False else (R.from_euler('Z',heading).as_matrix()@R.from_euler('Y',np.pi/2-tilt).as_matrix()@np.array([[0,0,1],[-1,0,0],[0,-1,0]])@R.from_euler('Z',twist).as_matrix())
def grippose(s,q):
 t=bases[s]
 for i in range(1,7):
  k=s+'_joint'+str(i)
  t=t@mounts[k]@mat(R.from_rotvec(axes[k]*q[i-1]).as_matrix())
 return t
def pose(s,q):
 g=grippose(s,q)
 return mat(g[:3,:3],xyz(g,tcp[:3,3]))
def err(t,g):
 return np.r_[g[:3,3]-t[:3,3],R.from_matrix(g[:3,:3].T@t[:3,:3]).as_rotvec()]
def solve(s,g,q):
 def score(v):return err(g,pose(s,v))*[1,1,1,.15,.15,.15]
 r=least_squares(score,np.clip(q,angles[:,0]+1e-4,angles[:,1]-1e-4),bounds=(angles[:,0]+1e-4,angles[:,1]-1e-4),ftol=1e-10,gtol=1e-10,xtol=1e-10,max_nfev=80)
 e=err(g,pose(s,r.x))
 return r.x,norm(e[:3]),np.degrees(norm(e[3:]))
def aim(s,pt,yaw=None,tilt=0):
 xy=(np.array(pt)-bases[s][:3,3])[:2]
 bearing=np.arctan2(xy[1],xy[0])
 r=rot(bearing,np.deg2rad(tilt),(yaw-bearing) if yaw!=None else 0)
 return mat(r,pt)
def ik(s,g,seed=None):
 if seed is None:seed=np.array([0.25*sign(s)*-1,1.9,1.45,-1.,0,0])
 q,pos,ang=solve(s,g,seed)
 if pos>1e-4 or ang>.05:raise ValueError((s,g[:3,3],q,pos,ang))
 return q
goals={'right':([.421,-.778,.034],.4),'left':([.395,-.125,.018],.13)}
if __name__=='__main__':
 for s in ('right','left'):
  pt,yaw=goals[s]
  for gtype,goal in [('grasp',pt),('above',[*pt[:2],.15]),('bowl',[.396,-.445,.17]),('bowllow',[.393,-.445,.134])]:
   for tilt in (0,15,28,37,45,55):
    g=aim(s,goal,yaw if gtype in ('grasp','above') else None,tilt)
    q,pos,ang=solve(s,g,[.3*sign(s)*-1,2,1.65,-.9,0,0])
    print(s,gtype,tilt, q.round(3),round(pos*1e3,2),round(ang,2))
    if pos<1e-4 and ang<.05:break
