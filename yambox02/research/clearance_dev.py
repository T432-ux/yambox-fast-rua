"""CAD checks for whole paths. No robot interfaces."""
from ik_dev import *
import fcl
from scipy.spatial import ConvexHull
from functools import lru_cache
from collections import defaultdict
from itertools import combinations
@lru_cache(None)
def cad():
 return mesh_data()
@lru_cache(None)
def raw_fcl(n):
 m=cad()[n]; ob=fcl.BVHModel()
 ob.beginModel(len(m.faces),len(m.vertices))
 ob.addSubModel(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype='int32'))
 ob.endModel()
 return ob
def obj(n,t):
 return fcl.CollisionObject(raw_fcl(n),fcl.Transform(t[:3,:3],t[:3,3]))
@lru_cache(None)
def pts(n):
 m=cad()[n];return np.ascontiguousarray(m.vertices[ConvexHull(m.vertices).vertices])
@lru_cache(None)
def sphere(n):
 a=pts(n);return np.min(a,0),np.max(a,0)
def bounds(n,t):
 lo,hi=sphere(n);w=xyz(t,(lo+hi)/2);d=abs(t[:3,:3])@((hi-lo)*.5)
 return w-d,w+d
def outside(box1,box2):
 a,b=box1;c,d=box2
 return max((a-d).max(),(c-b).max())
neighbors={(j.find('parent').get('link'),j.find('child').get('link')) for j in xml.findall('joint')}
def check_path(s,states,q0,detail=False):
 other='left' if s=='right' else 'right'
 parked=fk(other,q0[other],.093)
 min_clear={};carried=[]
 def keep(k,d,n,idx):
  if k not in min_clear or d<min_clear[k][0]:min_clear[k]=(float(d),n,idx)
 def check_frame(i,q,w):
  active=fk(s,q,w)
  L=active|parked|{'top_camera':mounts['top_camera_joint']}
  dic={n:bounds(n,t) for n,t in L.items() if n in cad()}
  objs={}
  def exact(n):
   if n not in objs:objs[n]=obj(n,L[n])
   return objs[n]
  for a,b in combinations(dic,2):
   if a not in active and b not in active:continue
   if (a,b) in neighbors or (b,a) in neighbors:continue
   near=outside(dic[a],dic[b])
   tag='self' if a in active and b in active else 'other'
   if near>.018:
    keep(tag,near,(a,b),i)
    continue
   dist=fcl.distance(exact(a),exact(b),fcl.DistanceRequest(),fcl.DistanceResult())
   keep(tag,dist,(a,b),i)
   if dist<.0001:raise RuntimeError(('CAD collision',a,b,dist,i))
  for n,t in active.items():
   if n not in cad() or n==s+'_base':continue
   pp=xyz(t,pts(n));x,y,z=pp.T
   # Preserve measured mounting surface tilt. The white worktop sits below the mounts.
   wt=z-(-.020-.044*y)
   support=z-bases[s][2,3]
   hand=('_tip_' in n)
   m=(x>.23)
   if np.any(m):keep('table_pad' if hand else 'table_body',np.min(wt[m]),n,i)
   if np.any(~m):keep('backstop',np.min(support[~m]),n,i)
   # Bounding cylinder includes the rim; the table plane rises away from left_base.
   r=np.hypot(x-.408,y+.440)
   d=np.hypot(np.maximum(0,r-.116),np.maximum(0,z-.102))
   keep('bowl',d.min(),n,i)
   keep('rear_wall',np.min(.556-x),n,i)
   if not hand:
    keep('bread_body',np.min(np.hypot(np.maximum(0,np.hypot(x-goals[s][0][0],y-goals[s][0][1])-.077),np.maximum(0,z-(.068 if s=='right' else .085)))),n,i)
   if np.max(z)>.71:raise ValueError('above workspace')
 for i,a in enumerate(states):check_frame(i,a[:6],a[6]*.0939)
 if detail: print({k:(round(v[0]*1000,1),v[1],v[2]) for k,v in min_clear.items()})
 return min_clear
def path(s,xi,yi,height,yaw,apron=.135,release=None,tilt=34):
 if release is None:release=[.391,-.462 if s=='right' else -.41,.162]
 q0=joints()
 q=q0[s][:6]
 above=ik(s,aim(s,[xi,yi,apron],yaw))
 mid=ik(s,aim(s,[xi,yi,.084 if s=='right' else .103],yaw),above)
 grab=ik(s,aim(s,[xi,yi,height],yaw),mid)
 reach=ik(s,aim(s,release,None,tilt))
 tr=np.array([.39,-.62 if s=='right' else -.256,.175])
 transition=ik(s,aim(s,tr,None,19))
 return [np.r_[q,.98],np.r_[above,.98],np.r_[mid,.98],np.r_[grab,.98],np.r_[grab,.48],np.r_[mid,.48],np.r_[above,.48],np.r_[transition,.48],np.r_[reach,.48],np.r_[reach,.98],np.r_[transition,.98],np.r_[above,.98],np.r_[q,.98]]
def samples(waypoints,res):
 seq=[]
 for a,b in zip(waypoints,waypoints[1:]):
  n=max(1,int(np.ceil(np.max(abs(a-b))/res)))
  seq.extend(np.linspace(a,b,n+1)[:-1])
 seq.append(waypoints[-1]);return np.array(seq)
if __name__=='__main__':
 for s in ('right','left'):
  print(s,flush=True)
  x,y,h,a=(.43,-.782,.03,.32) if s=='right' else (.395,-.123,.015,.22)
  r=path(s,x,y,h,a); print(np.stack(r)[:9].round(3),flush=True)
  for j in range(3):
   w=[r[:2],r[1:7],r[6:12]][j]
   states=samples(w,.046)
   print(j,len(states),flush=True)
   check_path(s,states,joints(),True)
