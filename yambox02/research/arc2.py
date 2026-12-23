from predict import *
from collections import OrderedDict
# No I/O to device. Calibrated world frame with the measured (not configured-home) rest vector.
GR={'right':[6.44369420920119,1.2293049515526047],'left':[6.4997711146715496,1.2365529869535354]}
def ref(s):
 q=q0[s].copy();a,b=GR[s]
 q[6]=(q[6]-a)/(b-a);return q
def tilt_pose(xyz,yaw,d):
 # X between pads, Y along the bread and Z pointing into the worktop.
 return mat(rot(yaw,np.deg2rad(d)),xyz)
def hover(s,h=.145):
 return ik(s,tilt_pose(*([[.407,-.749,.175],.53,30] if s=='right' else [[.369,-.097,h],.15,16])))
def retract(s,q,g):
 # Lift with both shoulder and base unchanged first. Fold the elbow before shoulder changes direction.
 a=np.array(q[:6]);a[2]=2.24;a[3]=-1.46
 a[5]=q[5]*.52
 a[4]=q[4]*.64
 b=a.copy();b[1]=1.48;b[2]=1.78;b[3]=-1.15;b[5]*=.55;b[4]*=.6
 c=ref(s);c[6]=g
 return [np.r_[a,g],np.r_[b,g],c+.025*(np.r_[b,g]-c),c]
def survey(s):
 a=ref(s);b=np.r_[hover(s),a[6]]
 return OrderedDict(zip(('start','depart','above','tuck','retract','near','rest'),[a,a+.025*(b-a),b,*retract(s,b,a[6])]))
def assess(s,w,detail=True,cad=True):
 v=list(w.values());stats=[]
 for nm,(q1,q2) in zip(list(w)[1:],zip(v,v[1:])):
  assert np.all(q1[:6]>angles[:,0]) and np.all(q1[:6]<angles[:,1])
  qs=samples([q1,q2],.008)
  tau=np.stack([gravity(q) for q in qs]);xyzs=np.stack([pose(s,q)[:3,3] for q in qs])
  stats.append((nm,xyzs.min(axis=0),xyzs.max(axis=0),np.max(abs(tau),axis=0)))
  if detail:print(nm,'q',q2[:6].round(3),'tcp',xyzs[-1].round(3),'rangeZ',np.round([xyzs[:,2].min(),xyzs[:,2].max()],3),'max tau2',np.max(abs(tau[:,1])).round(2),flush=True)
 if cad:
  states=samples(v,.014)
  cl=check_path(s,states,q0,True)
  for tag,k in dict(self=.001,other=.18,backstop=.04,table_body=.07,rear_wall=.022).items():
   assert cl[tag][0]>k,(tag,cl[tag])
 return stats
if __name__=='__main__':
 for s in ('right','left'):
  a=survey(s);print(s);assess(s,a,cad=False)
