"""Planning and independent checks only. No robot libraries or interfaces."""
from arc2 import *
import dryplant
from scipy.optimize import brentq
def align(s,pos,yaw,tilt):
 return tilt_pose(pos,yaw,tilt)@mat(R.from_euler('y',.085 if s=='right' else .0).as_matrix())
def disabled(log):
 a={}
 for line in (p/log).read_text().splitlines():
  if line.startswith('YAM '):
   v=json.loads(line[4:])
   if v['phase']=='rest' and 'side' in v:a[v['side']]=v
 assert set(a)==set(GR)
 return a
def actual(s,data):
 a=np.array(data[s]['pos'])
 a[6]=(a[6]-GR[s][0])/(GR[s][1]-GR[s][0]);return a
def lift(s,pos,yaw,q2):
 def sol(t):return ik(s,align(s,pos,yaw,t))
 t=brentq(lambda t:sol(t)[1]-q2,14,35)
 q=sol(t);q[1]=q2
 return q
def returnway(s,q,home):
 a=np.array(q[:6]);a[2]=2.264;a[3]=-1.564
 a[5]=q[5]*.65;a[4]=q[4]*.72
 b=a.copy();b[1]=1.53;b[2]=2.12;b[3]=-1.388;b[5]*=.55;b[4]*=.6
 b[0]=a[0]*.7
 return [a,b,home[:6]+.025*(b-home[:6]),home[:6]]
def trace(s,ss,air=False):
 ow=OrderedDict()
 start=actual(s,ss)
 end=ref(s)
 assert max(abs(start-end))<.025
 def put(k,a):
  ow[k]=np.r_[a[:6],start[6]]
  return a[:6]
 if s=='right':
  x,y,ya,t=.421,-.761,.72,36.
  out=[.384,-.487,.201]
  reach=ik(s,aim(s,out,None,53.7))
  grab=ik(s,align(s,[x,y,.0462],ya,t))
  above=ik(s,align(s,[x,y,.11],ya,t))
  first=np.r_[hover(s),start[6]]
 else:
  x,y,ya,t=.381,-.090,.126,22.5
  reach=ik(s,aim(s,[.376,-.420,.229],None,65.5))
  grab=ik(s,tilt_pose([x,y,.0605],ya,t))
  above=ik(s,tilt_pose([x,y,.142],ya,t))
  first=np.r_[ik(s,tilt_pose([.358,-.096,.199],ya,27)),start[6]]
 put('start',start)
 put('depart',start+.025*(first-start))
 put('above',first);put('look',above)
 if air not in ('look',True):
  put('preclose',ik(s,align(s,[x,y,.105],ya,t)))
  clear=lift(s,[x,y,.121],ya,grab[1])
  if air!='preclose':
   put('grip',grab)
   put('proof',grab+.457*(clear-grab))
  put('clear',clear)
 high=put('high',lift(s,[x,y,.216],ya,grab[1]))
 put('drop',reach)
 for k,a in zip(['tuck','retract','near','rest'],returnway(s,reach,end)):put(k,a)
 return ow
def profile4(s,way):
 dryplant.S=s
 names=[];out=[];last=None
 for k,b in way.items():
  if last is not None:
   arr=dryplant.samples_path(last,b,.036 if k=="retract" else .06 if k in ['depart','rest'] else .235)
   n=len(arr)-1
   points=np.array([pose(s,x)[:3,3] for x in arr])
   vel=np.max(np.linalg.norm(np.diff(points,axis=0),axis=1))/.01
   limit={'look':.032,'preclose':.016,'grip':.010,'proof':.010,'clear':.018,'high':.033,'drop':.042}.get(k,.061)
   if vel>limit:
    count=int(np.ceil(n*vel/limit))
    u=np.linspace(0,1,count+1);a=np.minimum(u,1-u)
    f=np.where(a<.1,(a-.1/np.pi*np.sin(np.pi*a/.1))/(2*.9),(a-.05)/.9)
    arr=last+(b-last)*np.where(u<.5,f,1-f)[:,None]
   names.extend([k]*len(arr));out.append(arr)
  last=b
 return np.asarray(names),np.vstack(out)
def describe(s,way,cadcheck=True):
 labels,targets=profile4(s,way)
 for k,q in list(way.items())[1:]:
  z=targets[labels==k]
  tc=np.array([pose(s,a)[:3,3] for a in z[::5]])
  g=np.array([gravity(a) for a in z[::5]])
  print(k,len(z)-1,q[:6].round(3),'xyz',pose(s,q)[:3,3].round(3),'z_min', round(tc[:,2].min(),3),'vmax',round(np.max(np.linalg.norm(np.diff(tc,axis=0),axis=1))/.05,3),'G2',round(g[:,1].min(),2),flush=True)
 if cadcheck:assess(s,way,detail=False,cad=True)
 return labels,targets
if __name__=='__main__':
 s='right'
 ss=disabled('survey-1797843179.log')
 for v in (True,False):
  w=trace(s,ss,v)
  describe(s,w)
