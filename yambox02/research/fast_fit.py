"""Offline binding of a single Fast-RUA object and receptacle click to measured geometry."""
from moved_pick import *
import route9,hashlib,sys
from yambox02.decision import parse_proposal,INSTRUCTION,SYSTEM,asdict,POLICIES
from yambox02.bridge import unpack
trial=p/'fast-trial'
run=Path((trial/'session').read_text().strip())
first='survey-1797846475.log'
initial=disabled(first)
homes={s:actual(s,initial) for s in GR}
hc=mounts["top_camera_joint"]
DT={'right':(.024,[.01644,-.07204,-.03267]),'left':(.044,[.01428,-.02072,.0022])}
def hashbytes(data):return hashlib.sha256(data).hexdigest()
def check_reply(key,packet):
 path=run/(key+'.json')
 data=json.loads(path.read_bytes())
 a=parse_proposal(data['calls'])
 assert json.loads(json.dumps(asdict(a)))==data['proposal']
 assert data['model']==POLICIES['rl'][0] and data['task']==INSTRUCTION and data['system']==SYSTEM
 assert a.action=='pickup_plan' and data['packet_sha256']==hashbytes(packet)
 assert a.restore and not data['motion_sent']
 return a,hashbytes(path.read_bytes())
def rect(img):
 r,g,b=img.astype('f4').transpose(2,0,1)
 m=((r>56)&(r>b*1.54)&(g>b*1.07)).astype('uint8')
 m[:237]=0;m[348:]=0;m[:,:110]=0;m[:,540:]=0
 n,lab,stat,cen=cv2.connectedComponentsWithStats(m,connectivity=4)
 return lab,stat,cen
def fit_object(camera,s,pixel):
 img=camera.image()
 lab,stat,cen=rect(img)
 i=lab[pixel[1],pixel[0]]
 assert i>0 and norm(cen[i]-pixel)<14 and 720<stat[i,4]<1450,('pick',pixel,stat[i])
 assert (s=='right' and cen[i,0]>384 or s=='left' and cen[i,0]<267) and 257<cen[i,1]<325
 yy,xx=np.where(lab==i)
 K=np.array(camera.camera("head")["K"])
 h,c=DT[s]
 n=np.r_[-np.array(c[:2]),1.]
 rays=np.c_[xx,yy,np.ones(len(yy))]@np.linalg.inv(K).T@hc[:3,:3].T
 pts=hc[:3,3]+rays*((c[2]+h-hc[:3,3]@n)/(rays@n))[:,None]
 mean=pts[:,:2].mean(0)
 eig,U=np.linalg.eigh(np.cov(pts[:,:2].T))
 axis=U[:,1]
 ang=np.arctan2(axis[1],axis[0]);ang=(ang+np.pi/2)%np.pi-np.pi/2
 ratio=eig[1]/eig[0]
 assert ratio>1.025 and (s=='left' or ratio>1.7),('bad axis',ratio)
 return mean,ang,cen[i],ratio
def origin(s):
 # Transform the confirmed local contact offset with the observation, never reuse a world pose.
 path,uv,pick,angle=({'right':('bread/1797842130597940346',[442,289],[.421,-.761],.72),
                  'left':('bread/1797845398797393529',[222,296],[.386,-.188],-.042)})[s]
 c=Observations((p/path/'00.rgbd').read_bytes())
 xy,yaw,_,_=fit_object(c,s,uv)
 return xy,yaw,np.array(pick),angle
def fitted(s,packet,reply):
 camera=Observations(packet)
 xy,yaw,uv,ratio=fit_object(camera,s,reply.object_xy)
 refpt,refrot,pick,angle=origin(s)
 phi=(yaw-refrot+np.pi/2)%np.pi-np.pi/2
 pt=xy+R.from_euler('z',phi).as_matrix()[:2,:2]@(pick-refpt)
 return np.r_[pt,angle+phi],uv,ratio
def bowl(frame,dest):
 d=np.array(dest)
 assert 295<d[0]<373 and 259<d[1]<330
 grey=cv2.cvtColor(frame.image(),cv2.COLOR_RGB2GRAY)
 entries=[]
 for t in [12,15,18,21]:
  circles=cv2.HoughCircles(cv2.GaussianBlur(grey[236:350,268:400],(5,5),1),cv2.HOUGH_GRADIENT,1,52,param1=32,param2=t,minRadius=29,maxRadius=45)
  if circles is not None:
   entries.extend([np.r_[x+268,y+236,r] for x,y,r in circles[0] if norm(np.r_[x+268,y+236]-d)<15])
 if not entries:return None
 return np.median(entries,axis=0)
def features(packet):
 m,blocks=unpack(packet)
 assert m['source']=='rgbd' and m['calibration']==info['calibration_id']
 img=cv2.cvtColor(cv2.imdecode(np.frombuffer(blocks['top'][0],np.uint8),1),cv2.COLOR_BGR2RGB)
 lab,stat,cen=rect(img)
 arr=sorted([(*cen[i],int(stat[i,4])) for i in range(1,len(stat)) if stat[i,4]>330])
 return arr,img
def binding(folder,key,s,report=True):
 files=sorted((p/folder).glob("*.rgbd"));packets=[f.read_bytes() for f in files]
 assert len(packets)>=12
 reply,digest=check_reply(key,packets[-1]);assert reply.arm==s
 seq=[unpack(raw)[0]['time_ns'] for raw in packets];assert min(np.diff(seq))>0
 fs=[features(v) for v in packets]
 assert all(len(row[0])==2 for row in fs)
 comps=np.array([row[0] for row in fs])
 assert np.ptp(comps[:,:,:2],axis=0).max()<2.3
 marks=np.median(comps,axis=0)
 assert 135<marks[0][0]<258
 if s=='right':assert 390<marks[1][0]<490
 else:assert 297<marks[1][0]<369
 checks=[fitted(s,a,reply) for a in packets[::3]]
 pts=np.stack([row[0] for row in checks])
 med=np.median(pts,axis=0)
 assert (np.ptp(pts,axis=0)<[.003,.003,.16]).all(),pts
 circles=[bowl(Observations(raw),reply.destination_xy) for raw in packets[::3]]
 circles=np.array([c for c in circles if c is not None])
 if s=='right':
  assert len(circles)>=3, circles
  center=np.median(circles,axis=0)
  assert max(np.ptp(circles[:,:2],axis=0))<7 and 32<center[2]<42
 else:
  center=np.array(json.loads((run/'right-receptacle.json').read_text())['rim'])
  assert norm(marks[1,:2]-center[:2])<29 and (not len(circles) or norm(np.median(circles,axis=0)[:2]-center[:2])<7)
 assert norm(center[:2]-reply.destination_xy)<15
 depth=Observations(packets[-1])
 k=np.array(depth.camera('head')['K'])
 cp=plane_pt(k,hc,center[:2],.073)
 release=cp[:2]+([-.011,-.021] if s=='right' else [-.018,.039])
 assert .356<release[0]<.402 and (-.505<release[1]<-.465 if s=='right' else -.442<release[1]<-.405)
 if s=='right': assert .406<med[0]<.438 and -.729<med[1]<-.703 and .19<med[2]<.46
 else: assert .379<med[0]<.409 and -.197<med[1]<-.17 and -.51<med[2]<-.12
 out=dict(model=POLICIES['rl'][0],decision_sha=digest,packet_sha=hashbytes(packets[-1]),arm=s,object_xy=reply.object_xy,destination_xy=reply.destination_xy,restore=reply.restore,stamp=seq[-1],marks=marks.tolist(),contact_xy_yaw=med.round(5).tolist(),rim=center.tolist(),place_xy=release.round(5).tolist())
 if report:print(json.dumps(out,indent=1),np.ptp(pts,axis=0))
 return out
def make_route(s,ss,bd,air=False):
 start=actual(s,ss);end=homes[s]
 assert max(abs(start-end))<.025
 x,y,ya=bd['contact_xy_yaw']
 rx,ry=bd['place_xy']
 ow=OrderedDict()
 def put(label,q):ow[label]=np.r_[q[:6],start[6]]
 if s=='right':
  shifted='recovery' in bd
  t=38.25 if shifted else 36.
  reach=ik(s,aim(s,[rx,ry,.201],None,48. if shifted else 53.7))
  grab=ik(s,align(s,[x,y,.0438],ya,t))
  above=ik(s,align(s,[x,y,.11],ya,t))
  first=np.r_[ik(s,align(s,[.402,-.742,.175],ya,30)),start[6]]
  lo,clearz,highz,frac,solver=.071,.095,.196,.548,route9.lift
 else:
  t=31.
  reach=ik(s,aim(s,[rx,ry,.229],None,65.5))
  grab=ik(s,align(s,[x,y,.0605],ya,t))
  above=ik(s,align(s,[x,y,.142],ya,t))
  first=np.r_[ik(s,align(s,[.358,-.096,.199],ya,27)),start[6]]
  lo,clearz,highz,frac,solver=.105,.121,.216,.457,lift
 put('start',start);put('depart',start+.025*(first-start))
 put('above',first);put('look',above)
 if air not in ('look',True):
  put('preclose',ik(s,align(s,[x,y,lo],ya,t)))
  clear=solver(s,[x,y,clearz],ya,grab[1])
  if air!='preclose':
   put('grip',grab);put('proof',grab+frac*(clear-grab))
  put('clear',clear)
 put('high',solver(s,[x,y,highz],ya,grab[1]))
 put('drop',reach)
 for k,a in zip(['tuck','retract','near','rest'],returnway(s,reach,end)):put(k,a)
 if s=='right' and shifted:
  ow['tuck'][2:4]=[2.282,-1.594]
  ow['retract'][2:4]=[2.18,-1.51]
 return ow
if __name__=='__main__':
 folder,key,s=sys.argv[1:4]
 bd=binding(folder,key,s)
 w=make_route(s,initial,bd)
 for k,q in w.items():print(k,q.round(3),pose(s,q)[:3,3].round(4))
 (run/(key+'-geometry.json')).write_text(json.dumps(bd,indent=2))
