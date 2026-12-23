"""Single-pair wrist measurements. No robot imports."""
import numpy as np,cv2,pyrealsense2 as rs
import json,zlib,math,time
cv2.setNumThreads(1)
class Wrist:
 def __init__(self,raw,role,mount):
  self.role=role;self.mount=np.array(mount)
  self.K=None;md,_,_=self.blocks(raw)
  info=rs.intrinsics()
  info.width=640;info.height=480
  info.fx=md['K'][0][0];info.fy=md['K'][1][1]
  info.ppx=md['K'][0][2];info.ppy=md['K'][1][2]
  info.model=rs.distortion.inverse_brown_conrady
  info.coeffs=md['distortion']
  # Retain the original table samples, plus three interleaved grids of native pixels.
  stride=2 if role=='left' else 4
  yy,xx=np.mgrid[12:476:stride,24:616:stride]
  self.yy=yy.ravel();self.xx=xx.ravel()
  self.regular=len(self.xx)
  if role in ('left','right'):
   yi,xi=np.mgrid[280:476,82:550]
   added=(yi%stride!=12%stride)|(xi%stride!=24%stride)
   self.yy=np.r_[self.yy,yi[added]]
   self.xx=np.r_[self.xx,xi[added]]
  raw_rays=np.array([rs.rs2_deproject_pixel_to_point(info,[float(i),float(j)],1.) for i,j in zip(self.xx,self.yy)])
  self.rays=raw_rays@self.mount[:3,:3].T
  self.off=self.mount[:3,3]
  self.align=np.array([[x,y,.147] for x in (-.052,.052) for y in (-.0085,.0085)])
 def blocks(self,raw):
  i=int.from_bytes(raw[:4],'big')+4
  meta=json.loads(raw[4:i])
  for role in ('top','left','right'):
   md=meta['cameras'][role]
   if role==self.role:
    if (md['width'],md['height'],md['model'],md['aligned'])!=(640,480,'inverse_brown_conrady',True):raise ValueError('D405 stream')
    cal=[md[k] for k in ('K','scale','distortion')]
    if self.K is None:self.K=cal
    if self.K!=cal:raise ValueError('intrinsics changed')
    return md,raw[i:i+md['jpeg']],raw[i+md['jpeg']:i+md['jpeg']+md['z16']]
   i+=md['jpeg']+md['z16']
  raise ValueError('missing camera')
 def sparse(self,raw):
  md,jpg,blob=self.blocks(raw)
  image=cv2.imdecode(np.frombuffer(jpg,np.uint8),cv2.IMREAD_COLOR)
  B,G,R=image[self.yy,self.xx].astype(np.float32).T
  zo=np.frombuffer(zlib.decompress(blob),'<u2').reshape(480,640)[self.yy,self.xx]*md['scale']
  pc=self.rays*zo[:,None]+self.off
  valid=(zo>.071)&(zo<.39)&(pc[:,2]>.082)
  color=(R>54)&(R>1.54*B)&(G>1.07*B)
  white=(B>38)&(B>.68*R)&(G>.75*R)&(B<1.3*R)
  return pc,valid,color,white
 def plane(self,raw,expected,tol=.026):
  pc,valid,color,white=self.sparse(raw)
  # Input and output plane n*x + offset in meters, pointing away from the table.
  n,d=expected
  x,y,z=pc.T
  bg=valid&white&(abs(x)<.161)&(abs(y)<.167)&(abs(pc@n+d)<tol)
  bg&=(z>.15)|(abs(x)>.077)
  bg[self.regular:]=False
  b=pc[bg]
  if len(b)<380:raise ValueError(('no plane',len(b)))
  keep=np.arange(len(b))
  for t in [.005,.003]:
   p1=b[keep]
   sums=p1.mean(0);x0=p1-sums
   normal=np.linalg.eigh(x0.T@x0)[1][:,0]
   if normal@n<0:normal=-normal
   offset=-(normal@sums)
   delta=abs(b@normal+offset)
   keep=np.flatnonzero(delta<t)
   if len(keep)<340:raise ValueError('poor plane')
  pp=b[keep]
  if np.ptp(pp[:,0])<.109 or np.ptp(pp[:,1])<.065 or len(keep)<len(b)*.68:raise ValueError('plane support')
  h=pc@normal+offset
  bread=valid&color&(h>.006)&(h<.11)&(abs(x)<.088)&(abs(y)<.145)
  near=bread&(abs(y)<.017)&(z<.1480)&(z>.082)
  v=np.percentile(x[near],[1.25,98.75]) if near.sum()>28 else np.array([0.,0.])
  hx=normal@np.array([.000039,.000097,.14465])+offset
  limits=self.align@normal+offset
  edges=[int(np.sum(near&(x<-.017))),int(np.sum(near&(x>.017)))]
  return dict(points=int(len(keep)),edges=edges,residual=float(np.median(delta)),normal=normal.tolist(),offset=float(offset),cos=float(n@normal),
              correction=float(hx-(n@np.array([.000039,.000097,.14465])+d)),tcp=float(hx),low=float(limits.min()),high=float(limits.max()),
              count=int(bread.sum()),height=float(np.percentile(h[bread],96)) if bread.sum()>40 else 0.,
              spread=np.percentile(x[bread],[1.5,98.5]).tolist() if bread.sum()>40 else [0.,0.],pads=v.tolist(),at=int(near.sum()))
 def between(self,raw,g):
  pc,valid,color,_=self.sparse(raw)
  x,y,z=pc.T
  # A captured object must move with the tool and occupy the space between the tips.
  mask=valid&color&(np.abs(x)<min(.040,.042*g))&(abs(y)<.048)&(z>.082)&(z<.158)
  return int(mask.sum()),float(np.median(z[mask])) if mask.sum() else .0
# Single reviewed, finite pick. The only motion source is the preflighted profile.
class Assisted(RoundTrip):
 def __init__(self,*args):
  super().__init__(*args)
  self.jaws=None
  self.wrist=Wrist(self.w.latest[1],self.side,self.plan['wrist'])
  self.track={}
  self.gid=None
  a,b,c=self.plan['plane'];u=np.array([-a,-b,1.]);self.table_normal=u/np.linalg.norm(u);self.table_offset=-c*self.table_normal[2]
  self.steps={z['label']:z for z in self.plan['way']}
  need(tuple(self.steps)==('depart','above','look','preclose','grip','proof','clear','high','drop','tuck','retract','near','rest'),'route order')
  self.fit=None
 def gap(self,q):
  pt,R=self.pose(q)
  n=R.T@self.table_normal
  return n,float(self.table_normal@pt+self.table_offset-n@self.tip)
 def box(self,q):
  pt,R=self.pose(q);x,y,z=pt
  if self.side=='left':
   near= .224<x<.44 and .11<z<.432 and -.214<y<.044
   bowl= .219<x<.457 and .173<z<.432 and -.452<y<-.183
   gx,gy,_=self.plan['vision_goal']['contact_xy_yaw']
   grab= .357<x<.414 and .051<z<.157 and -.206<y<-.162 and abs(y-gy)<.016 and abs(x-gx)<.016
   need(self.plan['route']=='via_bowl' and (near or bowl or grab),('left route bounds',pt))
   if y<-.208:need(z-.052*abs(R[2,0])-.016*abs(R[2,1])>.152,'left rim height')
   if z<.119:
    n=R.T@self.table_normal
    need(grab and self.table_normal@pt+self.table_offset-.0025*abs(n[2])-.0525*abs(n[0])-.0086*abs(n[1])>.031,'left finger clearance')
   return pt
  near= .234<x<.458 and .094<z<.45 and -.929<y<-.674
  bowl= .238<x<.458 and .151<z<.45 and -.703<y<-.445
  gx,gy,_=self.plan['vision_goal']['contact_xy_yaw']
  grab= .391<x<.447 and .042<z<.15 and abs(y-gy)<.016 and abs(x-gx)<.016 and -.744<y<-.687
  need(self.side=='right' and self.plan['route']=='via_bowl' and (near or bowl or grab),('path bounds',pt))
  if y>-.674:need(z-.051*abs(R[2,0])-.016*abs(R[2,1])>.130,'rim clearance')
  if z<.104:
   need(grab,'outside measured object column')
   n=R.T@self.table_normal
   clearance=self.table_normal@pt+self.table_offset-(.147-self.tip[2])*abs(n[2])-.0525*abs(n[0])-.0086*abs(n[1])
   need(clearance>.00635,('jaw distance to plane',clearance))
  return pt
 def inspect(self,startup=False):
  super().inspect(startup)
  need(abs(self.e[6])<.555 and not getattr(self.r._gripper_force_limiter,'_is_clogged',True),('jaw effort limit',self.e[6]))
  if self.phase in ('preclose','grip','closing','opening','proof','clear'):
   n,d=self.gap(self.q)
   need(min(self.wrist.align@n+d)>.009,'measured tip clearance')
 def grip_bounds(self,x):
  if self.jaws is None:
   need(x[6]==self.cmd[6],'gripper not permitted')
  else:
   step=x[6]-self.cmd[6]
   need(np.max(abs(x[:6]-self.cmd[:6]))<1e-10 and abs(step)<=.00082,'jaw-only step')
   need(.49<=x[6]<=1 and (x[6]<=.98 or step<=0),'jaw limits')
   need((step>=0 and self.jaws=='open') or (step<=0 and self.jaws=='close'),'jaw direction')
 def extra_checks(self,clock,r):
  # Simulate the alternate paths for missing evidence and native gripper mapping.
  verify=0
  for name,alt in self.plan['alternates'].items():
   a=np.asarray(self.steps[name]['to']);b=np.asarray(alt['to'])
   a[6]=b[6]=self.ref[6]
   self.cmd=a.copy();xx=self.box(self.cmd);n=alt['steps']
   need(80<n<1700 and max(abs(b[:6]-a[:6]))/(.009*n)<.25,'alt profile')
   for j in range(n+1):
    if j%40==0:time.sleep(.001)
    clock[0]+=.01;self.send(a+(b-a)*ramp(j/n))
    v=self.box(self.cmd)
    need(np.linalg.norm(v-xx)<.00065 and max(abs(r._commands.vel))<.25,'alternate path velocity')
    xx=v;verify+=1
   self.pub.clear('alternate')
  self.cmd=np.array(self.steps['grip']['to'])
  self.cmd[6]=self.ref[6];self.jaws='close'
  for end in [.495,.98]:
   start=self.cmd.copy()
   for j,g in enumerate(np.linspace(start[6],end,910)):
    if j%40==0:time.sleep(.001)
    clock[0]+=.01
    self.send(np.r_[start[:6],g])
    need(np.max(abs(r.remapper.to_command_joint_pos_space(r._commands.pos)-self.cmd))<1e-8 and max(abs(r._commands.vel))==0,'jaw mock')
   self.pub.clear('jaw mock')
   self.jaws='open'
  self.jaws=None
  event('exit_and_grip_checked',points=verify,aperture_samples=1820)
 def scene_now(self):
  bd=self.plan['vision_goal']
  need(bd['arm']==self.side and bd['restore'] and bd['model']=='Haodong082399/Fast-RUA-27B-RL','model identity')
  need(self.plan['used_session']=='1797846475','origin')
  auth=self.plan['proposal']
  need(auth['arm']==self.side and auth['restore'] and auth['action']=='pickup_plan','proposal')
  need(0<time.time()-self.plan['observation_ns']/1e9<240,'observation expired')
  i=1 if self.side=='right' else 0
  need(np.linalg.norm(np.array(auth['object_xy'])-bd['marks'][i][:2])<15 and np.linalg.norm(np.array(auth['destination_xy'])-bd['rim'][:2])<15,'point binding')
  ids=set()
  for attempt in range(10):
   self.w.check()
   gid,raw=self.w.latest
   if gid in ids:
    time.sleep(.035)
    continue
   ids.add(gid)
   i=4+int.from_bytes(raw[:4],'big')
   md=json.loads(raw[4:i])
   need(tuple(md['cameras'])==('top','left','right'),'changed camera order')
   buf=np.frombuffer(raw[i:i+md['cameras']['top']['jpeg']],np.uint8)
   image=cv2.imdecode(buf,cv2.IMREAD_COLOR)
   b,g,r=image.astype(np.float32).transpose(2,0,1)
   mask=((r>56)&(r>b*1.54)&(g>b*1.07)).astype(np.uint8)
   mask[:237]=0;mask[348:]=0;mask[:,:110]=0;mask[:,540:]=0
   n,labels,stats,cen=cv2.connectedComponentsWithStats(mask,connectivity=4)
   marks=sorted([(*cen[k],int(stats[k,4])) for k in range(1,n) if stats[k,4]>330])
   need(len(marks)==2,'change in object count')
   for (x,y,size),(cx,cy,expected) in zip(marks,bd['marks']):
    need(abs(size-expected)<expected*.15 and abs(x-cx)<2.6 and abs(y-cy)<2.6,'table layout changed')
   grey=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)[234:351,266:403]
   template=np.frombuffer(zlib.decompress(bytes.fromhex(self.plan['bowl_patch'])),np.uint8).reshape(grey.shape)
   need(np.mean(cv2.absdiff(template,grey))<3.8 and cv2.matchTemplate(grey,template,cv2.TM_CCOEFF_NORMED)[0,0]>.935,'bowl image changed')
   if len(ids)==3:
    event('layout_checked',distinct_frames=3,policy=bd['model'],proposal=self.plan['proposal_sha'],pixel=auth['object_xy'],receptacle=auth['destination_xy'])
    return
  raise RuntimeError('insufficient camera updates')
 def measure(self,tag):
  self.rest(.91,collect=tag)
  results=[];t0=mono();last=None
  while len(results)<4 and mono()-t0<.8:
   self.inspect()
   gid,raw=self.w.latest
   if gid==last:
    time.sleep(.009);continue
   last=gid
   try:
    row=self.wrist.plane(raw,self.gap(self.q))
    results.append(row)
   except ValueError as e:
    event('vision_uncertain',tag=tag,error=str(e))
    return None
  if len(results)<4:return None
  z={k:np.median([r[k] for r in results],axis=0).tolist() for k in results[0]}
  event('vision',tag=tag,result=z)
  if max(v['residual'] for v in results)>.0024 or min(v['cos'] for v in results)<.996 or max(abs(v['correction']) for v in results)>.0048:return None
  if np.ptp([v['low'] for v in results])>.0028:return None
  return z
 def accept(self,tag,z):
  if self.side=='left':
   if not z or not (.064<z['height']<.088 and z['count']>380):return False
   lo,hi=z['spread']
   if not (-.043<lo<-.015 and .015<hi<.043 and .047<hi-lo<.079):return False
   if tag=='look':return .117<z['tcp']<.157 and z['low']>.105
   if tag=='preclose':return .083<z['tcp']<.116 and z['low']>.071
   a,b=z['pads']
   return (z['low']>.035 and .043<z['tcp']<.065 and z['at']>85 and min(z['edges'])>=6 and -.04<a<-.018 and .018<b<.04 and
     abs((a+b)/2)<.0085 and .047<b-a<.074)
  if not z or not (.032<z['height']<.049 and z['count']>300):return False
  lo,hi=z['spread']
  if not (-.043<lo<-.012 and .012<hi<.043 and .043<hi-lo<.078):return False
  if tag=='look':return .068<z['tcp']<.104 and z['low']>.052
  if tag=='preclose':
   n,d=self.gap(np.array(self.steps['grip']['to']))
   return .038<z['tcp']<.063 and z['low']>.026 and min(self.wrist.align@n+d)+z['correction']>.0063
  a,b=z['pads']
  return (.010<z['low'] and .016<z['tcp']<.027 and z['at']>55 and -.039<a<-.015 and .015<b<.039 and
    abs((a+b)/2)<.0085 and .044<b-a<.074)
 def presence(self,tag):
  self.rest(.78,collect=tag)
  values=[];t0=mono();prev=None
  while mono()-t0<.65 and len(values)<4:
   self.inspect()
   gid,raw=self.w.latest
   if gid!=prev:
    prev=gid;values.append(self.wrist.between(raw,self.q[6]))
   time.sleep(.009)
  event('between_tips',tag=tag,count_depth=values,aperture=self.q[6],effort=self.e[6])
  return len(values)==4 and min(v[0] for v in values)>125 and all(.085<d<.154 for _,d in values)
 def jaw_step(self,target):
  x=self.cmd.copy();x[6]=float(target);self.send(x)
 def grasp(self,z):
  self.phase='closing';self.jaws='close'
  need(self.q[6]>.96 and not self.r._gripper_force_limiter._is_clogged,'initial jaw state')
  width=z['pads'][1]-z['pads'][0]
  # No fixed grasp goal. Envelope and permitted foam compression are travel guards.
  floor=max(.495,width/.095-.090)
  soft_stop=False; increasing=0; free_load=[]
  if width-.094*floor<=.0016:
   event('no_supported_gap',width=width)
   self.jaws=None
   return False
  event('seeking_contact',width=width,travel_guard=floor)
  last=mono();timer=last;points=[];resisted=False
  try:
   while mono()-timer<19.:
    time.sleep(.010);self.inspect()
    now=mono();need(.009<now-last<.043,'gripper timing');last=now
    goal=self.cmd[6];v=self.q[6];eff=self.e[6]
    points.append([now,v,eff,goal])
    if .735<v<.788:free_load.append(eff)
    if goal<=floor+1e-6:break
    if len(points)>=16:
     samples=np.array(points[-16:]);load=float(np.mean(samples[-9:,2]))
     still=abs(v-samples[0,1])<.0008
     if load>.318 and still and v-goal>.00275:
      resisted=True;break
     if v-goal>.0044 or eff>.471:break
     if len(free_load)>10 and v<.72 and width-.094*v>.0016:
      baseline=float(np.median(free_load))
      recent=float(np.median(samples[-15:,2]))
      supported=(recent-baseline>.022 and load-baseline>.022 and eff-baseline>.018 and
                 .125<eff<.405 and .001<v-goal<.0039)
      increasing=increasing+1 if supported else 0
      if increasing>=5:
       event('sustained_resistance',load=recent,baseline=baseline,opening=v)
       # Separate moving friction from static contact. Hold before taking each tiny step.
       self.pub.clear('settle jaw')
       pause_start=mono();stop_load=max(.145,baseline+.03)
       if stop_load>=.32:break
       while mono()-pause_start<1.65 and mono()-timer<19.:
        self.rest(.095)
        val=float(self.e[6]);lag=float(self.q[6]-self.cmd[6])
        if val>.405 or lag>=.0039 or abs(self.v[6])>=.025:break
        if val>stop_load and lag>.001:
         self.rest(.14)
         if (max(.125,baseline+.018)<self.e[6]<.405 and .001<self.q[6]-self.cmd[6]<.0039
             and abs(self.v[6])<.025):
          soft_stop=True;break
         continue
        if self.cmd[6]<=floor+1e-6 or lag<-.0002:break
        self.jaw_step(max(floor,self.cmd[6]-.00020,self.q[6]-.00390))
       event('settled_resistance',opening=float(self.q[6]),effort=float(self.e[6]),stable=soft_stop)
       break
    if eff>.405 or v-goal>=.0039:continue
    speed=.00060 if goal>.80 else .00032
    if goal<.74:speed=.000255
    if width>=.094*v and eff>.185:speed=min(speed,.00020)
    self.jaw_step(max(goal-speed,floor,v-.00392) if v-.00392<goal else goal)
  finally:
   self.pub.clear('jaw stop');self.jaws=None
  self.rest(.32)
  self.report('pinch')
  ok=bool(resisted and floor-.001<=self.q[6]<=.786 and self.e[6]>.185 and self.e[6]<.465)
  contact=self.measure('contact_surface')
  free=[p[2] for p in points if .735<p[1]<.788]
  reference=float(np.median(free)) if len(free)>10 else 1.
  load=float(np.median([x[2] for x in points[-15:]]))
  deform=False
  if contact and len(points)>25:
   a,b=contact['pads'];half=self.q[6]*.047
   edges=max(abs(a+half),abs(b-half))
   deform=bool((soft_stop or self.cmd[6]<=floor+.0003) and self.q[6]>.505 and self.q[6]<.72 and
       .001<self.q[6]-self.cmd[6]<.0044 and .125<self.e[6]<.42 and
       load-reference>.022 and self.e[6]-reference>.018 and abs(self.v[6])<.025 and
       contact['at']>140 and contact['count']>450 and edges<.0055 and
       width-2*half>.0016 and ((self.side=='right' and .032<contact['height']<.059 and contact['low']>.010)
          or (self.side=='left' and .063<contact['height']<.095 and contact['low']>.035)))
   event('compression',jaw_error=edges,overlap=width-2*half,reference=reference,moving_load=load,soft=deform)
  event('contact',accepted=ok or deform,floor=floor,soft_stop=soft_stop,stopped=resisted,requested=self.cmd[6],measured=self.q[6],effort=self.e[6])
  self.origin_surface=contact or z
  return ok or deform
 def verify_small_lift(self):
  sample=self.measure('low_lift')
  if not sample:return False
  before=self.origin_surface
  delta=sample['tcp']-before['tcp'];rise=sample['height']-before['height']
  valid=bool(.011<delta<.042 and rise>.008 and abs(delta-rise)<.014 and sample['at']>90 and sample['count']>400)
  event('small_lift',tool=delta,object=rise,attached=valid)
  return valid and self.presence('checked')
 def release(self):
  self.phase='opening';self.jaws='open'
  start=last=mono()
  try:
   need(.977<self.home[6]<=.98,'unsupported rest opening')
   while self.cmd[6]<self.home[6]-1e-9:
    time.sleep(.010);self.inspect();now=mono()
    need(.009<now-last<.043 and now-start<16,'opening progress')
    last=now
    if self.cmd[6]-self.q[6]>.00395 or self.e[6]<-.415:continue
    self.jaw_step(min(float(self.home[6]),self.cmd[6]+.00057,self.q[6]+.0041))
  finally:
   self.pub.clear('jaw stop');self.jaws=None
  self.rest(.48)
  self.report('release')
  need(self.q[6]>.964 and abs(self.e[6])<.42 and abs(self.q[6]-self.home[6])<.005,'not released')
 def pickup(self):
  steps=self.steps
  for label in ['depart','above','look']:self.segment(steps[label])
  finish=None
  for label in ('look','preclose','grip'):
   if label!='look':self.segment(steps[label])
   z=self.measure(label)
   if not self.accept(label,z):
    event('skip_contact',point=label)
    finish=label;break
  held=False
  if finish is None:
   held=self.grasp(z)
   if not held:self.release()
  if finish=='look':
   self.segment(self.plan['alternates']['look'])
  else:
   if finish!='preclose':
    self.segment(steps['proof'])
    if held and not self.verify_small_lift():
     self.release();held=False
   self.segment(self.plan['alternates']['preclose'] if finish=='preclose' else steps['clear'])
   if held:
    held=self.presence('lifted')
    if not held:self.release()
   self.segment(steps['high'])
  if held:held=self.presence('before_transfer')
  if not held and self.cmd[6]<.97:self.release()
  event('transfer',with_evidence=held)
  self.segment(steps['drop'])
  if held:
   visible=self.presence('above_bowl')
   event('at_bowl',object_visible=visible)
   self.release()
   need(not self.presence('after_release'),'object may be stuck after opening')
  for label in ['tuck','retract','near','rest']:self.segment(steps[label])
