import importlib.util
def single_publisher(side):
 source=root/'workspace_client/client/yambox/abc/motion.py'
 need(hashlib.sha256(source.read_bytes()).hexdigest()=='ea61b1c8a2c957514566996ac2bff9daaccf24382f74da78721b6da655d2bba9','unreviewed publication')
 spec=importlib.util.spec_from_file_location('one_station_motion',source)
 m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
 need(m.SIDES==('left','right') and side in m.SIDES,'follower name')
 # Private copy can publish to exactly one follower. No second arm is ever constructed.
 m.SIDES=(side,)
 need(m.motion_metadata()['gripper_velocity_ff']==0 and m.motion_metadata()['arm_velocity_ff']==1,'station FF')
 return m.NativeJointMotion
def ramp(u):
 x=min(u,1-u);r=.1
 a=(x-r/math.pi*math.sin(math.pi*x/r))/(2*(1-r)) if x<r else (x-r/2)/(1-r)
 return a if u<=.5 else 1-a
def frame_axes(way):
 out=[]
 for M,(x,y,z) in way:
  v=np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
  out.append((np.array(M),v,v@v))
 return out
class RoundTrip(LocalRun):
 def __init__(self,*args):
  super().__init__(*args)
  self.pub_type=single_publisher(self.side); self.pub=None
  self.kin=frame_axes(self.plan['joint_transforms'])
  self.base_tf=np.array(self.plan['base_pose'])
  self.tip=np.array(self.plan['tip_offset'])
  self.home=np.array(self.plan['original'][self.side])
  need(max(abs(self.home-self.ref))<.025 and np.linalg.norm(self.pose(self.home)[0]-self.pose(self.ref)[0])<.009,'parking geometry')
  need(np.max(abs(self.home[:6]-self.plan['way'][-1]['to'][:6]))<1e-8,'original destination')
  target=self.home[-1]
  if self.ref[-1]<.985 and self.side in self.plan['history']:
   stored=self.plan['station_states'][self.side][6]
   target=(stored-self.g[0])/(self.g[1]-self.g[0])
   need(abs(target-.98)<.002,'unexpected release aperture')
  need(abs(target-self.ref[-1])<.001,'confirmed parked aperture')
  self.tests=[]
 def pose(self,q):
  t=self.base_tf.copy()
  for (a,K,L),theta in zip(self.kin,q):
   t=t@a
   t[:3,:3]=t[:3,:3]@(np.eye(3)+math.sin(theta)*K+(1.-math.cos(theta))*L)
  return t[:3,:3]@self.tip+t[:3,3],t[:3,:3]
 def box(self,q):
  xyz,R=self.pose(q);x,y,z=xyz
  need(self.plan['route']=='via_bowl','route')
  if self.side=='left':
   near= .224<x<.427 and .11<z<.432 and -.214<y<.044
   bowl= .219<x<.457 and .173<z<.432 and -.452<y<-.183
   need(near or bowl,('left approach bounds',xyz))
   need(z-.052*abs(R[2,0])-.016*abs(R[2,1])>(.152 if y<-.208 else .096),'left pad clearance')
   return xyz
  near_food= .235<x<.457 and .094<z<.45 and -.929<y<-.674
  bowl= .24<x<.456 and .151<z<.45 and -.703<y<-.445
  need(near_food or bowl,('measured route bounds',xyz))
  if y>-.67:need(z-.051*abs(R[2,0])-.015*abs(R[2,1])>.129,'rim')
  need(z-.051*abs(R[2,0])-.015*abs(R[2,1])>.081,'pad height')
  return xyz
 def inspect(self,startup=False):
  super().inspect(startup)
  self.box(self.q)
 def send(self,x):
  need(x.shape==(7,) and np.isfinite(x).all(),'target')
  need(np.max(abs(x[:6]-self.cmd[:6]))<.0051 and abs(x[6]-self.cmd[6])<.0018,'step')
  need(np.all(x[:6]>[-.95,0,0,-1.617,-.31,-.52]) and np.all(x[:6]<[.95,2.355,2.3,.03,.32,.66]),'joint bounds')
  self.grip_bounds(x)
  self.box(x)
  if self.pub is None:self.pub=self.pub_type({self.side:self.r})
  self.pub.command({self.side:x.copy()},.01)
  self.cmd=x.copy()
 def grip_bounds(self,x):
  need(abs(x[6]-self.ref[6])<1e-8,'survey must leave the gripper untouched')
 def segment(self,z):
  label=z['label'];a=self.cmd.copy();b=np.array(z['to'],float);b[-1]=a[-1]
  if label=='rest':b[:6]=self.home[:6]
  self.phase=label
  n=z['steps']
  need(80<n<1700 and max(abs(b[:6]-a[:6]))/(.009*n)<.25,'invalid profile')
  event('segment',name=label,duration_s=n*.01)
  self.send(a)
  last=mono();vt=a.copy();sub=mono();qsub=self.q.copy()
  try:
   for i in range(1,n+1):
    wait=.010-(mono()-last)
    if wait>0:time.sleep(wait)
    self.inspect()
    x=a+(b-a)*ramp(i/n) if i<n else b.copy()
    now=mono()
    need(.009<now-last<.042,'dispatch timing')
    need(max(abs(x-self.cmd))<.00251,'speed')
    last=now
    if now-sub>.46:
     drift=abs(self.cmd[:6]-vt[:6]);delta=abs(self.q[:6]-qsub[:6])
     need(not ((drift>.025)&(delta<.0015)&(abs(self.cmd[:6]-self.q[:6])>.034)).any(),('stalled',drift,delta))
     sub=now;qsub=self.q.copy();vt=self.cmd.copy()
    self.send(x)
  finally:
   self.pub.clear('end_segment')
  self.rest(.55 if label!='rest' else .85)
  self.report(label)
  need(np.max(abs(self.v[:6]))<.125,('not settled',self.v))
 def safe_parked(self):
  return bool(np.max(abs(self.cmd[:6]-self.home[:6]))<.008 and np.max(abs(self.q[:6]-self.home[:6]))<.025 and np.max(abs(self.v[:6]))<.10)
 def survey(self):
  for z in self.plan['way']:
   self.segment(z)
   if z['label'] in ('look','drop'):
    self.rest(1.52,collect=z['label']);self.report('measured_'+z['label'])
 def protect(self):
  if self.pub:
   try:self.pub.clear('interruption')
   except BaseException:traceback.print_exc()
  # End the reference at the current verified state as the station's E-stop does.
  try:
   q,v,e,t,age=feedback(self.r)
   if np.max(abs(q[:6]-self.cmd[:6]))<.07 and age<.03:
    self.r.command_joint_pos(q.copy())
    event('freeze',at=q.tolist())
  except BaseException:traceback.print_exc()
  super().protect()
 def test_cache(self):
  from i2rt.robots.motor_chain_robot import JointCommands
  from i2rt.robots.utils import JointMapper
  from types import SimpleNamespace
  r=SimpleNamespace(_gripper_index=6,_commands=JointCommands.init_all_zero(7),_command_lock=threading.Lock(),_kp=self.gains[0],_kd=self.gains[1],_joint_limits=np.array([[-2.61799,3.14159],[0,3.66519],[0,3.14159],[-1.69297,1.5708],[-1.5708,1.5708],[-2.0944,2.0944]]),remapper=JointMapper(index_range_map={6:self.g},total_dofs=7))
  r._clip_robot_joint_pos_command=lambda x:np.r_[np.clip(x[:6],r._joint_limits[:,0],r._joint_limits[:,1]),x[6]]
  self.r=r;clock=[0.];self.pub=self.pub_type({self.side:r},clock=lambda:clock[0])
  mx=0;vv=0;low=10;high=-10;total=0;xx=self.box(self.ref)
  for z in self.plan['way']:
   a=self.cmd.copy();b=np.array(z['to']);b[-1]=self.ref[-1]
   if z['label']=='rest':b[:6]=self.home[:6]
   n=z['steps'];self.send(a)
   for i in range(1,n+1):
    if i%40==1:time.sleep(.001)
    clock[0]+=.01
    x=a+(b-a)*ramp(i/n)
    self.send(x)
    need(np.allclose(r.remapper.to_command_joint_pos_space(r._commands.pos),x,atol=1e-8,rtol=0) and r._commands.vel[6]==0,'simulation mapping')
    new=self.box(x)
    mx=max(mx,float(max(abs(r._commands.vel))))
    vv=max(vv,float(np.linalg.norm(new-xx))/.01)
    low=min(low,new[2]);high=max(high,new[2]);xx=new;total+=1
   self.pub.clear('test')
   need(not np.any(r._commands.vel),'retained speed')
  self.extra_checks(clock,r)
  self.pub=None;self.r=None;self.cmd=self.ref.copy()
  need(mx<.25 and vv<.068,'simulated speeds')
  event('dry_path',samples=total,max_tip=vv,max_joint=mx,heights=[low,high])
 def extra_checks(self,clock,r):pass
