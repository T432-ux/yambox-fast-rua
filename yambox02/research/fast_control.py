# Finite local process. No command socket, no network setpoints, no automatic retries.
import threading,traceback,hashlib
base=Path(__file__).resolve().parent
mono=time.monotonic
def station_profile(side):
 sys.path.insert(0,str(root/'workspace_client'))
 from client.yambox.abc.station import resolve_control_gains,resolve_station_config
 cfg=resolve_station_config()
 need(cfg.name=='abc_shenzhen_02.json','station')
 conf=json.loads(cfg.read_text())
 profile=resolve_control_gains(conf.get('control_gains'),conf['gripper']['type'])[side]
 need(profile.source=='validated_default_180_50_45' and profile.kp==(80.,80.,180.,50.,45.,10.,20.) and profile.kd==(5.,5.,5.,1.5,1.5,1.5,.5),'station gains')
 event('profile',source=profile.source,kp=profile.kp,kd=profile.kd)
 return np.array(profile.kp),np.array(profile.kd)
class Watch:
 def __init__(self,plan,out):
  self.last=0;self.last_camera=0;self.msg=None;self.out=out
  self.plan=plan;self.done=threading.Event();self.latest=None
  self.other=channels['left' if plan['side']=='right' else 'right']
  self.counter=Path('/sys/class/net')/self.other/'statistics/tx_packets'
  self.before=self.counter.read_text()
  self.th=threading.Thread(target=self.poll,daemon=True)
 def check(self):
  need(not self.msg,self.msg)
  need(mono()-self.last<.29 and time.monotonic_ns()-self.last_camera<300000000,'local supervisor unavailable')
 def sample(self):
  need(not (base/'STOP').exists() and not (self.out/'STOP').exists(),'local stop')
  need(self.counter.read_text()==self.before,'inactive arm has traffic')
  abc()
  raw=(base/'frame').read_bytes()
  n=int.from_bytes(raw[:4],'big')
  need(64<n<=16384,'camera header')
  md=json.loads(raw[4:4+n])
  need(md['calibration']=='yambox02_20261118_q12_200_15' and md['source']=='rgbd' and set(md['cameras'])=={'top','left','right'},'stream type')
  tm=[]
  for c in md['cameras'].values():
   need(c.get('valid',0)>24000 and c['aligned'] and c['clock']=='global_time' and c['width']==640 and c['height']==480,'camera invalid')
   need(c['rgb_n']>40 and abs(c['depth_ms']-c['rgb_ms'])<6 and -10<time.time()*1000-c['rgb_ms']<330,'stale RGB-D')
   tm.append(c['rgb_ms'])
  need(max(tm)-min(tm)<85,'camera skew')
  self.last_camera=min(c['received_ns'] for c in md['cameras'].values())
  need(0<time.monotonic_ns()-self.last_camera<250000000,'stale observer')
  self.latest=(md['time_ns'],raw);self.last=mono()
 def poll(self):
  while not self.done.is_set():
   try:self.sample()
   except BaseException as e:
    self.msg=str(e) or type(e).__name__
    break
   self.done.wait(.063)
 def start(self):
  self.sample(); first=self.latest[0];self.th.start()
  time.sleep(.4);self.check()
  need(self.latest[0]>first,'no new frame')
 def stop(self):
  self.done.set()
  if self.th.is_alive():self.th.join(1)
class LocalRun:
 def __init__(self,plan,out,w,ref,g):
  self.plan=plan;self.side=plan['side'];self.ref=ref;self.g=g
  self.out=out;self.w=w;self.log=(out/'feedback.ndjson').open('x',buffering=1)
  self.r=None;self.prev=None;self.q=ref.copy();self.cmd=ref.copy()
  self.still=mono();self.tick=mono();self.since=mono();self.tmax=0.;self.maxt=0.;self.epoch=mono()
  self.phase='hold';self.n=0;self.me=0.;self.lastg=0.;self.latest=np.zeros(7)
  self.halt=False
  self.gains=station_profile(self.side)
 def inspect(self,startup=False):
  now=mono();self.w.check()
  need(not self.halt,'stop signal')
  need(now-self.epoch<190,'sequence time budget')
  need(startup or now-self.tick<.070,'timing gap')
  self.tick=now
  r=self.r
  raw=r.motor_chain.state
  if raw is not self.prev:
   self.prev=raw;self.since=now
  need(now-self.since<.058 and len(raw)==7 and all(a.error_code=='0x1' and a.id==i+1 for i,a in enumerate(raw)),'motor feedback stalled or fault')
  q,v,e,t,dt=feedback(r)
  self.q=q;self.v=v;self.e=e;self.latest=e.copy()
  self.maxt=max(dt,self.maxt);self.tmax=max(t,self.tmax)
  track=abs(self.cmd-q)
  self.me=max(self.me,float(np.max(track[:6])))
  self.n+=1
  if self.n%3==1:
   self.log.write(json.dumps([round(time.time(),5),self.phase,*[x.round(6).tolist() for x in [q,self.cmd,v,e]],t,round(dt,6)])+'\n')
  need(mono()-now<.045,'feedback latency')
  need(np.all(track[:6]<[.045,.045,.045,.068,.056,.05]),('joint tracking',track))
  need(abs(q[-1]-self.cmd[-1])<.016,'gripper tracking')
  need(np.max(abs(v[:6]))<.90 and abs(v[6])<.5,('speed',v))
  need(np.all(abs(e)<[6,19,15,4.6,3.2,2.8,.78]),('effort',e))
  need(-.02<q[1]<2.38 and -.02<q[2]<2.34 and -1.65<q[3]<.05 and abs(q[4])<.38 and abs(q[5])<.72 and abs(q[0])<1.0,('working envelope',q))
 def report(self,label):
  event(label,state=self.q.round(6).tolist(),goal=self.cmd.round(6).tolist(),velocity=self.v.round(4).tolist(),eff=self.e.round(4).tolist(),temp=self.tmax,lag=round(self.maxt,5),err=round(self.me,5))
 def rest(self,sec,initial=False,collect=None):
  first=mono();ids=[];prev=0
  if collect:
   (self.out/collect).mkdir()
  while True:
   self.inspect(startup=initial and self.n==0)
   if initial:need(np.max(abs(self.q-self.ref))<.025,('start differs',self.q-self.ref))
   if collect:
    gid,pkt=self.w.latest
    if gid>prev and len(ids)<16:
     ids.append((gid,len(ids)));prev=gid
     (self.out/collect/f'{len(ids)-1:02d}.rgbd').write_bytes(pkt)
   if mono()-first>=sec:break
   time.sleep(.010)
  if collect:need(len(ids)>=6,'missing samples')
 def send(self,x):
  need(x.shape==(7,) and np.isfinite(x).all(),'command')
  need(np.max(abs(x[:6]-self.cmd[:6]))<.0051 and abs(x[6]-self.cmd[6])<.0018,'command step')
  need(np.all(x[:6]>[-.95,0,0,-1.617,-.31,-.52]) and np.all(x[:6]<[.95,2.355,2.3,.03,.32,.66]),'joint target')
  need(.41<=x[6]<=.98 or (.98<x[6]<=1. and x[6]<=self.cmd[6]+1e-10),'endpoint')
  self.r.command_joint_pos(x.copy());self.cmd=x.copy()
 def move(self,label,target,limit=.24,settle=.4):
  self.phase=label;start=self.cmd.copy();end=np.asarray(target,float)
  need(end.shape==(7,) and .01<=limit<=.27,'speed request')
  delta=end-start;amp=float(np.max(abs(delta[:6])))
  need(amp<2.26 and abs(delta[6])<.08,'waypoint')
  dur=max(1.,1.89*amp/limit,math.sqrt(5.9*amp/.55),(61*amp/2.0)**(1./3),1.89*abs(delta[6])/.055)
  event('segment',name=label,duration_s=round(dur,3))
  progress=0.;prev=mono();deadline=prev+2.2*dur+1.5
  while True:
   self.inspect()
   t=mono()
   need(t<deadline,'insufficient progress')
   # Decelerate before the tracking limit. Never increase the last target on stall.
   ratio=np.max(abs(self.q[:6]-self.cmd[:6])/[.045,.045,.045,.068,.056,.05])
   pace=np.clip((.87-ratio)/.16,0.,1.)
   progress+=min(.015,t-prev)*pace;prev=t
   u=min(1.,progress/dur)
   d=u*u*u*(10+u*(6*u-15))
   x=start+delta*d if u<1 else end.copy()
   if abs(delta[6])<1e-9:x[6]=start[6]
   self.send(x)
   if u==1:break
   time.sleep(.010)
  self.rest(settle)
  self.report(label)
  need(np.max(abs(self.v[:6]))<.125,('not settled',self.v))
 def survey(self):
  ref=self.ref.copy();apron=np.r_[self.plan['apron'],ref[6]]
  test=ref+.026*(apron-ref)
  self.move('departure',test,.06)
  self.move('stand_off',apron,self.plan['speed'],.65)
  self.rest(1.85,collect='stand_off')
  self.report('measured')
  self.move('near_rest',test,self.plan['speed'])
  self.move('rest',ref,.06,.75)
 def safe_parked(self):
  return bool(np.max(abs(self.cmd[:6]-self.ref[:6]))<.015 and np.max(abs(self.q[:6]-self.ref[:6]))<.025 and np.max(abs(self.v[:6]))<.10)
 def protect(self):
  event('stopped_no_new_targets',phase_at_stop=self.phase,measured=self.q.tolist(),command=self.cmd.tolist())
  if np.max(abs(self.cmd[:6]-self.ref[:6]))<.008 and np.max(abs(self.q[:6]-self.ref[:6]))<.025:
   disable(self.r);return
  # Hard faults require attended support. Never re-arm, auto-return or free-fall on release.
  event('operator_required',side=self.side)
  due=0.
  while not (self.out/'supported-and-release').exists():
   if not self.r.motor_chain.running or not self.r.motor_chain._thread.is_alive():
    event('motor_thread_stopped')
    break
   if mono()>due:
    due=mono()+2
    try:
     q,v,e,temp,age=feedback(self.r)
     event("stop_feedback",q=q.round(5).tolist(),e=e.round(4).tolist(),temp=temp)
    except BaseException as exc:event('stop_feedback_alert',error=str(exc))
   time.sleep(.05)
  disable(self.r)
 def run(self):
  self.w.check()
  self.r=energize(self.side,self.g)
  try:
   self.r.temp_record_flag=True
   self.rest(.75,initial=True);self.report('start')
   need(np.max(abs(self.v[:6]))<.12,'unstable resting pose')
   need(np.max(abs(self.r.motor_chain.motor_offset))<1e-7,'unexpected wrap')
   need(self.r.use_gravity_comp and np.allclose(self.r.gravity_comp_factor,[1.,1.1,1.1,1.2,1.,1.,1.]),'gravity setup')
   self.r.update_kp_kd(*self.gains)
   self.send(self.cmd.copy())
   self.rest(.5,initial=True);self.report('position_hold')
   if self.plan['kind']=='survey':self.survey()
   elif self.plan['kind']=='pickup':self.pickup()
   else:raise ValueError('kind')
   need(self.safe_parked(),'not supported at rest')
  except BaseException:
   traceback.print_exc()
   self.protect()
   raise
  else:disable(self.r)
  finally:self.log.close()
def local_main(plan,live=False):
 need(plan['side'] in channels and plan['kind'] in ('survey','pickup'),'plan')
 name=plan['name']
 need(re.fullmatch(r'(right|left)-[a-z0-9-]{3,28}',name) and name.startswith(plan['side']+'-'),'run name')
 out=base/name;out.mkdir(mode=0o700)
 event('ready',name=name,live=live)
 w=None
 with exclusive():
  try:
   parked={}
   for side,r in plan.get('history',{}).items():
    need(side in channels and re.fullmatch(side+'-[a-z0-9-]+[.]log',r['log']),'history')
    log=(base/r['log']).read_bytes()
    need(hashlib.sha256(log).hexdigest()==r['sha'],'changed log')
    events=[json.loads(t[4:]) for t in log.splitlines() if t.startswith(b'YAM ')]
    need(events[-2]['phase']=='disabled' and events[-2]['acknowledged']==7 and events[-1]['phase']=='parked_disabled','incomplete trajectory')
    parked[side]=np.array(events[-1]['status'])
    need(np.max(abs(parked[side]-plan['station_states'][side]))<.003,'post-run measurement changed')
    original=np.array(plan['original_raw'][side])
    releases=[e for e in events if e['phase']=='release']
    if releases:
     requested=releases[-1]['goal'][6]
     need(requested in (.98,round(plan['original'][side][6],6)) and .977<requested<=.98 and abs(releases[-1]['state'][6]-requested)<.002,'opening failed')
     g0,g1=plan['all_limits'][side]
     original[6]=g0+requested*(g1-g0)
     need(abs(parked[side][6]-original[6])<.010,'unexpected gripper opening after release')
    need(np.max(abs(parked[side]-original))<.025,'not in parked envelope')
   ref,g=validate(plan['side'],np.array(plan['reference_raw']),parked.get(plan['side']))
   need(np.max(abs(ref[:6]-plan['reference'][:6]))<.009 and abs(ref[-1]-plan['reference'][-1])<.004,'reference')
   a=np.asarray(plan['apron'])
   need(a.shape==(6,) and np.all(np.isfinite(a)) and np.max(abs(a-plan['approved']))<1e-6 and .15<=plan['speed']<=.27,'apron')
   need(np.max(abs(g-plan['station_limits']))<.001,'gripper calibration changed')
   other='left' if plan['side']=='right' else 'right'
   other_pos,other_out,_=disabled_read(channels[other],3)
   need(np.max(abs(other_pos-plan['station_states'][other]))<.01,'other arm moved')
   if other in parked:need(np.max(abs(other_pos-parked[other]))<.003,'other arm not at recorded rest')
   bus_idle()
   before=counts()
   w=Watch(plan,out)
   w.start()
   need(before==counts(),'activity after disabled checks')
   worker=(Assisted if plan['kind']=='pickup' else RoundTrip)(plan,out,w,ref,g)
   worker.test_cache()
   time.sleep(.135)
   if plan['kind']=='pickup':worker.scene_now()
   need(before==counts(),'bus changed while checking profile')
   w.check()
   def stop(*_):worker.halt=True
   for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):signal.signal(sig,stop)
   if not live:
    w.check();need(not worker.halt,'stop')
    event('preflight_ok',disabled=True)
    return
   need(not worker.halt and not (base/'STOP').exists(),'stop requested')
   w.check();bus_idle()
   worker.run()
   time.sleep(.3)
   pos,xout,fb=disabled_read(channels[plan['side']],4)
   event('parked_disabled',status=pos.tolist(),xout=xout.tolist(),peak_temp=float(fb[:,:,2:].max()))
  finally:
   if w is not None:w.stop()
