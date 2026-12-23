"""Device-local checks and one follower only. No remote server, firmware writes or reset."""
import sys,time,os,math,subprocess,json,socket,fcntl,http.client,contextlib,re,signal
from pathlib import Path
import numpy as np
root=Path.home()/'workspace'
sys.path.insert(0,str(root/'yam-abc-reproduce/third_party/i2rt'))
from i2rt.motor_config_tool.dm_motor_registers import read_register, _open_bus, REG_BY_ADDR
from i2rt.motor_drivers.motor_check import run_startup_checks
from i2rt.robots.get_robot import get_yam_robot
from i2rt.robots.utils import ArmType, GripperType
def need(condition,why):
 if not condition: raise RuntimeError(str(why))
def event(kind,**kw):
 print('YAM '+json.dumps(dict(phase=kind,stamp=time.time(),**kw),allow_nan=False),flush=True)
def abc():
 conn=http.client.HTTPConnection('127.0.0.1',8042,timeout=1)
 try:
  conn.request('GET','/api/collect/status')
  r=conn.getresponse()
  need(r.status==200,'ABC unavailable')
  s=json.load(r)
  for k in ('recording','live','teleop_running','hardware_connected','hardware_transition','estopped','powered_off','deploying','recording_busy','deploy_recording'):
   need(s.get(k) is False,('station not idle',k))
  need(not s['hardware_error'] and s['arms']=={},'hardware busy')
 finally:conn.close()
channels={'right':'can_follower_r','left':'can_follower_l'}
def bus_idle():
 abc()
 for p in Path('/proc/net/can').glob('rcvlist_*'):
  for line in p.read_text().splitlines():
   if any(key in line for key in (*channels.values(),'any:')) and 'no entry' not in line:raise RuntimeError(f'bus occupied {p.name}')
def counts():
 return [(Path('/sys/class/net')/bus/'statistics'/key).read_text().strip() for bus in channels.values() for key in ['tx_packets','rx_packets']]
def validate(side,base,continuation=None):
 need(socket.gethostname().split('.')[0]=='yambox02','wrong host')
 need(Path('/yambox_station_id').read_text().strip()=='abc_shenzhen_02','wrong station')
 cfg=json.loads((root/'workspace_client/client/yambox/abc/config/abc_shenzhen_02.json').read_bytes())
 cal=json.loads((Path.home()/'.local/share/yam-abc-reproduce/calibrations/active/calibration.json').read_bytes())
 need(cfg['channels']==channels and cfg['gripper']['type']=='linear_4310' and cfg['kinematics']['model']['sha256']==cal['source_urdf_sha256']=='bfa0a76be68d3851ce1dc59d7db318c585336862e1d9b88ad1be6b553f406557','configuration changed')
 need(cfg['cameras']['serials']=={c['role']:c['serial'] for c in cal['cameras']},'cameras changed')
 need(REG_BY_ADDR[81].name=='xout' and not REG_BY_ADDR[81].rw and REG_BY_ADDR[9].name.lower()=='timeout','register map')
 # Pin both physical endpoints to this boot's finished stock session. Never infer an offset.
 rows=subprocess.check_output(['journalctl','--user','-b','--no-pager','-u','yam-abc-reproduce-gui.service','--since','today','-o','cat','--grep','adjusted motor_offsets|follower gripper'],text=True)
 limits=[]
 offset=None
 for line in rows.splitlines():
  if 'adjusted motor_offsets:' in line:
   offset=json.loads(line.split('adjusted motor_offsets: ')[1])
  if side+' follower gripper (linear_4310): limits=' in line and 'auto-detected this run' in line:
   need(offset is not None and len(offset)==7,'missing current-session offset')
   limits.append(np.asarray(json.loads(line.split('limits=')[1].split(' (')[0]))+offset[6])
 need(len(limits)>=2 and np.max(abs(limits[-1]-limits[-2]))<.06,'gripper calibration inconsistent')
 g=limits[-1]
 need(5.15<g[0]-g[1]<5.32 and 1.20<g[1]<1.26,'unexpected travel')
 bus_idle()
 a=counts()
 time.sleep(.3)
 bus_idle()
 need(counts()==a,'CAN traffic')
 bus=channels[side]
 motors=[(i, 'DM4340' if i<=3 else 'DM4310') for i in range(1,8)]
 run_startup_checks(bus,motors,check_motor_types=True,check_motor_config=True,control_mode='MIT',repair=False)
 with _open_bus(bus) as iface:
  qraw=np.array([[read_register(iface,i,81) for i in range(1,8)] for _ in range(2)])
  need(all(read_register(iface,i,9)==8000 for i in range(1,8)),'timeout changed')
 need(np.all(np.isfinite(qraw)) and np.max(abs(qraw-base))<.022 and np.max(np.ptp(qraw,axis=0))<.004,'start moved')
 q,xafter,fb=disabled_read(bus,5)
 need(np.max(abs(xafter-qraw.mean(axis=0)))<.004,'movement during survey')
 disabled_origin={'right': [-0.006675822079804661, 0.007820248722056888, 0.0036240177004653873, -0.07534142061493831, 0.004386968795300206, -0.0024795910582131597, 1.338025482566568], 'left': [0.014686808575570254, 0.0024795910582131597, 0.008201724269474298, -0.0829709315632865, 0.032997634851605895, -0.018120088502326936, 1.35099565117876]}
 reference=np.array(disabled_origin[side])
 if continuation is not None:
  # A previous completed trajectory has an independent motor-off receipt.
  # Use it only as the new path entry, never as the requested return posture.
  if abs(continuation[6]-reference[6])>.012:
   # A verified release ends at the site's 2% end-stop margin. Compare raw radians
   # with that exact detent, using this boot's independently read calibration.
   reference[6]=g[0]+.98*(g[1]-g[0])
   need(abs(continuation[6]-reference[6])<.010,'post-release detent')
  need(np.max(abs(np.asarray(continuation)-reference))<.025,'not in parked envelope')
  need(np.max(abs(q-continuation))<.003,'disabled receipt disagrees')
  reference=continuation
 need(np.max(abs(q-reference))<.012,('status against recorded entry',q))
 need(np.max(abs(q[:6]-xafter[:6]))<.045,'encoder disagreement')
 event('disabled_reference',side=side,feedback=q.tolist(),xout=xafter.tolist())
 q[6]=(q[6]-g[0])/(g[1]-g[0])
 need(.96<q[6]<=1,'wrong starting aperture')
 event('survey',side=side,reference=q.tolist(),limits=g.tolist())
 bus_idle()
 return q,g
@contextlib.contextmanager
def exclusive():
 fd=os.open('/tmp/joyomega-yambox-abc.lock',os.O_RDWR|os.O_CREAT|os.O_NOFOLLOW,0o600)
 try:
  fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
  yield
 finally:os.close(fd)
def feedback(robot):
 need(robot.motor_chain.running and robot.motor_chain._thread.is_alive() and robot._server_thread.is_alive(),'control stopped')
 o=robot.get_observations()
 dt=time.monotonic()-o['state_snapshot_monotonic'].item()
 q=np.r_[o['joint_pos'],o['gripper_pos']]
 vel=np.r_[o['joint_vel'],o['gripper_vel']]
 eff=np.r_[o['joint_eff'],o['gripper_eff']]
 temp=np.r_[o['temp_rotor'],o['temp_mos']]
 need(q.shape==vel.shape==eff.shape==(7,) and temp.shape==(14,),'missing telemetry')
 need(np.isfinite(np.r_[q,vel,eff,temp,dt]).all(),'non-finite')
 need(0<=dt<.08 and temp.max()<55 and temp.min()>0 and -.001<=q[6]<=1.001,('bad feedback',dt,temp.max(),q[6]))
 return q,vel,eff,float(temp.max()),dt
def energize(side,g):
 # Only tighten for this process: reject the SDK's automatic fault-clear and mode writes.
 import i2rt.motor_drivers.dm_driver as driver
 from i2rt.robots.utils import _load_arm_config
 hw=_load_arm_config(ArmType.YAM)
 need(hw.directions==(1,)*6 and GripperType.LINEAR_4310.get_motor_direction(ArmType.YAM)==1,'polarity')
 def no_repair(channel,motors,**kwargs):
  need(channel==channels[side] and kwargs['check_motor_types'] and kwargs['check_motor_config'] and kwargs['control_mode']=='MIT','unexpected setup')
  return run_startup_checks(channel,motors,**(kwargs|{'repair':False}))
 def reject_clear(*a,**kw):
  raise RuntimeError('drive fault, automatic clearing forbidden')
 driver.run_startup_checks=no_repair
 driver.DMSingleMotorCanInterface.clean_error=reject_clear
 started=[]
 orig=driver.DMSingleMotorCanInterface.motor_on
 def launch(interface,motor_id,motor_type):
  need(motor_id==len(started)+1 and motor_id<=7,'unexpected motor')
  started.append((interface,motor_id))
  return orig(interface,motor_id,motor_type)
 driver.DMSingleMotorCanInterface.motor_on=launch
 chains=[]
 init=driver.DMChainCanInterface.__init__
 def track(chain,*a,**kw):
  init(chain,*a,**kw)
  chains.append(chain)
 driver.DMChainCanInterface.__init__=track
 try:
  return get_yam_robot(channel=channels[side],arm_type=ArmType.YAM,gripper_type=GripperType.LINEAR_4310,zero_gravity_mode=False,gripper_limits_override=g.copy(),gripper_calibration_motor_offset=0.,enable_auto_recovery=False)
 except BaseException:
  if chains:
   for chain in chains:chain.close()
  elif started:
   failures=[]
   for interface,i in started:
    try:interface.motor_off(i)
    except Exception:failures.append(i)
   event('startup_aborted',unconfirmed=failures)
  raise
def disable(robot):
 robot.close()
 need(robot.motor_chain.motor_disable_confirmed,'motor-off not confirmed')
 event('disabled',acknowledged=7)
def verify_hold(side,base,live=False):
 with exclusive():
  ref,g=validate(side,np.array(base))
  if not live:
   r=get_yam_robot(sim=True,arm_type=ArmType.YAM,gripper_type=GripperType.LINEAR_4310,gripper_limits_override=np.array([0.,1.]))
   try:
    from i2rt.robots.utils import JointMapper
    remap=JointMapper(index_range_map={6:g},total_dofs=7)
    raw=remap.to_robot_joint_pos_space(ref)
    need(abs(raw[-1]-(g[0]+(g[1]-g[0])*ref[-1]))<1e-7 and np.allclose(remap.to_command_joint_pos_space(raw),ref),'inconsistent SDK mapping')
    r.command_joint_pos(ref)
    need(np.allclose(ref,r.get_joint_pos()),'sim did not hold')
    time.sleep(.2)
    event('sim',dofs=int(r.num_dofs()),sample=r.get_joint_pos().tolist())
   finally:r.close()
   return
  r=energize(side,g)
  try:
   r.temp_record_flag=True
   window=[]
   for j in range(81):
    v=feedback(r)
    q,vel,eff,temp,age=v
    need(np.max(abs(q-ref))<.025,('startup displacement',q-ref))
    window.append(np.r_[q,vel,eff,temp,age])
    time.sleep(.01)
   a=np.stack(window)
   event('hold',side=side,state=q.tolist(),velocity=vel.tolist(),effort=eff.tolist(),span=np.ptp(a[:,:7],axis=0).tolist(),max_temp=float(a[:,-2].max()),max_age=float(a[:,-1].max()),peak_speed=np.max(abs(a[:,7:14]),axis=0).tolist(),offset=r.motor_chain.motor_offset.tolist())
  finally:disable(r)
