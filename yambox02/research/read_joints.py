"""Read only xout (SDK read-only register 81) and hardware timeout, no motor mode or commands."""
import contextlib, fcntl, hashlib, http.client, json, math, os, socket, sys, time
from pathlib import Path
root=Path.home() / "workspace"
sys.path.insert(0,str(root/'yam-abc-reproduce/third_party/i2rt'))
from i2rt.motor_config_tool.dm_motor_registers import read_register, _open_bus, REG_BY_ADDR
assert socket.gethostname().split('.')[0] == 'yambox02'
assert Path('/yambox_station_id').read_text().strip() == 'abc_shenzhen_02'
config=json.loads((root/'workspace_client/client/yambox/abc/config/abc_shenzhen_02.json').read_bytes())
channels={'right':'can_follower_r','left':'can_follower_l'}
assert config['channels']==channels
assert REG_BY_ADDR[81].name=='xout' and not REG_BY_ADDR[81].rw and REG_BY_ADDR[9].name.lower()=='timeout'
def check():
 c=http.client.HTTPConnection("127.0.0.1",8042,timeout=2)
 try:
  c.request("GET","/api/collect/status")
  r=c.getresponse();s=json.loads(r.read());assert r.status==200
  for k in ('recording','live','teleop_running','hardware_connected','hardware_transition','estopped','powered_off','deploying','recording_busy','deploy_recording'):
   assert s[k] is False, (k,s[k])
  assert not s['hardware_error'] and not s['arms']
 finally:c.close()
 for p in Path('/proc/net/can').glob("rcvlist_*"):
  for line in p.read_text().splitlines():
   if any(key in line for key in (*channels.values(),'any:')) and 'no entry' not in line:raise RuntimeError(f'bus occupied {p.name}')
def counts():return [(Path('/sys/class/net')/bus/'statistics'/key).read_text().strip() for bus in channels.values() for key in ['tx_packets','rx_packets']]
data={}
fd=os.open('/tmp/joyomega-yambox-abc.lock',os.O_RDWR|os.O_CREAT|os.O_NOFOLLOW,0o600)
try:
 fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
 check()
 a=counts()
 time.sleep(.35)
 check()
 assert counts()==a
 for side,bus in channels.items():
  check()
  from i2rt.motor_drivers.motor_check import run_startup_checks
  motors = [(i, "DM4340" if i<=3 else "DM4310") for i in range(1,8)]
  run_startup_checks(bus,motors,check_motor_config=True,check_motor_types=True,control_mode='MIT',repair=False)
  with _open_bus(bus) as motor:
   p=[[read_register(motor,motor_id,81) for motor_id in range(1,8)] for _ in range(3)]
   assert all(math.isfinite(v) for q in p for v in q)
   data[side]={'xout':p,'timeout':[read_register(motor,motor_id,9) for motor_id in range(1,8)]}
 data['time_ns']=time.time_ns()
 print(json.dumps(data))
finally:
 os.close(fd)
