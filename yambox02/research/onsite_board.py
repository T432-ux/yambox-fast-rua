import runpy,sys,shlex
from pathlib import Path
root=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(root),str(root/'scripts/rua_board')]
import yambox02.bridge as bridge
def command():
 code="""
import struct,os,socket,sys,json,select,time
from pathlib import Path
raise RuntimeError('Archived relay has no active station session')
if socket.gethostname().split('.')[0]!='yambox02' or sys.stdin.buffer.raw.readline(66).strip()!=(d/'cal.sha').read_bytes().strip():raise RuntimeError('station')
last=0
while select.select([sys.stdin.buffer.raw],[],[],4)[0] and sys.stdin.buffer.raw.read(1)==b'F':
 for _ in range(32):
  pkt=(d/'frame').read_bytes()
  n=int.from_bytes(pkt[:4],'big')
  m=json.loads(pkt[4:n+4])
  if m['time_ns']>last and time.time_ns()-m['time_ns']<250000000:break
  time.sleep(.01)
 else:raise RuntimeError('no fresh frame')
 last=m['time_ns']
 sys.stdout.buffer.write(struct.pack('!I',len(pkt))+pkt)
 sys.stdout.buffer.flush()
"""
 return "exec /usr/bin/python3 -I -B -u -c "+shlex.quote(code)
bridge.reader_command=command
runpy.run_path(str(root/'scripts/rua_board/serve.py'),run_name='__main__')
