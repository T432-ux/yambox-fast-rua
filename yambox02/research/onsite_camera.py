# Only for this supervised session: the robot and operator share the live frame in volatile RAM.
def onsite():
 import os
 d=Path(__file__).resolve().parent
 os.umask(0o077)
 cal=(ACTIVE/'calibration.json').read_bytes()
 expected=(d/'cal.sha').read_text().strip()
 if hashlib.sha256(cal).hexdigest()!=expected or socket.gethostname().split('.')[0]!='yambox02':raise ValueError('station')
 cfg=json.loads(cal)
 roster={s['role']:s for s in cfg['cameras']}
 now=time.monotonic()
 with ThreadPoolExecutor(max_workers=3) as pool:
  source=Source(roster,pool)
  try:
   while not (d/'camera.stop').exists() and time.monotonic()-now<3600:
    t=time.monotonic()
    if source.next_check<=t and (ACTIVE/'calibration.json').read_bytes()!=cal:raise RuntimeError('calibration')
    meta,blocks=source.pull()
    if meta.get('source')!='rgbd':raise RuntimeError('non-exclusive source')
    meta['calibration']=cfg['calibration_id']
    head=json.dumps(meta,separators=(',',':'),allow_nan=False).encode()
    tmp=d/'camera.tmp'
    with tmp.open('wb') as out:
     out.write(struct.pack('!I',len(head)))
     out.write(head)
     for blob in blocks:out.write(blob)
    tmp.replace(d/'frame')
    time.sleep(max(0,.053-(time.monotonic()-t)))
  finally:
   source.close()
   (d/'frame').unlink(missing_ok=True)
onsite()
