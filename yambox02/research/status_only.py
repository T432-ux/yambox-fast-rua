def disabled_read(bus,n=3):
 import can
 from i2rt.motor_drivers.utils import MotorType,uint_to_float
 need(bus in channels.values(),'not a follower')
 bus_idle()
 with _open_bus(bus) as iface:
  ids=list(range(1,8))
  need([read_register(iface,i,7) for i in ids]==[16+i for i in ids],'reply id')
  def refresh(i):
   # DM status-only request. Never issue a command to a motor/control ID.
   need(i in ids and iface.bus.recv(.003) is None, 'unexpected activity')
   iface.bus.send(can.Message(arbitration_id=0x7ff,data=bytes((i,0,0xcc,0,0,0,0,0)),is_extended_id=False),timeout=.015)
   msg=iface.bus.recv(.08)
   need(msg and not msg.is_error_frame and not msg.is_extended_id and msg.arbitration_id==i+16 and len(msg.data)==8,('missing status',i,str(msg)))
   data=msg.data
   need(data[0]==i,('not disabled',i,data[0]))
   c=MotorType.get_motor_constants('DM4340' if i<=3 else 'DM4310')
   pos=uint_to_float((data[1]<<8)|data[2],c.POSITION_MIN,c.POSITION_MAX,16)
   vel=uint_to_float((data[3]<<4)|(data[4]>>4),c.VELOCITY_MIN,c.VELOCITY_MAX,12)
   return [pos,vel,data[6],data[7]]
  fb=np.asarray([[refresh(i) for i in ids] for j in range(n)])
  xo=np.asarray([read_register(iface,i,81) for i in ids])
  need(np.isfinite(fb).all() and np.max(np.ptp(fb[:,:,0],axis=0))<.004,'unstable disabled')
  need(np.max(abs(fb[:,:,1]))<.09 and 0<np.min(fb[:,:,2:]) and np.max(fb[:,:,2:])<55,'status anomaly')
  return np.median(fb[:,:,0],axis=0),xo,fb
