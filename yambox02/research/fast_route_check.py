from fast_fit import *
import clearance_dev as cl
key=sys.argv[1]
bd=json.loads((run/(key+'-geometry.json')).read_bytes());s=bd['arm']
ss=disabled(sys.argv[2]) if len(sys.argv)>2 else initial
qa={n:actual(n,ss) for n in GR}
t=make_route(s,ss,bd)
labels,c=profile4(s,t);g=dryplant.makeplant(c)
print('profile', c.shape,'world',bd['contact_xy_yaw'],bd['place_xy'],'peaks',np.max(abs(g),0).round(3))
assert abs(np.diff(c[:,:6],n=2,axis=0)).max()<.00006
for ff,sf,bias in [(1,1,1),(.86,1.18,1.12),(.86,1.35,1.15)]:
 Q,V,U=dryplant.integrate(c,g,ff,sf,bias)
 E=abs(Q-c[:,:6])
 print('sensitivity',ff,sf,bias,'err',E.max(0).round(4),'speed',abs(V).max(0).round(3),'eff',abs(U).max(0).round(2),'label',labels[np.argmax(E[:,1])],flush=True)
 assert np.all(E.max(0)<np.array([.045,.045,.045,.068,.056,.05]))
 assert max(abs(V).max(0))<.90
 assert np.all(abs(U).max(0)<[6,19,15,4.6,3.2,2.8])
for name in [False,'look','preclose']:
 w=make_route(s,ss,bd,name)
 if name:
  a='high' if name=='look' else 'clear'
  x=samples([w[name],w[a]],.01)
 else:x=samples(list(w.values()),.009)
 if name==False:
  idx=[i for i,q in enumerate(x) if np.max(abs(q-w['grip']))<1e-5][0]
  end=[i for i,q in enumerate(x) if np.max(abs(q-w['drop']))<1e-5][0]
  x=np.concatenate([x[:idx],np.linspace(x[idx],np.r_[x[idx,:6],.50],14),x[idx:end],np.linspace(np.r_[x[end,:6],.50],x[end],14),x[end:]])
 print('checking',name,len(x),flush=True)
 result=cl.check_path(s,x,qa,True)
 for tag,d in dict(self=.001,other=.18,backstop=.04,table_body=.07,rear_wall=.022).items():
  assert result[tag][0]>d,(tag,result[tag])
 if not name: 
  x[idx+14:end+14,6]=.515
  result=cl.check_path(s,x[idx+14:end+14],qa,True)
  for tag,d in dict(self=.001,other=.18,backstop=.04,table_body=.07,rear_wall=.022).items():
   assert result[tag][0]>d,(tag,result[tag])
print('MODEL_GEOMETRY_OK')
