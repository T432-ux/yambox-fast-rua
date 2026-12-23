from fast_fit import *
from wrist_evidence import Wrist
def frameset(case,tag):
 side=case.split('-')[0]
 folder=p/'task'/case
 events=[json.loads(line[4:]) for line in (folder.parent/(case+'.log')).read_text().splitlines() if line.startswith("YAM ")]
 z=next(e['result'] for e in events if e['phase']=='vision' and e['tag']==tag)
 frames=sorted((folder/tag).glob('*.rgbd'))
 q=np.array(next(e['state'] for e in events if e['phase']==tag))
 wc=Wrist(frames[0].read_bytes(),side,mounts[side+'_camera_joint'])
 clouds=[]
 for f in frames:
  pc,v,co,wh=wc.sparse(f.read_bytes());a=pc[v&co]
  h=a@z['normal']+z['offset']
  clouds.append(a[(h>.008)&(h<.09)&(abs(a[:,0])<.08)&(abs(a[:,1])<.145)])
 pts=np.vstack(clouds)
 n=np.array(z['normal']);X=np.array([1.,0.,0.]);X=X-n*(n@X);X/=norm(X);Y=np.cross(n,X)
 fkc=grippose(side,q)
 top=xyz(fkc,pts)
 tcp=pose(side,q)[:3,3]
 return z,q,np.c_[(pts-[.000039,.000097,.14465])@X,(pts-[.000039,.000097,.14465])@Y,pts@n+z['offset']],top,xyz(fkc,[.000039,.000097,.14465]),np.array([fkc[:3,:3]@X,fkc[:3,:3]@Y])

def refine(before,case,reply,packet,key):
 bd=json.loads((run/(before+'-geometry.json')).read_text())
 s=bd['arm'];assert s==case.split('-')[0]
 raw=(p/packet).read_bytes()
 prop,sha=check_reply(reply,raw);assert prop.arm==s and norm(np.array(prop.object_xy)-bd['object_xy'])<14 and norm(np.array(prop.destination_xy)-bd['destination_xy'])<14
 assert norm(np.array(prop.destination_xy)-bd['rim'][:2])<15
 log=p/'task'/(case+'.log')
 events=[json.loads(row[4:]) for row in log.read_text().splitlines() if row.startswith('YAM ')]
 assert any(u['phase']=='transfer' and u['with_evidence']==False for u in events)
 assert events[-1]['phase']=='parked_disabled' and events[-2]['acknowledged']==7
 a,img=features(raw);assert len(a)==2 and np.max(abs(np.array(a)[:,:2]-np.array(bd['marks'])[:,:2]))<2.0
 mean,ang,uv,ratio=fit_object(Observations(raw),s,prop.object_xy)
 z,q,a,top,pt,xy=frameset(case,'grip');x,y,h=a.T
 old=bd['contact_xy_yaw'];assert norm(pt[:2]-old[:2])<.006
 choices=[]
 for t in np.arange(-.019,.01901,.001):
  measures=[]
  for yy in [t-.004,t,t+.004]:
   keep=(abs(y-yy)<.005)&(h>.014)
   if keep.sum()<145:break
   lo,hi=np.percentile(x[keep],[1,99])
   measures.append([hi-lo,(hi+lo)*.5,np.percentile(h[keep],94)])
  if len(measures)<3:continue
  w,c,height=np.array(measures).T
  if w.min()<.052 or max(abs(c))>.0075 or height.min()<.037:continue
  offset=np.array([np.median(c),t])
  delta=offset@xy
  if norm(delta)>.019 or np.max(abs(delta[:2]))>.0185:continue
  merit=min(w)-.11*abs(t)-.28*np.ptp(c)
  choices.append((merit,offset,delta,w,height))
 assert choices
 score,off,delta,width,hh=max(choices,key=lambda x:x[0])
 print('fit in mm (across, along, delta in left base, local width, sampled height)',*[np.round(a*1000,2) for a in (off,delta,width,hh)])
 v=np.array(old);v[:2]+=delta[:2]
 assert .405<v[0]<.438 and -.729<v[1]<-.701 and norm(v[:2]-mean)<.02
 bd.update(decision_sha=sha,packet_sha=hashbytes(raw),object_xy=prop.object_xy,destination_xy=prop.destination_xy,stamp=unpack(raw)[0]['time_ns'],contact_xy_yaw=v.round(5).tolist())
 print('new point',v.round(5))
 w=make_route(s,disabled('survey-1797847868.log'),bd)
 for k,q in w.items():print(k,q.round(3))
 (run/(key+'-geometry.json')).write_text(json.dumps(bd,indent=2))
 (run/(key+'-recovery.json')).write_text(json.dumps(dict(previous=before,previous_log_sha=hashbytes(log.read_bytes()),decision=reply,section_widths=width.tolist(),offset=delta.tolist(),choice='widest stable pad contact, unchanged grip constraints'),indent=2))
if __name__=='__main__':
 refine(*sys.argv[1:])
