from pathlib import Path
here=Path(__file__).resolve().parent
def replace(text,k,v):
 assert text.count(k)==1,k
 return text.replace(k,v)
s=(here/'control_local.py').read_text()
s=replace(s,"if plan['kind']=='pickup' and plan['side']=='left':worker.scene_now()","if plan['kind']=='pickup':worker.scene_now()")
s=replace(s,"need(releases[-1]['goal'][6]==.98 and abs(releases[-1]['state'][6]-.98)<.002,'opening failed')","requested=releases[-1]['goal'][6]\n     need(requested in (.98,round(plan['original'][side][6],6)) and .977<requested<=.98 and abs(releases[-1]['state'][6]-requested)<.002,'opening failed')")
s=replace(s,"original[6]=g0+.98*(g1-g0)","original[6]=g0+requested*(g1-g0)")
(here/'fast_control.py').write_text(s)
s=(here/'one_object.py').read_text()
s=replace(s,"grab= .391<x<.447 and .042<z<.15 and -.79<y<-.716","gx,gy,_=self.plan['vision_goal']['contact_xy_yaw']\n  grab= .391<x<.447 and .042<z<.15 and abs(y-gy)<.016 and abs(x-gx)<.016 and -.744<y<-.687")
s=replace(s,"grab= .357<x<.414 and .051<z<.157 and -.206<y<-.162","gx,gy,_=self.plan['vision_goal']['contact_xy_yaw']\n   grab= .357<x<.414 and .051<z<.157 and -.206<y<-.162 and abs(y-gy)<.016 and abs(x-gx)<.016")
s=replace(s,"need(self.side=='left','scene mismatch')","""bd=self.plan['vision_goal']
  need(bd['arm']==self.side and bd['restore'] and bd['model']=='Haodong082399/Fast-RUA-27B-RL','model identity')
  need(self.plan['used_session']=='1797846475','origin')
  auth=self.plan['proposal']
  need(auth['arm']==self.side and auth['restore'] and auth['action']=='pickup_plan','proposal')
  need(0<time.time()-self.plan['observation_ns']/1e9<240,'observation expired')
  i=1 if self.side=='right' else 0
  need(np.linalg.norm(np.array(auth['object_xy'])-bd['marks'][i][:2])<15 and np.linalg.norm(np.array(auth['destination_xy'])-bd['rim'][:2])<15,'point binding')""")
a=s.index('   for x0,x1,nlo,nhi')
b=s.index('   if len(ids)==3:',a)
s=s[:a]+"""   mask[:237]=0;mask[348:]=0;mask[:,:110]=0;mask[:,540:]=0
   n,labels,stats,cen=cv2.connectedComponentsWithStats(mask,connectivity=4)
   marks=sorted([(*cen[k],int(stats[k,4])) for k in range(1,n) if stats[k,4]>330])
   need(len(marks)==2,'change in object count')
   for (x,y,size),(cx,cy,expected) in zip(marks,bd['marks']):
    need(abs(size-expected)<expected*.15 and abs(x-cx)<2.6 and abs(y-cy)<2.6,'table layout changed')
   grey=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)[234:351,266:403]
   template=np.frombuffer(zlib.decompress(bytes.fromhex(self.plan['bowl_patch'])),np.uint8).reshape(grey.shape)
   need(np.mean(cv2.absdiff(template,grey))<3.8 and cv2.matchTemplate(grey,template,cv2.TM_CCOEFF_NORMED)[0,0]>.935,'bowl image changed')
""" +s[b:]
s=replace(s,"event('layout_checked',distinct_frames=3)","event('layout_checked',distinct_frames=3,policy=bd['model'],proposal=self.plan['proposal_sha'],pixel=auth['object_xy'],receptacle=auth['destination_xy'])")
s=replace(s,"while self.cmd[6]<.98-1e-9:","need(.977<self.home[6]<=.98,'unsupported rest opening')\n   while self.cmd[6]<self.home[6]-1e-9:")
s=replace(s,"self.jaw_step(min(.98,self.cmd[6]+.00057,self.q[6]+.0041))","self.jaw_step(min(float(self.home[6]),self.cmd[6]+.00057,self.q[6]+.0041))")
s=replace(s,"need(self.q[6]>.964 and abs(self.e[6])<.42,'not released')","need(self.q[6]>.964 and abs(self.e[6])<.42 and abs(self.q[6]-self.home[6])<.005,'not released')")
s=replace(s,'  floor=max(.515,min(.65,width/.095-.090))', '''  # No fixed grasp goal. Envelope and permitted foam compression are travel guards.
  floor=max(.495,width/.095-.090)
  soft_stop=False; increasing=0; free_load=[]
  if width-.094*floor<=.0016:
   event('no_supported_gap',width=width)
   return False
  event('seeking_contact',width=width,travel_guard=floor)''')
s=replace(s,'    if goal<=floor+1e-6:break','''    if .735<v<.788:free_load.append(eff)
    if goal<=floor+1e-6:break''')
s=replace(s,'     if v-goal>.0044 or eff>.471:break','''     if v-goal>.0044 or eff>.471:break
     if len(free_load)>10 and v<.72 and width-.094*v>.0016:
      baseline=float(np.median(free_load))
      recent=float(np.median(samples[-15:,2]))
      supported=(recent-baseline>.022 and load-baseline>.022 and eff-baseline>.018 and
                 .125<eff<.405 and .001<v-goal<.0039)
      increasing=increasing+1 if supported else 0
      if increasing>=5:
       soft_stop=True
       event('sustained_resistance',load=recent,baseline=baseline,opening=v)
       break''')
s=replace(s,'    if goal<.74:speed=.000255','''    if goal<.74:speed=.000255
    if width>=.094*v and eff>.185:speed=min(speed,.00020)''')
s=replace(s,'self.cmd[6]<=floor+.0003 and self.q[6]>.505','(soft_stop or self.cmd[6]<=floor+.0003) and self.q[6]>.505')
s=replace(s,'floor=floor,stopped=resisted,','floor=floor,soft_stop=soft_stop,stopped=resisted,')
(here/'fast_pickup.py').write_text((here/'wrist_evidence.py').read_text()+s)
s=(here/'left_final.py').read_text().split("if __name__")[0]
s=s.replace('from moved_pick import *','from fast_fit import *\nimport zlib\ndef ref(s):return homes[s].copy()\nstart=initial\ndef trace(s,ss,air):return make_route(s,ss,bd,air)')
s=s.replace('1797842130','1797846475').replace("plan['plane']=[.01428,-.02072,.0022]","plan['plane']=DT[s][1]")
s=replace(s," (p/(plan['name']+'.json')).write_text(json.dumps(plan,allow_nan=False))",""" plan['vision_goal']=bd
 raw=(p/capture).read_bytes()
 a,h=check_reply(decision,raw)
 assert a.arm==s and a.restore
 assert norm(np.array(a.object_xy)-bd['object_xy'])<13 and norm(np.array(a.destination_xy)-bd['destination_xy'])<14
 _,_,uv,_=fit_object(Observations(raw),s,a.object_xy)
 marks,src=features(raw)
 assert len(marks)==2 and np.max(abs(np.array(marks)[:,:2]-np.array(bd['marks'])[:,:2]))<2.3
 assert norm(np.array(bd['rim'][:2])-a.destination_xy)<15
 plan['bowl_patch']=zlib.compress(cv2.cvtColor(src,cv2.COLOR_RGB2GRAY)[234:351,266:403].tobytes()).hex()
 plan['proposal']=asdict(a);plan['proposal_sha']=h
 plan['observation_ns']=unpack(raw)[0]['time_ns']
 assert (run/(source+'-check.log')).read_text().strip().endswith('MODEL_GEOMETRY_OK')
 (p/(plan['name']+'.json')).write_text(json.dumps(plan,allow_nan=False))""")
s+="""
if __name__=='__main__':
 source,tag,log,rhist,lhist,decision,capture=sys.argv[1:]
 bd=json.loads((run/(source+'-geometry.json')).read_bytes())
 assert bd['decision_sha']==hashbytes((run/(source+'.json')).read_bytes())
 assert set(bd)-{'recovery'}==set(('model','decision_sha','packet_sha','arm','object_xy','destination_xy','restore','stamp','marks','contact_xy_yaw','rim','place_xy'))
 prepare(bd['arm'],tag,log,{'right':rhist,'left':lhist},False)
"""
(here/'fast_form.py').write_text(s)
s=(here/'full_loop.py').read_text().replace('pickup_local.py','fast_pickup.py').replace('control_local.py','fast_control.py')
(here/'fast_mock.py').write_text(s)
# Keep old fixed pad positions as a disagreement fixture. For moving jaws the simulated contact follows actual aperture.
s=s.replace("pads=[-.024,.023]","pads=[-.024,.023] if stop=='mismatch' else [-.046*worker.q[6],.046*worker.q[6]]")
s=s.replace("stop in ('soft','slip')","stop in ('soft','slip','mismatch')")
s=s.replace("  ev=dict(events)","  ev=dict(events)\n  if stop=='soft':assert 'sustained_resistance' in ev and ev['contact']['soft_stop'] and abs(ev['contact']['requested']-.515)>.001\n  if stop=='mismatch':assert ev['contact']['soft_stop'] and not ev['contact']['accepted']")
(here/'fast_mock.py').write_text(s)
