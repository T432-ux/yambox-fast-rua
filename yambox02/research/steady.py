from pathlib import Path
folder=Path(__file__).resolve().parent
def swap(s,a,b):
 assert s.count(a)==1,a
 return s.replace(a,b)
# Dense, native sampling confined to the tip ROI; leave the independent plane fit untouched.
s=(folder/'fast_pickup.py').read_text()
s=swap(s,"  if role=='left':\n   yi,xi=np.mgrid[294:476,91:551]\n   added=(yi%2==1)|(xi%2==1)","  if role in ('left','right'):\n   yi,xi=np.mgrid[280:476,82:550]\n   added=(yi%stride!=12%stride)|(xi%stride!=24%stride)")
s=swap(s,'   return False\n  event(\'seeking_contact\'',"""   self.jaws=None
   return False
  event('seeking_contact'""")
s=swap(s,'      if increasing>=5:',"""      if increasing>=5:""")
s=swap(s,'       soft_stop=True\n       event(\'sustained_resistance\',load=recent,baseline=baseline,opening=v)\n       break',"""       event('sustained_resistance',load=recent,baseline=baseline,opening=v)
       # Separate moving friction from static contact. Hold before taking each tiny step.
       self.pub.clear('settle jaw')
       pause_start=mono();stop_load=max(.145,baseline+.03)
       if stop_load>=.32:break
       while mono()-pause_start<1.65 and mono()-timer<19.:
        self.rest(.095)
        val=float(self.e[6]);lag=float(self.q[6]-self.cmd[6])
        if val>.405 or lag>=.0039 or abs(self.v[6])>=.025:break
        if val>stop_load and lag>.001:
         self.rest(.14)
         if (max(.125,baseline+.018)<self.e[6]<.405 and .001<self.q[6]-self.cmd[6]<.0039
             and abs(self.v[6])<.025):
          soft_stop=True;break
         continue
        if self.cmd[6]<=floor+1e-6 or lag<-.0002:break
        self.jaw_step(max(floor,self.cmd[6]-.00020,self.q[6]-.00390))
       event('settled_resistance',opening=float(self.q[6]),effort=float(self.e[6]),stable=soft_stop)
       break""")
(folder/'steady_pick.py').write_text(s)
s=(folder/'fast_mock.py').read_text().replace('fast_pickup.py','steady_pick.py')
s=s.replace("stop in ('soft','slip','mismatch')","stop in ('soft','slip','mismatch','relax')")
s=swap(s,"q[6]=r.target[6]+.00220","""q[6]=r.target[6]+.00220
   if stop=='relax' and 'sustained_resistance' in dict(events):
    first=dict(events)['sustained_resistance']['opening']-.00220
    q[6]=min(q[6],first+.00108)""")
s=s.replace("stop in ('success','soft')","stop in ('success','soft','relax')")
s=swap(s,"  if stop=='soft':assert","  if stop=='relax':assert ev['settled_resistance']['stable'] and ev['settled_resistance']['opening']<ev['sustained_resistance']['opening']\n  if stop=='soft':assert")
s=swap(s,"pads=[-.027,.027] if phase=='closing' else [-.031,.031]","pads=([-.018,.018] if stop=='mismatch' else [-.046*worker.q[6],.046*worker.q[6]]) if phase=='closing' else [-.031,.031]")
(folder/'steady_mock.py').write_text(s)
