from pathlib import Path
folder=Path(__file__).resolve().parent
source=(folder/'fast_setup1.snapshot').read_text()
edits="""s=replace(s,'  floor=max(.515,min(.65,width/.095-.090))', '''  # No fixed grasp goal. Envelope and permitted foam compression are travel guards.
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
s=replace(s,'  event(\'contact\',accepted=ok or deform,floor=floor,stopped=resisted,','  event(\'contact\',accepted=ok or deform,floor=floor,soft_stop=soft_stop,stopped=resisted,')
"""
edits=edits.replace("s=replace(s,'  event('contact',accepted=ok or deform,floor=floor,stopped=resisted,','  event('contact',accepted=ok or deform,floor=floor,soft_stop=soft_stop,stopped=resisted,')","s=replace(s,'floor=floor,stopped=resisted,','floor=floor,soft_stop=soft_stop,stopped=resisted,')")
source=source.replace("(here/'fast_pickup.py').write_text",edits+"(here/'fast_pickup.py').write_text")
(folder/'fast_setup.py').write_text(source)
