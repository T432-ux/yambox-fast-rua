from yambox02.observe import *
import statistics as stats
base=HERE/'local'
cal_id=check(current())['calibration_id']
records=[];elapsed=[];duplicates=0;prior={};start=time.monotonic()
for index in range(180):
 t=time.monotonic()
 raw=fetch()
 elapsed.append((time.monotonic()-t)*1000)
 m,obs=decode(raw,cal_id)
 if len(obs)!=3 or m['source']!='rgbd':
  print('Incomplete',index,m['source'],m['reason'],flush=True);time.sleep(.12);continue
 if prior and any(v.info["rgb_n"]<=prior[k]["rgb_n"] or v.info["depth_n"]<=prior[k]["depth_n"] for k,v in obs.items()): 
  duplicates+=1;time.sleep(.08);continue
 prior={k:v.info for k,v in obs.items()}
 data={'n':index,'bytes':len(raw),'time_ns':m['time_ns'],'ms':elapsed[-1]}
 for k,v in obs.items():
  z=v.depth()
  c=v.info
  data[k]={'coverage':round(100*np.mean(z>0),4),'range_coverage':round(100*np.mean((z>=.07)&(z<=.5)),4),'median_mm':float(np.median(z[z>0])*1000) if np.any(z>0) else None,'delta_ms':abs(c["rgb_ms"]-c["depth_ms"]),'rgb_n':c["rgb_n"],'depth_n':c["depth_n"],'clock':c['clock'],'rgb_ms':c['rgb_ms']}
 if all(o.info['clock']=='global_time' for o in obs.values()):
  data['skew']=float(np.ptp([v.info["rgb_ms"] for v in obs.values()]))
 records.append(data)
 time.sleep(max(0,.105-(time.monotonic()-t)))
def pct(v):
 return np.percentile(v,[5,50,95]).round(3).tolist() if len(v) else []
dt=time.monotonic()-start
result={'calibration':cal_id,'unique_sets':len(records),'elapsed_s':round(dt,3),'duplicates':duplicates,'request_p5_50_95_ms':pct(elapsed),'skew_ms_p5_50_95':pct([d["skew"] for d in records if 'skew' in d]),'size':pct([d["bytes"] for d in records]),'max_pair_delta_ms':round(max(d[k]['delta_ms'] for d in records for k in ROLES),4)}
for k in ROLES:
 result[k]={field:pct([d[k][field] for d in records]) for field in ['coverage','range_coverage','median_mm']}
 result[k]['frames_per_s']=round(1000*(records[-1][k]['rgb_n']-records[0][k]['rgb_n'])/(records[-1][k]['rgb_ms']-records[0][k]['rgb_ms']),3)
print(json.dumps(result,indent=2));(base/'assessed.json').write_text(json.dumps({'records':records,'summary':result},indent=2)); print(save(raw))
