from clearance_dev import *
import sys,hashlib
s=sys.argv[1]; name=s+'-'+sys.argv[2];params=([.429,-.772,.034,.30] if s=='right' else [.395,-.12,.027,.22])
w=path(s,*params,apron=.13)
ref=joints()[s].copy()
ref[6]=(.99912415152 if s=='right' else .998186038)
rr=joints('1797828229')[s]
q=samples(w[:2],.012)
q[:,6]=1.
cl=check_path(s,q,joints(),True)
for k,minimum in dict(other=.23,bowl=.10,backstop=.045,bread_body=.070,table_pad=.085,table_body=.12,rear_wall=.020,self=.002).items():
 if cl[k][0]<minimum:raise ValueError((k,cl[k]))
apron=w[1][:6];ap=pose(s,apron)
assert norm(ap[:3,3]-np.r_[params[:2],.13])<.0001
assert np.all(q[:,:6]>angles[:,0]) and np.all(q[:,:6]<angles[:,1])
plan=dict(name=name,side=s,kind='survey',speed=.25,apron=apron.tolist(),approved=np.round(apron,7).tolist(),reference_raw=rr.tolist(),reference=ref.tolist())
print(name,'survey only',plan['approved'])
(p/(name+'.json')).write_text(json.dumps(plan,allow_nan=False))
