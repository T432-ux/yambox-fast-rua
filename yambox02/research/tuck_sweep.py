from fast_fit import *
import concurrent.futures
key='r1-feedback'
bd=json.loads((run/(key+'-geometry.json')).read_text());ss=disabled('survey-1797847868.log')
s='right'
def probe(data):
 offset,tilt,tuck,turn=data
 adj=bd.copy()
 v=np.array(bd['contact_xy_yaw'])
 v[:2]-=np.array([.963,.270])*offset
 adj['contact_xy_yaw']=v.tolist()
 w=make_route(s,ss,adj)
 rx,ry=bd['place_xy'];a=w['drop'].copy()
 a[:6]=ik(s,aim(s,[rx,ry,.201],None,tilt))
 w['drop']=a; 
 for k,b in zip(['tuck','retract','near','rest'],returnway(s,a,homes[s])):w[k]=np.r_[b,a[6]]
 w['tuck'][2]=2.286;w['tuck'][3]=-1.597;w['retract'][2]=2.268;w['retract'][3]=-1.572;w['retract'][1]=turn
 labels,c=profile4(s,w)
 g=dryplant.makeplant(c)
 Q,V,U=dryplant.integrate(c,g,.86,1.35,1.15)
 e=abs(Q-c[:,:6]);en=e[:,1];y=np.where(en==en.max())[0][0]
 print(data,'q2',w['grip'][1].round(3),w['drop'][1].round(3),'error',en.max().round(5),labels[y],'other',round(np.max(e[:,[0,2,3,4,5]]),4),'eff',round(abs(U[:,1]).max(),2),'q4max',round(max(c[:,3]),3),flush=True)
if __name__=='__main__':
 trials=[(d,t,0,1.58) for d in [0,.004,.007] for t in [40,42.3,45,47,49]]
 with concurrent.futures.ProcessPoolExecutor(6) as pool:list(pool.map(probe,trials))
