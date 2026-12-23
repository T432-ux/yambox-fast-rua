"""Offline envelope check. A fitted friction sensitivity model only; no hardware imports."""
from arc2 import *
def samples_path(a,b,rate=.22,period=.010,kind='ramp'):
 n=max(1,int(np.ceil(np.max(np.abs(b[:6]-a[:6]))/.003)))
 poses=np.array([pose(S,q)[:3,3] for q in np.linspace(a,b,n+1)])
 d=max(abs(a[:6]-b[:6]))
 vcap=.065/(np.linalg.norm(np.diff(poses,axis=0),axis=1).max()*n+1e-8)
 spd=min(rate,max(1e-5,vcap*d))
 ramp=.1
 t=max(d/(spd*(1-ramp)),np.sqrt(np.pi*d/(2*.52*ramp*(1-ramp))),np.cbrt(np.pi**2*d/(2*1.9*ramp*ramp*(1-ramp))),.7)
 u=np.linspace(0,1,int(np.ceil(t/period))+1)
 x=np.minimum(u,1-u)
 frac=np.where(x<ramp,(x-ramp/np.pi*np.sin(np.pi*x/ramp))/(2*(1-ramp)),(x-ramp/2)/(1-ramp))
 a1=np.where(u<.5,frac,1-frac)
 return a+(b-a)*a1[:,None]
S='right'
def profile(s,goals):
 global S
 S=s;names=list(goals.keys());last=goals[names[0]];name=[];allq=[]
 for n in names[1:]:
  a=samples_path(last,goals[n],rate=.06 if n in ['depart','rest'] else .235)
  a=np.concatenate([a,np.tile(a[-1],(140 if n=='above' else 40,1))])
  allq.append(a);name+=[n]*len(a)
  last=goals[n]
 return np.array(name),np.vstack(allq)
def makeplant(A):
 return np.array([gravity(q) for q in A])[:,:6]
def friction(g,spd,fx=1.):
 load=np.abs(g);f=np.array([.43,.78,.86,.11,.07,.091])+np.array([0,.100,.083,.034,.04,.06])*load
 st=np.array([.62,1.12,1.23,.153,.101,.135])+np.array([0,.147,.12,.05,.05,.08])*load
 return fx*(f+(st-f)*np.exp(-(spd/.023)**2))
def integrate(cmd,gs,ff=1.,sf=1.,bias=1.,period=.01):
 q=cmd[0,:6].copy();v=q*0;X=[];V=[];U=[];dt=.002
 inertia=np.array([.45,.55,.38,.045,.028,.012]);damp=np.array([.35,.47,.41,.08,.06,.062])
 mult=np.array([.00,.074,.148,-.05,.00,.00])*bias
 for i,(target,g) in enumerate(zip(cmd[:,:6],gs)):
  planned=np.zeros(6) if i==0 else (target-cmd[i-1,:6])/period*ff
  for j in range(5):
   u=(target-q)*hw_kp+(planned-v)*hw_kd
   drive=u-g*mult
   nextv=v+dt/inertia*(drive-damp*v)
   v=np.sign(nextv)*np.maximum(0,abs(nextv)-dt/inertia*friction(g,v,sf))
   q+=dt*v
  X.append(q.copy());V.append(v.copy());U.append(u+g)
 return np.array(X),np.array(V),np.array(U)
def checks(s,waypoints):
 names,command=profile(s,waypoints);gs=makeplant(command)
 print('total s',len(names)/100,'peak standard gravity',abs(gs).max(0).round(2))
 for ff,sf,bias in [(0,1,1),(1,1,1),(1,1.18,1.12),(1,1.35,1.15)]:
  Q,V,U=integrate(command,gs,ff,sf,bias);E=abs(Q-command[:,:6])
  print(ff,sf,bias,'error',E.max(0).round(4),'v',abs(V).max(0).round(2),'eff',abs(U).max(0).round(1),'finish',E[-1].round(4))
  if sf==1 and ff:
   for n in list(waypoints)[1:]:
    m=names==n;xyzs=np.stack([pose(s,q)[:3,3] for q in Q[m]])
    print(' ',n,m.sum()/100,'e',np.max(E[m,:],0).round(3),'vmax',round(np.max(np.linalg.norm(np.diff(xyzs,axis=0),axis=1))/.01,3),'end',xyzs[-1].round(3))
if __name__=='__main__':
 checks(S,survey(S))
