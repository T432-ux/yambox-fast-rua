from route4 import *
def release(q2=1.885):
 for q3,q4 in [(2.265,-1.56)]:
  a=np.array([.774,q2,q3,q4,-.043,.014,.98])
  b=np.array([.536,1.48,1.78,-1.15,-.022,.006,.98])
  for c in [b,np.array([.27,1.07,1.24,-.9,-.04,.01,.98]),ref('right')]:
   aa=dryplant.samples_path(a,c,.235)
   tc=np.array([pose('right',q)[:3,3] for q in aa])
   gs=dryplant.makeplant(aa)
   print(q2,c[1].round(3),len(aa),np.max(abs(np.diff(aa[:,1])))*100,round(np.linalg.norm(np.diff(tc,axis=0),axis=1).max()*100,3),end=' ')
   for f,bias in [(1,1),(1.18,1.12),(1.35,1.15)]:
    q,v,u=dryplant.integrate(aa,gs,.86,f,bias)
    e=abs(q-aa[:,:6])[:,1]
    print(f' {e.max():.4f} @{e.argmax()/100:.1f}',end='')
   print(flush=True)
if __name__=='__main__':
 for v in (1.965,1.88,1.838):release(v)
