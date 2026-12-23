from target_dev import *
from ik_dev import *
run=p/'bread/1797842130597940346'
start={t['side']:t for t in [json.loads(line[4:]) for line in (p/'survey-1797842130.log').read_text().splitlines() if line.startswith('YAM ')]}
q0={s:np.array(t['pos']) for s,t in start.items()}
def initial_measure():
 fs=frames(q0);ob,d,img=burst(run)
 k=np.array(ob.camera("head")["K"]);top=fs['top_camera']
 for s in ['right','left']:
  w=s+'_wrist';K=np.array(ob.camera(w)['K']);wc=fs[s+'_camera']
  u=target(img['head'],390 if s=='right' else 135,255,500 if s=='right' else 239,345)
  print(s,'from head')
  v,xs=np.where(u)
  print('pixels',len(v),np.array([xs.min(),v.min(),xs.max(),v.max()]),[xs.mean(),v.mean()])
  for z0 in ([.04,.06,.08] if s=='right' else [.03,.055,.08]):
   rays=np.c_[xs,v,np.ones(len(xs))]@np.linalg.inv(k).T@top[:3,:3].T
   pts=top[:3,3]+rays*((z0-top[2,3])/rays[:,2])[:,None]
   print('z',z0,cv2.minAreaRect(pts[:,:2].astype('f4')))
  print('top-depth',np.nanpercentile(cloud(k,top,d['head'])[u],[10,50,90],axis=0))
  print('initial-tcp',pose(s,q0[s])[:3,3])
  print('pad projection',proj(k,top,xyz(fs[s+'_gripper'],[[-.0465,0,.145],[.0465,0,.145]])).round(2))
  mask=target(img[w],20,228,598,472)
  pc=cloud(K,wc,d[w]);x,y,z=pc.transpose(2,0,1)
  yy,xx=np.indices(mask.shape)
  ground=(z>-.05)&(z<.075)&~binary_dilation(mask,iterations=11)&(d[w]<.49)&(d[w]>.15)&(x<.525)&(x>.31)
  print('ground',ground.sum())
  coeff,res,frac=fit(pc[ground])
  print('plane',coeff,'err',res,'inliers',frac)
  a=pc[mask & (d[w]<.5)&(d[w]>.17)&np.isfinite(z)&(z<.14)&(z>-.03)]
  h=a[:,2]-np.c_[a[:,:2],np.ones(len(a))]@coeff
  a=a[(h>.009)&(h<.105)]
  print('x y z',np.percentile(a,[1,50,99],axis=0),'h',np.percentile(h,[2,50,95,99]))
  p2=proj(k,top,a);print('reproj',np.percentile(p2,[1,50,99],axis=0))
  for theta in ([.65,.75,.82,.90,1.,1.1] if s=='right' else [-.12,0,.05,.1,.2]):
   r=R.from_euler('Z',theta).as_matrix();b=a@r
   mn,mx=np.percentile(b,[.7,99.3],axis=0);ctr=r@((mn+mx)*.5)
   print('r',theta,'span',(mx-mn).round(4),'center',ctr.round(4),'table',round(coeff@np.r_[ctr[:2],1],4))
 print('bowl')
 for z in [.03,.06,.08,.09]:
  print(z,plane_pt(k,top,[331,291],z),plane_pt(k,top,[368,291],z))
if __name__=='__main__':initial_measure()
