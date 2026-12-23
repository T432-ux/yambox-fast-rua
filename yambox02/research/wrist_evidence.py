"""Single-pair wrist measurements. No robot imports."""
import numpy as np,cv2,pyrealsense2 as rs
import json,zlib,math,time
cv2.setNumThreads(1)
class Wrist:
 def __init__(self,raw,role,mount):
  self.role=role;self.mount=np.array(mount)
  self.K=None;md,_,_=self.blocks(raw)
  info=rs.intrinsics()
  info.width=640;info.height=480
  info.fx=md['K'][0][0];info.fy=md['K'][1][1]
  info.ppx=md['K'][0][2];info.ppy=md['K'][1][2]
  info.model=rs.distortion.inverse_brown_conrady
  info.coeffs=md['distortion']
  # Retain the original table samples, plus three interleaved grids of native pixels.
  stride=2 if role=='left' else 4
  yy,xx=np.mgrid[12:476:stride,24:616:stride]
  self.yy=yy.ravel();self.xx=xx.ravel()
  self.regular=len(self.xx)
  if role=='left':
   yi,xi=np.mgrid[294:476,91:551]
   added=(yi%2==1)|(xi%2==1)
   self.yy=np.r_[self.yy,yi[added]]
   self.xx=np.r_[self.xx,xi[added]]
  raw_rays=np.array([rs.rs2_deproject_pixel_to_point(info,[float(i),float(j)],1.) for i,j in zip(self.xx,self.yy)])
  self.rays=raw_rays@self.mount[:3,:3].T
  self.off=self.mount[:3,3]
  self.align=np.array([[x,y,.147] for x in (-.052,.052) for y in (-.0085,.0085)])
 def blocks(self,raw):
  i=int.from_bytes(raw[:4],'big')+4
  meta=json.loads(raw[4:i])
  for role in ('top','left','right'):
   md=meta['cameras'][role]
   if role==self.role:
    if (md['width'],md['height'],md['model'],md['aligned'])!=(640,480,'inverse_brown_conrady',True):raise ValueError('D405 stream')
    cal=[md[k] for k in ('K','scale','distortion')]
    if self.K is None:self.K=cal
    if self.K!=cal:raise ValueError('intrinsics changed')
    return md,raw[i:i+md['jpeg']],raw[i+md['jpeg']:i+md['jpeg']+md['z16']]
   i+=md['jpeg']+md['z16']
  raise ValueError('missing camera')
 def sparse(self,raw):
  md,jpg,blob=self.blocks(raw)
  image=cv2.imdecode(np.frombuffer(jpg,np.uint8),cv2.IMREAD_COLOR)
  B,G,R=image[self.yy,self.xx].astype(np.float32).T
  zo=np.frombuffer(zlib.decompress(blob),'<u2').reshape(480,640)[self.yy,self.xx]*md['scale']
  pc=self.rays*zo[:,None]+self.off
  valid=(zo>.071)&(zo<.39)&(pc[:,2]>.082)
  color=(R>54)&(R>1.54*B)&(G>1.07*B)
  white=(B>38)&(B>.68*R)&(G>.75*R)&(B<1.3*R)
  return pc,valid,color,white
 def plane(self,raw,expected,tol=.026):
  pc,valid,color,white=self.sparse(raw)
  # Input and output plane n*x + offset in meters, pointing away from the table.
  n,d=expected
  x,y,z=pc.T
  bg=valid&white&(abs(x)<.161)&(abs(y)<.167)&(abs(pc@n+d)<tol)
  bg&=(z>.15)|(abs(x)>.077)
  bg[self.regular:]=False
  b=pc[bg]
  if len(b)<380:raise ValueError(('no plane',len(b)))
  keep=np.arange(len(b))
  for t in [.005,.003]:
   p1=b[keep]
   sums=p1.mean(0);x0=p1-sums
   normal=np.linalg.eigh(x0.T@x0)[1][:,0]
   if normal@n<0:normal=-normal
   offset=-(normal@sums)
   delta=abs(b@normal+offset)
   keep=np.flatnonzero(delta<t)
   if len(keep)<340:raise ValueError('poor plane')
  pp=b[keep]
  if np.ptp(pp[:,0])<.109 or np.ptp(pp[:,1])<.065 or len(keep)<len(b)*.68:raise ValueError('plane support')
  h=pc@normal+offset
  bread=valid&color&(h>.006)&(h<.11)&(abs(x)<.088)&(abs(y)<.145)
  near=bread&(abs(y)<.017)&(z<.1480)&(z>.082)
  v=np.percentile(x[near],[1.25,98.75]) if near.sum()>28 else np.array([0.,0.])
  hx=normal@np.array([.000039,.000097,.14465])+offset
  limits=self.align@normal+offset
  edges=[int(np.sum(near&(x<-.017))),int(np.sum(near&(x>.017)))]
  return dict(points=int(len(keep)),edges=edges,residual=float(np.median(delta)),normal=normal.tolist(),offset=float(offset),cos=float(n@normal),
              correction=float(hx-(n@np.array([.000039,.000097,.14465])+d)),tcp=float(hx),low=float(limits.min()),high=float(limits.max()),
              count=int(bread.sum()),height=float(np.percentile(h[bread],96)) if bread.sum()>40 else 0.,
              spread=np.percentile(x[bread],[1.5,98.5]).tolist() if bread.sum()>40 else [0.,0.],pads=v.tolist(),at=int(near.sum()))
 def between(self,raw,g):
  pc,valid,color,_=self.sparse(raw)
  x,y,z=pc.T
  # A captured object must move with the tool and occupy the space between the tips.
  mask=valid&color&(np.abs(x)<min(.040,.042*g))&(abs(y)<.048)&(z>.082)&(z<.158)
  return int(mask.sum()),float(np.median(z[mask])) if mask.sum() else .0
