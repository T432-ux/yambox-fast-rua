from scene_geometry import *
from scipy.spatial import cKDTree
from scipy.ndimage import median_filter
import warnings
def burst(folder):
 files=sorted(folder.glob('*.rgbd'))
 data=[Observations(f.read_bytes()) for f in files]
 zs={}
 frames={}
 for cam in CAMS:
  with warnings.catch_warnings():
   warnings.filterwarnings('ignore',message='All-NaN slice encountered')
   zs[cam]=np.nanmedian(np.stack([o.depth(cam) for o in data]),axis=0)
  frames[cam]=np.median(np.stack([o.image(cam) for o in data]),axis=0).astype(np.uint8)
 return data[-1],zs,frames
def fit(pts):
 a=np.c_[pts[:,:2],np.ones(len(pts))]
 keep=np.ones(len(pts),bool)
 for i in range(8):
  x=np.linalg.lstsq(a[keep],pts[keep,2],rcond=None)[0]
  err=pts[:,2]-a@x
  keep=abs(err)<max(.003,np.median(abs(err))*2.5)
 return x,np.percentile(abs(err),[50,75,90,95,99]),np.mean(keep)
def span(a):
 print('low-high',np.percentile(a,[1,99],axis=0).round(4))
 for orient in np.arange(-.4,.81,.1):
  r=R.from_euler('z',orient).as_matrix()
  q=a@r;mn,mx=np.percentile(q,[.8,99.2],axis=0)
  print(round(orient,2),'d ',np.round((mx-mn)*1000,1),'center ',np.round(r@((mn+mx)/2)*1000,1))
def analyze(s,folder,frame):
 f,d,img=burst(folder)
 w=s+'_wrist'; wc=frame[s+'_camera'];hc=frame['top_camera']
 K=np.array(f.camera(w)['K']);H=np.array(f.camera('head')['K'])
 z=d[w];coords=cloud(K,wc,z);mask=target(img[w],143,240,490,440)
 ys,xs=np.indices(z.shape)
 keep=(z<.5)&(z>.07)&(coords[:,:,2]>-.060)&(coords[:,:,2]<.080)&(xs>141)&(xs<484)&(ys>323)
 v=coords[keep&~binary_dilation(mask,iterations=12)]
 pars,error,quality=fit(v)
 print(s,'table',pars,'quantiles',error,'fraction',quality)
 a=coords[mask&np.isfinite(z)&(z<.4)&(z>.19)]
 a=a[(a[:,2]<.10)&(a[:,2]>-.025)]
 h=a[:,2]-np.c_[a[:,:2],np.ones(len(a))]@pars
 print(s,'above surface',np.percentile(h,[.2,1,2,10,50,90,95,99,99.9]))
 span(a[(h>.012)&(h<.100)])
 mh=target(img['head'],130 if s=='left' else 404,252,254 if s=='left' else 500,345)
 print('head center',np.where(mh)[1].mean(),np.where(mh)[0].mean())
 observed=proj(H,hc,a)
 print('wrist to head min-max',np.percentile(observed,[.5,99.5],axis=0))
 yy,xx=np.where(mh)
 adj=np.c_[xx,yy,np.ones_like(xx)]@np.linalg.inv(H).T@hc[:3,:3].T
 for zz in [.02,.04,.06]:
  pts=hc[:3,3]+adj*((zz-hc[2,3])/adj[:,2])[:,None]
  rect=cv2.minAreaRect(pts[:,:2].astype('f4'))
  print('plane',zz,'minrect',np.round(rect[0],4),np.round(rect[1],4),round(rect[2],2))
 print('head depth estimate',np.round(np.nanpercentile(cloud(H,hc,d['head'])[mh],[5,50,95],axis=0),4))
if __name__=='__main__':
 for s in ('right','left'):analyze(s,p/'bread/1797828478624903254',frames(joints()))
