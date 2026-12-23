import json
import numpy as np,cv2
from pathlib import Path
from scipy.spatial.transform import Rotation as R
from scipy.optimize import least_squares
from xml.etree import ElementTree as ET
from yambox02.station import current,check,HERE
from yambox02.fast_rua import Observations,CAMS
from yambox02.observe import decode
p=HERE/'local'
folder=current()
info=check(folder)
station=json.loads((p/'station-client.json').read_bytes())
xml=ET.parse(folder/'yambox.urdf').getroot()
np.set_printoptions(suppress=True,precision=5)
def vec(s):return np.fromstring(s,sep=" ")
def mat(r=np.eye(3),t=(0,0,0)):
 m=np.eye(4);m[:3,:3]=r;m[:3,3]=t;return m
def origin(e):
 t=e.find("origin")
 return mat(R.from_euler('xyz',vec(t.get('rpy'))).as_matrix(),vec(t.get('xyz')))
def xyz(t,pts):return np.array(pts)@t[:3,:3].T+t[:3,3]
def inv(t):return mat(t[:3,:3].T,-t[:3,:3].T@t[:3,3])
def norm(v):return np.linalg.norm(v)
mounts={j.get('name'):origin(j) for j in xml.findall('joint')}
bases={'left':np.eye(4),'right':mounts['right_base_joint']}
tcp=mat(R.from_quat(np.roll(station['kinematics']['tcp_quat_wxyz'],-1)).as_matrix(),station['kinematics']['tcp_translation_m'])
axes={j.get('name'):vec(j.find('axis').get('xyz')) for j in xml.findall('joint') if j.get('type')!='fixed'}
def sign(side):return 1 if side=='left' else -1
angles=np.array([[float(xml.find("joint[@name='left_joint%d']/limit"%i).get(x)) for x in ['lower','upper']] for i in range(1,7)])
def fk(side,q,w=.094):
 tr=bases[side].copy()
 links={side+'_base':tr}
 for i in range(6):
  k=side+'_joint'+str(i+1)
  tr=tr@mounts[k]@mat(R.from_rotvec(axes[k]*q[i]).as_matrix())
  links[side+('_link'+str(i+1) if i<5 else '_gripper')]=tr
 for i,lr in [(7,'left'),(8,'right')]:
  k=side+'_joint'+str(i)
  links[side+'_tip_'+lr]=tr@mounts[k]@mat(t=axes[k]*(w*.5))
 return links|{side+'_camera':tr@mounts[side+'_camera_joint'],side+'_tcp':tr@tcp}
def joints(when=None):
 if when is None:
  rows=[json.loads(t[4:]) for t in (p/'baseline.log').read_text().splitlines() if t.startswith('YAM ')]
  return {r['side']:np.array(r['pos']) for r in rows}
 q=json.loads((p/f'joints-{when}.json').read_text())
 return {s:np.median(q[s]['xout'],axis=0) for s in ('right','left')}
def scene(name="scene-check.json"):
 packet=Path(json.loads((p/name).read_text())['saved']).read_bytes()
 obs=Observations(packet)
 return obs
def frames(q):
 return {'top_camera':mounts['top_camera_joint']}|{k:v for s in bases for k,v in fk(s,q[s]).items()}
def mesh_data():
 import trimesh
 return {e.get('name'):trimesh.load_mesh(folder/e.find('visual/geometry/mesh').get('filename')).apply_transform(origin(e.find('visual'))) for e in xml.findall('link') if e.find('visual') is not None}
def proj(k,pose,points):
 pts=xyz(inv(pose),points)
 pix=pts@k.T
 return pix[...,:2]/pix[...,2:]
def unproj(k,pose,uv,d):
 return xyz(pose,np.linalg.inv(k)@np.r_[uv,1.]*d)
def plane_pt(k,pose,uv,z=0):
 ray=pose[:3,:3]@np.linalg.inv(k)@np.r_[uv,1.]
 return pose[:3,3]+ray*(z-pose[2,3])/ray[2]
def cloud(k,pose,z):
 v,u=np.indices(z.shape)
 return xyz(pose,z[...,None]*(np.stack([u,v,np.ones_like(u)],-1)@np.linalg.inv(k).T))
if __name__=='__main__':
 q=joints();fr=frames(q);ob=scene();me=mesh_data()
 k=np.array(ob.camera('head')['K']);top=fr['top_camera']
 print('K',k,'top',top)
 for side in bases:
  print(side,q[side])
  print(fr[side+'_gripper'])
  print('tcp',fr[side+'_tcp'][:3,3],'proj',proj(k,top,fr[side+'_tcp'][:3,3]))
  print('wrist',fr[side+'_camera'])
  for link,t in fk(side,q[side]).items():
   if link not in me:continue
   vertices=xyz(t,me[link].vertices)
   pix=proj(k,top,vertices)
   print(link,vertices.min(0),vertices.max(0),pix.min(0).round(1),pix.max(0).round(1))
   if '_tip_' in link:
    print('tip in flange',xyz(inv(fr[side+'_gripper']),vertices).min(0),xyz(inv(fr[side+'_gripper']),vertices).max(0))
  roi=side+'_wrist';d=ob.depth(roi)
  c=cloud(np.array(ob.camera(roi)['K']),fr[side+'_camera'],d)
  rgb=ob.image(roi)
  m=(rgb[:,:,0].astype(float)>1.6*rgb[:,:,2])&(rgb[:,:,0]>65)&np.isfinite(d)
  print('color mask',m.sum(), 'depth',np.percentile(d[m],[2,50,98]),'point',np.percentile(c[m],[2,50,98],axis=0))
  print('wrist→top',proj(k,top,np.median(c[m],axis=0)))
 for uv in [(197,290),(322,294),(450,290),(319,245),(317,361)]:
  print('top',uv,'z=0',plane_pt(k,top,uv,0),'z=.04',plane_pt(k,top,uv,.04))
