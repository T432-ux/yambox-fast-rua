from geometry_dev import *
from scipy.ndimage import binary_erosion,binary_dilation,label
from scipy.stats import binned_statistic
def target(rgb,x1,y1,x2,y2):
 r,g,b=rgb.astype(float).transpose(2,0,1)
 mask=(r>56)&(r>1.54*b)&(g>1.07*b)
 m=np.zeros_like(mask);m[y1:y2,x1:x2]=mask[y1:y2,x1:x2]
 l,n=label(m)
 return l==np.bincount(l.ravel())[1:].argmax()+1
def main():
 q=joints();fs=frames(q)
 o=scene()
 k=np.array(o.camera('head')['K'])
 for side in ('left','right'):
  w=side+'_wrist';c=fs[side+'_camera']; d=o.depth(w)
  img=o.image(w);K=np.array(o.camera(w)['K'])
  coords=cloud(K,c,d);z=coords[:,:,2]
  reg=target(img,140,240,490,450)
  v,u=np.indices(d.shape);valid=np.isfinite(z)
  for name,m in [('bread',reg),('middle',binary_erosion(reg,iterations=11)),('table',(u>140)&(u<490)&(v>319)&~binary_dilation(reg,iterations=9)),('table low',(u>140)&(u<490)&(v>435)&~binary_dilation(reg,iterations=6))]:
   mk=m&valid
   print(side,name,"valid",round(mk.sum()/m.sum(),3),"ideal",round((m&(d<=.5)&(d>=.07)).sum()/m.sum(),3),"z",np.percentile(z[mk],[1,10,25,50,75,90,99]).round(4))
   print('x y',np.percentile(coords[mk][:,:2],[5,50,95],axis=0).T)
  print('z medians mm by block for whole wrist, D=depth hole')
  for y in range(260,480,22):
   print(y,' '.join(f'{int(np.nanmedian(a)*1000):>4}' if np.isfinite(a).sum()>120 else '   D' for a in [z[y:y+22,x:x+28] for x in range(123,515,28)]))
  coords_top=cloud(k,fs["top_camera"],o.depth("head"))
  m=target(o.image("head"),130 if side=='left' else 398,236,250 if side=='left' else 489,349)
  y,x=np.where(m);print("bbox top",x.min(),y.min(),x.max(),y.max(), x.mean(),y.mean())
  print('z top bread',np.nanpercentile(coords_top[m,2],[2,10,25,50,75,90,98]))
  print('z top expected if mounted near',np.median(z[reg&valid]))
  print('tcp tips expected projected',proj(k,fs['top_camera'],xyz(fs[side+'_gripper'],[[-.0465,0,.145],[.0465,0,.145]])))
  print('finger tips wrist',proj(K,c,xyz(fs[side+'_gripper'],[[-.0465,0,.145],[.0465,0,.145]])))
if __name__=='__main__':main()
