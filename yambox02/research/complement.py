from concurrent.futures import ThreadPoolExecutor,as_completed
from pathlib import Path
import json, os, hashlib, time, urllib.request, random, sys
base=Path(__file__).resolve().parent
version="27B-Real"
meta=json.loads((base/f"model-{version}.json").read_text())
assert meta["sha"]=="77f167782d73a411d4f84646ed8eca9b7bcce2b1"
dst=base/"fast-rua-27b-real"/"hf"
dst.mkdir(exist_ok=True,parents=True)
items=[i for i in meta['siblings'] if not i['rfilename'].startswith('.')]
url="https://modelscope.cn/models/haodong123/Fast-RUA-27B-Real/resolve/9b832df9b828b8640b0a6c74389e45c576b5313f/"
def download(part):
 i,a,b=part
 name=i['rfilename']
 assert Path(name).name==name
 n=i["size"]
 mark=dst.parent/("parts-"+name)/str(a)
 p=dst/(name+'.part')
 if mark.exists() and p.exists() and p.stat().st_size>=b:return 0
 mark.parent.mkdir(exist_ok=True)
 for trial in range(2):
  try:
   req=urllib.request.Request(url+name+f'?download=true&part={a}&try={trial}',headers={"Range":f"bytes={a}-{b-1}","Accept-Encoding":"identity"}) if 'lfs' in i else urllib.request.Request(url+name)
   with urllib.request.urlopen(req,timeout=75) as r:
    if 'lfs' in i and r.getheader("Content-Range")!=f"bytes {a}-{b-1}/{n}":raise ValueError("wrong range")
    block=r.read(b-a+1)
    if len(block)!=b-a:raise ValueError(("length",len(block),b-a))
   fd=os.open(p,os.O_CREAT|os.O_WRONLY,0o600)
   try:assert os.pwrite(fd,block,a)==len(block)
   finally:os.close(fd)
   mark.write_text(hashlib.sha256(block).hexdigest())
   return len(block)
  except Exception as e:
   print(name,a,trial,type(e).__name__,getattr(e,'code',''),flush=True)
   if trial==1:raise
   time.sleep(min(40,2**trial)+random.random())
def valid(f,i):
 if f.stat().st_size!=i["size"]:return False
 if 'lfs' in i:
  with f.open("rb") as inp:return hashlib.file_digest(inp,"sha256").hexdigest()==i["lfs"]["sha256"]
 v=f.read_bytes()
 return hashlib.sha1(b"blob "+str(len(v)).encode()+b"\0"+v).hexdigest()==i['blobId']
size=32*1024**2

i=max(items,key=lambda i:i['size'])
n=i['size']
coordinates=list(range(0,n,size))
# Run a bounded complementary range set, separate from the initial forward stream.
blocks=[a for a in coordinates[1190:-23] if not (dst.parent / ("parts-"+i['rfilename']) /str(a)).exists()]
def issue(a):
 try:return download((i,a,min(n,a+size)))
 except Exception as e:print('skipped',a,type(e).__name__,flush=True);return 0
with ThreadPoolExecutor(2) as ex:
 start=time.monotonic();total=0
 futures=[ex.submit(issue,a) for a in reversed(blocks)]
 for j,u in enumerate(as_completed(futures),1):
  total+=u.result()
  if j==1 or j%10==0 or j==len(blocks):print(time.strftime('%T'),j,len(blocks),round(total/1024**2/(time.monotonic()-start),1),'MiB/s',flush=True)
