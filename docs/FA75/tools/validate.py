from pathlib import Path
import json,xml.etree.ElementTree as ET
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
out=[];missing=[]
for file in sorted(Path.cwd().glob('FA75_*.mcap')):
 topics={};types={};count=0;last=0
 with file.open('rb') as f:
  for schema,ch,msg in make_reader(f,validate_crcs=True).iter_messages(log_time_order=True):
   assert msg.log_time>=last;last=msg.log_time;count+=1
   if schema.name not in types:types[schema.name]=get_message(schema.name)
   # Decode every message, including the inherited reference channels.
   obj=deserialize_message(msg.data,types[schema.name]);topics.setdefault(ch.topic,obj)
 def resolve(path):
  keys=[t for t in topics if path==t or path.startswith(t+'/')]
  if not keys:return False
  t=max(keys,key=len);obj=topics[t]
  try:
   for key in path[len(t):].strip('/').split('/'):
    if key:obj=getattr(obj,key)
   return True
  except AttributeError:return False
 for curve in ET.parse(file.with_suffix('.xml')).iter('curve'):
  for attr in ('name','curve_x','curve_y'):
   path=curve.get(attr)
   if path and path.startswith('/') and not resolve(path):missing.append([file.name,path])
 out.append(dict(file=file.name,messages=count,topics=len(topics),crc=True,decoded_all=True))
Path('VALIDATION.json').write_text(json.dumps(dict(mcap=out,missing=missing,gui_tested=False),indent=2))
print(out,'missing',missing)
if missing:raise SystemExit(1)
