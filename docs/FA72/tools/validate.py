"""Validate all MCAP CRCs, decode every channel, and resolve PlotJuggler fields."""
import json,xml.etree.ElementTree as ET
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from clone_diag import D
out=[];full_topics={}
for file in sorted(D.glob('FA72_*.mcap')):
 topics={};count=0;last=0
 with open(file,'rb') as f:
  for schema,ch,msg in make_reader(f,validate_crcs=True).iter_messages(log_time_order=True):
   if msg.log_time<last:raise ValueError('nonmonotonic index')
   last=msg.log_time;count+=1
   if ch.topic not in topics:
    if schema is None:raise ValueError(ch.topic)
    topics[ch.topic]=deserialize_message(msg.data,get_message(schema.name))
   if ch.topic in ('/fa72/origin_revised','/fa72/relative_motion'):
    obj=topics[ch.topic]
    assert obj.header.frame_id=='map'
 out.append(dict(file=file.name,messages=count,decoded_topics=len(topics),crc=True));
 if file.stem in ('FA72_sim_closed','FA72_fault','FA72_l44','FA72_l7'):full_topics[file.stem[5:]]=topics

def resolve(path,topics):
 keys=[t for t in topics if path==t or path.startswith(t+'/')]
 if not keys:return False
 t=max(keys,key=len);o=topics[t]
 try:
  for key in path[len(t):].strip('/').split('/'):
   if key:o=getattr(o,key)
  return True
 except AttributeError:return False
missing=[]
for k,topics in full_topics.items():
 tree=ET.parse(D/f'FA72_{k}.xml')
 for el in tree.iter('curve'):
  for attr in ('curve_x','curve_y','name'):
   p=el.get(attr)
   if p and p.startswith('/') and not resolve(p,topics):missing.append((k,p))
(D/'VALIDATION.json').write_text(json.dumps(dict(mcap=out,layout_missing=missing,gui_tested=False),indent=2))
print('files',len(out),'missing',missing)
if missing:raise SystemExit(1)
