from pathlib import Path
import xml.etree.ElementTree as ET,struct,json,collections
from mcap.reader import make_reader
D=Path(__file__).resolve().parent
O=dict(sim_closed=1798110232532066000,fault=1798110232532066000,l44=1763205419863639180,l7=1791984957733924379)
results=[]
for k in O:
 for suffix in ('','_windows'):
  p=D/f'FA71_{k}{suffix}.mcap';counts=collections.Counter();bad=0;prev=-1
  with p.open('rb') as f:
   rd=make_reader(f,validate_crcs=True);s=rd.get_summary();topics={c.topic for c in s.channels.values()}
   for schema,ch,m in rd.iter_messages(log_time_order=True):
    counts[ch.topic]+=1
    if m.log_time<prev:bad+=1
    prev=m.log_time
    if ch.topic.startswith('/fa71/analysis/'):
     if len(m.data)!=12 or m.data[:4]!=b'\x00\x01\x00\x00':bad+=1
     else:struct.unpack('<d',m.data[4:])
  tree=ET.parse(D/f'FA71_{k}.xml');missing=set()
  for c in tree.iter('curve'):
   for key in ('name','curve_x','curve_y'):
    v=c.get(key,'')
    if not v.startswith('/'):continue
    if not any(v==t or v.startswith(t+'/') for t in topics):missing.add(v)
  results.append(dict(file=p.name,messages=sum(counts.values()),topics=len(counts),invalid=bad,xml_missing=sorted(missing)))
(D/'VISUAL_VALIDATION.json').write_text(json.dumps(results,indent=2))
print(json.dumps(results,indent=2))
