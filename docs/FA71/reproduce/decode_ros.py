from pathlib import Path
from mcap.reader import make_reader
from rosidl_runtime_py.utilities import get_message
from rclpy.serialization import deserialize_message
import json
d=Path(__file__).resolve().parent
out=[]
for k in ['sim_closed','fault','l44','l7']:
 seen=set()
 with open(d/f'FA71_{k}.mcap','rb') as f:
  r=make_reader(f);s=r.get_summary()
  for schema,ch,m in r.iter_messages(log_time_order=False):
   if ch.id in seen:continue
   if schema is None:raise ValueError(ch.topic)
   obj=deserialize_message(m.data,get_message(schema.name))
   if hasattr(obj,'header'):
    h=obj.header.stamp
    stamp=h.sec*1000000000+h.nanosec
   else:stamp=None
   out.append(dict(case=k,topic=ch.topic,type=schema.name,first_header_ns=stamp))
   seen.add(ch.id)
   if len(seen)==len(s.channels):break
(d/'ROS_DECODE_CHECK.json').write_text(json.dumps(out,indent=2))
print('decoded channels',len(out))
