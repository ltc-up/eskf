"""Combine original FA74 comparison (including GT) with new actual closed outputs.
All derived plot series are indexed by original physical Header, not receive time.
Raw ROS bags remain separately archived with receive timestamps.
"""
from pathlib import Path
import csv,sys,struct,heapq,xml.etree.ElementTree as ET,collections
import numpy as np
from mcap.reader import make_reader
from mcap.writer import Writer,CompressionType
R=Path.home()/'flyagle/eskf_localizer/docs'
sys.path.insert(0,str(R/'FA75/tools'))
from score import ts,gt,gy,interp,O,axis
s=(R/'FA72/tools/visualize.py').read_text()
exec(s[s.index('POINT_SCHEMA='):s.index('def csvrows')])
D=Path.cwd()
for case in ('sim_closed','fault'):
 o=O[case]
 a,b=(76.54,97.54) if case=='sim_closed' else (192.72,199.50)
 lo,hi=(75.5,98.6) if case=='sim_closed' else (191.7,200.)
 u,n=axis(np.interp(a,ts,gy));values=collections.defaultdict(dict)
 topics={'/A/odom':'Raw','/A/shadow/D':'D','/A/shadow/D_checked':'Checked'}
 for f in (D/f'closed_v3_{case}/ros_full/bag').glob('*.mcap'):
  with f.open('rb') as stream:
   for _,ch,msg in make_reader(stream,validate_crcs=True).iter_messages():
    if ch.topic not in topics:continue
    sec,ns=struct.unpack_from('<iI',msg.data,4);h=sec*10**9+ns
    assert len(msg.data)==716
    values[topics[ch.topic]][h]=[*struct.unpack_from('<2d',msg.data,36),*struct.unpack_from('<2d',msg.data,380)]
 series={}
 def add(key,h,v):
  m=np.isfinite(v).all(1) if v.ndim==2 else np.isfinite(v)
  if m.any():series[key]=(h[m],v[m])
 for label,rs in values.items():
  h=np.array(sorted(rs),dtype='i8');z=np.array([rs[x] for x in h]);t=(h-o)*1e-9;p=z[:,:2]
  add('xy/'+label,h,p)
  m=(t>=lo)&(t<=hi);add('local/'+label,h[m],p[m])
  m=(t>=a)&(t<=b)
  if m.any():add('entry/'+label,h[m],(p[m]-p[m][0])@np.array([u,n]).T*1000)
  g=interp(t,ts,gt[:,:2],.15);ang=np.interp(t,ts,gy);err=p-g
  add('e_lat/'+label,h,(-np.sin(ang)*err[:,0]+np.cos(ang)*err[:,1])*1000)
  add('e_lon/'+label,h,(np.cos(ang)*err[:,0]+np.sin(ang)*err[:,1])*1000)
  add('error/'+label,h,np.linalg.norm(err,axis=1))
  add('vx/'+label,h,z[:,2]);add('vy/'+label,h,z[:,3])
  add('diff/'+label,h[1:],(np.diff(p,axis=0)@n)/np.diff(t))
 # Passive diagnostics are from the frozen run only.
 rows=[x for x in csv.DictReader(open(case+'_C_clone.csv')) if float(x['start'])==(78 if case=='sim_closed' else 193.22) and float(x['end'])==(97 if case=='sim_closed' else 198.42)]
 h=np.array([int(x['t_ns']) for x in rows],dtype='i8')
 for key in ['M_lat','M_lon','C_lat','C_lon','sigma_relative','sigma_lon']:
  add('frozen/'+key,h,np.array([float(x[key])*1000 for x in rows]))
 z=np.load(case+'_C_pub1.npz');h=z['h'];v=z['x'];add('xy/Frozen',h,v[:,:2])
 r=list(csv.DictReader(open(case+'_C_mode.csv')))
 h=np.array([int(x['t_ns']) for x in r],dtype='i8')
 for key in ['active','reason','speed']:add('frozen/'+key,h,np.array([float(x[key]) for x in r]))
 z=np.load(case+'_C_lidar.npz')
 for j,key in enumerate(['nis','Rxx','Ryy']):add('frozen/'+key,z['t'],z['v'][:,j])
 vg=np.gradient(gt[:,:2],ts,axis=0)
 for key,axis_v in [('vx',np.c_[np.cos(gy),np.sin(gy)]),('vy',np.c_[-np.sin(gy),np.cos(gy)])]:
  add(key+'/GT',o+np.rint(ts*1e9).astype('i8'),(vg*axis_v).sum(1))
 target=D/f'FA75_{case}.mcap'
 assert not target.exists()
 with (D.parent/'FA74'/f'FA74_{case}.mcap').open('rb') as f:
  rd=make_reader(f,validate_crcs=True);summary=rd.get_summary();w=Writer(str(target),compression=CompressionType.ZSTD,enable_crcs=True);w.start(profile='ros2')
  schemas={i:w.register_schema(v.name,v.encoding,v.data) for i,v in summary.schemas.items()}
  channels={i:w.register_channel(v.topic,v.message_encoding,schemas[v.schema_id],v.metadata) for i,v in summary.channels.items()}
  ids=[w.register_schema('std_msgs/msg/Float64','ros2msg',b'float64 data\n'),w.register_schema('geometry_msgs/msg/PointStamped','ros2msg',POINT_SCHEMA)]
  def original():
   for _,ch,m in rd.iter_messages(log_time_order=True):yield m.log_time,channels[ch.id],m.data,m.publish_time
  def gen(h,v,ch,xy):
   for t,x in zip(h,v):
    t=int(t);yield t,ch,point(t,*x) if xy else scalar(x),t
  streams=[original()]
  for key,(h,v) in series.items():
   xy=int(v.ndim==2);ch=w.register_channel('/fa75/'+key,'cdr',ids[xy])
   streams.append(gen(h,v,ch,xy))
  for t,ch,data,pub in heapq.merge(*streams,key=lambda x:x[0]):w.add_message(ch,t,data,pub)
  w.finish()
 tree=ET.parse(R/'FA74'/f'FA74_{case}.xml')
 for pl in tree.iter('plot'):
  for curve in list(pl.findall('curve')):
   attr=dict(curve.attrib);txt=' '.join(attr.values())
   if '/fa74/' not in txt or 'FA74D' not in txt:continue
   for label,color in [('D','#de7b0e'),('Raw','#7c3aed'),('Frozen','#8c5030')]:
    out={}
    for key,value in attr.items():
     out[key]=value.replace('/fa74/','/fa75/').replace('FA74D',label) if '/fa74/' in value else value
    if out.get('name','')=='ParkD':out['name']='FA75 '+label
    out['color']=color
    paths=[x for x in out.values() if x.startswith('/fa75/')]
    if paths and all(any(x.startswith('/fa75/'+key+'/') for key in series) for x in paths):ET.SubElement(pl,'curve',out)
 for pl in tree.iter('plot'):
  for key in ['vx','vy']:
   if any(c.get('name','')=='/fa75/'+key+'/D/data' for c in pl.iter('curve')):
    ET.SubElement(pl,'curve',name='/fa75/'+key+'/GT/data',color='#151515')
 for curve in tree.iter('curve'):
  if curve.get('curve_x','').startswith('/fa74/'):curve.set('name','FA74B '+curve.get('curve_x').split('/')[-3].replace('FA74',''))
 root=tree.find('tabbed_widget')
 for title,keys in [('11 FA75 冻结相对运动与修订 mm',['M_lon','C_lon','M_lat','C_lat','sigma_lon','sigma_relative']),('12 FA75 冻结资格和地图更新',['active','reason','speed','nis','Rxx','Ryy'])]:
  tab=ET.SubElement(root,'Tab',containers='1',tab_name=title)
  sp=ET.SubElement(ET.SubElement(tab,'Container'),'DockSplitter',orientation='|',count=str(len(keys)),sizes=';'.join(['1.0']*len(keys)))
  for key in keys:
   plot=ET.SubElement(ET.SubElement(sp,'DockArea',name=title+key),'plot',mode='TimeSeries',style='Lines',line_width='1.5')
   ET.SubElement(plot,'curve',name='/fa75/frozen/'+key+'/data',color='#de7b0e')
 ET.indent(tree);tree.write(D/f'FA75_{case}.xml',encoding='utf-8',xml_declaration=True)
 with target.open('rb') as f:
  rr=make_reader(f,validate_crcs=True);count=sum(1 for _ in rr.iter_messages())
 print(case,count,target.stat().st_size,flush=True)
