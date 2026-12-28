"""Merge native FA74 publications with the existing reference MCAP."""
from pathlib import Path
import sys,os,csv,heapq,struct,xml.etree.ElementTree as ET
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mcap.reader import make_reader
from mcap.writer import Writer,CompressionType
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from score import load,ts,gt,gy,interp,O,axis,Rotation
s=(ROOT.parent/'FA72/tools/visualize.py').read_text()
exec(s[s.index('POINT_SCHEMA='):s.index('def csvrows')])
D=Path.cwd();k=sys.argv[1];o=O[k]
a,b=(76.54,97.54) if k=='sim_closed' else (192.72,199.50)
lo,hi=(75.5,98.6) if k=='sim_closed' else (191.7,200.)
series={}
def add(key,t,v):
 t=np.asarray(t,dtype='i8');v=np.asarray(v)
 m=np.isfinite(v) if v.ndim==1 else np.isfinite(v).all(1)
 ix=np.argsort(t[m],kind='stable')
 if len(ix):series[key]=(t[m][ix],v[m][ix])
u,n=axis(np.interp(a,ts,gy))
for i,name in [(0,'FA74Raw'),(1,'FA74D')]:
 h,p,y,v=load(k,'C',i);t=(h-o)*1e-9
 add('xy/'+name,h,p)
 mask=(t>=lo)&(t<=hi);add('local/'+name,h[mask],p[mask])
 mask=(t>=a)&(t<=b);add('entry/'+name,h[mask],(p[mask]-p[mask][0])@np.array([u,n]).T*1000)
 g=interp(t,ts,gt[:,:2],.15);ang=np.interp(t,ts,gy);e=p-g
 add('vx/'+name,h,v[:,0]);add('vy/'+name,h,v[:,1])
 add('e_lat/'+name,h,(-np.sin(ang)*e[:,0]+np.cos(ang)*e[:,1])*1000)
 add('e_lon/'+name,h,(np.cos(ang)*e[:,0]+np.sin(ang)*e[:,1])*1000)
 add('error/'+name,h,np.linalg.norm(e,axis=1))
 add('diff/'+name,h[1:],(np.diff(p,axis=0)@n)/np.diff(t))
 if i==1:
  tt=t[mask];pp=p[mask];gg=g[mask];ee=pp-gg
  fig,axs=plt.subplots(2,2,figsize=(12,8),layout='constrained')
  ax=axs[0,0];ax.plot(*((pp-pp[0])@np.array([u,n]).T*1000).T,label='FA74 D',color='#009fae')
  ax.plot(*((gg-gg[0])@np.array([u,n]).T*1000).T,'k--',label='GT');ax.set_aspect('equal',adjustable='datalim');ax.set(xlabel='Longitudinal mm',ylabel='Lateral mm')
  ax=axs[0,1];ax.plot(tt-a,(pp-pp[0])@u*1000,label='FA74 D');ax.plot(tt-a,(gg-gg[0])@u*1000,'k--',label='GT');ax.set_ylabel('Longitudinal mm')
  ax=axs[1,0];ax.plot(tt-a,ee@n*1000,label='FA74 D');ax.set_ylabel('Lateral GT error mm')
  ax=axs[1,1];ax.plot(tt-a,v[mask,0]*1000,label='vx');ax.plot(tt-a,v[mask,1]*1000,label='vy');ax.set_ylabel('Body velocity mm/s')
  for ax in axs.flat:ax.grid(alpha=.25);ax.legend()
  fig.suptitle(f'{k}  {a:g}–{b:g} s  |  FA74');fig.savefig(D/f'FA74_{k}.png',dpi=150);plt.close(fig)
z=np.load(f'{k}_C_state.npz');h=z['t'];r=Rotation.from_matrix(z['R']).as_euler('xyz')
for j,name in enumerate(['roll','pitch','yaw']):add(name,h,r[:,j])
for j,name in enumerate(['bg_x','bg_y','bg_z','ba_x','ba_y','ba_z']):
 add('C/'+name,h,z['x'][:,2+j//3,j%3])
for j,name in enumerate(['px','py','pz','vx','vy','vz','roll','pitch','yaw','bgx','bgy','bgz','bax','bay','baz']):
 add('C/sigma_'+name,h,np.sqrt(np.maximum(0,z['Pdiag'][:,j])))
z=np.load(f'{k}_C_lidar.npz')
for j in range(z['v'].shape[1]):add('NDT/'+('nis' if j==0 else 'R'+str(j-1) if j<=6 else 'innovation'+str(j-7)),z['t'],z['v'][:,j])
z=np.genfromtxt(f'{k}_C_mode.csv',delimiter=',',names=True)
for key in ['reason','active','speed','translation']:add('mode/'+key,z['t_ns'].astype('i8'),z[key])
groups={}
for row in csv.DictReader(open(f'{k}_C_clone.csv')):
 t=int(row['t_ns']);win=(float(row['start']),float(row['end']))
 # Prefer the most specific interval at each time.
 if t not in groups or win[1]-win[0]<groups[t][0]:groups[t]=(win[1]-win[0],row)
h=np.array(sorted(groups),dtype='i8')
for name,col in [('M','M_lat'),('C','C_lat'),('Mlon','M_lon'),('Clon','C_lon'),('sigma','sigma_relative'),('sigma_lon','sigma_lon'),('absolute','sigma_absolute')]:
 add('C/'+name,h,np.array([float(groups[int(t)][1][col]) for t in h])*1000)

def build(clip):
 stem=f'FA74_{k}'+('_stop' if clip else '')
 base=D.parent/'FA73'/(f'FA73_{k}'+('_stop' if clip else '')+'.mcap')
 with base.open('rb') as f:
  reader=make_reader(f,validate_crcs=True);summary=reader.get_summary()
  w=Writer(str(D/(stem+'.mcap')),compression=CompressionType.ZSTD,enable_crcs=True);w.start(profile='ros2')
  sm={i:w.register_schema(x.name,x.encoding,x.data) for i,x in summary.schemas.items()}
  cm={i:w.register_channel(x.topic,x.message_encoding,sm[x.schema_id],x.metadata) for i,x in summary.channels.items()}
  ids=[w.register_schema('std_msgs/msg/Float64','ros2msg',b'float64 data\n'),w.register_schema('geometry_msgs/msg/PointStamped','ros2msg',POINT_SCHEMA)]
  streams=[];used=set()
  def original():
   for _,ch,msg in reader.iter_messages(log_time_order=True):
    yield msg.log_time,cm[ch.id],msg.data,msg.publish_time
  streams.append(original())
  def gen(h,v,ch,xy):
   for t,x in zip(h,v):
    t=int(t);yield t,ch,point(t,*x) if xy else scalar(x),t
  for key,(h,v) in series.items():
   if clip:
    m=(h>=o+round(lo*1e9))&(h<=o+round(hi*1e9));h,v=h[m],v[m]
   if not len(h):continue
   used.add(key);xy=int(v.ndim==2);ch=w.register_channel('/fa74/'+key,'cdr',ids[xy])
   streams.append(gen(h,v,ch,xy))
  for t,ch,data,pub in heapq.merge(*streams,key=lambda x:x[0]):w.add_message(ch,t,data,pub)
  w.finish()
 template=ROOT.parent/'FA73'/('FA73_'+k+('_stop' if clip else '')+'.xml')
 tree=ET.parse(template)
 for pl in tree.iter('plot'):
  for c in list(pl.findall('curve')):
   attrs=dict(c.attrib);text=' '.join(attrs.values())
   if '/ParkD/' not in text and '/Park/' not in text and '/hold/' not in text:continue
   for old,new in [('/fa73/hold/','/fa74/C/'),('/fa73/','/fa74/')]:
    pass
   for key,val in attrs.items():
    if '/fa73/hold/' in val:val=val.replace('/fa73/hold/','/fa74/C/')
    elif '/fa73/' in val and ('/ParkD/' in val or '/Park/' in val):
     val=val.replace('/fa73/','/fa74/').replace('ParkD','FA74D').replace('Park','FA74Raw')
    attrs[key]=val
   attrs['color']='#009fae' if 'FA74D' in str(attrs) else '#138549'
   if all(not val.startswith('/fa74/') or any(val.startswith('/fa74/'+u+'/') or val=='/fa74/'+u for u in used) for val in attrs.values()):
    ET.SubElement(pl,'curve',attrs)
 ET.indent(tree);tree.write(D/(stem+'.xml'),encoding='utf-8',xml_declaration=True)
build(True);build(False)
