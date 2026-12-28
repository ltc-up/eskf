"""Build FA72 analytical MCAPs, PlotJuggler layouts and equal-aspect plots."""
from pathlib import Path
import sys,csv,math,struct,heapq,collections,xml.etree.ElementTree as ET
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mcap.reader import make_reader
from mcap.writer import Writer,CompressionType
from clone_diag import D,E,W,ORIG,SOURCES
from measure import ts,gt,interp,get
FOCUS={'sim_closed':[(76.54,97.54),(193.22,198.42)],'fault':[(76.54,97.54),(193.22,198.42)],'l44':[(155,182.9)],'l7':[(952.627,971.804),(1001,1168)]}
COL={'gt':'#111111','ndt':'#777777','B15':'#e68613','B27':'#8053a5','raw':'#2070bb','D':'#d62728','M':'#2070bb','C':'#8053a5','Ddiff':'#e68613'}
POINT=b'geometry_msgs/PointStamped' # schema name below uses ROS 2 spelling
POINT_SCHEMA=b'''std_msgs/Header header\ngeometry_msgs/Point point\n================================================================================\nMSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n================================================================================\nMSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n================================================================================\nMSG: geometry_msgs/Point\nfloat64 x\nfloat64 y\nfloat64 z\n'''
def point(t,x,y):
 sec,ns=divmod(int(t),1000000000)
 return b'\x00\x01\x00\x00'+struct.pack('<iII',sec,ns,4)+b'map\0'+struct.pack('<ddd',float(x),float(y),0.)
def scalar(v):return b'\x00\x01\x00\x00'+struct.pack('<d',float(v))
def csvrows(p):
 with open(p) as f:yield from csv.DictReader(f)
def key(a,b):return f'{a:g}_{b:g}'
def suffix(topic):
 x=topic.replace('/fa71/eskf/raw','/fa72/raw').replace('/fa71/eskf/D','/fa72/D')
 return x.replace('/fa71/','/fa72/')
def make_derived(k,only=None):
 o=ORIG[k];groups=collections.defaultdict(list);meas={}
 for r in csvrows(D/'MATCHED_EVENTS.csv'):
  if r['case']==k:meas[(float(r['start']),float(r['end']),int(r['t_ns']))]=r
 # Focus windows take precedence in the full file, other windows in descending duration.
 priority=FOCUS[k]+sorted(W[k],key=lambda w:-(w[1]-w[0]))
 rank={w:i for i,w in reversed(list(enumerate(priority)))}
 selected={}
 for r in csvrows(D/f'{k}_clone.csv'):
  a,b=float(r['start']),float(r['end']);t=int(r['t_ns']);w=(a,b)
  if only is not None and w!=only:continue
  if t not in selected or rank[w]<rank[selected[t][0]]:selected[t]=(w,r)
 raw=dict(np.load(E.parent/'FA69_20261228'/f'{k}_A0.npz'));d=dict(np.load(E.parent/'FA69_20261228'/f'{k}_A1.npz'))
 out=[]
 def add(t,name,typ,data):out.append((t,'/fa72/'+name,typ,data))
 for t,(w,r) in selected.items():
  a,b=w;q=meas[(a,b,t)];n=np.array([float(r['normal_x']),float(r['normal_y'])]);p=np.array([float(r['frontier_x']),float(r['frontier_y'])]);c=np.array([float(r['origin_revised_x']),float(r['origin_revised_y'])]);p0=np.array([float(r['origin_online_x']),float(r['origin_online_y'])]);
  for name,v in [('origin_online',p0),('origin_revised',c),('relative_motion',p-c),('absolute_revision',c-p0),('raw_relative',p-p0)]:add(t,name,'point',point(t,*v))
  dp=get(d,t);d0=get(d,int(r['anchor_ns']));rp=get(raw,t)
  if dp is not None and d0 is not None:add(t,'D_relative','point',point(t,*(dp-d0)))
  if dp is not None and rp is not None:add(t,'D_tracking_difference','point',point(t,*(dp-rp)))
  if k in ('sim_closed','fault'):
   t0=int(r['anchor_ns']);g=interp(np.array([(t-o)*1e-9,(t0-o)*1e-9]),ts,gt[:,:2],.15)
   if np.isfinite(g).all():add(t,'relative_motion_gt','point',point(t,*(g[0]-g[1])))
  for name,col in [('relative_motion_lat','M_lat'),('relative_motion_lon','M_lon'),('absolute_revision_lat','C_lat'),('absolute_revision_lon','C_lon'),('total_lat','total_lat'),('total_lon','total_lon'),('sigma_absolute','sigma_absolute'),('sigma_relative','sigma_relative'),('position_cross_covariance','cross_lat')]:add(t,name,'scalar',scalar(r[col]))
  for src in SOURCES:add(t,'origin_source/'+src,'scalar',scalar(r['C_'+src+'_lat']))
  for name,col in [('GT_motion_lat','GT_motion_lat_mm'),('motion_error_lat','motion_error_lat_mm'),('origin_error_lat','origin_error_lat_mm'),('D_feedback_lat','D_feedback_lat_mm'),('D_net_lat','D_net_lat_mm')]:
   if q[col]!='':add(t,name,'scalar',scalar(float(q[col])*1e-3))
  if q['D_feedback_lat_mm']!='':
   # instantaneous D-Raw point comes from the actual output streams, not an inferred covariance.
   pass
  add(t,'window_start_s','scalar',scalar(a))
 seen=set()
 for r in csvrows(D/'NDT_GT_ERRORS.csv'):
  if r['case']!=k or (only and (float(r['start']),float(r['end']))!=only):continue
  t=o+round(float(r['t_s'])*1e9)
  if t not in seen:add(t,'ndt_gt_lat_error','scalar',scalar(float(r['ndt_gt_lat_mm'])*1e-3));seen.add(t)
 for r in csvrows(E/'NDT_DETAILS.csv'):
  if r['case']!=k or r['model']!='ESKF':continue
  t=o+round(float(r['measurement_t_s'])*1e9);v=(t-o)*1e-9
  if only and not only[0]<=v<=only[1]:continue
  for name,col in [('innovation','prior_lat_innovation_m'),('gain','lat_gain'),('correction','lat_correction_m')]:add(t,'ndt/'+name,'scalar',scalar(r[col]))
 for r in csvrows(D/'VELOCITY_BUDGET.csv'):
  if r['case']!=k:continue
  v=float(r['t_s']);win=(float(r['start']),float(r['end']))
  if only is not None:
   if win!=only:continue
  else:
   candidates=[w for w in priority if w[0]<=v<=w[1]]
   if not candidates or win!=candidates[0]:continue
  t=o+round(v*1e9);src=r['source']
  for name,col in [('lat_dv','lat_v_delta_mps'),('lat_dp','lat_p_delta_mm'),('vy','vy_after_mps')]:add(t,'finalized/'+src+'/'+name,'scalar',scalar(r[col]))
 # Stable sort retains separate overlapping NDT windows; metadata identifies the source CSV.
 out.sort(key=lambda x:x[0]);return out

def build(k,only=None):
 src=E/f'FA71_{k}.mcap';name=f'FA72_{k}'+(f'_{key(*only)}' if only else '')+'.mcap';dest=D/name
 lo,hi=(ORIG[k]+round(x*1e9) for x in only) if only else (0,2**63-1)
 derived=make_derived(k,only)
 with open(src,'rb') as fi,open(dest,'wb') as fo:
  rd=make_reader(fi,validate_crcs=True);wr=Writer(fo,compression=CompressionType.ZSTD,enable_data_crcs=True);wr.start(profile='ros2')
  schemas={};channels={};ds={}
  def base_iter():
   for s,c,m in rd.iter_messages(log_time_order=True):
    if not lo-100000000<=m.log_time<=hi+100000000 or '/screenshot/' in c.topic:continue
    yield (m.log_time,0,(s,c,m))
  def derived_iter():
   for t,topic,typ,data in derived:yield (t,1,(topic,typ,data))
  for t,typ,item in heapq.merge(base_iter(),derived_iter(),key=lambda x:(x[0],x[1])):
   if typ==0:
    s,c,m=item
    if s and s.id not in schemas:schemas[s.id]=wr.register_schema(s.name,s.encoding,s.data)
    if c.id not in channels:channels[c.id]=wr.register_channel(suffix(c.topic),c.message_encoding,schemas.get(c.schema_id,0),c.metadata)
    wr.add_message(channels[c.id],m.log_time,m.data,m.publish_time,m.sequence)
   else:
    topic,kind,data=item
    if topic not in ds:
     if kind not in ds:
      ds[kind]=wr.register_schema('geometry_msgs/msg/PointStamped' if kind=='point' else 'std_msgs/msg/Float64','ros2msg',POINT_SCHEMA if kind=='point' else b'float64 data\n')
     ds[topic]=wr.register_channel(topic,'cdr',ds[kind],{'time':'physical header; offline diagnostic','frame':'map; displacement points are vectors in map axes'})
    wr.add_message(ds[topic],t,data,t)
  wr.finish()
 return dest

def layout(k,filename):
 root=ET.Element('root',version='3.0');tabs=ET.SubElement(root,'tabbed_widget',name='Main Window',parent='main_window')
 def page(name,curves,xy=False):
  tab=ET.SubElement(tabs,'Tab',containers='1',tab_name=name);co=ET.SubElement(tab,'Container');sp=ET.SubElement(co,'DockSplitter',orientation='-',count='1',sizes='1.0');ar=ET.SubElement(sp,'DockArea',name=name);pl=ET.SubElement(ar,'plot',mode='XYPlot' if xy else 'TimeSeries',style='Lines',line_width='1.5')
  for title,color,*paths in curves:
   attrs=dict(name=title if xy else paths[0],color=color)
   if xy:attrs.update(curve_x=paths[0],curve_y=paths[1])
   ET.SubElement(pl,'curve',attrs)
 def series(items):
  missing={'GT_motion_lat','motion_error_lat','origin_error_lat','ndt_gt_lat_error'} if k in ('l44','l7') else set()
  return [(n,c,'/fa72/'+p+'/data') for n,c,p in items if p not in missing and not (k in ('fault','l44') and p.startswith('finalized/KISTLER/'))]
 poses=[('GT','gt','/fa72/gt'),('NDT','ndt','/fa72/ndt'),('B27','B27','/fa72/production/B27'),('Raw','raw','/fa72/raw'),('D','D','/fa72/D')]
 if k in ('l44','l7'):poses=poses[1:]
 page('01 后轴绝对等比例 XY',[(n,COL[c],p+'/pose/pose/position/x',p+'/pose/pose/position/y') for n,c,p in poses],True)
 rel=[('Raw',COL['raw'],'raw_relative'),('D',COL['D'],'D_relative'),('M',COL['M'],'relative_motion'),('C',COL['C'],'absolute_revision')]
 if k not in ('l44','l7'):rel.append(('GT',COL['gt'],'relative_motion_gt'))
 page('02 入口对齐 XY',[(n,c,'/fa72/'+p+'/point/x','/fa72/'+p+'/point/y') for n,c,p in rel],True)
 page('03 同信息集相对运动',series([('M',COL['M'],'relative_motion_lat'),('GT',COL['gt'],'GT_motion_lat'),('M−GT',COL['D'],'motion_error_lat')]))
 page('04 历史绝对位置修订',series([('C',COL['C'],'absolute_revision_lat'),('origin error',COL['D'],'origin_error_lat')]))
 page('05 M C D 反馈分解',series([('M',COL['M'],'relative_motion_lat'),('C',COL['C'],'absolute_revision_lat'),('D feedback',COL['Ddiff'],'D_feedback_lat'),('D net',COL['D'],'D_net_lat')]))
 page('06 速度与横向速度', [('vx',COL['raw'],'/fa72/raw/twist/twist/linear/x'),('vy',COL['D'],'/fa72/raw/twist/twist/linear/y')]+series([('IMU vy',COL['ndt'],'finalized/IMU/vy'),('NHC vy',COL['B27'],'finalized/NHC/vy')]))
 page('07 最终历史逐事件速度修正',series([(src,col,'finalized/'+src+'/lat_dv') for src,col in [('IMU',COL['ndt']),('NHC',COL['D']),('LIDAR',COL['B27']),('KISTLER',COL['raw']),('WHEEL',COL['B15'])]]))
 page('08 绝对与相对标准差',series([('absolute σ',COL['raw'],'sigma_absolute'),('relative σ',COL['D'],'sigma_relative')]))
 page('09 NDT 误差与创新',series([('NDT−GT',COL['ndt'],'ndt_gt_lat_error'),('innovation',COL['B27'],'ndt/innovation'),('correction',COL['D'],'ndt/correction')]))
 page('10 刹停停车起步与健康',series([('D net',COL['D'],'D_net_lat'),('M',COL['M'],'relative_motion_lat'),('C',COL['C'],'absolute_revision_lat')])+[('observer valid',COL['gt'],'/fa72/metric/observer_valid/data')])
 ET.indent(root);ET.ElementTree(root).write(D/filename,encoding='utf-8',xml_declaration=True)

def plots():
 out=D/'plots';out.mkdir(exist_ok=True)
 rows=list(csvrows(D/'MATCHED_EVENTS.csv'));cross={(r['case'],r['start'],r['end'],r['t_ns']):r for r in csvrows(D/'CROSS_COVARIANCE.csv')}
 for k,windows in FOCUS.items():
  for a,b in windows:
   rr=[r for r in rows if r['case']==k and float(r['start'])==a and float(r['end'])==b]
   if not rr:continue
   t=np.array([float(r['t_s']) for r in rr]);n=np.array([float(x) for x in next(csvrows(D/f'{k}_clone.csv')).values()][0:0]) if False else None
   def arr(col):return np.array([float(r[col]) if r[col]!='' else np.nan for r in rr])
   cc=[cross[(r['case'],r['start'],r['end'],r['t_ns'])] for r in rr];sa=np.array([float(v['sigma_absolute_m']) for v in cc]);sr=np.array([float(v['sigma_relative_m']) for v in cc]);
   fig,axs=plt.subplots(2,2,figsize=(13,9));ax=axs[0,0]
   for col,label,color in [('GT_motion_lat_mm','GT motion',COL['gt']),('M_lat_mm','M relative',COL['M']),('C_lat_mm','C revision',COL['C']),('D_feedback_lat_mm','D feedback change',COL['Ddiff']),('D_net_lat_mm','D net',COL['D'])]:
    v=arr(col)
    if np.isfinite(v).any():ax.plot(t,v,label=label,color=color,lw=1)
   ax.set(xlabel='physical time [s]',ylabel='fixed lateral [mm]',title='Signed change from matched entry');ax.legend(fontsize=8)
   ax=axs[0,1];ax.plot(t,sa*1000,label='absolute σ');ax.plot(t,sr*1000,label='relative σ');ax.set(xlabel='physical time [s]',ylabel='mm',title='Model uncertainty');ax.legend()
   ax=axs[1,0];px=arr('frontier_x');py=arr('frontier_y');cx=arr('origin_revised_x');cy=arr('origin_revised_y');
   for x,y,label,col in [(px,py,'Raw matched',COL['raw']),(cx,cy,'Revised origin',COL['C'])]:ax.plot((x-x[0])*1000,(y-y[0])*1000,label=label,color=col,lw=1)
   ax.set_aspect('equal',adjustable='datalim');ax.set(xlabel='map X change [mm]',ylabel='map Y change [mm]',title='Equal aspect · entry aligned');ax.legend(fontsize=8)
   ax=axs[1,1];cl=[r for r in csvrows(D/f'{k}_clone.csv') if float(r['start'])==a and float(r['end'])==b];ct=np.array([(int(r['t_ns'])-ORIG[k])*1e-9 for r in cl]);
   for src,col in [('NDT_XYZ',COL['ndt']),('NDT_RPY',COL['B15']),('NHC',COL['D']),('KISTLER',COL['raw']),('WHEEL',COL['B27']),('PRE_ANCHOR_REPLAY','#555555')]:
    vals=np.array([float(r['C_'+src+'_lat'])*1000 for r in cl]);ax.plot(ct,vals,label=src,lw=1,color=col)
   ax.set(xlabel='physical time [s]',ylabel='signed revision [mm]',title='Historical revision · direct updates');ax.legend(fontsize=7)
   for ax in axs.flat:ax.grid(alpha=.25)
   fig.suptitle(f'{k} {a:g}–{b:g} s | FA72 passive clone');fig.tight_layout();fig.savefig(out/f'{k}_{key(a,b)}.png',dpi=150);plt.close(fig)
def dynamics():
 out=D/'plots';out.mkdir(exist_ok=True);groups=collections.defaultdict(list)
 for r in csvrows(D/'VELOCITY_BUDGET.csv'):groups[(r['case'],float(r['start']),float(r['end']))].append(r)
 for (k,a,b),rr in groups.items():
  if (a,b) not in FOCUS[k]:continue
  fig,ax=plt.subplots(2,1,figsize=(12,7),sharex=True)
  for src in sorted({r['source'] for r in rr}):
   ss=[r for r in rr if r['source']==src];tt=np.array([float(r['t_s']) for r in ss]);dv=np.array([float(r['lat_v_delta_mps']) for r in ss]);dp=np.array([float(r['lat_p_delta_mm']) for r in ss]);
   ax[0].plot(tt,np.cumsum(dv),label=src,lw=1);ax[1].plot(tt,np.cumsum(dp),label=src,lw=1)
  ax[0].set(ylabel='cumulative Δv [m/s]',title='Finalized physical history · signed event sums');ax[1].set(xlabel='physical time [s]',ylabel='cumulative Δp [mm]')
  for aa in ax:aa.grid(alpha=.3);aa.legend(fontsize=8,ncol=5)
  fig.suptitle(f'{k} {a:g}–{b:g} s | separate ledger, not online M/C');fig.tight_layout();fig.savefig(out/f'{k}_{key(a,b)}_velocity.png',dpi=150);plt.close(fig)
if __name__=='__main__':
 for k in W:
  build(k);layout(k,f'FA72_{k}.xml')
  for w in FOCUS[k]:build(k,w)
 plots();dynamics()
