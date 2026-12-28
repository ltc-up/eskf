import csv,collections,math,struct,heapq,xml.etree.ElementTree as ET
from pathlib import Path
from mcap.reader import make_reader
from mcap.writer import Writer,CompressionType
D=Path(__file__).resolve().parent
F=D.parent/'FA70_20261228'
O=dict(sim_closed=1798110232532066000,fault=1798110232532066000,l44=1763205419863639180,l7=1791984957733924379)
W=dict(sim_closed=[(76,98),(122,129),(192.6,199.5),(228,235),(335,342),(377,385)],fault=[(76,98),(122,129),(192.6,199.5),(228,235),(335,342),(377,385)],l44=[(66,78),(150,190),(290,294),(337,341),(905,918)],l7=[(952.627,971.804),(1001,1178)])
vals={k:{} for k in O}
def put(k,t,name,v,add=False):
 try:v=float(v)
 except (ValueError,TypeError):return
 if not math.isfinite(v):return
 bucket=round(t*10); key=(bucket,name)
 vals[k][key]=(vals[k].get(key,0.)+v) if add else v
for r in csv.DictReader(open(D/'ESKF_STATES.csv')):
 k=r['case'];t=float(r['t_s'])
 # All four effective baseline YAML files disable stationary mode.
 put(k,t,'eskf_stationary_mode',0.)
 for c in ['roll','pitch','yaw','bg_x','bg_y','bg_z','ba_x','ba_y','ba_z']:
  put(k,t,'eskf_'+c,r[c])
 for c,n in [('lat_var','lat_sigma_m'),('lon_var','lon_sigma_m'),('lat_vel_var','lat_vel_sigma_mps')]:
  put(k,t,'eskf_'+n,math.sqrt(max(0,float(r[c]))))
for r in csv.DictReader(open(D/'ESKF_PROPAGATION_BUDGET.csv')):
 put(r['case'],float(r['t_s']),'eskf_pred_lat_delta_m',r['rear_lat_delta_m'],True)
 put(r['case'],float(r['t_s']),'eskf_pred_lat_delta_var',r['delta_var'],True)
for r in csv.DictReader(open(D/'ESKF_UPDATES.csv')):
 if r['accepted']!='1':continue
 k=r['case'];t=float(r['t_s']);src=r['source'].lower()
 put(k,t,'eskf_'+src+'_accepted_count',1.,True)
 put(k,t,'eskf_'+src+'_lat_delta_m',r['rear_lat_delta_m'],True)
 put(k,t,'eskf_'+src+'_lat_delta_var',float(r['var1'])-float(r['var0']),True)
for r in csv.DictReader(open(D/'PRODUCTION_EVENTS.csv')):
 if r['kind']=='PROD_PRED' or r['accepted']=='1':
  put(r['case'],float(r['t_s']),'b27_lat_sigma_m',math.sqrt(max(0,float(r['var1']))))
for r in csv.DictReader(open(D/'NDT_DETAILS.csv')):
 k=r['case'];t=float(r['receive_t_s']);m=r['model'].lower()
 for c in ['prior_lat_innovation_m','lat_gain','lat_correction_m']:
  put(k,t,m+'_ndt_'+c,r[c],c=='lat_correction_m')
def write(k,clip=False):
 src=F/f'FA70_{k}.mcap';dest=D/f'FA71_{k}{"_windows" if clip else ""}.mcap'
 with src.open('rb') as f,dest.open('wb') as o:
  rd=make_reader(f,validate_crcs=True);s=rd.get_summary()
  w=Writer(o,compression=CompressionType.ZSTD,enable_crcs=True);w.start(profile='ros2',library='FA71 archived data with diagnostic projections')
  sm={i:w.register_schema(x.name,x.encoding,x.data) for i,x in s.schemas.items()}
  cm={i:w.register_channel(c.topic.replace('/fa70/','/fa71/'),c.message_encoding,sm.get(c.schema_id,0),metadata=c.metadata) for i,c in s.channels.items()}
  scalar=w.register_schema('std_msgs/msg/Float64','ros2msg',b'float64 data\n')
  diag={n:w.register_channel('/fa71/analysis/'+n,'cdr',scalar,metadata={'time':'physical event bucket 100 ms; last value or sum within bucket','derived':'true'}) for n in sorted({name for _,name in vals[k]})}
  def keep(t):return not clip or any(a-.5<=t<=b+.5 for a,b in W[k])
  def orig():
   for _,c,m in rd.iter_messages(log_time_order=True):
    if keep((m.log_time-O[k])*1e-9):yield m.log_time,cm[c.id],m.data,m.publish_time,m.sequence
  def derived():
   for (bucket,n),v in sorted(vals[k].items()):
    t=bucket*.1
    if keep(t):
     h=O[k]+bucket*100000000
     yield h,diag[n],b'\x00\x01\x00\x00'+struct.pack('<d',v),h,0
  for h,c,data,pub,seq in heapq.merge(orig(),derived(),key=lambda x:x[0]):w.add_message(c,h,data,pub,seq)
  w.finish()
 print(dest.name,flush=True)
 with dest.open('rb') as f:
  count=sum(1 for _ in make_reader(f,validate_crcs=True).iter_messages(log_time_order=False))
 print('CRC messages',count,flush=True)
 tree=ET.parse(F/f'FA70_{k}.xml')
 for el in tree.iter():
  for a,v in list(el.attrib.items()):el.set(a,v.replace('/fa70/','/fa71/'))
 tabs=tree.getroot().find('tabbed_widget')
 groups=[('11 横向位置标准差',['eskf_lat_sigma_m','b27_lat_sigma_m']),('12 传播与观测横向修正',['eskf_pred_lat_delta_m','eskf_nhc_lat_delta_m','eskf_lidar_lat_delta_m','eskf_wheel_lat_delta_m']),('13 NDT 创新与增益',['eskf_ndt_prior_lat_innovation_m','b27_ndt_prior_lat_innovation_m','eskf_ndt_lat_gain','b27_ndt_lat_gain']),('14 姿态与偏置',['eskf_roll','eskf_pitch','eskf_ba_y','eskf_bg_y']),('15 模式与来源',['eskf_stationary_mode','eskf_nhc_accepted_count','eskf_lidar_accepted_count','eskf_wheel_accepted_count'])]
  # no GUI claims; standard PlotJuggler time-series layout
 for title,names in groups:
  tab=ET.SubElement(tabs,'Tab',containers='1',tab_name=title);con=ET.SubElement(tab,'Container')
  spl=ET.SubElement(con,'DockSplitter',orientation='-',count='1',sizes='1.0');area=ET.SubElement(spl,'DockArea',name=title)
  plot=ET.SubElement(area,'plot',mode='TimeSeries',style='Lines',line_width='1.5')
  for n,col in zip(names,['#2070bb','#8053a5','#d62728','#e68613']):
   if any(nn==n for _,nn in vals[k]):ET.SubElement(plot,'curve',name='/fa71/analysis/'+n+'/data',color=col)
 tree.write(D/f'FA71_{k}.xml',encoding='utf-8',xml_declaration=True)
if __name__=='__main__':
 for k in O:
  write(k);write(k,True)
