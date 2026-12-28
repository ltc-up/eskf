from score import *
from mcap.writer import Writer,CompressionType
import struct,heapq,xml.etree.ElementTree as ET
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
source=(Path(__file__).resolve().parents[2]/'FA72/tools/visualize.py').read_text()
exec(source[source.index('POINT_SCHEMA='):source.index('def csvrows')])
colors=dict(GT='#171717',NDT='#91979f',Raw='#2467bf',D='#cf3440',Park='#138549',ParkD='#009fae',B27='#8044ba')
focus=dict(sim_closed=(76.54,97.54),fault=(193.22,198.42),l44=(155,182.9),l7=(1001,1168))
local=dict(sim_closed=(75.5,98.6),fault=(192.72,199.5),l44=(150,190),l7=(999,1178))
def multi(k):
 o=O[k];a,b=focus[k];lo,hi=local[k];sim=k in ['sim_closed','fault']
 tr=tracks(k);tr.pop('B15')
 for i,name in enumerate(['Park','ParkD']):tr[name]=load(k,'hold',i)
 h,_,yaw,_=tr['D'];t=(h-o)*1e-9
 g=interp(t,ts,gt[:,:2],.15) if sim else None
 if sim:tr['GT']=(h,g,np.interp(t,ts,gy),None)
 sens=dict(np.load(k+'_sensors.npz'));nd=sens['7'];tr['NDT']=(nd[:,1].astype('i8'),nd[:,2:],None,None)
 u,n=axis(np.interp(a,ts,gy) if sim else np.interp(a,t,yaw))
 names=[x for x in colors if x in tr];series={}
 def add(name,hh,v):
  v=np.asarray(v);m=np.isfinite(v) if v.ndim==1 else np.isfinite(v).all(1)
  j=np.argsort(hh[m],kind='stable');series[name]=(hh[m][j],v[m][j])
 ix=(t>=a)&(t<=b);fig,axs=plt.subplots(3,1,figsize=(11,8),sharex=True,layout='constrained')
 for name in names:
  hh,p,y,v=tr[name];tt=(hh-o)*1e-9
  add('xy/'+name,hh,p);m=(tt>=lo)&(tt<=hi);add('local/'+name,hh[m],p[m])
  m=(tt>=a)&(tt<=b);rel=(p[m]-p[m][0])@np.array([u,n]).T
  add('entry/'+name,hh[m],rel*1000)
  if name!='NDT':
   axs[0].plot(tt[m]-a,rel[:,1]*1000,label=name,color=colors[name],lw=1.6)
   add('lat/'+name,hh[m],rel[:,1]*1000)
  if v is not None:
   add('vx/'+name,hh,v[:,0])
   if name!='B27':add('vy/'+name,hh,v[:,1])
   if name in ['D','ParkD']:
    axs[1].plot(tt[m]-a,v[m,1]*1000,color=colors[name])
    add('diff/'+name,hh[1:],(np.diff(p,axis=0)@n)/np.diff(tt))
  if sim and name!='GT':
   e=p-interp(tt,ts,gt[:,:2],.15);ang=np.interp(tt,ts,gy)
   add('e_lat/'+name,hh,(-np.sin(ang)*e[:,0]+np.cos(ang)*e[:,1])*1000)
   add('e_lon/'+name,hh,(np.cos(ang)*e[:,0]+np.sin(ang)*e[:,1])*1000)
   add('error/'+name,hh,np.linalg.norm(e,axis=1))
 z=np.load(k+'_hold_pub0.npz');att=Rotation.from_quat(z['x'][:,3:7]).as_euler('xyz')
 for i,name in enumerate(['roll','pitch']):add(name,z['h'],att[:,i])
 for tag in ['A','hold']:
  base=Path('../FA72_20261228/'+k+'_clone.csv' if tag=='A' else k+'_hold_clone.csv')
  rs=[r for r in csv.DictReader(open(base)) if float(r['start'])==a and float(r['end'])==b]
  hh=np.array([int(r['t_ns']) for r in rs])
  for name,col in [('M','M_lat'),('C','C_lat'),('sigma','sigma_relative'),('absolute','sigma_absolute'),('Mlon','M_lon'),('Clon','C_lon')]:
   val=np.array([float(r[col]) for r in rs])*1000;add(tag+'/'+name,hh,val)
   if name in ('M','C'):axs[2].plot((hh-o)*1e-9-a,val,label=tag+' '+name,ls='-' if name=='M' else '--',color=colors['D' if tag=='A' else 'Park'])
  d=np.load(k+'_'+tag+'_state.npy')
  for j,name in enumerate(['bg_x','bg_y','bg_z','ba_x','ba_y','ba_z','sigma_px','sigma_py','sigma_pz','sigma_vx','sigma_vy','sigma_vz','sigma_roll','sigma_pitch']):
   add(tag+'/'+name,d[:,0].astype('i8'),d[:,j+1])
 gate=dict(np.load(k+'_hold_gate.npz'))
 for key,v in gate.items():
  if key!='t':add('gate/'+key,o+np.rint(gate['t']*1e9).astype('i8'),v.astype(float))
 for i,fields in [('0','gx gy gz ax ay az'),('1','optical_x optical_y'),('2','stst_original'),('3','fl fr rl rr')]:
  z=sens[i]
  for j,name in enumerate(fields.split()):add('sensor/'+name,z[:,1].astype('i8'),z[:,2+j])
 health=list(csv.reader(open(k+'_hold_pubhealth.csv')))
 add('valid',np.array([int(r[1]) for r in health]),np.array([float(r[2]=='VALID') for r in health]))
 if k=='l44':
  z=np.load('gps.npz');add('gps_error',z['t'],z['xy'])
 for ax,title in zip(axs,['Lateral change (mm)','Body vy (mm/s)','M and C (mm)']):
  ax.set_ylabel(title);ax.grid(alpha=.23);ax.spines[['top','right']].set_visible(False)
 axs[0].legend(ncol=6,loc='best');axs[2].legend(ncol=4);axs[2].set_xlabel('Seconds from window entry')
 fig.suptitle(f'{k}    /    {a:g} – {b:g} s     •     Rear axle',weight='bold')
 stem='FA73_'+k;fig.savefig(stem+'.png',dpi=150);plt.close(fig)
 def build(dest,clip):
  w=Writer(dest+'.mcap',compression=CompressionType.ZSTD,enable_crcs=True);w.start(profile='ros2')
  ids=[w.register_schema('std_msgs/msg/Float64','ros2msg',b'float64 data\n'),w.register_schema('geometry_msgs/msg/PointStamped','ros2msg',POINT_SCHEMA)]
  used=set();streams=[]
  def gen(hh,v,ch,xy):
   for tm,x in zip(hh,v):
    tm=int(tm);yield tm,ch,point(tm,*x) if xy else scalar(x)
  for key,(hh,v) in series.items():
   if clip:
    j=(hh>=o+round(lo*1e9))&(hh<=o+round(hi*1e9));hh,v=hh[j],v[j]
   if not len(hh):continue
   used.add(key);xy=int(v.ndim==2)
   ch=w.register_channel('/fa73/'+key,'cdr',ids[xy]);streams.append(gen(hh,v,ch,xy))
  for tm,ch,payload in heapq.merge(*streams):w.add_message(ch,tm,payload,tm)
  w.finish()
  root=ET.Element('root',version='3.0');tabs=ET.SubElement(root,'tabbed_widget',name='Main Window',parent='main_window')
  def page(title,groups,xy=False):
   groups=[[s for s in g if s in used] for g in groups];groups=[g for g in groups if g]
   tab=ET.SubElement(tabs,'Tab',containers='1',tab_name=title);co=ET.SubElement(tab,'Container')
   sp=ET.SubElement(co,'DockSplitter',orientation='|',count=str(len(groups)),sizes=';'.join(['1.0']*len(groups)))
   for j,keys in enumerate(groups):
    area=ET.SubElement(sp,'DockArea',name=title+' '+str(j));pl=ET.SubElement(area,'plot',mode='XYPlot' if xy else 'TimeSeries',style='Lines',line_width='1.5')
    for i,key in enumerate(keys):
     path='/fa73/'+key;short=key.split('/')[-1];col=colors.get(short,['#2563a8','#c53035','#009580','#7a43a8','#bb7100'][i%5])
     args=dict(name=path+'/data',color=col)
     if xy:args.update(name=short,curve_x=path+'/point/x',curve_y=path+'/point/y')
     ET.SubElement(pl,'curve',args)
  group=lambda p:[p+'/'+n for n in names]
  for title,p in [('01 后轴 XY · m','xy'),('02 刹停起步 · m','local'),('03 入口对齐 · mm','entry')]:page(title,[group(p)],True)
  page('04 GT 横纵误差 · mm' if sim else '04 入口横移 · mm',[group('e_lat'),group('e_lon')] if sim else [group('lat')])
  page('05 相对运动与入口修订 · mm',[[s+'/'+key for s in ['A','hold']] for key in ['M','C','sigma','absolute']])
  page('06 后轴速度与固定轴位置差分 · mps',[['vx/D','vx/ParkD'],['vy/D','vy/ParkD'],['diff/D','diff/ParkD']])
  page('07 姿态与零偏及标准差',[['roll','pitch']]+[['hold/'+p+x for x in 'xyz'] for p in ['ba_','bg_','sigma_v']])
  page('08 资格与传感器',[['gate/mode','gate/ready','gate/opt'],['gate/wheel','gate/v'],['gate/acc','gate/delta'],['sensor/gx','sensor/gy','sensor/gz']])
  page('09 生产对照 · mm',[['lat/D','lat/ParkD','lat/B27'],['vx/D','vx/ParkD','vx/B27']])
  page('10 高速与有效覆盖',[['error/D','error/ParkD','error/B27','gps_error'],['vx/ParkD'],['valid']])
  ET.indent(root);ET.ElementTree(root).write(dest+'.xml',encoding='utf-8',xml_declaration=True)
 build(stem+'_stop',True);build(stem,False)
if __name__=='__main__':multi(sys.argv[1])
