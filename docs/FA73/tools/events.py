from score import *
import mmap,yaml
sys.path.insert(0,'../FA71_20261228')
from analyze_full import records,index
windows={'fault':[(193.22,198.42),(198.445,199.5)],'sim_closed':[(76.54,97.54),(77,97),(377.97,385)],'l44':[(155,182.9),(182.9,190)],'l7':[(1001,1011),(1001,1168),(1168,1178)]}
def run(k,tag):
 l=np.array(yaml.safe_load(open(k+'.yaml'))['/**']['ros__parameters']['extrinsics']['imu_bosch'][:3])
 path=Path('../FA72_20261228/'+k+'_publish.bin' if tag=='A' else k+'_'+tag+'_publish.bin')
 sums=collections.defaultdict(lambda:np.zeros(6));out=[];o=O[k]
 h,p,y,v=tracks(k)['Raw'] if tag=='A' else load(k,tag,0)
 axes={(a,b):np.r_[axis(np.interp(a,(h-o)*1e-9,y))[1],0] for a,b in windows[k]}
 with path.open('rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
  for a,b,t,e,tx,et,kind,m in records(buf,decode=False):
   if kind!='PUBLISH_RAW':continue
   d=next(records(buf,a,b))[-1];P=d['P'];x=d['x']
   out.append([t,*x[2],*x[3],*np.sqrt(P.diagonal()),P[6,13]/np.sqrt(P[6,6]*P[13,13]),P[7,12]/np.sqrt(P[7,7]*P[12,12]),np.linalg.eigvalsh(P)[0]])
  for et,lo,hi in index(buf):
   t=(et-o)*1e-9;wins=[w for w in axes if w[0]<=t<=w[1]]
   if not wins:continue
   for _,_,_,eid,tx,_,kind,m in records(buf,lo,hi):
    if kind=='ESKF_PRED':src='CONTACT' if m['F'][0,3]==0 else 'INS';acc=1
    elif kind.startswith('ESKF_UPD:'):src=kind.split(':')[1];acc=m['status'][0,0]
    else:continue
    dp=m['x1'][0]-m['x0'][0]-(m['R1']-m['R0'])@l
    dv=m['x1'][1]-m['x0'][1]
    for w in wins:
     n=axes[w];sums[(*w,src)]+=[1,acc,n@dp*1000,n@dv,abs(n@dp)*1000,abs(n@dv)]
 stem=k+'_'+tag
 data=np.array(out);np.save(stem+'_state',data)
 save(stem+'_events',[dict(case=k,tag=tag,start=a,end=b,source=s,n=x[0],accepted=x[1],rear_lat_mm=x[2],imu_dv_lat=x[3],rear_path_lat_mm=x[4],imu_abs_dv_lat=x[5]) for (a,b,s),x in sums.items()])
 rows=[]
 for a,b in axes:
  t=(data[:,0]-o)*1e-9;d=data[(t>=a)&(t<=b)]
  rows.append(dict(case=k,tag=tag,start=a,end=b,n=len(d),min_eig=d[:,-1].min(),roll_bay_corr=np.median(d[:,-3]),pitch_bax_corr=np.median(d[:,-2]),bay_delta=d[-1,5]-d[0,5],bax_delta=d[-1,4]-d[0,4],vysig_start=d[0,11],vysig_end=d[-1,11],bgz_end=d[-1,3],ba_norm_end=np.linalg.norm(d[-1,4:7])))
 save(stem+'_cov',rows)
if __name__=='__main__':run(*sys.argv[1:])
