import csv,collections,math,json
import numpy as np
from analyze_full import D,ORIG,setup_axes,axis_at,Writer
setup_axes()
W={
 'sim_closed':[(76.54,97.54),(122.5,129),(193.22,198.42),(228.65,235),(335.745,342),(377.97,385)],
 'fault':[(76.54,97.54),(122.5,129),(193.22,198.42),(228.65,235),(335.745,342),(377.97,385)],
 'l44':[(66,78),(150,155),(155,182.9),(182.9,190),(290,294),(337,341),(905,912),(916,918)],
 'l7':[(952.627,971.804),(1001,1011),(1011,1168),(1001,1168),(1168,1178)]}
def matches(k,t):return [(k,a,b) for a,b in W[k] if a<=t<=b]
def new():return dict(pred_n=0,upd_n=0,pred_dvar=0.,upd_dvar=0.,pred_net=0.,upd_net=0.,pred_abs=0.,upd_abs=0.,first=None,last=None)
agg=collections.defaultdict(new);src=collections.defaultdict(lambda:dict(n=0,net=0.,abs=0.,dvar=0.))
def add(k,t,model,kind,v0,v1,dp):
 for key in matches(k,t):
  d=agg[(*key,model)]
  if d['first'] is None:d['first']=v0
  d['last']=v1;d[kind+'_n']+=1;d[kind+'_dvar']+=v1-v0
  d[kind+'_net']+=dp;d[kind+'_abs']+=abs(dp)
def source(k,t,model,s,v0,v1,dp):
 for key in matches(k,t):
  d=src[(*key,model,s)];d['n']+=1;d['net']+=dp;d['abs']+=abs(dp);d['dvar']+=v1-v0
def rows(p):
 with open(D/p) as f:yield from csv.DictReader(f)
for r in rows('ESKF_PROPAGATION_BUDGET.csv'):
 k=r['case'];t=float(r['t_s']);v0,v1,dp=map(float,(r['var0'],r['var1'],r['rear_lat_delta_m']))
 add(k,t,'ESKF','pred',v0,v1,dp)
seen=set()
for r in rows('ESKF_UPDATES.csv'):
 if r['accepted']!='1' or r['final_step_match']!='1':continue
 ident=(r['case'],r['event_id'],r['source'])
 if ident in seen:continue
 seen.add(ident)
 k=r['case'];t=float(r['t_s']);v0,v1,dp=map(float,(r['var0'],r['var1'],r['rear_lat_delta_m']))
 add(k,t,'ESKF','upd',v0,v1,dp);source(k,t,'ESKF',r['source'],v0,v1,dp)
for r in rows('PRODUCTION_EVENTS.csv'):
 k=r['case'];t=float(r['t_s']);v0,v1,dp=map(float,(r['var0'],r['var1'],r['rear_lat_delta_m']))
 if r['kind']=='PROD_PRED':add(k,t,'B27','pred',v0,v1,dp)
 elif float(r['accepted'] or 0)==1:
  add(k,t,'B27','upd',v0,v1,dp);source(k,t,'B27',r['kind'],v0,v1,dp)
def dump(name,rs):
 with open(D/name,'w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rs[0]));w.writeheader();w.writerows(rs)
out=[]
for (k,a,b,m),d in agg.items():
 v0=d.pop('first');v1=d.pop('last')
 out.append(dict(case=k,start=a,end=b,model=m,first_var=v0,last_var=v1,
   first_sigma_mm=math.sqrt(max(0,v0))*1000,last_sigma_mm=math.sqrt(max(0,v1))*1000,
   delta_var=v1-v0,variance_balance_error=(v1-v0)-d['pred_dvar']-d['upd_dvar'],**d))
dump('WINDOW_BUDGET.csv',out)
dump('SOURCE_BUDGET.csv',[dict(case=k,start=a,end=b,model=m,source=s,**v) for (k,a,b,m,s),v in src.items()])
nn=[]
for m,file in [('ESKF','ESKF_NEES.csv'),('B27','PROD_NEES.csv')]:
 data=collections.defaultdict(list)
 for r in rows(file):
  k=r['case'];t=float(r['t_s'])
  if not r.get('nees'):continue
  for key in matches(k,t):data[key].append([float(r['nees']),float(r['inside_95'])])
 for (k,a,b),v in data.items():
  x=np.array(v);x=x[np.isfinite(x).all(1)]
  if len(x):nn.append(dict(case=k,start=a,end=b,model=m,n=len(x),mean_nees=float(x[:,0].mean()),
    median_nees=float(np.median(x[:,0])),coverage_95=float(x[:,1].mean())))
dump('NEES_SUMMARY.csv',nn)
for r in out:
 if (r['case'],r['start']) in [('fault',193.22),('l44',155),('l7',1001)] and r['end'] in (198.42,182.9,1168):
  print(r)
