from pathlib import Path
import os,sys,csv
root=Path.cwd()
os.chdir('../FA55C_20261226/dot_full');sys.path.insert(0,os.getcwd());__file__=str(Path.cwd()/'evaluate.py')
exec(Path('evaluate.py').read_text().split('tracks={}')[0])
os.chdir(root)
rows=[]
for name,path in [('D','../FA69_20261228/l44_A1'),('B27','../FA68_20261227/l44_B270'),('realD','l44_real_pub1'),('holdD','l44_hold_pub1')]:
 z=np.load(path+'.npz');x=z['x']
 ok,e,lat,lon=evaluate(z['h'],x[:,:3],x[:,3:7],np.eye(3),np.zeros(3))
 for lap in ['all']+['lap%d'%i for i in range(8)]:
  m=ref&ranges[lap]&(sp>=25);a=m&ok
  rows.append(dict(case='l44',output=name,group='GPS1_high_'+lap,n=a.sum(),expected=m.sum(),coverage=a.sum()/m.sum(),xy_rms_mm=np.sqrt(np.mean(norm(e[a])**2))*1000))
 if name=='holdD':np.savez('gps',t=times[a|ref],xy=norm(e[a|ref]),speed=sp[a|ref])
with open('GPS.csv','w') as f:
 c=csv.DictWriter(f,fieldnames=rows[0]);c.writeheader();c.writerows(rows)
