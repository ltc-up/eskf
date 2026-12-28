from audit import *
rows=[]
for k in ['sim_closed','fault']:
 for a in ['REF','DIR','Map','Bin','Prior']:
  z=np.load(k+'_'+a+'_pub1.npz')
  rows.extend(score(k,a,z['h'],z['x']))
save('ABLATIONS',rows)
