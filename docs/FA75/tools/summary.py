from audit import *
for k in ['sim_closed','fault']:
 z=np.load(k+'_C_pub1.npz')
 for x in score(k,'C',z['h'],z['x']):print(k,x['start'],*[round(x[a],2) for a in ['xy_rms','fixed_ptp','max_step','lon_net']])
