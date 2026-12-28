from pathlib import Path
import sys,os
k,tag=sys.argv[1:]
os.environ['FA72_DIR']=os.getcwd()
s=(Path(__file__).resolve().parents[2]/'FA72/tools/clone_diag.py').read_text()
s=s.replace('E.parent/"FA69_20261228"/f"{k}_A0.npz"','D/f"{k}_{tag}_pub0.npz"').replace("f'{k}_","f'{k}_{tag}_")
s=s.replace("W['fault']=W['sim_closed'].copy()", """W['fault']=W['sim_closed'].copy()
for name in ['fault','sim_closed']:
 W[name] += [(77,97),(193.22,198.38)]""")
s=s.replace("  elif e:", """  elif e:
   if k=="l44" and not any(a<=(et-ORIG[k])*1e-9<=b for a,b in [(66,78.1),(150,190.1),(290,294),(337,341),(905,918.1)]): continue""")
s=s.replace("cross_lat=float(n@U@n)", "sigma_lon=math.sqrt(max(0,float(u@delta@u))),cross_lat=float(n@U@n)")
s=s.replace("(77,97),(193.22,198.38)", "(77,97),(193.22,198.38),(78,97),(194,198.38),(124,140)")
exec(s)
