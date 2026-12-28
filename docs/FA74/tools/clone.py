"""Passive clone reconstruction using native trace F and independent contact Q."""
from pathlib import Path
import sys,os
k=sys.argv[1]
os.environ['FA72_DIR']=os.getcwd()
s=(Path(__file__).resolve().parents[2]/'FA72/tools/clone_diag.py').read_text()
s=s.replace('E.parent/"FA69_20261228"/f"{k}_A0.npz"','D/f"{k}_C_pub0.npz"')
s=s.replace("return D/f'{k}_publish.bin'","return D/f'{k}_C_publish.bin'")
s=s.replace("F@p@F.T+G@Q@G.T-m['P1']","F@p@F.T+G@Q@G.T+m.get('extra',0)-m['P1']")
s=s.replace("sigma_absolute=math.sqrt", "sigma_lon=math.sqrt(max(0,float(u@delta@u))),sigma_absolute=math.sqrt")
s=s.replace("W['fault']=W['sim_closed'].copy()", """W['fault']=W['sim_closed'].copy()
for name in ['fault','sim_closed']:
 W[name] += [(78,97),(194,198.38),(124,140)]""")
s=s.replace("f'{k}_clone.csv'","f'{k}_C_clone.csv'").replace("f'{k}_checks.json'","f'{k}_C_checks.json'")
s=s.replace("for kind,m in ops:", """for oi,(kind,m) in enumerate(ops):
  # Native propagation inside the directional map is an intermediate probe.
  if kind=='ESKF_PRED' and oi+1<len(ops) and ops[oi+1][0]=='ESKF_PRED' and np.max(abs(ops[oi+1][1]['P0']-m['P0']))<1e-12:continue""")
exec(s)
