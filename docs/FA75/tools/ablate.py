from probe import *
from concurrent.futures import ThreadPoolExecutor
s=(Path.home()/'flyagle/eskf_localizer/src/estimation/delayed_replay.cpp').read_text()
b=build('v2.log')
def run(arm):
 src=s
 if arm=='Map':src=s.replace('const bool repeated_view = rear_model_', 'const bool repeated_view = false && rear_model_')
 if arm=='Bin':src=s.replace('.00775 * .00775 / 3.', '0.').replace('.01 * .01 / 3.', '0.')
 if arm=='Prior':src=s.replace('if (s.rear.priorDue(e.stamp_ns))','if (false && s.rear.priorDue(e.stamp_ns))')
 assert src!=s
 Path(arm+'.cpp').write_text(src)
 compile(b,arm+'.cpp',arm+'.o')
 link(b,'ablate_'+arm,[D/'restore_harness.o',D/(arm+'.o')])
with ThreadPoolExecutor(3) as pool:list(pool.map(run,['Map','Bin','Prior']))
