from pathlib import Path
import shlex,subprocess,concurrent.futures,os
D=Path(os.environ.get('FA72_DIR','/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA72_20261228')).resolve();E=D.parent/'FA71_20261228'
model=next(s[12:] for s in (E/'build.log').read_text().splitlines() if s.startswith('build_model='))
base=Path('/media/ltc/新加卷/autoeagle/eskf_build/build/incremental-v1')
B=max(base.glob('*'+model+'/run-*/eskf_localizer'),key=lambda p:(p/'CMakeFiles/eskf_node.dir/link.txt').stat().st_mtime)
def flags(d):return sum([shlex.split(l.split(' = ')[1]) for l in (d/'flags.make').read_text().splitlines() if l.startswith('CXX_') and ' = ' in l],[])
def compile(job):
 f,src,out=job;subprocess.run(['g++',*f,'-I'+str(D),'-O1','-Wno-error','-c',str(D/src),'-o',str(D/out)],check=True);print(out,flush=True)
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as ex:list(ex.map(compile,[(flags(B/'CMakeFiles/eskf_core.dir'),'replay_publish.cpp','replay_publish.o'),(flags(B/'CMakeFiles/eskf_node.dir'),'node_publish.cpp','node_publish.o')]))
cmd=shlex.split((B/'CMakeFiles/eskf_node.dir/link.txt').read_text());i=cmd.index('CMakeFiles/eskf_node.dir/src/main.cpp.o')
# Direct object precedes libeskf_ros.a so the native node archive member is not pulled.
cmd[i:i+1]=[str(x) for x in [E/'harness.o',E/'imu.o',E/'filter.o',D/'replay_publish.o',D/'node_publish.o']]
cmd[cmd.index('-o')+1]=str(D/'eskf_publish_trace')
subprocess.run(cmd,cwd=B,check=True);print('LINKED',flush=True)
