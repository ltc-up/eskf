from pathlib import Path
import shlex,subprocess,os,concurrent.futures
D=Path.cwd();E=D.parent;R=Path.home()/'flyagle/eskf_localizer';P=Path.home()/'flyagle/auto-eagle'
model=next(s[12:] for s in (D/'build.log').read_text().splitlines() if s.startswith('build_model='))
base=Path('/media/ltc/新加卷/autoeagle/eskf_build/build/incremental-v1')
B=max(base.glob('*'+model+'/run-*/eskf_localizer'),key=lambda p:(p/'CMakeFiles/eskf_node.dir/link.txt').stat().st_mtime)
def flags(d):
 return sum([shlex.split(l.split(' = ')[1]) for l in (d/'flags.make').read_text().splitlines() if l.startswith('CXX_') and ' = ' in l],[])
def link(d):return shlex.split((d/'link.txt').read_text())
core=flags(B/'CMakeFiles/eskf_core.dir');node=flags(B/'CMakeFiles/eskf_node.dir')
prod=flags(P/'build/ekf_localizer/CMakeFiles/ekf_localizer_node.dir')
jobs=[(core,D/'imu_propagation.cpp','imu.o'),(core,D/'eskf_filter.cpp','filter.o'),
      (core,D/'delayed_replay.cpp','replay.o'),(node,E/'FA69_20261228/harness.cpp','harness.o'),(prod,D/'ekf_module.cpp','module.o'),
      (prod,D/'time_delay_kalman_filter.cpp','delay.o')]
def compile(j):
 f,src,out=j;cmd=['g++',*f,'-I'+str(D),'-O1','-Wno-error','-c',str(src),'-o',out]
 print('COMPILE',out,flush=True);subprocess.run(cmd,check=True)
with concurrent.futures.ThreadPoolExecutor(max_workers=3) as ex:list(ex.map(compile,jobs))
cmd=link(B/'CMakeFiles/eskf_node.dir')
idx=cmd.index('CMakeFiles/eskf_node.dir/src/main.cpp.o')
cmd[idx:idx+1]=[str(D/x) for x in ['harness.o','imu.o','filter.o','replay.o']]
cmd[cmd.index('-o')+1]=str(D/'eskf_trace')
subprocess.run(cmd,cwd=B,check=True)
a=shlex.split((P/'build/ekf_localizer/CMakeFiles/ekf_localizer_node.dir/link.txt').read_text())[4:]
b=shlex.split((P/'build/ekf_converter/CMakeFiles/ekf_converter.dir/link.txt').read_text())[4:]
a=[str(P/'install/ekf_localizer/lib'/x) if x.startswith('libekf_localizer') else x for x in a]
subprocess.run(['g++','-o',str(D/'prod_trace'),*[str(D/x) for x in ['module.o','delay.o']],str(E/'FA68_20261227/extended/production.o'),str(E/'FA68_20261227/extended/converter.o'),*a,*b],check=True)
print('LINKED',flush=True)
