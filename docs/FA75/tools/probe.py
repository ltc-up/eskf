from pathlib import Path
import subprocess as sp, shlex,sys
D=Path.cwd();F=D.parent/'FA74';E=D.parent/'FA71_20261228'
def build(log):
 return Path(next(l[6:] for l in Path(log).read_text().splitlines() if l.startswith('build=')))/'eskf_localizer'
def link(b,name,objs):
 cmd=shlex.split((b/'CMakeFiles/eskf_node.dir/link.txt').read_text())
 i=cmd.index('CMakeFiles/eskf_node.dir/src/main.cpp.o')
 cmd[i:i+1]=list(map(str,objs));cmd[cmd.index('-o')+1]=str(D/name)
 sp.run(cmd,cwd=b,check=True)
def compile(b,p,obj,target='eskf_core'):
 flags=sum([shlex.split(l.split(' = ')[1]) for l in (b/f'CMakeFiles/{target}.dir/flags.make').read_text().splitlines() if l.startswith('CXX_') and ' = ' in l],[])
 sp.run(['g++',*flags,'-I'+str(F),'-O1','-Wno-error','-c',str(p),'-o',str(obj)],check=True)
