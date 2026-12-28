from probe import *
s=Path('events.cpp').read_text()
s=s.replace('  Estimate e;', '  if(v!=.15 || !available || !mode) continue;\n  Estimate e;')
s=s.replace('    if(!res.accepted)', '''    const auto S=(h*b.P*h.transpose()+tr.observation.R)(0,0);
    auto cov=[&](int j,int d){return (b.P.block<1,3>(j,d)*h.block<1,3>(0,d).transpose())(0,0);};
    std::cout<<i<<","<<S<<","<<cov(1,3)<<","<<cov(1,6)<<","<<cov(4,3)<<","<<cov(4,6)<<","<<so3Log(b.x.R).z()<<","<<(b.x.R.transpose()*b.x.v).y()<<"\\n";
    if(!res.accepted)''')
Path('components.cpp').write_text(s)
b=build('../FA74B_20261228/p1_build.log')
flags=sum([shlex.split(l.split(' = ')[1]) for l in (b/'CMakeFiles/eskf_core.dir/flags.make').read_text().splitlines() if l.startswith('CXX_') and ' = ' in l],[])
sp.run(['g++','-Iold_abi',*flags,'-O1','-c','components.cpp','-o','components.o'],check=True)
link(b,'components',[D/'components.o'])
