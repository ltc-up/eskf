from probe import *
b=build('v2.log')
s=(D.parent/'FA74B_20261228/synthetic_pair_oracle.cpp').read_text()
Path('handoff.cpp').write_text(s[:s.index(' // Adverse')]+s[s.index(' std::cout<<"phase,'):])
s=Path('slow.cpp').read_text().replace('double vy=v*std::clamp((t-.5)/1.,0.,1.);','double phase=std::clamp(t-.5,0.,1.); double vy=v*(1.-std::cos(M_PI*phase))*.5;').replace('(t>=.5&&t<1.5)?v/1.:0.', '(t>=.5&&t<1.5)?v*(std::cos(M_PI*phase)-std::cos(M_PI*(phase+.01)))*50.:0.')
assert 'std::cos' in s and ')*50.' in s
Path('smooth.cpp').write_text(s)
for name in ['handoff','smooth']:
 compile(b,name+'.cpp',name+'.o')
 link(b,name,[D/(name+'.o')])
 with open(name+'.csv','w') as f,open(name+'_events.csv','w') as err:sp.run(['./'+name],stdout=f,stderr=err,check=True)
