from pathlib import Path
import sys,struct,numpy as np
sys.path.insert(0,str(Path.cwd().parent/'FA57_20261227'))
from streams import read
for k in sys.argv[1:]:
 z={i:[] for i in [0,1,2,3,7]}
 for r,t,i,b in read(k+'.in'):
  if i==0:v=struct.unpack_from('<3d72x3d',b,132)
  elif i==1:v=struct.unpack_from('<2d',b,100)
  elif i==2:v=[b[29]]
  elif i==3:v=struct.unpack_from('<4d',b,20)
  elif i==11:v=struct.unpack_from('<4f',b,12);i=3
  elif i==7:v=struct.unpack_from('<2d',b,20)
  else:continue
  z[i].append([r,t,*v])
 np.savez(k+'_sensors',**{str(i):np.array(a) for i,a in z.items()})
