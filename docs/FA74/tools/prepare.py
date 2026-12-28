from pathlib import Path
import os,shutil
d=Path(os.environ['D']); old=d.parent/'FA73'; root=Path.home()/'flyagle/eskf_localizer'
for k in ['fault','sim_closed']:
 for ext in ['.in','.yaml']:
  p=d/(k+ext)
  if not p.exists():p.symlink_to(old/(k+ext))
