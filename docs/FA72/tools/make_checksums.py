import hashlib
from clone_diag import D
paths=sorted(p for p in D.rglob('*') if p.is_file() and not p.is_symlink() and '__pycache__' not in p.parts and p.name!='SHA256SUMS')
with (D/'SHA256SUMS').open('w') as out:
 for p in paths:
  h=hashlib.sha256()
  with p.open('rb') as f:
   for chunk in iter(lambda:f.read(8*1024*1024),b''):h.update(chunk)
  out.write(f'{h.hexdigest()}  {p.relative_to(D)}\n')
print(f'{len(paths)} files hashed')
