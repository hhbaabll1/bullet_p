"""Repeat the exact ABBA experiment with the same library pathname for both consumers.
Reject if the providers are not in fact byte-identical. Equal-length child arguments.
"""
import hashlib,sys,subprocess
from pathlib import Path
W=Path(sys.argv[2])
base,new=[Path((W/(v+'.provider')).read_text().strip()) for v in ['base','new']]
digest=hashlib.sha256(base.read_bytes()).digest()
if digest!=hashlib.sha256(new.read_bytes()).digest():raise ValueError('not the same provider')
src=Path(__file__).with_name('run.py')
original=src.read_text()
key="W/v/('prep_'+p),(W/(v+'.provider')).read_text().strip(),str(i)],capture_output=True"
replacement="'./prep_'+p,str(base),str(i)],cwd=W/v,capture_output=True"
if original.count(key)!=1:raise RuntimeError('runner source mismatch')
exec(compile(original.replace(key,replacement),str(src),'exec'))
