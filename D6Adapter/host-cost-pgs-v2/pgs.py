"""Extra resolution for the short SI-only frames. Do not replace the 72-point data."""
from pathlib import Path
import subprocess as sp,os,sys,hashlib
S=Path(__file__).resolve().parent
O=Path(os.environ['O']);J=Path(os.environ['J'])
src=S/'run.py'
assert hashlib.sha256(src.read_bytes()).hexdigest()=='03cd2ea16e391e61e644ecbb78648dc195608a8dd2abeb67f9215982aa607b39'
s=src.read_text().replace('rep=1 if smoke else 10','rep=1 if smoke else 20').replace('count=1 if smoke else 5','count=1 if smoke else 51')
s=s.replace('order=random.Random(732019)',"design=[x for x in design if x[1]==1 and x[2]==0]\norder=random.Random(732019)")
script=J/'pgs_long.py'
script.write_text(s)
sp.run(['taskset','-c','2',sys.executable,'-B',script,O/'pgs-extra',J/'official'],check=True)
