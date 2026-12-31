"""Verify source hashes and syntax without writing bytecode or modifying the release."""
from pathlib import Path
import hashlib,subprocess
S=Path(__file__).resolve().parent.parent
subprocess.run(['sha256sum','--quiet','-c','SOURCE.sha256'],cwd=S,check=True)
for f in S.rglob('*'):
    if f.suffix=='.sh':subprocess.run(['bash','-n',f],check=True)
    if f.suffix=='.py':compile(f.read_bytes(),str(f),'exec')
print('Source and syntax OK')
