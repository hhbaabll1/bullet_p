"""Materialize public evaluation assets only after verifying each pinned file.

Run this from a *local copy* of the policy folder. Keep the distributed
results unchanged. The original HD1910 final/standup weights are not here.
Only the ONNX CPU snapshot is inferenced. The constants source is read
with ast.literal_eval, never imported or executed.
"""
from pathlib import Path
import urllib.request as net
import hashlib
HERE=Path(__file__).resolve().parent
ROOT='https://raw.githubusercontent.com/qiaosiyi/microduck_rl_hd1910/hd1910/'
SNAP='models/hd1910-walking-iter-2000/'
FILES={
    'SHA256SUMS':'43cdb76b5eeccebbe180f8eeb0965431ca4095b695e283fcc703757f081ced0f',
    'LICENSE':'2d3fd9ffffa70a4307498ec630b14a6b4731e010f8ddda92686eaf65733c2dfe',
    'README.md':'c1fa624ffd8f8bd5299c7d7dd1b8ca16f3b0d8de57dfd4eed3c2595ffa705320',
    'source_hashes.json':'35d0948a7f635fdb98674af494b7b5b241ade77c642ebb8b14534297a6514a76',
    'verification.json':'ed8e83d21749dfc5a39645dbac42a32c07fe5c4679ccba757e97f4dd13aa967e',
    'release.json':'fe5df1481d54830d99c6b8c4061e2e7a33e4f3eaa61c165a595f31ba4a98fc68',
    'microduck_constants.py':'ee5d68840ddd5835a755c6c28be31e3ee66125b2518477e567ca5f77dd5657e6',
    'policy.onnx':'40f7af33cc67218a9b5dc8c8daa4dc0c52260dfcbb76d8a71f66335cd254dec2'}
for name,expected in FILES.items():
    path=HERE/name
    if path.exists():
        data=path.read_bytes()
    else:
        prefix='src/mjlab_microduck/robot/' if name=='microduck_constants.py' else SNAP
        with net.urlopen(ROOT+prefix+name,timeout=45) as r:
            if not r.url.startswith('https://'):raise RuntimeError('TLS required')
            data=r.read(1024*1024)
    if hashlib.sha256(data).hexdigest()!=expected:raise RuntimeError('source changed '+name)
    if not path.exists():
        with path.open('xb') as f:f.write(data)
    print(name,expected)
