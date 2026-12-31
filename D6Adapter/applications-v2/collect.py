"""Collect the accepted run only. Keep experiments and superseded builds in their own paths."""
from pathlib import Path
import json,os,shutil,hashlib
import numpy as np
base=Path(os.environ['R']);aligned=base/'align';out=base/'accepted'
def copy(root,items):
    for name in items.split():
        src=root/name;dst=out/name
        if src.is_symlink():raise ValueError(src)
        dst.parent.mkdir(parents=True,exist_ok=True)
        if src.is_dir():shutil.copytree(src,dst)
        else:shutil.copy2(src,dst)
pre={}
for d in sorted((base/'win-rollout').glob('*/closed.npz')):
    old=np.load(d);new=np.load(aligned/d.relative_to(base))
    assert set(old.files)==set(new.files)
    pre[d.parent.name]={k:bool(np.array_equal(old[k],new[k])) for k in old.files}
    assert all(pre[d.parent.name].values())
assert len(pre)==6
out.mkdir()
copy(base,"""bench inputs portable closed20 onnx-win four sdk-release sdk-checked template
evidence/scalar-final evidence/simd-final previous.log before.log after.log export.log registry191.csv
four.log viewer.log closed20.log toolchain.log deps.log Applications20-linux-x86_64.tar.gz replay.log""")
copy(aligned,"""evidence/win64-final win-rollout win-rollout.log windows-compat.patch abi.log
win64.configure win64.build wine-init.log wine-final.log""")
copy(base,"rerun.log")
shutil.copy2(Path(os.environ['W'])/'bench/recheck.log',out/'bench-recheck.log')
copy(Path(os.environ['S']),"native-win/evidence")
copy(Path(os.environ['W']),"rollout/release.json rollout/SHA256SUMS rollout/LICENSE")
(out/'alignment-comparison.json').write_text(json.dumps(pre,indent=2)+'\n')
assert not any(f.is_symlink() for f in out.rglob('*'))
