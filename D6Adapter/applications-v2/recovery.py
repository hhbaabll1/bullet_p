"""Reuse the unmodified reference comparator on the explicitly controlled plane."""
import sys,os,json
from pathlib import Path
sys.path.insert(0,str(Path(os.environ['D'])/'examples/microduck'))
import WalkingRecoveryCompare as ref
p=Path(os.environ['R'])
fixture=p/'bench/recovery-controlled'
data=ref.read_fixture(fixture)
for name in sys.argv[1:]:
    cases={}
    base=p/'evidence'/name
    for b in ('bullet','d6'):
        for pose in ('prone','supine'):
            k=b+'-passive-'+pose
            try:
                cases[k]=ref.compare(fixture,base/'recovery'/k,data,b,pose,0.005,40)
            except (OSError,KeyError,ValueError,AssertionError,RuntimeError) as exc:
                cases[k]={'plumbing_pass':False,'failure':str(exc)}
            print(name,k,cases[k].get('failure','pass'))
    (base/'recovery-compare.json').write_text(json.dumps(cases,indent=2)+'\n')
