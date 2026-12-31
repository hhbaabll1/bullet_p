from pathlib import Path
import shutil,sys
s=Path(__file__).resolve().parent
a=s.parent
dest=Path(sys.argv[1]).resolve()
assert dest.is_relative_to(a/'build')
f=dest/'fixtures'
f.mkdir(parents=True,exist_ok=True)
for p in [a/'build/d6-fp64-step13-20261221-01/final/world_fixture.hpp',a/'examples/tgs_settings.hpp',
          a/'acceptance-v2/boundary/loaded.cpp',*(a/'contact-v2/tests'/name for name in
          ['routing.cpp','friction.cpp','islands.cpp','boundary.cpp'])]:
    shutil.copy2(p,f/p.name)
for p in [s/'CMakeLists.txt',s/'scene.hpp',*s.glob('*.cpp')]:
    if p.name!='special.cpp':shutil.copy2(p,dest/p.name)
