"""Use the previously pinned source, changing only worker admission bookkeeping."""
import sys,difflib,subprocess
from pathlib import Path
S=Path(__file__).resolve().parent
A=S.parent
w=Path(sys.argv[1])
assert __debug__ and not w.exists() and w.resolve()==w and w.is_relative_to(A/'build')
subprocess.run(['sha256sum','--quiet','-c','SOURCE.sha256'],cwd=A/'cache-boundary-v2',check=True)
subprocess.run([sys.executable,'-B',A/'cache-boundary-v2/overlay.py',w,sys.argv[2]],check=True)
p=w/'src/worker.cpp'
old=t=p.read_text()
for a,b in [
('struct Scene {','''// No second implementation of the original native timing/admission rules.
// Mark actual entry before the source starts any internal physical substep.
class AdmittedWorld final : public physxbridge::TwoPhaseWorld {
    using Base=physxbridge::TwoPhaseWorld;
public:
    using Base::Base;
    bool entered=false;
protected:
    void internalSingleStepSimulation(btScalar dt) override {
        entered=true;
        Base::internalSingleStepSimulation(dt);
    }
};
struct Scene {'''),
('physxbridge::TwoPhaseWorld world{','AdmittedWorld world{'),
('s.requested=world.stepSimulation','world.entered=false;\n            s.requested=world.stepSimulation'),
('            invalidateViews();\n            throw;', '            if(world.entered)invalidateViews();\n            throw;')]:
    assert t.count(a)==1,a
    t=t.replace(a,b)
p.write_text(t)
Path(str(w)+'.admission.patch').write_text(''.join(difflib.unified_diff(old.splitlines(True),t.splitlines(True),'step17','step18')))
with (w/'CMakeLists.txt').open('a') as f:
    f.write("""
set(R18 "${D6_ADAPTER_ROOT}/recovery-boundary-v2")
if(EXISTS "${R18}/original18.cpp")
    program(lr_original "${R18}/original18.cpp")
    target_include_directories(lr_original PRIVATE "${D6_ADAPTER_ROOT}/cache-boundary-v2")
    target_link_libraries(lr_original PRIVATE client ${CMAKE_DL_LIBS})
endif()
""")
