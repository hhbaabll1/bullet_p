set -eo pipefail
cd /home/ai/wangky/physics/bullet_p
B=build/native-cpu-policy-20261215/double
R=$(mktemp -d test/PhysXContact/results/native-cpu-policy-20261215/ordinary-XXXXXX)
echo "$R"
python3 - "$R" <<'PY'
from pathlib import Path
import sys
f=Path('test/PhysXPrismaticConstraint/test_ordinary_joint_tgs.cpp')
s=f.read_text()
key='world.setTgsIterations(8,2);'
assert s.count(key)==1
s=s.replace(key, key+"""
        btPhysXCpuSceneSettings cpu;
        cpu.m_enabled=true;
        cpu.m_enableSolverResidualReporting=true;
        cpu.m_enhancedDeterminism=true;
        if (!world.getContactRouting().setCpuSceneSettings(cpu).isOk()) std::abort();
    """)
(Path(sys.argv[1])/'ordinary.cpp').write_text('#include <cstdlib>\n'+s)
PY
exe="$B/cpu-ordinary-replay"
g++ -std=c++11 -DBT_USE_DOUBLE_PRECISION -DNDEBUG -O2 -Isrc "$R/ordinary.cpp" "$B/src/BulletDynamics/libBulletDynamics.a" "$B/src/BulletCollision/libBulletCollision.a" "$B/src/LinearMath/libLinearMath.a" -lpthread -o "$exe"
status=0
ulimit -c 0
for mode in mixed kinematic feedback extension sleeping zero_response_spring wake_chain collision_lifecycle five_joint_world spherical_break eight_joint_world eight_joint_world_native_float; do
  result=0
  "$exe" "$mode" > "$R/$mode.log" 2>&1 || result=$?
  if test "$result" != 0; then cat "$R/$mode.log"; status=1; fi
  echo "$mode $result" | tee -a "$R/status.txt"
done
exit "$status"
