# 刚体 PATCH 扭转摩擦　顺序 5 验收

2026-12-03 在 4090 验收。原版 PhysX 5.6.1 固定为 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。支撑使用原有接触帧、刚体质量与惯量状态、PATCH 锚点缓存和逐对路由。之前的实验协议和结果继续保存在各自目录。 [编译器与源码校验和](environment.txt) · [启用方式与物理合同](../../../../docs/physx-integration/contact-torsional-phase5.md)

## 通过结果

| 配置 | CTest 通过 | 相对顺序 4 新增 | 实际命令和结果 |
|---|---:|---:|---|
| 双精度 Release，无 SDK | 174/174 | 5 | [命令](double/commands.log) · [CTest](double/ctest.log) · [XML](double/ctest.xml) |
| 单精度 Release，无 SDK | 77/77 | 5 | [命令](float/commands.log) · [CTest](float/ctest.log) · [XML](float/ctest.xml) |
| 双精度 Debug，ASan／UBSan | 103/103 | 5 | [命令](sanitizer/commands.log) · [CTest](sanitizer/ctest.log) · [XML](sanitizer/ctest.xml) |
| 原版 PhysX SDK，接触与 Articulation 对照 | 43/43 | 2 | [命令](native/commands.log) · [CTest](native/ctest.log) · [XML](native/ctest.xml) |

四组按测试名逐一比对顺序 4，均覆盖此前对应配置的测试。新增五项无 SDK 用例覆盖半径和锚点、纯角响应与惯量缩放、缓存及失败写回、两个世界各自的 Bullet／TGS 混合与全合格对 TGS。ASan／UBSan 日志没有诊断。 [顺序 4 的正式结果](../contact-patch-phase4-20261203-v1/report.md)

固定对单位逆惯量、法向冲量 `2`、动摩擦 `0.4`、最小半径 `0.2` 的饱和扭转冲量为 `0.16`，初始旋转速度 `4` 降为 `3.84`。名义半径 `0.5` 与最深有效穿透 `0.0625` 得到有效半径 `0.176777`。两个世界的混合堆叠用例中，TGS 接触的法向冲量为 `3`，上方刚体收到角冲量 `−0.24`，原生 Bullet 地面同时向共享刚体施加 `−0.16`。全合格对使用 TGS 时，未配置扭转半径的地面对给出零扭转角冲量。 [双精度完整日志](double/ctest.log)

两项新增 SDK 用例覆盖十二组单步输入和五帧固定输入序列。单步最大位置差 `1.59e−9`，姿态矩阵差 `3.95e−8`，线速度差 `1.81e−7`，角速度差 `1.24e−6`，法向冲量差 `1.52e−7`，切向冲量差 `6.56e−8`。五帧中第 3 帧只靠扭转滑移使锚点失效，第 4 帧冷启动，第 5 帧重新使用静摩擦锚点。原版扭转响应通过角速度及锚点复用测量，迁入标量反馈另用解析上界和双端角动量验证。 [SDK 固定输入日志](native/ctest.log)

## 改动文件与层次

| 层次 | 改动 |
|---|---|
| 约束构建 | 沿用 `btPhysXContactInput` 的有序端点、半径字段和逐项取最大值规则。 |
| 后端准备与求解 | 在原 PATCH 块准备单锚点扭转行、纯角 Jacobian 和有效半径。共享本轮法向载荷、角响应、TGS 子步及锚点失效。 [btPhysXHardContactTgs.h](../../../../src/BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h) · [btPhysXHardContactTgs.cpp](../../../../src/BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.cpp) |
| 同世界写回 | 两个世界共用的接触路由提供扭转计数和逐流形反馈。 [btPhysXContactRouting.h](../../../../src/BulletDynamics/Dynamics/btPhysXContactRouting.h) · [btPhysXContactRouting.cpp](../../../../src/BulletDynamics/Dynamics/btPhysXContactRouting.cpp) |
| 固定输入与混合用例 | [test_physx_patch_contact_tgs.cpp](../../test_physx_patch_contact_tgs.cpp) · [test_physx_contact_hybrid.cpp](../../test_physx_contact_hybrid.cpp) |
| 原版 SDK 对照与测试注册 | SDK 夹具保留接触端点顺序并将动态刚体排在求解体数组开头，支持独立验证两种运动学端点顺序。 [native_contact_fixture.cpp](../../native_contact_fixture.cpp) · [test_physx_contact_native.cpp](../../test_physx_contact_native.cpp) · [CMakeLists.txt](../../CMakeLists.txt) |
| 接手资料 | [HANDOFF](../../../../docs/physx-integration/HANDOFF.md) · [公共接口](../../../../docs/physx-integration/public-interfaces.md) · [分类矩阵](../../../../docs/physx-integration/inventory/classification-matrix.md) · [硬法向](../../../../docs/physx-integration/contact-hard-normal-phase2.md) · [同世界路由](../../../../docs/physx-integration/contact-hybrid-phase3.md) · [PATCH 切向](../../../../docs/physx-integration/contact-patch-phase4.md) · [扭转摩擦](../../../../docs/physx-integration/contact-torsional-phase5.md) |

## 在 4090 重跑专项

```bash
CTEST=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
BUILD=/home/ai/wangky/physics/bullet_p/build/contact-torsional-phase5-20261203-v1
for mode in double float sanitizer; do
    "$CTEST" --test-dir "$BUILD/$mode" -V --no-tests=error \
        -R '^PhysX(PatchContactTgs|ContactHybrid)_torsional_'
done
"$CTEST" --test-dir "$BUILD/native" -V --no-tests=error -R '^PhysXContactNative_torsional_'
```

表中各组 `commands.log` 保留完整配置、构建和回归命令。SDK 组使用 `BUILD_PHYSX_CONTACT_ORACLE=ON` 和服务器上的固定源码与静态库。固定输入与两个运行世界的用法示例使用无 SDK 构建重新编译和执行。 [交付验证](handoff-verification.log)

## Bullet 路径与后续阶段

Bullet 继续负责碰撞检测、流形、默认材料以及选用 Bullet 后端的接触与关节。迁入 TGS 从同一接触帧接收解析后的材料，使用 `btScalar` 标量准备和迭代。独立源版比较使用同输入，场景狭相、PCM、CCD 和原版 SIMD 批路径属于独立差异。柔顺接触与含树 link 的接触响应仍待接入。 [接触路线和源版边界](../../../../docs/physx-integration/contact-torsional-phase5.md)
