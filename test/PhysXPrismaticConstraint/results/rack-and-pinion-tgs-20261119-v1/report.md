# RackAndPinion 普通刚体约束复核

2026-11-19 在 4090 的 /home/ai/wangky/physics/bullet_p 完成。对照服务器的 PhysX 5.6.1 提交 7845321d31fa3619917ebe127ab5e08e73de0bdb。RackAndPinion 与另外七类普通刚体约束共用框架，可用全 TGS 或按实例与原有 Bullet 约束混合。

| 阶段 | 实现与本轮复核 |
|---|---|
| 约束构建 | Gear／Rack 的 btPhysXCouplingConstraint 共用引用解析、角采样和跨周累计。Rack 保留 ExtRackAndPinionJoint.cpp 的方向系数、比例、齿数／长度换算及线／角混合行。本轮修正断开任一引用后继续使用最后一组已采样的有符号直线位移和角相位。重新绑定或改比例会重置角跟踪，源版缓存会保留到下一次两引用有效的采样。 |
| 后端准备 | 沿用 btPhysXOrdinaryRigidJoint 的 Bullet 行准备和普通 TGS 世界的共享响应。新增真负方向、负比例、偏心锚点、反向引用、D6 两种坐标角色及缺失引用的对照。 |
| 求解与状态 | 沿用原有 SI、TGS 子步、反馈、断裂与普通工厂。Rack payload v3 追加有符号缓存。v2 仍可读取。v2 加载后，两个引用有效时用旧相位和当前位姿重建缓存。旧的部分引用记录没有该缓存，初始化为零。 |

在同一 btPhysXTgsDynamicsWorld 中加入坐标关节与 RackAndPinion。齿轮端引用 Revolute 或 D6 的 twist，齿条端引用 Prismatic 或 D6 的相对 X 位移。选用 BT_CONSTRAINT_BACKEND_PHYSX_TGS 时运行迁移的 TGS 行。需要与 Bullet 混合时，原有 Bullet 约束显式选择 BT_CONSTRAINT_BACKEND_BULLET。Rack 可以逐实例选择同一 Bullet 后端。八类同链回归对两条路径检查实际行数、交替迭代及传动速度约束。

```cpp
btPhysXRackAndPinionConstraint rack(pinion, carriage, pinionFrame, rackFrame);
if (!rack.setJoints(&hinge, &slider, hingeId, sliderId).isOk() ||
    !rack.setData(30, 10, btScalar(2)).isOk())
    { /* 处理引用或比例错误 */ }
world.addConstraint(&rack);
if (!world.setConstraintBackend(&rack, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk())
    { /* 处理后端设置错误 */ }
if (world.stepSimulation(dt, 0) < 0 || !world.getTgsStatus().isOk())
    { /* 处理求解错误 */ }
```

直接使用时，先移除 Rack 再释放被引用关节。应用通过稳定 ID 调用共用 Factory／Archive 保存恢复。先恢复对象的 COM 帧、速度和世界配置，再装载关节。工厂按依赖顺序创建并级联删除。工厂所有的对象如需改变引用拓扑，应移除后重建。直接管理的对象可以调用 setJoints 切换到部分引用，随后可保存该状态。旧档案读取和保存新档案都走同一入口。新增 C++ 字段要求应用与库一起重编译。

| 验证 | 结果 |
|---|---:|
| 八类功能回归，双精度 | 99/99 |
| 单精度无 SDK 回归 | 96/96 |
| ASan／UBSan | 18/18 |
| RackAndPinion SDK 严格独立轨迹 | 11/11 |
| RackAndPinion 刚体同输入，保留各自历史相位与默认顺序 | 9/11 |
| RackAndPinion 对齐相位及必要约束顺序的诊断 | 2/2 |
| 八类 SDK 严格独立轨迹 | 94/96 |
| 八类刚体同输入 | 90/96 |

上一轮 Rack 有四个独立轨迹用例。本轮共十一例，新增负传动比、真负方向、偏心、反向引用、D6 用作铰链、初始部分引用和运行中断开引用。默认相位和顺序下，负传动比与偏心的刚体同输入仍超过既定四元数范数阈值 5×10⁻⁶。负传动比同时对齐累计相位后，最大四元数范数差从 2.52×10⁻⁵ 降到 9.93×10⁻⁸。偏心用例仅对齐相位仍为 1.05×10⁻⁵，再在 Bullet 对照中让 Rack 行优先执行后降为 9.85×10⁻⁸。该顺序只用于诊断。默认顺序、相位各自累计及独立轨迹的结果均保留。全组独立仍有两项旧 Distance 差异。刚体同输入还保留四项旧 Gear 差异。

当前完成的是八类普通刚体的功能覆盖和两种执行路径，严格数值一致性仍有上述差异。Articulation 引用留到多刚体阶段。接触、摩擦、碰撞检测、岛管理和显式选用的 Bullet 行继续由 Bullet 执行。生产库无需链接 PhysX SDK。

```sh
cd /home/ai/wangky/physics/bullet_p
export CMAKE_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/cmake
export CTEST_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
bash test/PhysXPrismaticConstraint/run_ordinary_validation.sh \
  "$PWD/build/my-rack-float" "$PWD/test/PhysXPrismaticConstraint/results/my-rack-float" OFF
PHYSX_SOURCE_ROOT=/home/ai/wangky/physics/PhysX \
bash test/PhysXPrismaticConstraint/run_ordinary_validation.sh \
  "$PWD/build/my-rack-sdk" "$PWD/test/PhysXPrismaticConstraint/results/my-rack-sdk" ON
"$CTEST_BIN" --test-dir "$PWD/build/my-rack-sdk" -V -R '^OrdinaryJointNativeMatchedRack_'
```

SDK 脚本保留严格对照的非零退出。Rack 专项可用 CTest 正则 ^OrdinaryJoint(Tgs_(rack_phase_and_references|eight_joint_world|coupling_archive)|Native((Operator|Rollout)_7_|MatchedRack_))。新结果位于 /home/ai/wangky/physics/bullet_p/test/PhysXPrismaticConstraint/results/rack-and-pinion-tgs-20261119-v1。改前文件位于 /home/ai/wangky/physics/bullet_p/build/rack-and-pinion-tgs-20261119-v1/before。旧实验及协议保留在各自目录。


## 修改文件

以下路径位于 4090 的 /home/ai/wangky/physics/bullet_p。完整 11 个文件及改前／改后 SHA256 见 source-manifest.json。

| 文件 | 职责 |
|---|---|
| src/BulletDynamics/ConstraintSolver/btPhysXCouplingConstraint.h/.cpp | 共用约束构建与来源状态。保留 Rack 上次采样，新增 v3 payload，并读取 v2。 |
| src/BulletDynamics/ConstraintSolver/btPhysXOrdinaryJointArchive.cpp | 共用归档及工厂识别内置 Rack v3。 |
| test/PhysXPrismaticConstraint/test_ordinary_joint_tgs.cpp | 反向引用和真实负方向、整周采样、重复准备、断开引用、比例改变、v2/v3 兼容、稳定 ID 删除行为。 |
| test/PhysXPrismaticConstraint/test_ordinary_joint_native.cpp、CMakeLists.txt | 扩展 7 套原生工况并注册 2 项相位与必要顺序对齐诊断。 |
| docs/physx-integration/HANDOFF.md、ordinary-eight-tgs.md、rack-and-pinion-tgs.md、description-format.md、inventory/ordinary-rigid-tgs-status.json | 更新接手、使用、范围与格式。 |

## 证据文件

| 检查 | 新目录内文件 |
|---|---|
| 双精度功能、原生 Bullet 回归 | double-regression.log、double-regression.xml |
| 单精度无 SDK、生产链接 | standalone-float/regression.log、standalone-float/regression.xml、standalone-linkage.txt |
| ASan 和 UBSan | sanitize.log、sanitize.xml |
| 同刚体输入、独立轨迹 | operator.log、strict-rollout.log、对应 XML 及退出码 |
| 对齐诊断和偏心顺序对照 | matched-rack.log/.xml、matched-rack-refs-first.log、offcenter-rack-first.log |
| 变更、测试矩阵与安装 | source-manifest.json、summary.json、install.log |

原生对照每例 120 帧。dt 为 1/120 s，8 次位置迭代，2 次速度迭代。没有修改原有比较阈值。
