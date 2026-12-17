# 三板块复核顺序 7、8 · 载荷与刚体停用、恢复

2026-12-15 · 4090 · `/home/ai/wangky/physics/bullet_p`

[复核表](native-reaudit.md)中的顺序 7、8 已通过本页范围的验收。两个集成世界共用 `getConstraintLifecycle()`。刚体可在模拟期间保留查询身份，步间切换是否参与模拟。动态刚体和已注册 Articulation 的 link 通过同一接口提交世界空间载荷。[顺序 9、10 的回调和报告容量](native-events-capacity.md)已另行验收。

参考版本为 PhysX 5.6.1 CPU，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。项目改前 HEAD 为 `1840a19d01977375c0039163a05f7e90efe2c2f3`，工作区包含此前的迁移。补丁以本轮改前的实际文件为基准。原版源码、上轮结果、工作表和 Kinova 实验均保留。

## 1. 在两种世界中使用

`btPhysXTgsDynamicsWorld` 用于刚体，`btPhysXArticulationDynamicsWorld` 还可注册树。在对象注册后、两次 `stepSimulation` 之间调用。下列片段假定变量已就绪，状态失败时调用方应检查 `m_message` 并停止本次操作。

```cpp
using M = btPhysXForceMode;
auto& api = world.getConstraintLifecycle();
const btVector3 force(4,0,0), torque(0,1,0);
if (!api.setRetainAccelerations(body,true).isOk()) return false;
if (!api.setForceAndTorque(body,force,torque,M::eFORCE).isOk()) return false;
if (!api.addForce(body,btVector3(2,0,0),M::eIMPULSE).isOk()) return false;
if (world.stepSimulation(dt,0) != 1) return false;
if (!api.setRetainAccelerations(body,false).isOk()) return false;
// 如需立刻结束持续力和力矩，在下一步之前清除两项。
if (!api.clearForce(body).isOk() || !api.clearTorque(body).isOk()) return false;
```

树世界的根为 0，其余取树的 link 索引。直接使用树身份，无须借用刚体端点。以下载荷与关节驱动、关节力和场景输入分别管理。

```cpp
btPhysXForceTarget link(tree,1);
if (!api.addForce(link,force,M::eFORCE,false).isOk()) return false;
if (!api.addTorque(link,torque,M::eACCELERATION).isOk()) return false;
if (!api.setRetainAccelerations(link,true).isOk()) return false;
```

| 模式 | 线性输入与角输入 | 入账时刻和清除范围 | 支持端点 |
|---|---|---|---|
| `eFORCE` | 力、力矩 | 提交时乘逆质量或世界逆惯量，写入加速度组 | 动态刚体、link |
| `eACCELERATION` | 线加速度、角加速度 | 直接写入加速度组，和上行共用 | 动态刚体、link |
| `eIMPULSE` | 线冲量、角冲量 | 提交时乘逆质量或世界逆惯量，写入单步速度增量组 | 动态刚体 |
| `eVELOCITY_CHANGE` | 线速度增量、角速度增量 | 直接写入单步速度增量组，和上行共用 | 动态刚体 |

- 向量均用世界坐标，力矩绕当前质心。提交后改变质量或主轴不会重新解释已归一化的输入。力和力矩可分别累加、清除。默认模式为 `eFORCE`。清除时，同组任一模式都会清掉该方向对应的整组累计值。
- `setForceAndTorque` 同时替换两项加速度。对刚体的两个瞬时模式，按源版 `setSpatialForce` 调用 `scAddSpatialVelocity` 的行为继续累加。非法模式、非有限量、换算溢出、无效端点和步内写入均返回失败。
- `addForce` 和 `addTorque` 默认自动唤醒。关闭自动唤醒后，非零输入依然唤醒，保留已有唤醒计时。零输入不会自行激活。主动休眠清除未用载荷，保留跨步开关。
- 一次实际物理步成功后消耗瞬时量，零步调用不消耗。固定步长一次执行多步时，只有第一步用到瞬时量。受保留开关控制的加速度逐步生效。关闭开关后已保留值再生效一步。需要立即归零时显式清除。位置迭代分摊外力时，整步增量只计一次。
- `getForceState(target)` 返回借用的只读视图，无效目标返回空指针。状态切换或修改后重新查询。刚体运行快照包含两组累计值和保留位。树使用直接载荷时以 `BTPXART8` 归档，逐 link 保存加速度、保留位和写入状态，兼容旧版 1–7。场景成员关系仍由世界管理。
- 已有 `btRigidBody::addPhysXForce(force, torque, autowake)` 和 Bullet 的 `apply*` 保持原来的外力通道与清除时机。需要上表语义时使用 `api`，同一载荷只提交一次。`clearForces()` 单独清理 Bullet 通道。

## 2. 刚体停用与恢复

```cpp
if (!api.setSimulationDisabled(body,true).isOk()) return false;
// body.isPhysXSimulationDisabled() 为真，仍可 rayTest。
// api.isConstraintInSimulation(joint) 为假，joint 保留注册。
if (world.stepSimulation(dt,0) != 1) return false;
if (!api.setSimulationDisabled(body,false).isOk()) return false;
// 启用 PhysX 运行状态的动态刚体如需立即运动，可调用 body.wakeUpPhysX()。
```

1. 覆盖当前世界注册的静态、动态和运动学刚体。重复设置同值是幂等的。拒绝未注册对象、树端点代理和步进或报告过程中的切换。使用 `setSimulationDisabled` 执行完整状态转换，直接改 Bullet 激活标志无法完成该流程。
2. 停用清除速度、推离与转动修正、两套载荷、唤醒计时、运动学目标和插值速度。接触邻居被唤醒，纯触发器不作为承载接触。原生接触和触发按订阅发出一次丢失事件，对象和形状没有被删除。保留查询代理、形状设置、后端与 CCD 配置。
3. 停用期间排除模拟、约束准备、断裂检查和碰撞响应。拒绝设置速度、载荷及其清除、运动学目标、唤醒计时、唤醒与休眠。Bullet 的无返回值速度与施力入口忽略写入。场景查询仍可命中。
4. 恢复后不回放旧目标、速度或力。动态刚体从休眠恢复，可显式唤醒或重新施力。约束只在两端都恢复后重新参与，保留原来的启用、断裂和绑定状态。停用时移除的约束不会复活。后续接触重新建立配对。外部用 `isConstraintInSimulation` 检查参与资格，实际行执行还取决于关节启用、限位和唤醒状态。
## 3. 约束构建 → 后端准备 → 求解

| 层次 | 本轮工作与代码位置，以下相对 `src/BulletDynamics/` |
|---|---|
| 约束构建和状态 | `Dynamics/btPhysXConstraintLifecycle.h`、`btPhysXSceneRuntime.cpp`、`btPhysXRuntimeState.{h,cpp}`、`btRigidBody.{h,cpp}` 共用目标、模式、载荷、唤醒和停用检查。外力改变自由运动输入，无须伪造关节行。`Featherstone/btPhysXArticulation.{h,cpp}` 保存逐 link 状态和版本化归档。 |
| 后端准备 | `Dynamics/btPhysXConstraintLifecycle.cpp`、`btPhysXSceneRuntime.cpp`、`btPhysXContactRouting.h`、`btPhysXContactScene.cpp` 维护注册对象和当前模拟集合，清理旧接触与流形，按步准备自由运动。`Featherstone/btPhysXArticulationDynamicsWorld.{h,cpp}`、`btMultiBodySliderConstraint.h` 与点约束、固定约束共用刚体端点识别。`btPhysXArticulationCache.cpp` 让待处理载荷参与树的唤醒判定。 |
| 求解与写回 | `Dynamics/btPhysXTgsDynamicsWorld.cpp` 排除停用端点的预检，`btPhysXCpuScene.cpp` 与运行状态通道选择整步或逐位置迭代应用。`Featherstone/btPhysXArticulationTgs.cpp` 按当前质量与世界惯量还原树力与力矩，复用原有树响应、TGS 和完成逻辑。直接载荷写过的 link 覆盖缓存中的该 link 空间加速度槽，场景显式输入另行相加。取消预备步骤不消耗载荷。 |

混合路径继续用 `addConstraint` 配合 `setConstraintBackend(..., BT_CONSTRAINT_BACKEND_BULLET)`，树端可用 `addMultiBodyConstraint`。全 TGS 对迁入的刚体关节选择 `BT_CONSTRAINT_BACKEND_PHYSX_TGS`，含树端点时使用 `addTgsConstraint`。需要接触参与时同样选择接触后端。载荷和停用调用不因路由而改变。测试检查实际求解行及结果，例如质量均为 2 的物体重连后，速度 1 和 0 变为共同速度 0.5。

保留 Bullet 的刚体、世界调度、固定步累积、查询代理、可选的流形和混合路径 SI 行。停用时 PhysX 将关联约束移出模拟场景，项目保留应用拥有的约束及碰撞引用，步内筛选活动列表，步外登记数量可与原版场景统计不同。直接改写 Bullet 底层标志或状态引用不具备整套边界检查。全 TGS 指所测迁入约束的准备和求解，未替换整个 Bullet 世界，也未承诺跨精度位级一致。新增刚体字段和快照成员，集成程序需重新编译。

### 源版核对

- `PxRigidBody.h:133–142,515–645`、`NpRigidBodyTemplate.h:507–621`、`NpRigidDynamic.cpp:295–417`、`NpArticulationLink.cpp:236–324` 定义模式、累加和清除。按公开合同限制 link 的瞬时模式。
- `ScBodySim.cpp:656–717`、`ScBodySim.h:224–250`、`ScArticulationSim.cpp:511–576`、`DyFeatherstoneInverseDynamic.cpp:366–399` 对应步末重置、跨步保留和树缓存。
- `PxActor.h:83–98`、`NpRigidActorTemplate.h:315–337`、`NpRigidDynamic.cpp:588–597`、`NpScene.cpp:2006–2044` 对应参与模拟、关节和休眠。
- `DyTGSDynamics.cpp:1561,1578` 和 `DySleep.cpp:171–223` 使用积分运动量判定休眠。展开单精度对照时复现了旧版本的自由刚体误差。无相互作用且未逐迭代分摊外力时，直接取该步速度，避免从世界坐标差反推小速度。其他情形保留原有步内运动估计。55 帧的 `runtime_rigid_energy` 单精度唤醒计时最大差从 0.119999 秒降到 0，双精度保持 2.98023e-8 秒，见 `diagnostics/rigid-energy.log`。

## 4. 验收和复现

独立结果目录为 `bullet_p/test/PhysXArticulationState/results/native-forces-disable-20261215/validation-EunGQA/`。改前专项 790/790。四套配置合计 4,687 次 CTest 执行，按配置分别检查 JUnit，组内无同名重复、失败或跳过。各配置覆盖范围不同。

| 配置 | 通过 | 其中本轮新增 | 新增中直接对照 SDK | 载荷最大向量差 | 停用、恢复最大向量差 |
|---|---:|---:|---:|---:|---:|
| Release 双精度 | 1741/1741 | 68 | 19 | 5.72395e-6 | 0 |
| Release 单精度 | 1470/1470 | 68 | 19 | 8.82382e-6 | 0 |
| Debug 双精度 ASan + UBSan | 1336/1336 | 68 | 19 | 5.72395e-6 | 0 |
| 关闭原生场景几何及 SDK 对照 | 140/140 | 39 | 0 | — | — |

- 项目新增 49 项。载荷 23 项覆盖普通、运行状态、CPU 整步和逐位置迭代、冲量与固定子步、非法输入、快照、树归档与取消、质量变化、休眠和两种路由。停用 26 项覆盖两世界、查询、触发、接触邻居、丢失与重建、CCD、静态与运动学、两端交替停用、移除、树桥接、自定义约束和回调拒绝。高速扫掠用例使用 CCD 配对标志，离散接触和触发用例另装事件过滤器。关闭几何的配置未注册 6 个原生场景用例，且未选入 4 个自定义生命周期用例。
- 新增 19 项 SDK 独立对照。载荷 15 项各 7 步，比较位置、线速度和角速度。停用 4 项各 5 步，检查动态、运动学、关联关节、静态端点的状态、位置及适用的速度。每套含 SDK 的配置合计 125 步，最大向量差按欧氏长度计，原判据严格小于 `2e-5`。这里的 0 仅指本组已测数值。检查构建沿用 SDK 无 RTTI 适配目标的 vptr 例外和外部 Release 库。
- 单、双精度各 33/33 个场景通过 `--uniform`，混合、全 TGS、原版每条路径每精度各 3,200 帧。与[顺序 5、6](native-mass-friction.md)正式结果逐个比较，66 个轨迹 CSV 的 SHA-256 均相同。独立复算 198 组累计冲量比较，超限 0 组。全 TGS 对 SDK 的最大全程累计误差仍在 `friction`，双精度 6.00139708e-5，单精度 3.51156054e-5。混合路径按实际 Bullet 行和行为验证。

在 4090 项目根目录执行。第一条只跑新增 68 项。完整脚本使用已固定的 SDK 和本轮 `baseline/`，每次生成新的 `validation-XXXXXX`，保留本次正式结果。

```bash
cd /home/ai/wangky/physics/bullet_p
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-forces-disable-20261215
D=test/PhysXArticulationState/results/native-forces-disable-20261215/validation-EunGQA
"$C/ctest" --test-dir "$B/double" -j6 --no-tests=error --output-on-failure \
  -R '^PhysX(Runtime(Native)?_(forces_|loads_|disabled_)|Lifecycle_disabled_)'
bash "$D/reproduce.sh"
```

| 结果目录内文件 | 内容 |
|---|---|
| `test-summary.json`、`new-tests.tsv` | 按构建计数、SDK 差值和逐项明细 |
| `{double,float,sanitize,disabled}/` | 构建及测试命令、日志、JUnit 和退出码，单精度对照见 `float/sdk/` |
| `{double,float}/traces/`、`impulse-audit.log` | 逐帧轨迹、对照表和独立复算 |
| `../baseline/` | 修改前状态、源码哈希、专项结果和上轮相同协议的轨迹副本 |
| `modified-files.tsv`、`source-after.sha256`、`step7-8.patch`、`patch-check.txt` | 文件清单、哈希和相对本轮初始工作区的双向补丁检查 |
| `native-forces-disable-evidence.zip` | 本轮改动文件、补丁、脚本与验证证据 |

测试文件在 `test/PhysXArticulationState/`，包括 `CMakeLists.txt`、`test_physx_runtime.cpp`、`test_physx_constraint_lifecycle.cpp`、`test_physx_articulation_native.cpp` 与新增 `runtime_loads_native.inl`。后续按[复核顺序](native-reaudit.md)继续 11–13。
