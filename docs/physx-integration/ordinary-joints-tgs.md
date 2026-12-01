> 最新八类实现、使用与验证见 [ordinary-eight-tgs.md](ordinary-eight-tgs.md)。正文记录早期阶段。

# 普通刚体关节：TGS 三阶段与共用支撑

**Spherical 已接入第五类普通刚体关节。** 新增类别的使用、五类回归和最新证据见 [Spherical 说明](spherical-tgs.md)。下文的原始四类测试计数保留其阶段含义。

更新：2026-11-18。范围是 Distance、Fixed、Revolute、Prismatic 的普通刚体约束；源码参照 PhysX 5.6.1 提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。生产库不依赖外部 PhysX。本页取代早期原型文档对这四类的能力描述；历史实验结果保留。

四类现在有两条执行方式：在同一个 `btPhysXTgsDynamicsWorld` 中逐实例选择 Bullet 或迁移 TGS；或者将这四类全部选择 TGS，完成类别构建、TGS 准备和求解。共享响应、准备、子步、反馈及归档不按类别复制。**这里的“全部 TGS”限定普通刚体关节；碰撞、接触与摩擦继续来自 Bullet。** Articulation、PhysX 接触和整个 SDK scene 并未因此迁完。

## 1. 本次补齐与三阶段归属

| 层次 | 实现与修正 | 代码入口 |
|---|---|---|
| 约束构建 | 四类提供准确 solve hint、OUTPUT_FORCE、break force/torque、body0 offset、质量/惯量缩放；Distance 对齐原生 TGS 准备锚点；硬限位、软限位和 drive 不再按冲量界猜测 hint；Revolute drive 不贡献原生关节反力/断裂 | `btDistanceConstraint`、`btPhysXFixedConstraint`、`btPhysXRevoluteConstraint`、`btPhysXPrismaticConstraint` |
| 帧与持久状态 | 四类可设置 actor→COM 偏置；COM/actor/world 帧保留；Prismatic 描述 codec；Revolute v2 保存角展开状态，同时读取旧 v1 | 同上，公共 `btConstraintExtension` 帧/描述合同 |
| 约束转换／后端准备 | 按源 hint 排序、质量度量正交化、disablePreprocessing、minResponseThreshold、一次 force→impulse 换算、运动学速度修正、spring/bounce/drive 系数；帧初始惯量响应在本帧保持 | `btPhysXTgsJointRows.h`、`btPhysXTgsDynamicsWorld.cpp` 的 `preprocessRows`、`prepareRow` |
| 求解 | 类别无关 `solveRow`；位置子步与速度迭代；重算转动力臂及线性行对锁转轴的投影；累计位移与转角；同一刚体 q/v 与 Bullet 行交替共享 | `btPhysXTgsDynamicsWorld.cpp` |
| 刚体支撑 | TGS 端点按 PhysX 线性阻尼公式准备外力速度，默认角速度 cap=100 rad/s；本帧惯量固定；指数四元数子步；运动学反作用；睡眠岛唤醒；共享状态只积分一次 | 同上，`BodyState`、`BulletIterationBridge` |
| 回写与生命周期 | prepared row 的 OUTPUT_FORCE、关节处原生冲量/断裂、兼容 COM 力反馈；四类共用安全步间归档、稳定 ID resolver、引用依赖顺序、碰撞忽略恢复 | `btTypedConstraint`、`btPhysXOrdinaryJointArchive.h/.cpp` |

源实现阅读入口：`ExtDistanceJoint.cpp`、`ExtFixedJoint.cpp`、`ExtRevoluteJoint.cpp`、`ExtPrismaticJoint.cpp`、`ExtConstraintHelper.h`、`DyConstraintSetup.cpp`、`DyTGSContactPrep.cpp`、`DyCpuGpu1dConstraint.h`、`DyTGSDynamics.cpp`。对应 SDK 源文件都位于 `/home/ai/wangky/physics/PhysX/physx/source`。改编文件保留 NVIDIA 许可证和来源。

### 类别注意事项

- Distance 的 min/max/等长、容差、退化方向和 spring 参数规则沿用既有类别构建；TGS 的两端准备 anchor 均取 B joint point，与源 solverPrep 输出一致。不能把 Bullet 行的原始角 Jacobian 直接当 TGS 子步力臂。
- Fixed 的六个锁轴行有 equality hint 和 OUTPUT_FORCE，保留偏心锚点、四元数误差和两端独立惯量缩放。
- Revolute 的五个基础行、等界锁定、硬/软限位、bounce、drive gear ratio、freespin、force/impulse drive cap 均使用共用 TGS 内核。drive hint=NONE，OUTPUT_FORCE=false；drive 本身不触发原生关节反力断裂。Bullet/MB 类别共用的反馈处理也修正了这一标记。
- Prismatic 仍沿局部 X 自由，锁 Y/Z 和三转动；等界按源锁零帧间位移，不将非零 lower 当目标。原始构建行的锁轴/限位力臂有区别；**TGS 准备使用 solverPrep 返回的共享 anchor**，不能由原始行力臂反推另一套迭代几何。

## 2. 两种使用方式

创建 Bullet 碰撞配置、dispatcher、broadphase 和刚体以后：

```cpp
btPhysXTgsDynamicsWorld world(&dispatcher, &broadphase, &configuration);
world.setTgsIterations(8, 2); // 位置子步、速度迭代；不是源版固定推荐值
world.setDefaultConstraintBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS);
// 将 bodyA/bodyB 加入 world，并创建四类中的任一 joint
world.addConstraint(&joint);
btPhysXTgsSettings settings;
settings.m_disablePreprocessing = false;
settings.m_minResponseThreshold = 0;
if (!joint.setPhysXTgsSettings(settings)) { /* 处理错误 */ }
if (!world.setConstraintBackend(&joint, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk())
    { /* 处理错误 */ }
// 混合方式：原有 Bullet 约束必须显式路由至 Bullet。
world.addConstraint(&originalBulletJoint);
world.setConstraintBackend(&originalBulletJoint, BT_CONSTRAINT_BACKEND_BULLET);
if (world.stepSimulation(dt, 0) < 0 || !world.getTgsStatus().isOk())
    { /* 处理错误，禁止静默继续 */ }
const btPhysXTgsFeedback& reaction = joint.getPhysXTgsFeedback();
```

若场景只有这四类关节，全部保持 TGS 即为本范围内的完整构建→准备→TGS 路径；也可逐实例改为 Bullet。改变后端应在步间进行。默认后端为 TGS；原有不提供行的 Bullet 类型不能误选 TGS，步进会明确拒绝。若全部约束选 Bullet，world 使用原 `btDiscreteDynamicsWorld` 执行路径。

`setTgsLengthScale` 设置源版 bias 的长度尺度，`setTgsBiasCoefficient` 显式覆盖 CPU 默认 `2/sqrt(positionIterations)`；关节 ERP 使用其一半。`setTgsVelocityLimits(linear, angular)` 设置本世界 TGS 端点的速度 cap，默认线速度为大有限哨兵、角速度为 100。每个 setter 的返回状态/`getTgsStatus()` 都要检查。类别参数、common 参数与 actor 偏置修改应在安全步间执行。

混合调度先准备 Bullet 接触/原有约束与 TGS 行；一轮 Bullet SI 后交换速度，再执行一轮 TGS。仅位置阶段推进物理时间，之后的速度迭代不再推进。外力不会在两个后端重复积分；共用刚体只维护一份姿态。Bullet split impulse 与接触 warmstart 仍由 Bullet 负责，接触行按帧初始几何准备。

`getTgsPreparedRowCount()`、`getBulletPreparedJointRowCount()`、`getBulletPreparedContactRowCount()`、`getInterleavedIterationCount()` 可审计实际路由。混合世界没有原生 PhysX 的等价场景，有限迭代的收敛性需按场景检查。

## 3. 行与反馈合同

A/B Jacobian 均带符号：`Jv=JA·vA+JB·vB`。native body1 的减号由类别转换处理一次。`m_solveHint` 当前接受 NONE=0、EQUALITY=2048、INEQUALITY=2049；angular 标记生成相应排序键。NONE 的 spring/drive 不被当作等式基投影。`m_equality` 是兼容字段，不代替精确 hint。新行的 OUTPUT_FORCE 默认 false，类别必须显式声明。

纯线性行的角分量由共享 anchor 与当前力臂重建；angular 行保留其原角 Jacobian，并允许 Rack 类型同时具有线性分量。不能只因 angular=true 就丢掉 linear。力界只在准备时乘一次完整帧 dt；位置子步 h 进入 spring/ERP 系数，不能把 drive cap 重复乘 h。普通关节的原生 TGS 1D 行不跨帧导入上一帧累计冲量；每帧重新准备，帧内累计。

`getPhysXTgsFeedback()` 表示最近一次 TGS 回写；切回 Bullet 后应使用该类别既有反馈 API，不能把旧 TGS 值当本帧 Bullet 反馈。

`getPhysXTgsFeedback()` 中 `m_linearImpulse`、`m_angularImpulse` 是原生关节 writeback 意义的冲量，以完整 dt 相除后用于 SDK `getForce` 对照；`m_forceA/B`、`m_torqueA/B` 是 COM 处的兼容反馈。断裂分别比较关节线冲量与 `breakForce*dt`、角冲量与 `breakTorque*dt`。raw 反馈及断裂所需行不受类别用户侧 legacy 输出开关影响；OUTPUT_FORCE=false 的 drive 不计入。不能直接将 COM torque 当 native joint torque。断裂保留在类别状态；`repair()` 允许恢复。

## 4. 保存恢复与共同工厂

`btPhysXOrdinaryJointFactory` 持有其创建的关节，应用持有刚体、world、resolver 与注册 codec；这些对象必须比 factory 活得久。先加入刚体，再由稳定 ID resolver 查找；world 端点为 `btConstraintObjectRef()`。factory 支持这四类与刚体/world、刚体/刚体，不创建 MultiBody。

```cpp
btPhysXOrdinaryJointFactory factory(world, resolver);
btConstraintValueArray<btPhysXOrdinaryJointRecord> records;
btAlignedObjectArray<unsigned char> bytes;
// 已通过 factory.create(record) 或 restore(records) 创建关节后：
factory.capture(records);
btPhysXOrdinaryJointArchive::writeBinary(records, bytes);
// 在目标 world 先恢复刚体状态和 solver 配置，再解码并恢复关节：
btConstraintValueArray<btPhysXOrdinaryJointRecord> decoded;
auto status = btPhysXOrdinaryJointArchive::readBinary(&bytes[0], bytes.size(), decoded);
if (status.isOk()) status = targetFactory.restore(decoded);
```

每条 record 包含描述图、actor→COM 两端偏置、TGS 设置、backend、enabled；描述 payload 包含 broken，Revolute 还包含角累计状态。capture 读取真实当前对象，而不是照抄创建时记录。create/update/remove/removeObject 共同维护碰撞忽略状态，多条关节与已有外部 ignore 都保留；拓扑变更应 remove 后 create，update 不允许换类别/端点/关节引用列表。

这是**安全步间关节归档**：应用另存并恢复刚体 q/v、质量/惯量、外力、激活、运动学输入、world 时间/迭代/尺度/速度 cap，以及若需要的 Bullet 接触/行 warmstart。不是整个 SDK 或 `.bullet` 世界快照，也不保证从任意迭代中间恢复。测试验证无接触、同配置、恢复刚体后的续步一致性。文件格式细节见 `description-format.md`；损坏输入解码失败不改变目标，restore 新增失败回滚新增对象。

## 5. 为后续类别保留的复用入口

Spherical 已复用现有线性 equality 与角 limit TGS，并与 Prismatic 共用 Bullet 行适配及反馈。Gear/Rack 使用 `m_constraintReferences` 稳定 ID 引用其他关节；`btPhysXOrdinaryJointCodec` 接受类别 validate/create/read/write/actor 偏置回调，共用工厂负责先引用后创建、反向输入排序及依赖删除。codec 为借用指针，不能提前析构；validate/read/setActorToCom 必须对合法数据一致，失败不得遗留部分更新。

已经对照 `ExtGearJoint.cpp:239`、`ExtRackAndPinionJoint.cpp:293`：二者均使用 hint NONE、OUTPUT_FORCE 与 ANGULAR_CONSTRAINT；Rack 同时具有 linear 与 angular Jacobian，已由公共内核保留。`OrdinaryJointTgs_extension` 用合成混合行、反序引用和级联删除验证合同，**不是 Gear/Rack 物理实现或验收**。具体引用类型、符号、比例、相位、跨周采样、退化几何仍由未来类别实现并逐项测试。公共图可以传输未执行的普通类别 payload；无注册 codec 时明确拒绝创建。

## 6. 运行证据与可复现命令

本轮独立结果：`/home/ai/wangky/physics/bullet_p/test/PhysXPrismaticConstraint/results/ordinary-tgs-20261118-v1`；构建与改前备份：`/home/ai/wangky/physics/bullet_p/build/ordinary-tgs-20261118-v1`。没有覆盖 Kinova、旧验证 CSV、正式报告或原实验协议。

```bash
cd /home/ai/wangky/physics/bullet_p
CMAKE_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/cmake \
CTEST_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest \
bash test/PhysXPrismaticConstraint/run_ordinary_validation.sh \
  "$PWD/build/ordinary-tgs-new-double" "$PWD/test/PhysXPrismaticConstraint/results/my-new-run" ON
```

脚本默认不链接 SDK；第三参数为 USE_DOUBLE_PRECISION。添加环境 `PHYSX_SOURCE_ROOT=/home/ai/wangky/physics/PhysX` 才启用独立 SDK oracle；其静态库须事先构建。脚本分别运行回归、同输入算子和严格独立 rollout；任何测试失败均在对应日志/JUnit 中保留，脚本最终返回非零，不把诊断失败吞成成功。结果目录必须新建且非空目录拒绝覆盖。

本轮双精度常规与算子 138/138（78 既有+11 新公共回归+49 SDK 算子），单精度无 SDK 回归 89/89，ASan+UBSan 公共回归 11/11，另有 3/3 原 Bullet 核心回归、安装头 C++11 编译与无 SDK 链接检查。49 个同输入对照各运行 120 帧，每帧将移植路径初态设为 SDK 当前状态，比较单帧运算；**它不是独立轨迹**。姿态指标用符号不变四元数差的范数，不是 rad。

严格独立 120 帧 rollout 双精度为 47/49：Distance 的 offset 和 damping 未达到已设严格阈值，完整日志保留在 `strict-rollout.log`。一步算子通过并不能证明任意长期轨迹与 SDK 相等。单精度 SDK 诊断、各模式最大误差、阈值及浮点敏感性见结果 `summary.json` 和 `report.md`。

## 7. 源版差异、边界与未完成项

- 采用 Bullet 对象/碰撞/岛激活和标量执行；原版使用自己的 SIMD/batch、图调度与 float 数据。SDK 单帧与迁移算子在已测状态上接近，不承诺位级或一般长期轨迹等价；Distance 两种独立轨迹严格验收仍失败，需要保留为差异。
- 冻结惯量的 world-angular 表示是源 momocity 变量的线性等价实现，不复制 SDK 内部 ABI/缓冲布局。默认数值遵照普通 CPU TGS 1D；性能、SIMD/block/GPU 未验收。
- 速度 cap 为当前 world 的 TGS 端点设置，不是 SDK 完整逐 body 配置。Bullet axis factor、CCD、PhysX stabilization、完整 mobility flags 和全部睡眠参数协议没有完整迁移；标准正质量普通刚体、各向异性惯量、静态/world、运动学及局部响应缩放是本次范围。
- mixed 模式接触/摩擦、原有 Bullet 关节、碰撞过滤和场景管理仍由 Bullet 执行；它们没有改成 PhysX TGS。睡眠使用 Bullet 岛规则并补共享求解所需唤醒，不等于 PhysX sleep 模型。
- Gear/Rack/D6 具体类别、普通关节 MultiBody TGS、Articulation、tendon/coupling、接触/车辆按用户顺序另行迁移。本轮没有推进 Kinova，也不把这些后续类别当成本轮缺口来扩范围。
- 旧图格式与旧 v1 Revolute 可读；新增 Prismatic codec、Revolute v2 和普通归档为项目自有协议，不是 PhysX 原生序列化。重新编译依赖库/应用以适配新增结构与虚方法。
