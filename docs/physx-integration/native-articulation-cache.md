# 顺序 16 · Articulation 状态缓存与动力学查询

> 2026-12-15 更新见[三板块复核顺序 13](native-complex.md)。CCD 写回保留离散求解反馈。两个固定根独立分支的关节状态与碰撞体同步。原版在命中帧的公开关节缓存仍可读到碰前值，报告同时保留缓存与世界坐标。

> 2026-12-15 更新见[三板块复核顺序 5、6](native-mass-friction.md)。树关节摩擦的双精度累计误差降至 0.000060014，单、双精度均通过 33/33。已注册 link 支持步间修改质量、主惯量和局部质心。加速度与反力按独立累计的求解器速度增量读回。下文保留该阶段的历史结果。

> 2026-12-15 同场景三路复核见[顺序 17](native-three-path.md)。33 个场景共用输入，混合与全 TGS 的求解路由均已核验。按统一累计冲量阈值，单精度全 TGS 对原版通过 33/33，双精度通过 32/33，剩余树关节摩擦近静止段的差异。

2026-12-15 在 4090 的 `bullet_p` 验收。基准为同级 PhysX 5.6.1 的 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。范围对应[验收矩阵](native-cpu-tgs-validation.md)中的“树缓存与查询”，覆盖固定根与浮动根。旧实验目录、Kinova 协议和源版 SDK 保持原样。

## 接入位置

| 层次 | `src/BulletDynamics/` 下的文件 | 职责 |
|---|---|---|
| 约束构建与状态 | `Featherstone/btPhysXArticulation.{h,cpp}`、`btPhysXArticulationCache.{h,cpp}`、`Dynamics/btPhysXRuntimeState.cpp` | 沿用原树定义、关节对象与坐标。创建、清零、释放、按位复制与应用缓存，六轴打包，检查归属、尺寸、代次和有限值，衔接休眠及归档。 |
| 后端准备 | `Featherstone/btPhysXArticulationDynamics.{h,cpp}`、`btPhysXArticulationMath.h`、`btPhysXArticulationTgs.{h,cpp}` | 复用现有树响应分解、运动子空间、世界惯量、复合质心、速度限幅与偏置计算。查询在已发布构型上执行。 |
| 求解与读回 | `Featherstone/btPhysXArticulationTgs.{h,cpp}`、`btPhysXArticulationInternal.cpp`、`btPhysXArticulationDynamicsWorld.{h,cpp}`、`Dynamics/btPhysXTgsBody.cpp` | 将缓存载荷接入现有步进，统计树内行残差，区分外部冲量和关节传入力。世界与单树读取同一组步末数据。 |
| 构建与验收 | `src/BulletDynamics/CMakeLists.txt`、`test/PhysXArticulationState/` 内的 `CMakeLists.txt`、`test_physx_articulation_cache.cpp`、`test_physx_articulation_native.cpp`、`articulation_cache_native.inl` | 项目测试单独链接 Bullet。源版对照复用已有 SDK 场景、关节设置和索引映射。 |

原先已有拓扑、降维状态、序列化、单位冲量响应、树内 TGS 及 CPU 场景统计。原来的测试用 SDK 的 Jacobian 和质量矩阵检查响应，生产侧缺少这些可调用查询。顺序 16 共用上述实现，未另建积分器或第二份关节树。

## 使用

按 `btScalar` 精度一起重编库和调用端。下例输入为已初始化、至少有一个自由度的树。`world` 非空时树必须已用 `world.addArticulation(tree,input)` 注册。示例执行一个物理步，读取结果，再做一次不推进时间的重力补偿查询。实际程序中同一世界每步只推进一次。

```cpp
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamics.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"

bool runTree(btPhysXArticulation& tree, btPhysXArticulationDynamicsWorld* world,
             const btPhysXArticulationTgsInput& input, btPhysXArticulationCache& cache)
{
    using F = btPhysXArticulationCacheFlag;
    if (tree.getDofCount() == 0 || !tree.createCache(cache).isOk()) return false;
    if (!tree.copyInternalStateToCache(cache).isOk()) return false;
    cache.m_jointVelocity[0] = btScalar(.25);
    const auto applied = world ? world->applyArticulationCache(tree,cache,F::eVELOCITY)
                               : tree.applyCache(cache,F::eVELOCITY);
    if (!applied.isOk()) return false;
    const btScalar dt = btScalar(1)/120;
    if (world)
    {
        if (world->stepSimulation(dt,0) != 1 || !world->getArticulationStatus().isOk()) return false;
    }
    else
    {
        btPhysXArticulationTgs tgs;
        if (!tgs.step(tree,dt,input).isOk()) return false;
    }
    if (!tree.copyInternalStateToCache(cache,F::eALL|F::eLINK_INCOMING_JOINT_FORCE).isOk()) return false;
    btPhysXArticulationDynamics query;
    const auto ready = world ? world->commonInit(tree,query)
                             : query.commonInit(tree,input.m_gravity,input.m_armature);
    return ready.isOk() && query.computeDenseJacobian(cache).isOk()
        && query.computeMassMatrix(cache).isOk() && query.computeGravityCompensation(cache).isOk();
}
```

- **独立或同世界全 TGS**。单树传入空世界，使用 `btPhysXArticulationTgs::step`。有多棵树、扩展关节或接触时，注册到 `btPhysXArticulationDynamicsWorld`，按已有路由为相关约束和接触选择迁入 TGS。检查 `getBulletJointRowCount()` 和 `getBulletContactRowCount()`。查询不会改变路由。
- **同世界混用**。在同一世界用 `getArticulationView(tree)` 取得借用视图，用 `btMultiBodyPoint2Point` 等 Bullet 约束连接刚体，再调 `addMultiBodyConstraint`。视图 link 0 对应树 link 1。写缓存时调用世界入口，它会同步视图和碰撞体。具体创建和拆除顺序见 `test_physx_articulation_cache.cpp` 的 `world` 用例。
- **时机**。只在步边界修改或查询。树比查询对象和已注册视图活得久。缓存可跨步复用，重新初始化、赋值、读档或切换根模式后重建。`commonInit` 捕获已发布的构型、根速度、重力和 armature。状态写入、参数更新、步进后要重做准备，旧树状态的查询会返回 `BT_CONSTRAINT_STALE_FRAME`。只修改世界重力或输入也要主动重做准备。
- **残差**。在注册或独立步进前设置 `input.m_enableSolverResidualReporting=true`，也可由启用的 CPU 场景策略统一打开。`tree.getSolverResidual()` 提供末次位置和速度迭代的 `m_position`、`m_velocity`，分别用 `rms()`、`m_maxResidual` 和 `m_count` 读取。树内关节行和整场景统计分开，Bullet 行沿用 Bullet 的反馈。

## 缓存合同

`createCache` 按当前树分配并清零，`zeroCache` 恢复完整尺寸和默认值，根姿态用单位变换。`release` 可重复调用。`getCacheDataSize` 表示新建时项目精度下的有效负载字节数，排除容器、容量和 SDK 临时内存。`copyInternalStateToCache` 保留未选字段。`applyCache` 对选中可写字段先校验再发布，未知位、异树、错尺寸和非有限输入会报错。只读位不会驱动求解器。

| `btPhysXArticulationCacheFlag` | 读写语义 |
|---|---|
| `ePOSITION`、`eVELOCITY` | 降维关节坐标及速度。部分开放球关节额外保留锁轴残量，确保已有构型可恢复。 |
| `eROOT_TRANSFORM`、`eROOT_VELOCITIES` | 根 actor 世界姿态、质心世界线速度和角速度。根加速度只读，反映步初无约束响应。 |
| `eACCELERATION`、`eLINK_VELOCITY`、`eLINK_ACCELERATION` | 只读。关节加速度、连杆质心世界速度与加速度。连杆加速度包括求解冲量引起的速度变化，排除动量重投影。直接查询可用 `getLinkAcceleration`。 |
| `eALL` | 仅包含上面三行。读出或写回所有状态时仍须明确选择下列字段。 |
| `eFORCE` | 持续关节力，按自由度覆盖缓存通道。与显式步输入相加，清除时写零。 |
| `eJOINT_TARGET_POSITIONS`、`eJOINT_TARGET_VELOCITIES` | 读写已有驱动的目标，保留驱动类型、增益和限幅。 |
| `eLINK_FORCE`、`eLINK_TORQUE` | 只写，分别设置世界系质心力和力矩。成功步进后清除，取消步进不消耗。与查询用的 `m_externalForces` 分开。 |
| `eLINK_INCOMING_JOINT_FORCE` | 只读，父连杆经关节传给子连杆的空间力，表达在子关节帧。根为零。 |

树坐标按 `getDof` 和本树 link 顺序索引。`packJointData` 和 `unpackJointData` 在每个非根 link 的六槽数组与降维数组之间转换。六槽依次为 Twist、Swing1、Swing2、X、Y、Z，锁轴解包为零。与 SDK 比对时再按 `getLinkIndex` 及实际入关节 DOF 偏移重排，避免分支顺序差异。

`writeBinary/readBinary` 继续支持 `BTPXART1–6`。存在缓存载荷数组时使用 `BTPXART7`，保留原格式标识、持续关节力和待施加的连杆力／力矩。派生矩阵、求解中间量和上一步诊断不写入持久档。主动休眠清除缓存载荷。`autowake=false` 仍会在写入非零速度、载荷或不同驱动目标时按需唤醒。

## 查询合同

设 N 为含根的连杆数，D 为不含根的活动关节自由度。固定根的列数 C = D，浮动根 C = D + 6。矩阵按行存储。空间速度与力的公开矩阵分量先线性 xyz、后角向 xyz。浮动根六列在关节列前。读取 `btSpatialMotionVector` 或 `btSpatialForceVector` 时使用 `getLinear()` 和 `getAngular()`。

| `btPhysXArticulationDynamics` 方法 | 读写与范围 |
|---|---|
| `computeDenseJacobian` | 固定根输出 6(N−1) × C，浮动根输出 6N × C。`m_jacobianRows`、`m_jacobianCols` 给出尺寸。 |
| `computeMassMatrix`、`computeGeneralizedMassMatrix` | 输出 `m_massMatrix`，阶数见 `m_massMatrixSize`。完整矩阵 C 阶，旧式矩阵 D 阶，浮动根旧接口消元。与固定源版一致，质量矩阵不加 armature。 |
| `computeGravityCompensation`、`computeCoriolisCompensation` | 输出 `m_gravityCompensationForce`、`m_coriolisForce`，均为 C 项。速度项读取 `m_jointVelocity`，根速度取已发布树。按源版的整组速度限制处理。 |
| `computeGeneralizedGravityForce`、`computeCoriolisAndCentrifugalForce` | 旧式 D 项结果写入 `m_jointForce`。与完整接口分开，浮动根包含根响应。 |
| `computeGeneralizedExternalForce` | 读取 `m_externalForces` 中每个质心的世界系力和力矩，输出 `m_jointForce`。不会施力或推进模拟。 |
| `computeJointForce` | 给定 `m_jointAcceleration`，求当前构型下的惯性广义力。保留源版浮动根速度项的实际行为。重力、关节速度、驱动及摩擦应按各自合同处理。 |
| `computeJointAcceleration` | 读取 `m_jointVelocity` 和 `m_jointForce`，用已准备的树响应求 `m_jointAcceleration`。计入 armature、重力、逐连杆重力开关和速度偏置。驱动、接触、阻尼、摩擦和附加载荷由实际步进处理。 |
| `computeArticulationCOM` | 返回全树质心。第二个参数为 true 时使用根质心帧。 |
| `computeCentroidalMomentumMatrix` | 浮动根输出 6 × C 质心动量矩阵和 6 项偏置。内部按源版顺序重算完整质量矩阵和科氏项。固定根返回 `BT_CONSTRAINT_UNSUPPORTED`。 |

`m_jointForce` 与 `m_jointAcceleration` 同时是若干查询的输出。连续执行查询时按需保存输入。修改缓存内位置后应先应用到树，再做 `commonInit`。只修改查询缓存不会改变树。

## 源版核对与边界

- 对照 `PxArticulationReducedCoordinate.h`、`PxResidual.h`、`NpArticulationReducedCoordinate.cpp`、`ScArticulationSim.cpp` 和 `DyFeatherstone{Articulation,ForwardDynamic,InverseDynamic}.cpp`。固定版快速重力补偿使用所有连杆质量，实际正动力学响应遵守逐连杆重力开关。旧式浮动根查询保留各自的消元和力方向。
- 帧末连杆加速度来自无约束响应与求解器速度增量。按位置迭代施加外力时，缓存的无约束载荷仅含帧初部分。传入力计算复用树响应反向消元时的子树载荷。混用时从连杆惯性力中扣除 Bullet 已写回的外部约束反力。使用显式连杆冲量或端点时保留作用点，手工只注入广义速度差的 `applyPreparedVelocityDelta` 本身没有外力作用点信息。
- 保留 Bullet 世界、刚体、碰撞体、空间代数、混合调度及被选为 Bullet 的约束和接触。项目实现独立 CPU 标量查询，运行时无需创建 PhysX 场景。CPU TGS 指迁入的求解路径，SDK 独立场景仅作验收。项目的精度、内存布局、临时存储和链索引按本地合同，不能与 SDK 直接交换二进制缓存。无 GPU／Direct GPU API 或 SDK 全场景批量缓存接口。
- 本轮覆盖约化坐标树和现有扩展约束的步边界。PhysX 已弃用的外部闭环注册、`computeCoefficientMatrix` 和 `computeLambda` 依赖另一套闭环对象与迭代合同，尚未迁入。现有双端点扩展关节仍可参加实际 TGS。未对任意闭环组合、车辆或 Kinova 重新验收。

## 复现与结果

改前回归 362/362。先前工作区已有改动，差异基于本轮开始前的服务器文件。参考 HEAD 为 `1840a19d01977375c0039163a05f7e90efe2c2f3`。正式结果目录为 `test/PhysXArticulationState/results/native-articulation-cache-20261215/validation-8Y7RsY/`，同级 `baseline/` 保存起点记录。

```bash
cd /home/ai/wangky/physics/bullet_p
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-articulation-cache-20261215/double
"$C/cmake" --build "$B" --target Test_PhysXArticulationCache Test_PhysXArticulationStateNative -j6
"$C/ctest" --test-dir "$B" --no-tests=error -R '^PhysXArticulationCache(Native)?_' --output-on-failure
"$C/ctest" --test-dir "$B" --no-tests=error -R '^PhysXArticulationCache_(full|mixed|full_drive|mixed_drive)$' -V
```

在 4090 上执行 `bash test/PhysXArticulationState/results/native-articulation-cache-20261215/validation-8Y7RsY/reproduce.sh` 可复现四组配置，脚本会生成独立的 `validation-XXXXXX` 目录。源版对照需要 `BUILD_PHYSX_ARTICULATION_STATE_ORACLE=ON` 和固定 SDK。纯项目用例可关闭几何和 SDK 选项。

| 配置 | 通过／总数 | 其中本轮专项 |
|---|---:|---:|
| Release 双精度 | 1472/1472 | 18 项目 + 72 SDK |
| Release 单精度 | 1086/1086 | 18 项目 |
| Debug 双精度 ASan＋UBSan | 1024/1024 | 18 项目 + 72 SDK |
| 关闭场景几何和 SDK 对照 | 89/89 | 18 项目 |

服务器 PhysX 静态库关闭了 RTTI。沿用接触测试的设置，消毒器构建仅对链接 SDK 的对照测试翻译单元关闭 `vptr`。项目库与独立缓存用例保留完整 ASan＋UBSan。首次 SDK 对照链接失败的日志保存在同级 `validation-RqOIoA/sanitize/build.log`。最终判据采用修正测试构建配置后独立目录中的结果。

专项 90/90 已包含在相应回归中。项目用例覆盖按字段读写、错树与失效、失败原子性、六轴映射、根切换、只含根、部分球关节、查询语义、休眠、取消、归档、外部冲量和双路径。混合用例检查 Bullet 行数、刚体实际冲量、关节状态、加速度及关节传入力，全 TGS 用例检查 Bullet 行数为零。

源版对照分别创建固定／浮动根、直线／旋转分支、单关节驱动与多步载荷场景。72 个独立场景共对比 4050 个标量，使用 `abs(project-sdk)/(1+abs(sdk)) < 1e-4`。最大归一化误差 `3.59647e-5` 出现在 `fr_substeps`，最大绝对差 `2.08979e-4` 出现在 `vr_coriolis`。两项统计的量纲及场景不同。逐例记录见 `double/cache-native.log`。详细命令、日志、JUnit、SDK 摘要、代码清单和补丁分别见各组目录、`sdk-sources.sha256`、`files.tsv` 和 `step16.patch`。重跑应保留原目录。
