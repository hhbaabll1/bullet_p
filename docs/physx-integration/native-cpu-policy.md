# 顺序 15 · 原生 CPU 场景与求解策略

2026-12-15，4090 上的 `bullet_p`。本轮对照 PhysX 5.6.1 提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。项目内两个集成世界共用一套可选 CPU 场景策略。默认关闭，保持已有场景的求解顺序、测试参数和实验目录。应用程序与库要一起重编。

## 怎样使用

`btPhysXTgsDynamicsWorld` 和 `btPhysXArticulationDynamicsWorld` 都从 `getContactRouting()` 配置。下例假定场景初次配置，普通关节 `migrated` 已经通过 `addConstraint` 加入世界。创建原生接触场景需要 `BUILD_PHYSX_SCENE_GEOMETRY=ON` 及支持跳过指定离散碰撞对的 dispatcher。任一步返回失败都应停止该次配置并检查状态。

```cpp
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"

template<class World>
bool configure(World& world, btTypedConstraint& migrated,
               btCollisionObject* bulletA = nullptr, btCollisionObject* bulletB = nullptr)
{
    auto& route = world.getContactRouting();
    btPhysXCpuSceneSettings policy;
    policy.m_enabled = true;
    policy.m_externalForcesEveryIteration = true;
    policy.m_enhancedDeterminism = true;
    policy.m_enableBodyAccelerations = true;
    policy.m_enableSolverResidualReporting = true;
    policy.m_enableActiveActors = true;
    if (!route.setCpuSceneSettings(policy).isOk()) return false;
    if (!route.setSceneContactGeneration(true).isOk()) return false;
    if (!route.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk()) return false;
    if (!world.setConstraintBackend(&migrated, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk())
        return false;
    if (bulletA && bulletB)
        return route.setPairBackend(*bulletA, *bulletB, BT_CONSTRAINT_BACKEND_BULLET).isOk();
    return !bulletA && !bulletB;
}
```

- **混合**。把要保留的 Bullet 接触对传给 `configure(world,joint,&a,&b)`。原有 Bullet 关节用 `world.setConstraintBackend(&bulletJoint,BT_CONSTRAINT_BACKEND_BULLET)`。同一动态端点可以同时承受两类行，Bullet 行仍由 SI 或多刚体求解器处理。
- **合格约束全 TGS**。调用 `configure(world,joint)`，其余普通关节也逐个选 `BT_CONSTRAINT_BACKEND_PHYSX_TGS`。树在多刚体世界用 `addArticulation` 注册，涉及 link 的扩展关节沿用 `addTgsConstraint`。清除旧 Bullet 显式覆盖，核对世界和路由的状态、`getSceneFallbackPairCount()==0`、预期 TGS 行数，以及两种世界各自的 Bullet 关节和接触行数为零。只打开 CPU 策略不会改写后端选择。
- 场景已配置时可单独在步间调用 `setCpuSceneSettings`，无需重建原有接触场景。传入默认构造的设置可退出 CPU 策略。仿真中更改设置返回错误。关闭原生几何时仍可用 CPU 分批、自由运动和关节，不能创建原生场景接触。单独的固定输入 API 保持自己的步进合同。
- `world.stepSimulation(dt,0)` 后读取 `route.getStatus()`，刚体世界查 `world.getTgsStatus()`，多刚体世界查 `world.getArticulationStatus()`。读 `route.getCpuScene().statistics()` 得到本次最后一个实际子步的岛、批、分区、分组、宽相、行扫描和残差。`getBodyInfo(object,info)` 返回本批迭代数、岛号、批号和加速度。树用 `*world.getLinkCollider(tree,link)` 查询。`activeActors()` 返回当前世界对象的借用指针，勿跨删除或下一次步进持有。零子步清空本轮记录。

## 约束构建 → 后端准备 → 求解

| 阶段 | 代码位置，基于 `src/BulletDynamics/` | 与固定版核对的行为 |
|---|---|---|
| 约束构建 | `Dynamics/btPhysXContactScene.cpp`、`Dynamics/btPhysXSceneCcd.inl`、`PhysXGeometry/btPhysXCpuBroadPhase.{h,inl}`、`BroadPhase/` | 依照 `NpImmediateMode.cpp` 接入 `Bp::BroadPhase`。按启用的叶形状提交包围盒，复用接触偏移、过滤、触发器、PCM／非 PCM 和修改回调。拓扑不变时用更新和增删配对维护集合。MBP 的 CCD 候选要求两个扫掠盒共享区域。可选平均点在修改回调前进入接触帧。 |
| 后端准备 | `Dynamics/btPhysXCpuScene.{h,cpp}`、`btPhysXSceneRuntime.cpp`、`btPhysXConstraintLifecycle.{h,cpp}`、`btRigidBody.h` 和两个集成世界 | 按 `PxsSimpleIslandManager.cpp`、`DyTGSDynamics.cpp`、`DyConstraintPartition.cpp` 对照活动图、整岛合批、迭代数和描述符顺序。一个树的所有 link 共用一个冲突节点，静态或运动学端不连通两个岛。普通关节、扩展关节、接触及树内部使用同一批的位置步长。 |
| 求解和反馈 | `Dynamics/btPhysXContactRouting.{h,cpp}`、`btPhysXTgsDynamicsWorld.cpp`、`ConstraintSolver/btPhysXHardContactTgs.{h,cpp}`、`Featherstone/btPhysXArticulationDynamicsWorld.{h,cpp}`、`btPhysXArticulationTgs.{h,cpp}`、`btPhysXArticulationInternal.cpp` | 按 `DyTGSDynamics.cpp`、`DyTGSContactPrep{,Block}.cpp`、`DyFeatherstoneArticulation.cpp`、`DyResidualAccumulator.h` 及 `ScPipeline.cpp` 核对外力时序、分组行扫描、树接触次序、位置积分、速度写回和残差。已迁移的行构建、质量响应、驱动和断裂继续共用。 |

### 策略字段

- `m_broadPhase` 默认 `BT_PHYSX_CPU_PABP`，还可选 `BT_PHYSX_CPU_ABP`、`BT_PHYSX_CPU_SAP`、`BT_PHYSX_CPU_MBP`。MBP 用 `m_regions.emplace_back(minimum,maximum)`，每轴须为可表示的有限正区间，最多 256 个区域。空区域不生成原生离散对，越界数量按叶统计。更改策略或形状拓扑重建宽相状态。
- `m_solverBatchSize` 和 `m_solverArticulationBatchSize` 默认 128 和 16。整岛装入，任一阈值达到后开始下一批。批内取位置和速度迭代数各自的最大值。普通刚体用 `btPhysXTgsRigidBodySettings` 设置单体计数，未指定时取世界值，树用 `btPhysXArticulationTgsInput`。因此两座不连通的岛也可能共享迭代数。需要隔离单刚体岛时可设刚体批阈值为 1。
- 动态对先分配最多 64 个互斥分区，溢出独立串行处理，静态描述符排在对应动态端点的动态分区之后。普通关节先按约束索引逆序，再处理接触。同批同区的同类普通刚体描述符每组最多四项，树端逐项处理。`m_fourWideHeaders` 统计四项分组。扭转半径非零或四项总接触点超过 64 时用普通逐项残差规则。
- `m_externalForcesEveryIteration` 默认关闭，刚体和树在求解前一次处理外力。打开后每个位置迭代施加本批步长对应的变化，速度迭代不重复施力。保留锁轴、禁用重力、阻尼和限速。多子步保留待用载荷，避免 SI 再次积分。TGS 摩擦沿用每次迭代求解，`eENABLE_FRICTION_EVERY_ITERATION` 是源版 PGS 的选择。
- `m_solveArticulationContactLast` 关闭时先解外部动态接触再做树内行，静态 link 描述符留在树内阶段。打开后把树内驱动、摩擦和位置限位提前，外部接触后再做关节速度限幅。`m_enhancedDeterminism` 用稳定代理编号排序，不以地址为顺序。重放需固定物体插入顺序、设置、精度和时间步。
- `m_enableStabilization` 接入既有 PhysX 刚体运行状态，需以 `setPhysXRuntimeSettings` 启用该状态。仅当本步参与更新时应用场景选择，不永久修改单体设置。`m_enableAveragePoint` 为同材质、近共法线、多点的接触片加入平均点。材料按解析后的数值及标记判断，法线点积阈值 0.999。保留首点面索引，含平均点超过 256 点时报错。
- `m_enableBodyAccelerations` 控制动态刚体加速度。速度在入场前设定与在入场后设定具有不同的首次采样基准。树 link 在两种开关下都可获得求解后的运动变化，取重新投影到末帧前的速度。`m_enableActiveActors` 发布活动对象，`m_excludeKinematicsFromActiveActors` 过滤运动学对象。
- `m_enableSolverResidualReporting` 同时开启关节残差和场景统计。查 `m_position`、`m_velocity` 下的 `rms()`、`m_maxResidual`、`m_count`。只读取相应阶段最后一次迭代。普通 1D 关节按约束写回量再次平方累加，树内行按标量除法，接触和普通 1D 使用源版快速倒数。5.6.1 的扩展和四路切向行把 `(ΔF0,m0,ΔF1,m1)` 传给形参顺序为 `(ΔF0,ΔF1,m0,m1)` 的统计函数。项目按该次序复现，四路跳过零分母。该细节只作用于诊断，不能据此直接推断速度误差。Bullet 行不计入 PhysX 残差。

## 验收证据

修改前在上一阶段双精度构建上跑了 523 项基线，全部通过。新结果根目录为 `test/PhysXContact/results/native-cpu-policy-20261215/`。原有实验、测试用例和旧结果均保留。正式验收目录为 `test/PhysXContact/results/native-cpu-policy-20261215/validation-4QRh0Z/`。各组统计来自独立 JUnit 文件，组间有重复覆盖。

| 构建 | 通过 | 其中本轮 CPU 策略 |
|---|---:|---|
| 双精度 Release | 1382/1382 | 119 个项目场景及 29 个独立 SDK 对照 |
| 单精度 Release | 1068/1068 | 119 个项目场景，不链接外部 PhysX。其余回归中普通关节 SDK 组另行链接 |
| 双精度 Debug，ASan＋UBSan | 934/934 | 119 个项目场景及 29 个独立 SDK 对照。检测泄漏并在未定义行为处停止，独立发布版 SDK 库未插桩 |
| 单精度，关闭原生场景几何 | 71/71 | 12 个自由运动、批次、运行状态与零步用例 |

专项代码在 `test/PhysXContact/{cpu_scene_fixture.h,test_physx_cpu_scene.cpp,test_physx_cpu_scene_native.cpp,CMakeLists.txt}`。两个集成世界使用相同输入。覆盖显式 Bullet 关节或接触与 TGS 共用端点、合格行完全交给 TGS、切换、断裂、休眠唤醒、越界与再进入、四项分组、溢出、树驱动与限速。`replay` 在另一场景保留额外的非交互动态物体，核对接触后的平移、旋转和速度。`scaled_rack` 与 `scaled_rack_float` 检查非单位惯量下扭矩驱动 80 步的齿条解析行程和速度关系。两组行程均为 0.0736271，速度关系误差分别为 0 和 −1.49×10⁻⁸。

`Test_PhysXCpuSceneNative` 在独立 SDK 中实际创建 `PxScene` 并选择 `PxSolverType::eTGS`。比较用例所读分量，刚体位姿、速度、加速度用绝对差 `2e-5`，刚体场景残差为 `0.002`，树的状态、加速度和残差均为 `2e-5`。四项分组比较首个对象和场景汇总残差，项目内另查全部对象的速度。下列数值摘自 `double/cpu-native.log`，显示精度下两边一致。

| 对照输入 | 结果 |
|---|---|
| `once` 和 `every` | 末速度同为 `-0.125`，竖直位移分别为 `-0.00195312` 和 `-0.00146484` |
| `split` 和 `batch` | 两个独立岛分批或合批，第一刚体竖直位移分别为 `-0.00146484` 和 `-0.00109863` |
| `avg` 和 `no_avg` | 箱体有平均点时 5 个法向点，末速度 x 为 0。无平均点时 4 个，末速度 x 约为 `-0.041004` |
| `lanes` 和 `fixed_lanes` | 分别为四个球接触和四个固定关节，位置迭代 RMS 分别为 `2.06112` 和 `9.40285` |
| `link` 和 `link_last` | 滑动关节速度分别为 `1.29153` 和 `1.19270`，对应位置迭代 RMS 为 `0.647086` 和 `0.546941` |

补充重放独立于 CTest 计数。`ordinary-replay.sh` 把原普通关节测试复制到新的实验目录，仅在副本的场景构造时打开 CPU 策略、增强确定性和残差。12/12 通过，含八关节 80 步全 TGS、50 步同体混用 Bullet、再切换 Gear、RackAndPinion 和 D6 后 30 步。原断言和容差保持不变。记录在 `test/PhysXContact/results/native-cpu-policy-20261215/ordinary-gs8g7o/status.txt`，正式包也保存了副本和状态。

调试过程保留在同级 `quick-*` 和 `ordinary-*`。SAP 配对哈希在原版 C++ 有符号回绕时触发 UBSan，项目内改为显式 32 位无符号回绕并保留原算术右移语义。另修正了入场前后的加速度基准、四项和树接触残差参数次序、树内标量除法、唤醒后分批。初轮完整验证 `validation-g4gPju` 后的 `ordinary-5BCK0q` 发现原生浮点八关节耦合偏差。现在通过 `Dynamics/btPhysXTgsBody.h` 的 `getIntegratedScaledAngularMotion()` 向浮点 1D 行传递惯量缩放后的角位移，普通行保留世界角位移。正式结果采用修复后的重跑目录。

### 复现

在 4090 项目根目录执行。构建目录和结果目录相互独立，完整脚本通过 `mktemp` 另建结果目录。

```bash
cd /home/ai/wangky/physics/bullet_p
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-cpu-policy-20261215/double
R=test/PhysXContact/results/native-cpu-policy-20261215/validation-4QRh0Z
"$C/cmake" --build "$B" --target Test_PhysXCpuScene Test_PhysXCpuSceneNative -j6
"$C/ctest" --test-dir "$B" --no-tests=error -R '^PhysXCpuScene(Native)?_' --output-on-failure
bash "$R/reproduce.sh"
bash "$R/ordinary-replay.sh"
```

`commands.txt` 记录各构建的实际命令，`*.xml` 和 `*.log` 是逐例结果。`usage-check.log` 对上面的接入示例做两个世界、两种精度的语法检查。`float/cpu-linkage.txt` 和 `float/cpu-symbols.txt` 检查项目测试的外部依赖。`broadphase-sources.tsv` 对照宽相源文件。`step15.patch` 相对于本轮接手时的工作区，`files.tsv` 是每个改动文件的增删行数。`step15-evidence.zip` 收录日志、文档和增量，不含构建产物。

## 源版差异和下一步边界

1. Bullet 继续承载对象、世界步进、代理、混合路径的岛管理和显式 Bullet 行。原生 CPU 宽相仅为开启原生场景构建的 PhysX 对提供候选。仅启用策略时，既有 Bullet 流形适配仍可使用。已有受保护叶子的错误处理和其他几何回退合同不变。CCD 沿用顺序 13 的独立扫掠与限制。
2. `PhysXGeometry/BroadPhase/` 内 20 个文件中 19 个与固定版逐字节一致，仅 `BpBroadPhaseSapAux.cpp` 有上述哈希修复。原版 SDK 保持不变。宽相使用项目私有 Foundation，同步运行。PABP 选择原生算法，未引入 SDK 并行任务图。
3. 活动图按实际子步重算。PhysX 5.6.1 的增量岛历史、脏节点预算和工作线程时序没有逐项复制。增强确定性的证据限定于固定步长和既定输入顺序，不保证跨平台、不同迭代配置或任意复杂场景逐位相等。
4. 分区和分组决定实际行处理顺序，四项组内逐项调用项目求解器。源版四路 SIMD 指令、全部不等长填充情形、缓存布局及性能未逐项复刻。普通浮点行、扩展行和混合路径保留各自精度。残差的固定算例通过不代表任意长轨迹与 SDK 逐位一致。
5. 场景级稳定化依赖已启用的 PhysX 刚体运行状态，未托管刚体的睡眠跟随 Bullet。树沿用已有树运行状态。平均点使用解析后的材质和已有接触帧，复杂网格材质标识与源版压缩流仍存在差异。未迁入 GPU、整个 `PxScene` 对象系统或并行调度，也没有重新开展 Kinova 实验。
6. 构建日志中仍有 `btPhysXSceneCcd.inl` 的 GCC `-Wsubobject-linkage` 警告。`Sweep::Proxy` 保存指向匿名命名空间中 `Leaf` 的指针，既有 CCD 内部类型布局保持不变。
