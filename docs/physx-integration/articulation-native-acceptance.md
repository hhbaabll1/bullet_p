# Articulation 原生范围补齐与双路径验收

本轮对应《约束分类_标红.xlsx》Sheet1 的 PhysX 列 C16–C37。源版为 PhysX 5.6.1 CPU TGS，固定提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。

## 约束构建

用 `btPhysXArticulation::initialize` 建立固定或浮动基座。可用入树类型为 `FIX`、`PRISMATIC`、`REVOLUTE`、`REVOLUTE_UNWRAPPED`、`SPHERICAL`。活动轴由各 link 的 `m_motion` 指定。

新树的活动入树关节自动采用关节级摩擦系数 `0.05` 与逐轴速度上界 `100`。角轴单位为 rad/s，线轴为长度单位/s。`getJointParameters(link)` 返回有效参数。用 `setJointParameters(link, parameters)` 安装整个参数块，配置限位、驱动、包络、摩擦或速度。构造的默认参数块可直接复制再修改。未配置的 `LIMITED` 轴上下界为零。用 `setCouplings` 配置同树 Mimic、Fixed Tendon 和 Spatial Tendon。

## 后端准备

`prepareInternalRows` 对显式参数和隐式默认参数使用同一个关节行构建流程。默认摩擦复用帧初无约束加速度、隔离刚体载荷与沿父子树传递的力和力矩。默认限速复用帧初打包 DOF 速度缩放和逐轮实际轴限速。两种执行方式共用整树质量、惯量、armature 与 CFM 响应。

## 求解与使用

- **独立 PhysX CPU TGS**。在已初始化的树上调用 `btPhysXArticulationTgs::step(tree, dt, input)`。可用 `begin`、`startIteration`、`endIteration`、`finish` 进行分阶段控制。位置子步、速度迭代和写回均由迁入的 TGS 执行。可在关闭 SDK 对照开关的构建中使用。
- **同世界混合**。构建 `btPhysXArticulationDynamicsWorld` 与 `btPhysXArticulationConstraintSolver`，用 `world.addArticulation(tree, input)` 注册树。用 `world.getArticulationView(tree)` 取得 Bullet MultiBody 约束端点。树 link 1 对应 Bullet link 0，根对应 -1。添加原生 Bullet 刚体和约束后调用 `world.stepSimulation(dt, 1, dt)`，检查 `world.getArticulationStatus()`。树内行仍使用 TGS。Bullet 构建并求解外部约束、碰撞、接触法向和摩擦。两个后端逐轮交换速度变化。

两种方式共享空间腱、固定腱、Mimic、关节内部项的求解顺序，以及子步状态与最终写回。用 `writeBinary`／`readBinary` 在步边界恢复树定义、显式参数、耦合配置和状态。新模式使用 `BTPXART5` 保存模式语义。载荷、迭代数与 CFM 由调用方随 `btPhysXArticulationTgsInput` 持有。

`BTPXART1` 至 `BTPXART4` 恢复为兼容模式。未显式配置的关节保留无摩擦、无速度上界的历史行为。可在创建旧协议树前调用 `tree.setUseNativeJointDefaults(false)`，或在旧树状态恢复后于步边界调用 `tree.setUseNativeJointDefaults(true)` 启用源版默认值。模式更新使已准备的 TGS 步失效，现有混合绑定可继续使用。

## 表格覆盖

| PhysX 单元格 | 已在独立 CPU TGS 与 Bullet 混合中验收的能力 |
|---|---|
| C16–C19 | 固定、平移、回绕转动、连续转动和球形入树关节。固定／浮动基座与球形部分锁定继承顺序 1 至 4 的回归。 |
| C21、C22 | 单自由度及球形位置限位。阶段 5 验证平移限位。新增回绕、连续转动和球形三个活动角轴的上下界加载。 |
| C23、C24 | 平移与两种单轴转动的力式及加速度式驱动、力和冲量上限、性能包络；球形三轴驱动及带 Bullet 负载的角惯量响应。 |
| C25、C26 | 原生缺省摩擦和限速；每轴静、动、黏性摩擦；Bullet 端注入速度触发正负速度上界；兼容模式对照。 |
| C31、C32、C33、C36 | 两种腱与硬式／柔顺 Mimic。新增柔顺 Mimic 受 Bullet 加载，及固定腱和空间腱各自的下界、上界、区间内三个工况。 |

C20 属于平面关节组合。C27–C29 为普通关节的复用型外部连接，C30 为外部 Gear 耦合组合，按当前迁移范围暂缓。C34 的线性子集和 C35 的弹性目标通过现有 Mimic 与两种腱提供。通用非线性坐标等式、一般双腱硬等式和 C37 腱干摩擦在该版 PhysX 无对应原生项。

## 源版差异

迁入内核用现有整树因子即时传播响应。PhysX CPU 使用递归与延迟冲量传播，性能与浮点运算顺序可能有差异。步间状态使用项目自身的二进制归档。混合外部行和接触仍走 Bullet 顺序冲量。外部附加闭环、PhysX 接触和车辆分别留在其迁移阶段。

## 复现

使用本轮已生成的独立构建目录可直接重跑专项。构建参数和测试过滤器见每组结果中的 `commands.log`，逐例输出见 `ctest.log`，机器可读结果见 `ctest.xml`。

```bash
CTEST=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
BUILD=/home/ai/wangky/physics/bullet_p/build/articulation-native-acceptance-20261202-v2
"$CTEST" --test-dir "$BUILD/double" -V -R '^PhysXArticulationAcceptance_' --no-tests=error
"$CTEST" --test-dir "$BUILD/native" -V -R '^PhysXArticulationInternalNative_native_defaults$' --no-tests=error
```

源码基准见 [PhysX 关节默认值](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/include/DyArticulationJointCore.h)和[内部行准备与 CPU TGS](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp)。[本轮验收报告](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-native-acceptance-20261202-v2/report.md)
