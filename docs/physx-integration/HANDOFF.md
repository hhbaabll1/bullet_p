# Bullet / PhysX 融合项目：后续开发者统一接手文档

核对日期 **2026-11-26**。当前开发目录 `/home/ai/wangky/physics/bullet_p`，4090 服务器。

本文是当前工作的统一入口。类别细节、源版逐项清单、历史测试日志仍保存在原目录；本文负责说明它们之间的关系、当前实现边界、复现方式和下一步开发要求。**2026-11-18 已接入八类普通刚体关节并完成同链混合／全 TGS 功能回归。** [八类使用、差异与复现](ordinary-eight-tgs.md)。 [Spherical 实施与验证](spherical-tgs.md) · [普通刚体关节公共支撑](ordinary-joints-tgs.md)。第10节记录此前 Kinova 正式结果。

## 1. 先掌握当前结论

1. 项目最初做的是“保留 Bullet 动力学和求解器，扩展 PhysX 约束分类与行规则”。Distance、Fixed、Revolute 已有刚体和 MultiBody 的类别适配、公共属性与专项测试。它们使用 Bullet 求解的实现，不等于原生 PhysX PGS/TGS 已全部迁移。
2. **普通刚体关节八类**均已接入。Distance、Fixed、Revolute、Prismatic、Spherical、D6、Gear、RackAndPinion 可逐实例选择 Bullet/TGS。八类同链、混合与运行时切换均已验证。
3. 八类复用同一 TGS 内核和公共归档。Gear/Rack 按稳定 ID 解析 Revolute/Prismatic/D6，并恢复累计相位。关节树坐标引用留在多刚体阶段。
4. 2026-11-19 RackAndPinion 复核补齐断开引用后的原生缓存状态和 v2 兼容的 v3 归档。双精度 **99/99**，单精度无 SDK **96/96**，ASan+UBSan **18/18**。Rack 独立轨迹 **11/11**，全组 **94/96**。原阈值下刚体同输入 **90/96**，仍有四项 Gear 和两项 Rack 差异。Rack 两例在对齐相位／必要顺序后各通过。见 [RackAndPinion 专项说明](rack-and-pinion-tgs.md) 及 test/PhysXPrismaticConstraint/results/rack-and-pinion-tgs-20261119-v1。
5. 混合世界的 **接触与摩擦仍全部走 Bullet**。完整 PhysX Articulation/接触/摩擦不在本轮范围；已有 MB 外部关节 Bullet 适配不等于 Articulation 迁移。SDK Revolute 桥接和新SDK oracle仅用于独立对照，不能当作迁移执行路径。
6. **当前优先级不推进 Kinova。** 顺序按用户要求：普通关节→多刚体关节树→多刚体限位/驱动→附加链接→腱与耦合→等式耦合→腱约束→接触→车辆。`test/6BTest` 的旧协议、数据和正式结果保留，相关五组能力说明仍在第10～11节。
7. **多刚体实施顺序 1 已验收。** 《约束分类》第 16–17 行的 `eFIX`、`ePRISMATIC` 共用 `btPhysXArticulation`。固定／浮动基座、轴与帧、link 运动学和状态归档已经接入。双精度含旧回归 101/101，单精度专项 5/5，ASan／UBSan 13/13，源版状态对照 5/5。见 [关节树与公共状态](articulation-tree-state.md)。
8. **多刚体实施顺序 2 已验收。** 固定／浮动基座的 `FIX` 与 `FREE PRISMATIC` 支持整树冲量响应与独立 CPU TGS。两种外力时序、armature、动量与状态回写已对照。普通关节和关节树复用 TGS 子步计时和姿态推进。双精度含旧回归 109/109，单精度专项 12/12，ASan／UBSan 38/38，源版对照 11/11。 [Articulation 最小 CPU TGS](articulation-tgs-phase2.md)
9. **多刚体实施顺序 3 已验收。** `btPhysXArticulationDynamicsWorld` 在同一步内让迁入的固定／浮动树与原生 Bullet 刚体、MultiBody、约束以及接触双向交换冲量。树的整树响应、位置子步和最终状态由 CPU TGS 负责。接触和外部 Bullet 行使用 Bullet 构建与顺序冲量。混合专项 11/11，双精度含旧回归 120/120，单精度 23/23，ASan／UBSan 49/49，源版关节树与独立 TGS 对照 11/11。 [Articulation 同世界混合](articulation-hybrid-phase3.md) · [验证报告](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-hybrid-phase3-20261126-v2/report.md)
10. **多刚体实施顺序 4 已验收。** `REVOLUTE`、`REVOLUTE_UNWRAPPED`、`SPHERICAL` 接入固定／浮动树，支持 `FREE` 运动的独立 CPU TGS 和 Bullet 同世界混合。球形任意一至三个活动角轴，转动回绕、连续角及部分球形姿态归档均已验证。双精度 126/126，单精度 29/29，ASan／UBSan 55/55，原生 PhysX 对照 18/18。 [转动及球形树关节](articulation-rotation-phase4.md) · [验证报告](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/results/articulation-rotation-phase4-20261126-v1/report.md)

## 2. 项目目标与术语

最终目标是把 PhysX 的约束能力按 Bullet 代码与对象环境迁入当前项目，保留原有 Bullet 类型及默认使用方式，新增可选择的类别和后端。不能因为 Bullet 没有对应参数、状态或响应算子就省略 PhysX 规则；应补支撑，或明确报告尚未实现、拒绝执行的范围。

本项目约定三个阶段如下，后续报告必须沿用此划分：

| 阶段 | 包含什么 | 典型产物 |
|---|---|---|
| **约束构建** | 用户约束对象与参数、局部关节帧、当前坐标与激活判定，以及 Jacobian、误差、速度目标、行标志和界的生成；碰撞检测产生接触约束也属于构建 | 类别对象、PhysX 风格 1D 行或接触/摩擦描述 |
| **约束转换／后端准备** | 结合质量/惯量、初始速度、时间步长，把构建结果转换成 PGS/TGS 对应的有效响应、系数、求解块和初始状态 | 后端专用的 prepared rows/blocks、质量系数、bias、冲量界 |
| **约束求解** | 迭代更新速度、累计冲量、TGS 子步姿态/相关几何与响应，完成反馈和状态回写 | 下一帧状态、反馈、缓存与生命周期状态 |

必须分别核查类别语义、后端准备、求解及刚体/关节树状态推进，不能把“生成了相似的行”称为“三阶段完整迁移”。Bullet 的顺序冲量属于 PGS 类方法，但不是 PhysX 原版 PGS 实现。

当前可用路径

| 路径 | 当前实现 | 外部 PhysX 依赖 | 能否称为完整原生 PhysX |
|---|---|---|---|
| 类别适配 → Bullet 求解 | Distance/Fixed/Revolute 的 RB/MB；其余五类的 RB | 无 | 否，求解仍是 Bullet |
| 八类普通刚体行 → 独立迁移 CPU TGS | `btPhysXTgsDynamicsWorld`，完整三阶段和共用支撑，可混合 Bullet 行 | 无 | 仅本轮普通刚体关节范围；不是整个 SDK scene，长期严格数值对照尚有两例差异 |
| 原生 PhysX Revolute 对照桥接 | `btPhysXRevoluteNativeBridge`，独立 PhysX scene，PGS/TGS 对照 | 有，构建时显式开启 | 是特定对照路径调用原 SDK，不能当成独立迁移或同世界混合实现 |
| 多刚体 → 独立 CPU TGS | `btPhysXArticulationTgs::step`，固定／浮动的五种原生树关节，活动轴为 `FREE` | 无 | 已对照树状态、整树响应和独立推进 |
| 多刚体 TGS 与 Bullet 同世界 | `btPhysXArticulationDynamicsWorld`，树和 Bullet 外部约束及接触使用同一轮速度交换 | 无 | 迁入树走 TGS，世界外部行走 Bullet |

## 3. 工作目录、版本与历史

| 项目 | 当前位置／版本 | 接手注意 |
|---|---|---|
| 目标 Bullet 源码 | `/home/ai/wangky/physics/bullet_p` | 后续生产代码迁移和编译使用这里；不再下载另一套 Bullet 引擎 |
| PhysX 源码参照 | `/home/ai/wangky/physics/PhysX` | 当前提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`，PhysX 5.6.1 |
| 历史 GitHub | `https://github.com/hhbaabll1/bullet.git`，`feature/physx-constraint-integration` | **当前 4090 目录没有 `.git`**；不能假定该目录已推送或与远端分支同步 |
| 最初 Bullet 基线 | 原版 `63c4d67e337017f9d8b298c900e9aabdb69296e7`；移植基线 `a3ebe727e0bc8d4e780e9c8fb90f512769ca4299` | 属于历史固定基线，见 baseline 文档；不是当前无 Git 快照的 HEAD |
| 早期 H200 工作区 | `/cnic/work/wangky/bullet3`、`/cnic/work/wangky/PhysX` | 历史说明和脚本仍可能指向这里；不要直接照抄作为当前运行目录 |
| 当前 CMake/CTest | `/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/cmake`、同目录 `ctest` | 已核实存在；服务器普通 PATH 不一定有 cmake |

如后续需要提交 Git，先核对当前文件与远端分支并安排保存/同步；本文不代表已完成提交或上传。不要在文档和提交中记录服务器密码或凭据。

## 4. 推荐阅读顺序

先完成前四项，再按开发任务选择后续材料，不必一开始逐页读完全部清单。

| 顺序 | 文件 | 阅读目的 |
|---|---|---|
| 1 | 本文 `HANDOFF.md` | 搞清目标、当前状态、可用运行路径和结果含义 |
| 2 | [完整清单入口](/home/ai/wangky/physics/bullet_p/docs/physx-integration/inventory/README.md)、[分类矩阵](/home/ai/wangky/physics/bullet_p/docs/physx-integration/inventory/classification-matrix.md) | 明确约束类别、子模式和移植义务 |
| 3 | [参数合同](/home/ai/wangky/physics/bullet_p/docs/physx-integration/inventory/parameter-contracts.md)、[对象组合](/home/ai/wangky/physics/bullet_p/docs/physx-integration/inventory/object-matrix.md)、[后端边界](/home/ai/wangky/physics/bullet_p/docs/physx-integration/inventory/backend-classification.md) | 不遗漏单位、默认值、帧、RB/MB、同树响应和后端差异 |
| 4 | [公共接口](/home/ai/wangky/physics/bullet_p/docs/physx-integration/public-interfaces.md)、[描述图格式](/home/ai/wangky/physics/bullet_p/docs/physx-integration/description-format.md) | 理解稳定 ID、参数/帧、行、快照和保存恢复 |
| 5A | [RackAndPinion 专项](rack-and-pinion-tgs.md)、[八类普通刚体说明](ordinary-eight-tgs.md)、[Spherical 说明](spherical-tgs.md)、[普通刚体公共TGS说明](/home/ai/wangky/physics/bullet_p/docs/physx-integration/ordinary-joints-tgs.md)、[Revolute 类别说明](/home/ai/wangky/physics/bullet_p/docs/physx-integration/revolute/README.md)、[TGS 原型说明](/home/ai/wangky/physics/bullet_p/docs/physx-integration/validation/tgs-joint-prototype.md)、[Prismatic 说明](/home/ai/wangky/physics/bullet_p/docs/physx-integration/prismatic-tgs.md) | 接手具体类别或 TGS；以当前代码校正历史文档范围 |
| 5B | [混合机械臂场景说明](/home/ai/wangky/physics/bullet_p/docs/physx-integration/validation/hybrid-arm-push.md)及对应测试源码 | 接手单世界、逐约束后端选择与交替调度 |
| 5C | [6BTest 入口](/home/ai/wangky/physics/bullet_p/test/6BTest/README.md) → [源码/存档对应审计](/home/ai/wangky/physics/bullet_p/test/6BTest/correspondence.md) → [初态与时间协议](/home/ai/wangky/physics/bullet_p/test/6BTest/ALIGNMENT.md) → [新结果报告](/home/ai/wangky/physics/bullet_p/test/6BTest/results/Cube_aligned/report.md) | 接手当前真实数据和五组对比实验 |
| 5D | [Articulation 关节树与公共状态](articulation-tree-state.md)及对应类和专项测试 | 接手固定／移动内部关节、关节坐标与状态、归档和源版对照 |
| 5E | [Articulation 整树响应与最小 CPU TGS](articulation-tgs-phase2.md)及对应类和专项测试 | 接手整树因子、固定／浮动基座、外力时序、分阶段接口和源版对照 |
| 5F | [Articulation 同世界混合](articulation-hybrid-phase3.md)及对应类和专项测试 | 接手 Bullet 端点、同树与跨树后端准备和同世界冲量交换 |
| 5G | [Articulation 转动及球形树关节](articulation-rotation-phase4.md)及对应类和专项测试 | 接手转动回绕、球形旋转向量、活动轴惯量块和 Bullet 端点映射 |

**历史文档的两类歧义：**

- `inventory/status.json` 仍保留 2026-10-14 清单冻结时的 `implementation: not_started`、`engine_tests: not_run`。这些不是整个当前项目尚未实现的结论；但也不能直接批量改成全部完成。
- 类别 README 和早期 `validation/README.md` 描述的是当时阶段。比如 Revolute README 的“未接入 TGS”、TGS 初版说明的“拒绝接触世界”，要结合后来的 TGS/混合代码阅读：当前允许 Bullet 接触参与混合世界，**不代表 PhysX 接触已移植**。

清单中的 **193 项是覆盖义务，不是 193 种独立可创建约束**；包括类型、子模式、参数规则、行语义、后端、工程支撑与排除项。后续更新时应逐 ID 绑定具体代码、测试和差异，不以文件数量替代完成度。

## 5. 按原步骤的实际状态

“类别已实现”仅描述现有类别适配；与“完整原生 PhysX 后端已迁移”是两项独立验收。

| 步骤 | 类别／工作包 | 当前落地情况与缺口 |
|---|---|---|
| 1～3 | 基线、完整清单、公共接口 | 已有固定基线、源码清单与公共接口；早期记录主要针对 H200，后续类别能力不能只看早期能力拒绝表 |
| 4 | Distance | min/max、双界/等长、容差、弹簧阻尼、帧/响应/反馈/生命周期/描述图，以及 RB/MB 的 Bullet 适配；RB 三阶段与共同反馈/归档已补齐；同输入SDK算子通过，独立rollout的offset/damping两例严格对照失败 |
| 5 | Fixed | 六个锁定自由度、四元数角误差、偏心锚点、公共属性和 RB/MB Bullet 适配；RB三阶段、反馈/响应与共同归档已补齐；见本轮SDK算子与rollout证据 |
| 6 | Revolute | 五个基础行、硬/软限位、回弹、速度驱动、freespin、扩展角、公共属性及 RB/MB Bullet 适配；RB TGS三阶段、drive OUTPUT_FORCE、持续角归档已补齐；可选SDK桥接和新oracle独立对照 |
| 7 | Prismatic | RB对象/状态、五个基础行、硬/软限位、等界锁定、TGS专属准备与描述codec/共用归档已完成本轮实现；MB TGS不在本轮，完整长期数值等价未由有限案例证明 |
| 8 | Spherical | 普通 RB 三阶段完成。含球锚点、swing/twist、椭圆锥硬/软限位、回弹及共用归档。SDK 算子与独立轨迹各 11/11 |
| 9 | D6 | 普通 RB 六轴、限位、三种角驱动、归档，独立 SDK 轨迹 21/21 |
| 10 | Gear | 普通 RB Revolute/D6 引用、比例、相位、归档，独立 SDK 轨迹 4/4，同输入四元数四例超阈值 |
| 11 | Rack and Pinion | 普通 RB Revolute/Prismatic/D6 引用、方向、齿数换算、相位归档，独立 SDK 轨迹 11/11，v2/v3 归档与引用断开已复核 |
| 12～13 | Articulation FIX、PRISMATIC | 构建、公共状态、整树响应、独立 CPU TGS 和同世界混合已验收。支持 FIX 与 FREE PRISMATIC，内部限位待对应阶段 |
| 14～16 | Articulation REVOLUTE、REVOLUTE_UNWRAPPED、SPHERICAL | 树构建、状态归档、整树响应、独立 CPU TGS 和 Bullet 混合已验收。支持单活动角轴转动及一至三活动角轴球形，活动轴求解覆盖 `FREE` |
| 17～19 | Mimic、Fixed tendon、Spatial tendon | 有清单和合同，尚未完成对应物理实现；涉及关节树耦合响应与成员状态 |
| 20 | 外部关节闭环 | 现有类别已覆盖部分同树/跨树外部连接；全类别闭环、完整 PhysX 后端和组合验收未完成 |
| 21 | 接触法向/回弹/预测接触 | 当前使用 Bullet；PhysX 接触构建合同、后端准备和 TGS 接触求解未完成 |
| 22 | PATCH 摩擦 | 当前使用 Bullet 摩擦；PhysX 静/动摩擦、strong friction、持久 patch、扭转与材料组合尚未迁移 |
| 23 | Compliant 接触 | 尚未完成 PhysX force/acceleration 两种柔顺接触与组合 |
| 24 | 运动限制与对象状态 | 部分借助 Bullet 现有行为；不代表 PhysX 六轴锁、cap、运动学、睡眠、唤醒等合同全部对齐 |
| 25 | 自定义约束 | 有描述、行适配和 operator 协议等公共基础；公开自定义路径与所有行/后端语义未全部完成 |
| 26 | Pulley | 尚未完成源 snippet 的具体类别迁移 |
| 27～29 | suspension hardstop、纵/横向 sticky tire | 尚未完成对应车辆约束迁移 |
| 30～34 | PBD 颗粒接触、流体、布料、充气体积、粒子刚体 | 尚未迁入物理算子；只有公共描述/协议不等于实现，需同时核对源版 CPU/GPU 支持边界 |
| 35～38 | FEM surface 膜内/弯曲、volume 共旋/NeoHookean | 尚未迁入单元、材料、接触和耦合算子；不能简单作为当前 CPU 1D TGS 的几个新增关节 |
| 39～42 | Surface/Volume/Deformable 及旧附件 | 尚未逐组合实现；清单有 11 组可创建、6 组原生应拒绝及 4 项旧接口，不能把拒绝项实现成默认接受 |
| 43 | 全量集成验收 | 未完成；需要逐 ID、对象组合、后端、保存恢复、旧 Bullet 回归和长期稳定性闭环 |

## 6. 代码地图：从哪一层开始看

下表以 `.h` 为接口入口；有对应 `.cpp` 的文件要一起阅读。`.h` 里出现能力声明不代表所有执行路径都已实现。

| 层次 | 主要文件 | 负责什么 |
|---|---|---|
| 公共描述/状态/帧/数学/图 | [btConstraintExtension.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btConstraintExtension.h)、[btConstraintExtension.cpp](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btConstraintExtension.cpp) | 稳定引用、参数与帧、能力/错误状态、快照、角跟踪和描述图等公共支撑；各类别也在这里扩展共享规则 |
| 普通 RB 通用行适配 | [btRowDescriptorConstraint.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btRowDescriptorConstraint.h) | 公共行到 Bullet 刚体约束接口的适配；有自己的能力边界 |
| MB 通用行适配 | [btMultiBodyRowDescriptorConstraint.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Featherstone/btMultiBodyRowDescriptorConstraint.h) | 广义 Jacobian/响应适配；同样不能代替所有专属类别实现 |
| PhysX Articulation 关节树与公共状态 | [btPhysXArticulation.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Featherstone/btPhysXArticulation.h)及对应 cpp | 五种树关节拓扑、活动 DOF、COM 运动列、link 状态与步间归档 |
| PhysX Articulation 响应与 TGS | [btPhysXArticulationTgs.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Featherstone/btPhysXArticulationTgs.h)及对应 cpp | 整树因子、冲量传递、TGS 位置／速度阶段、浮动基座动量与状态回写 |
| PhysX Articulation 同世界混合 | [btPhysXArticulationDynamicsWorld.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h)及对应 cpp | Bullet 约束端点和 link 碰撞器、同一求解批次的 Bullet 与 TGS 速度交换、位姿回写后的碰撞同步 |
| 非刚体公共协议 | [btConstraintElementOperator.h](/home/ai/wangky/physics/bullet_p/src/BulletSoftBody/btConstraintElementOperator.h) | 协议，不是已完成的 PBD/FEM 求解器 |
| Distance RB/MB | [btDistanceConstraint.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btDistanceConstraint.h)、[btMultiBodyDistanceConstraint.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Featherstone/btMultiBodyDistanceConstraint.h) | 类别参数/构建、Bullet 适配、factory 和生命周期；刚体类含 TGS 行入口 |
| Fixed RB/MB | [btPhysXFixedConstraint.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h)、[btPhysXMultiBodyFixedConstraint.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Featherstone/btPhysXMultiBodyFixedConstraint.h) | 三平移+三转动锁定及本类别适配 |
| Revolute RB/MB | [btPhysXRevoluteConstraint.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h)、[btPhysXMultiBodyRevoluteConstraint.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Featherstone/btPhysXMultiBodyRevoluteConstraint.h) | 铰链坐标、限位/驱动、Bullet 求解适配及 RB TGS 行提供 |
| Prismatic RB | [btPhysXPrismaticConstraint.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h)、[对应实现](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.cpp) | 局部 X 平移、锁轴/限位、专属锚点、状态和 TGS 行提供 |
| 共用生命周期/安全步间归档 | [btPhysXOrdinaryJointArchive.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btPhysXOrdinaryJointArchive.h)及cpp | 八类共用factory、稳定引用、参数/帧/状态/选项/backend保存恢复、codec扩展与碰撞ignore所有权 |
| TGS 中性行 | [btPhysXTgsJointRows.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btPhysXTgsJointRows.h) | 类别输出与后端准备之间的合同；包含 Jacobian、误差、目标、界、spring/bounce/drive 标志、逐行锚点和局部质量缩放 |
| TGS 行接口与回写挂钩 | [btTypedConstraint.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btTypedConstraint.h) | `getPhysXTgsJointRows`、扩展行求解反馈及 TGS 完成回调 |
| TGS 后端准备+内核+世界调度 | [btPhysXTgsDynamicsWorld.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h)、[btPhysXTgsDynamicsWorld.cpp](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.cpp) | `prepareRow`、`solveRow`、刚体子步、与 Bullet 的速度交换；目前同一 cpp 承担多层工作 |
| Bullet 原有求解及扩展接点 | [btSequentialImpulseConstraintSolver.cpp](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btSequentialImpulseConstraintSolver.cpp)、[btMultiBodyConstraintSolver.cpp](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/Featherstone/btMultiBodyConstraintSolver.cpp) | Bullet 行执行、广义响应及扩展支撑；新增类别能力也需要检查这些接点 |
| 外部 SDK 对照桥接 | [btPhysXRevoluteNativeBridge.h](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btPhysXRevoluteNativeBridge.h)及对应 cpp | 独立原生 PhysX scene，编译开关控制；不属于无外部库的执行路径 |
| 源码与测试注册 | [BulletDynamics/CMakeLists.txt](/home/ai/wangky/physics/bullet_p/src/BulletDynamics/CMakeLists.txt)、[test/CMakeLists.txt](/home/ai/wangky/physics/bullet_p/test/CMakeLists.txt) | 是否实际编译、链接和进入 CTest；新增文件必须在这里或对应子目录注册 |

公共行有几个容易出错的约定：`btPhysXTgs1DRow` 的 A/B Jacobian **都带符号**，`Jv=JA·vA+JB·vB`；源 PhysX 的 body1 字段在求解时有减号，不能再减一次。力/力矩界变成冲量界只乘一次正确的时间步长；spring 的力式/加速度式也不能共用错误系数。公共行与 TGS 行不是可以无条件 memcpy 的相同结构。

稳定 ID 必须由应用分配，不能保存裸指针。MultiBody 广义顺序为基座角速度、基座线速度、关节 DOF。保存恢复使用公共描述图与对象 resolver；旧 `.bullet` importer 不会自动恢复新增类别 payload。端点销毁前先移除引用它的约束，并恢复碰撞忽略等生命周期状态。

## 7. 当前同世界混合调度的真实流程

### 7.1 普通刚体

API 入口在 `btPhysXTgsDynamicsWorld.h`：`setDefaultConstraintBackend`、`setConstraintBackend`、`getConstraintBackend`、`setTgsIterations`、`getTgsStatus`。先把约束 `addConstraint` 加入 world，再选择其后端，并检查选择返回值和步进状态。不支持的类别不能静默改用 Bullet。

当前 world 继承 `btDiscreteDynamicsWorld`，是 **RB 世界**；不是 `btMultiBodyDynamicsWorld` 的替代品。动态/静态/world、运动学端点的已适配普通关节可用，活动岛与运动学关节链唤醒已补齐；完整 MB、CCD、源版稳定化及接触 TGS 未迁移。世界构造默认 TGS 迭代数是 **4+1**；机械臂推箱子测试显式设置 **8 次位置+4 次速度**，Bullet 主迭代设置 12，不能把测试配置当成统一最优值。

以该测试的一帧 `dt` 为例：

1. 更新碰撞/接触等输入。Bullet 为它负责的关节与接触准备行，并处理相应外力速度输入；被选为 TGS 的关节不再作为 Bullet 关节重复求解。
2. 已选 TGS 的类别调用 `getPhysXTgsJointRows`，随后 `prepareRow` 生成 TGS 专用系数。Bullet 和 TGS 各准备自己的后端数据，使用共同刚体状态。
3. 主循环轮数是 `max(Bullet 主迭代数, TGS 位置次数+速度次数)`。每轮先执行仍在其次数内的 Bullet 一次顺序冲量迭代，发布当前速度，再执行仍在其次数内的 TGS 行迭代并回传速度。
4. 第 1～8 轮：TGS 按位置阶段执行，更新求解所需的误差/锚点等近似量，每轮用 `dt/8` 推进刚体姿态，累计位移与角位移。不是每行返回类别构建器重建整个关节。
5. 第 9～12 轮：TGS 按速度阶段执行，仍与 Bullet 交替共享速度，但不再推进仿真时间。它们消耗计算用时，不增加本帧覆盖的物理时间。
6. 完成累计冲量/反馈回调和世界状态维护，把本帧姿态、速度等交给下一帧。只推进一份世界状态，不是先独立跑一个 Bullet 世界、再独立跑一个 PhysX 世界。

Bullet split impulse 有单独处理，不能把上面 12 轮简写成其全部工作。Bullet 主行按本帧初始几何准备，并未因混合而成为完整的 TGS 子步接触重建。TGS 也不是每轮重新调用全部 solverPrep。本轮已核对四类所需的冻结帧惯量响应、hint预处理、帧内冲量、关节反馈与断裂，并补SDK同输入算子验证；混合接触及一般长期稳定性仍不能据此称为源版完整场景等价。

若两个后端次数不同，循环后段可能只剩一个后端；后求解的一方仍可能改变另一方刚满足的速度。选择次数需固定时间步，分别扫描位置/速度次数，记录残差、限位越界、接触穿透、能量及耗时，做收敛核验。不得宣称 8:4 是原生 PhysX 的固定规定或最优比例。

### 7.2 多刚体

通过 `addArticulation` 把五种已迁入的树关节接入 `btPhysXArticulationDynamicsWorld`，活动轴需为 `FREE`。用 `getArticulationView` 接外部 Bullet MultiBody 约束，用 `setLinkCollisionShape` 开启 Bullet 碰撞。每个世界子步准备整树因子和 Bullet 行，随后逐轮交换广义速度。位置和速度轮后，由同一 TGS 写回树并更新 Bullet 端点与 AABB。混合世界的普通刚体约束走 Bullet。普通刚体 TGS 入口见 7.1。 [混合用法](articulation-hybrid-phase3.md) · [转动及球形状态合同](articulation-rotation-phase4.md)

## 8. PhysX 原始源码从哪里看

根目录为 `/home/ai/wangky/physics/PhysX/physx`。先读公开参数和类别行构建，再沿后端准备/求解阅读，避免把 solverPrep 当成 TGS 内核。

| 入口 | 原始文件 |
|---|---|
| 参数、flags、默认/合法值 | `/home/ai/wangky/physics/PhysX/physx/include/extensions/PxDistanceJoint.h`、`PxFixedJoint.h`、`PxRevoluteJoint.h`、`PxPrismaticJoint.h`、`PxSphericalJoint.h`、`PxGearJoint.h`、`PxRackAndPinionJoint.h`；并核对对应 Ext cpp setter |
| 各类别构建 | `/home/ai/wangky/physics/PhysX/physx/source/physxextensions/src/ExtDistanceJoint.cpp`、`ExtFixedJoint.cpp`、`ExtRevoluteJoint.cpp`、`ExtPrismaticJoint.cpp`、`ExtSphericalJoint.cpp`、`ExtGearJoint.cpp`、`ExtRackAndPinionJoint.cpp` |
| 共享几何与行构建 | `/home/ai/wangky/physics/PhysX/physx/source/physxextensions/src/ExtConstraintHelper.h` 及该目录的限位辅助代码 |
| TGS 准备与 1D 求解 | `/home/ai/wangky/physics/PhysX/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp` 中的 `setupSolverConstraintStep`、`solve1DStep`、`solveExt1DStep` 等 |
| TGS 场景/岛调度 | `/home/ai/wangky/physics/PhysX/physx/source/lowleveldynamics/src/DyTGSDynamics.cpp` |
| PGS 准备与求解对照 | `/home/ai/wangky/physics/PhysX/physx/source/lowleveldynamics/src/DyConstraintSetup.cpp`、`DySolverConstraints.cpp`、`DySolverControl.cpp` |

完整源版语义不意味着不加分析地复制整套 SDK；要移植必要状态、算子和时序，并保留源版权/许可和来源说明。不要把默认桥接开关打开后调用原 SDK 当成完成独立迁移。

## 9. 测试入口与复现

### 9.1 约束和混合世界测试

| 测试源文件 | 主要覆盖 |
|---|---|
| [公共接口测试](/home/ai/wangky/physics/bullet_p/test/ConstraintInterface/test_constraint_interface.cpp) | 数学、帧快照、描述图、RB/MB 行、明确拒绝和 element 协议 |
| [Distance 测试](/home/ai/wangky/physics/bullet_p/test/DistanceConstraint/test_distance_constraint.cpp) | 距离模式、spring、偏心锚点、缩放/反馈/断裂、MB 同树/跨树/混合端、factory/保存恢复 |
| [Fixed 测试](/home/ai/wangky/physics/bullet_p/test/PhysXFixedConstraint/test_physx_fixed_constraint.cpp) | 六行与角误差、刚体/MB、公共属性、反馈/断裂与生命周期 |
| [Revolute 测试](/home/ai/wangky/physics/bullet_p/test/PhysXRevoluteConstraint/test_physx_revolute_constraint.cpp) | 基础行、限位/软限位/回弹、驱动、freespin、扩展角、单位及 MB/factory |
| [TGS 世界测试](/home/ai/wangky/physics/bullet_p/test/PhysXRevoluteConstraint/test_physx_tgs_world.cpp) | 多类别行、铰链模式、源版参考小场景、不支持路径和可选后端 |
| [混合机械臂推箱子](/home/ai/wangky/physics/bullet_p/test/PhysXRevoluteConstraint/test_hybrid_arm_push.cpp) | 简化 RB 机械臂/工具、相机 Fixed、箱子/地面；混合与全 Bullet 两组，无 D6/安全绳；与 Kinova 6BTest 是不同场景 |
| [Prismatic 测试](/home/ai/wangky/physics/bullet_p/test/PhysXPrismaticConstraint/test_physx_prismatic_constraint.cpp) | 基础/硬软限位/等界行、world、逐行锚点、metadata、滑车+双摆的短时耦合 |
| [可选原生桥接测试](/home/ai/wangky/physics/bullet_p/test/PhysXRevoluteConstraint/test_physx_revolute_native_bridge.cpp) | 依赖 SDK 的单类原生 PGS/TGS 对照，不是 Kinova 原生 PhysX 完整场景 |
| [Articulation 状态专项](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/CMakeLists.txt) | `PhysXArticulationState_` 与可选 `PhysXArticulationStateNative_`。核对树拓扑、状态、保存恢复及源版初始运动学 |
| [Articulation TGS 专项](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/test_physx_articulation_tgs.cpp) | `PhysXArticulationTgs_` 与可选 `PhysXArticulationTgsNative_`。核对响应、相位、动量、续步和独立源版轨迹 |
| [Articulation 混合专项](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/test_physx_articulation_hybrid.cpp) | `PhysXArticulationHybrid_`。核对 Bullet 外部约束、接触法向与摩擦、锁轴、同树及跨树、子步速度交换和恢复 |
| [Articulation 转动与球形专项](/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/test_physx_articulation_rotation.cpp) | `PhysXArticulationRotation_` 与可选 `PhysXArticulationRotationNative_`。核对角度回绕、多轴惯量、归档恢复、混合关节与接触及原生轨迹 |

建议从独立构建目录运行，下面是针对当前路径的命令模板。先保留已有结果；若测试会写结果，应查看其输出位置后再执行。

```bash
PROJECT=/home/ai/wangky/physics/bullet_p
CMAKE_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/cmake
CTEST_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
BUILD_DIR="$PROJECT/build/handoff-core-double"

"$CMAKE_BIN" -S "$PROJECT" -B "$BUILD_DIR" \
  -DCMAKE_BUILD_TYPE=Release -DUSE_DOUBLE_PRECISION=ON \
  -DBUILD_UNIT_TESTS=ON -DBUILD_BULLET3=OFF -DBUILD_EXTRAS=OFF \
  -DBUILD_PYBULLET=OFF -DBUILD_BULLET2_DEMOS=OFF -DBUILD_OPENGL3_DEMOS=OFF \
  -DBUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE=OFF

"$CMAKE_BIN" --build "$BUILD_DIR" --target \
  Test_ConstraintInterface Test_DistanceConstraint Test_PhysXFixedConstraint \
  Test_PhysXRevoluteConstraint Test_PhysXTgsWorld Test_HybridArmPush \
  Test_PhysXPrismaticConstraint Test_OrdinaryJointTgs -j8

"$CTEST_BIN" --test-dir "$BUILD_DIR" --output-on-failure \
  -R '^(OrdinaryJointTgs_|ConstraintInterface_|DistanceConstraint_|PhysXFixedConstraint_|PhysXRevoluteConstraint_|PhysXTgsWorld_|HybridArmPush_|PhysXPrismaticConstraint_)'
```

若确需原 SDK 对照，应使用另一构建目录，开启 `BUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE=ON` 并设置 `PHYSX_SOURCE_ROOT=/home/ai/wangky/physics/PhysX`，且先核对该 SDK 的静态库已构建。独立迁移交付必须能在此开关 OFF 时构建运行。

本轮新增复现入口 `bash test/PhysXPrismaticConstraint/run_ordinary_validation.sh BUILD_DIR NEW_RESULT_DIR ON`，默认SDK关闭；设置 `PHYSX_SOURCE_ROOT` 时分开运行SDK算子与严格rollout，严格失败会保留并返回非零。完整配置/结果见普通关节说明及独立结果目录。

已有类别 `validation.md`、`validation/tgs-joint-prototype.md`、`validation/hybrid-arm-push.md` 记录各阶段结果；77/77、80/80 等是当时的测试集，不能作为本次新运行或当前全部测试通过的证明。`test/6BTest/build_bullet` 的单元测试开关是 OFF，不能在那里运行空 CTest 后宣称约束回归通过。后续改核心代码需针对相关类别、公共接口、组合和原有 Bullet 路径验证；有必要时再做 float/double 与 sanitizer。

### 9.2 旧场景的位置和用途

- `test/NativeCartDoublePendulum`、`test/PhysXTgsCartDoublePendulum`：移动车+双摆，分别为原生 Bullet 和已迁移 TGS 路径。实际输入/实验条件未完全恢复，不能拿其真实数据误差直接给求解器排名；也不是 Articulation 完整迁移的验收。
- `test/3BTest`：TriFinger 真实数据测试，C++ 实现，有开放式/闭环及摩擦敏感性历史结果；真实摩擦/初态等条件仍有不确定性。它不是当前 Kinova 结果目录，也不是五组都已完成。
- `docs/physx-integration/validation/hybrid_arm_push.csv`、`bullet_arm_push.csv`：简化 RB 混合场景的历史 CSV；角度符号依两种关节坐标定义，不能单看正负判定物理运动相反。

## 10. 已有 Kinova 场景：6BTest 的真实数据、代码与结果（本轮未推进）

### 10.1 场景和来源

上游项目：[Quantifying the Reality Gap in Robotic Manipulation Tasks](https://github.com/erwincoumans/quantifying-the-reality-gap-in-robotic-manipulation-tasks)。`test/6BTest/upstream` 固定于 `2b21d34a506199eefb72c640ff1571dbb433ffea`。这里只取其模型、脚本、数据和许可证，没有引入第二套 Bullet 引擎源码。

主场景 Experiment 3：固定基座 Kinova Mico2/KG3 机械臂分阶段运动推立方体。当前 URDF 实际加载 14 个 joint 条目，包含 **6 个机械臂+3 个夹指的转动 DOF、5 个固定连接**；根基座固定。四个机械臂 continuous 关节不能当成有界转角。C++ 使用本项目已有的 `b3RobotSimulatorClientAPI_NoGUI`/Direct URDF 接口，底层是原生 Bullet MultiBody 世界。没有调用 Python PyBullet 做仿真；Python 仅做数据读取、协议估计、核验和画图。

| 内容 | 文件／设置 |
|---|---|
| 场景 C++ | [test_kinova.cpp](/home/ai/wangky/physics/bullet_p/test/6BTest/test_kinova.cpp) |
| 真实数据 | `/home/ai/wangky/physics/bullet_p/test/6BTest/upstream/Data/MotionCapture/Experiment3/CubeExp0001_6D.tsv` ～ `CubeExp0020_6D.tsv`；额外 0031～0033 不在当前 20 次主评测中 |
| 存档 Bullet 数据 | `/home/ai/wangky/physics/bullet_p/test/6BTest/upstream/Data/Simulation/Experiment3/CubeExp_PyBullet_0.csv` ～ `_19.csv`；现有 20 份数值相同，不能当成 20 次独立随机仿真 |
| 原存档格式 | 14 个状态值，空格分隔、无表头/时间列；按公开程序推定 `time=k×0.05 s` 的步进前采样 |
| 仿真设置 | `dt=0.01 s`，控制/记录间隔 `0.05 s`，20 s/2000 步，400 个样本，`0～19.95 s`；20 s 最终积分状态另存 |
| 单位与姿态 | 仿真位置 m、时间 s、关节角 rad；四元数 x,y,z,w。实测位置 mm 转 m；动捕矩阵约定见 provenance/审计 |
| 实际模型/参数审计 | 各结果内 `topology.txt`、`dynamics.csv`、`engine_parameters.json`、`run_config.json` |

先读 `correspondence.md`：存档先于后续公开脚本/模型改动，源程序的日志还有注释关闭问题，不能证明某个当前公开脚本唯一生成了该存档。当前 C++ `Cube_velocity` 与存档的腕部位置差约 **0.955 mm RMSE**、方块约 **0.069 mm RMSE**；这是存档复现核验，不是与实物的误差。

### 10.2 当前初态和控制协议

`Cube_velocity` 保留原公开代码条件，`Cube_legacy` 为历史公开代码对照。新协议输出在 `Cube_aligned_initial_only` 和 `Cube_aligned`，没有用新结果覆盖旧配置。

新协议详见 [ALIGNMENT.md](/home/ai/wangky/physics/bullet_p/test/6BTest/ALIGNMENT.md)，核心文件为 [prepare_alignment.py](/home/ai/wangky/physics/bullet_p/test/6BTest/prepare_alignment.py)、[aligned_initialization.h](/home/ai/wangky/physics/bullet_p/test/6BTest/aligned_initialization.h)、[evaluate_alignment.py](/home/ai/wangky/physics/bullet_p/test/6BTest/evaluate_alignment.py) 和 `alignment_protocol/`。

- 观测腕部是 API link 6 对应的物理 `m1n6s300_link_5`，不是简单的“第六关节后的末端”。原输出 COM 与实测跟踪点不同，新协议对每一帧应用固定 COM→tracker 刚体变换，同时保留原始 COM 输出。
- 每次重复的跟踪外参使用其他 19 次重复前 0.25 s 和名义零关节先验估计；动捕已在基座坐标下，公共世界变换为单位阵。它不是独立测得的硬件标定。
- 本次第一帧腕部全姿态通过 URDF 逆解估计前五关节，真实第六关节在该观测点不可观测，保留名义零。C++ 实际设置 joint state 后回读核验，并独立核对 FK；不是改 CSV 第一行，也不是直接设腕部坐标。
- 当前 C++ API 的 `resetJointState` 包装器存在返回 false 但命令已执行的情况；测试以实际状态回读和 FK 检查判断成功。接手时不要仅根据该返回值跳过初始化或取消核验，也不要为此擅自改变所有接口的行为。
- 真实数据未给出实际关节初态/速度、安装标定、命令日志等全部信息。新协议初速度假定零；初始腕部最大位置残差约 0.08167 mm、最大姿态残差约 4.8925°，没有隐藏姿态未匹配的问题。
- 方块从每次实测第一帧的完整位置与姿态创建，假定初速零。观测初态可能带约毫米级底面穿透，保留并审计，不暗中抬升物体。
- 最多前三秒的持续运动检测给出控制起点估计，范围 1.25～2.58 s；不是实测命令时间戳。原三个目标阶段整体后移，间隔仍为 8 s、6 s。后续不回放实测位姿，不逐帧重置机器人。
- 记录中 `strict_physical_alignment_verified=false` 是重要限制。腕部改善主要来自时序估计，不能解释成换求解器的收益。

### 10.3 现在该看哪些结果

下表均为对 20 次实测分别计算 RMSE 后再取均值，单位 cm，全程 `0～19.95 s`。最后一列是报告中最后采样时刻的方块误差，不能与 20 s `final_state.csv` 混用。

| 原生 Bullet 配置 | 腕部位置 RMSE | 方块位置 RMSE | 最后采样方块位置误差 |
|---|---:|---:|---:|
| 旧 `Cube_velocity` 原始 COM 口径 | 14.3709 | 4.1726 | 9.7484 |
| 旧物理条件，改为公共跟踪点 | 14.3517 | 4.1726 | 9.7484 |
| `Cube_aligned_initial_only` | 14.7987 | 4.0417 | 9.4772 |
| **`Cube_aligned`：初态+起点估计** | **3.8471** | **4.0409** | **9.4768** |
| 原存档，改为公共跟踪点 | 14.3036 | 4.1674 | 9.7365 |

未使用于本次初态/起点估计的后续区间 `3～19.95 s`，`Cube_aligned` 腕部/方块位置 RMSE 为 **4.1538/4.3819 cm**。原存档和 C++ 都没有很好复现实物方块的约 9.7 cm 位移；当前仍不能仅凭此数据将所有误差归因于求解器。

| 想看什么 | 正式文件 |
|---|---|
| 最新结果解释 | [Cube_aligned/report.md](/home/ai/wangky/physics/bullet_p/test/6BTest/results/Cube_aligned/report.md) |
| 完整逐重复/汇总指标 | [Cube_aligned/summary.json](/home/ai/wangky/physics/bullet_p/test/6BTest/results/Cube_aligned/summary.json)、同目录 `comparison.csv` |
| 一个重复的仿真/实测逐帧比较 | [repeat_01/aligned_reference.csv](/home/ai/wangky/physics/bullet_p/test/6BTest/results/Cube_aligned/repeat_01/aligned_reference.csv)；字段 `native_*`、`real_*` |
| 全部重复逐帧比较 | [Cube_aligned/aligned_reference.csv](/home/ai/wangky/physics/bullet_p/test/6BTest/results/Cube_aligned/aligned_reference.csv)；先按 `real_repeat` 筛选，再看 time，避免把不同重复串成一条轨迹 |
| 旧公开代码／存档／实测三方比较 | [Cube_velocity/aligned_reference.csv](/home/ai/wangky/physics/bullet_p/test/6BTest/results/Cube_velocity/aligned_reference.csv)；字段 `native_*`、`archived_*`、`real_*`；不能要求其初态与新协议相同 |
| 初始化是否真的设置 | 各 `repeat_XX/initialization_readback.csv`、`initialization_audit.json`、`joints.csv`、`control_events.csv` |
| 状态与测量点 | 各 `repeat_XX/trajectory.csv` 为跟踪点，`trajectory_com.csv` 为原始 COM，`final_state.csv` 为完整积分最终状态 |
| 来源和已有检查 | [validation_checks.json](/home/ai/wangky/physics/bullet_p/test/6BTest/results/Cube_aligned/validation_checks.json)、`original_baseline_unchanged.txt`、`determinism_check.txt`；`results/provenance.json` 和 `results/Cube_aligned/provenance.json` |

已有检查记录包括 40 次初始化回读、URDF/Bullet FK 一致、旧主轨迹未变和重复运行哈希核验。这些证明实现和运行过程的性质，不能证明估计条件就是真实硬件条件。

### 10.4 如何重跑

```bash
cd /home/ai/wangky/physics/bullet_p/test/6BTest
./build.sh
./run_aligned.sh
```

`build.sh` 只从当前 bullet_p 源码构建双精度 BulletRobotics，使用本目录已有分析 `.venv`。`run_aligned.sh` 会重新生成估计协议，再运行两种模式各 20 次并更新分析，**会覆盖同名结果**。`./run_all.sh` 则重跑旧三个场景/两种配置，不是迁移 TGS 实验。实验性 `pd` 计算量更大，不属于默认正式组。

仅重跑一个已冻结的协议：

```bash
cd /home/ai/wangky/physics/bullet_p/test/6BTest
./test_kinova "$PWD" Cube aligned 1
# 已有其余 19 次结果时，重新汇总：
.venv/bin/python evaluate_alignment.py
```

做新后端对比前应保存/冻结 `alignment_protocol`、模型、参数、控制输入、评估脚本及原结果，并使用新的独立结果目录。不能为每个后端分别重新拟合初态、时延、摩擦或质量，然后把误差变化归为求解器收益。

## 11. 五组实验：尚需完成的能力

五组必须采用同一个已冻结的 Kinova 场景与输入协议。多刚体混合入口已覆盖自由转动轴及其他已迁入的树关节。Kinova 仍需要转动限位、驱动和摩擦，以及相应组别所需的 PhysX 接触与场景基准。

| 组别 | 目标 | 当前状态 |
|---|---|---|
| 1 | 全部原生 Bullet | 已有 C++ 场景与正式结果；估计协议的物理不确定性需保留 |
| 2 | 全部原生 PhysX | 尚无对应完整 Kinova 场景/结果；单 Revolute SDK 测试不能代替 |
| 3 | bullet_p 内完整迁移 PhysX 构建→准备→TGS | 尚未具备所需 Articulation 与接触摩擦全链路 |
| 4 | 机器人关节/限位/驱动用 Bullet，接触摩擦用迁移 PhysX | 尚未完成；需先明确整个接触块还是仅切摩擦，再建立共享状态/冲量交换 |
| 5 | 机器人关节/限位/驱动用迁移 PhysX，接触摩擦用 Bullet | 五种树关节的自由运动已验证同世界接入。Kinova 所需的树内限位、驱动与摩擦仍待迁移 |

后续完整工作包：

1. **机器人树和动力学响应。** 固定基座、内部 FIX、有界 REVOLUTE、连续 REVOLUTE_UNWRAPPED，六臂轴及三夹指的状态、限位、驱动/力矩界、阻尼/摩擦和惯量；以及 PhysX 关节树广义响应、同树交叉项、RB/树接触反作用、必要因子/缓存更新和姿态推进。不能用几个外部 MB 铰链类替代此工作包。如果保留 Bullet ABA，需要如实标注混用的动力学层。
2. **PhysX 接触法向。** 几何/接触输入合同、间隙/rest/contact offset、预测/回弹、目标/冲量 cap、局部质量缩放，以及 RB/Articulation link 的准备、内核、回写和生命周期。可先共享 Bullet 碰撞输入，但必须标清与原生 PhysX narrowphase/PCM 的边界。
3. **PhysX PATCH 摩擦。** 静/动摩擦、摩擦锚点与持久 patch、strong friction、法向冲量耦合、扭转/相关模式、材料组合及缓存。相同对象摩擦数值不代表相同接触对有效摩擦：Bullet 常用乘积组合，PhysX 的默认组合方式不同，应冻结明确的对级合同。
4. **MultiBody 混合调度与路由。** 每类/每实例/每接触对可选择后端，统一 q/v、位姿和子步状态；每个约束/电机/接触只有一个实际执行者；外力、重力与姿态积分不能重复。关节树响应因子、warm start、断裂/反馈、碰撞生命周期和禁用路径也要明确归属。
5. **只混摩擦的定义。** 若用户确实只切切向摩擦而保留另一后端法向，要设计共同接触/patch 标识、每轮法向冲量交换、μN 界更新、缓存与积分所有权。不能未经说明把“切摩擦”改成整个接触块切换，也不能两个独立 world 各 step 一次。
6. **原生 PhysX 参照和统一评估。** 建对应原生 PhysX CPU 场景，核对模型质量/COM/惯量、碰撞几何与 margin、轴向、motor 控制意义及采样；与完整迁移的准备/迭代状态做小案例对照，再冻结五组输入跑主场景。用同样字段、时刻、点位、单位输出，并同时报告相对实测与原 SDK 的误差、物理残差和运行耗时。

当前场景不要求为了凑列表而先迁入 D6、Gear、Rack、PBD/FEM；新增任务以实际场景覆盖和用户优先级为准。若声称完整 PhysX TGS，需要按源版能力清单验收，不能仅凭本场景运行成功得出结论。

## 12. 后续迁移一个类别的完成标准

1. 先对照 inventory 和固定 PhysX 源码列出全部公开参数、默认/合法值、启用组合、内部持久状态和原生拒绝条件。区分独立类别、配置子规则、底层行、关节树内部连接和组合场景。
2. 分开实现/核验构建、后端准备、求解回写三阶段。专属转换放在明确位置，共有的响应/时间步/质量处理复用通用后端，不能写死某个约束必须走哪个后端。
3. 对照 actor/COM/world、A/B 顺序和有符号坐标；角速度/驱动速度不能误用加速度，力式/加速度式弹簧及 force/impulse 界不能混用。
4. RB/world、RB/RB、静态/运动学、MB-base/link、RB-MB、同树/跨树分别记录支持与拒绝；至少完成用户指定的全部组合。若 MB 或某种引用未实现，明确保留为缺口，不能将整类标成完整。
5. 测试包含源公式/边界、真正正向动力学、运行时更新、生命周期、反馈/断裂、保存恢复和跨类别耦合。具有角度或引用状态的类别检查重复 prepare、长时间跨周和对象删除；不要在同一物理步的多轮迭代中重复累计“新一帧”状态。
6. 无外部 PhysX 库构建通过；原生 Bullet 路径、公共接口及相关组合回归通过。原 SDK 可以作为独立对照，不得变成迁移路径的隐藏运行依赖。
7. 更新类文档、实际测试证据、本接手文档和受影响的逐 ID 状态；报告代码位置、接口、三阶段各自完成内容、仍用 Bullet 的部分、已运行命令与结果，以及尚存差异。

Prismatic 后续要延续现有实现，不要从零重写：局部 X 自由、Y/Z+三转动共五个基础行；硬非等限位加两行，软限位依源版违反条件激活，等界分支锁帧间零位而不是自动定位到非零 lower；锁定行和限位行锚点不同，逐行锚点已有数据字段。描述codec/共用归档现已补齐；本轮只验普通RB。后续普通类别完成前，不自动扩到MB/Articulation。TGS迭代anchor必须按源solverPrep输出取值，不能由原始行不同力臂推断。

D6、Gear 和 Rack 普通刚体已接入。Articulation 坐标响应待后续迁移。Gear/Rack 需要引用其他关节的坐标，必须区分“读取引用关节的坐标”与“由这些关节子对象拼装父约束”。要核对源版允许的 Revolute/Prismatic/D6/Articulation 引用种类、方向与连续状态；如果只先抽取 D6 坐标读取支撑，不能宣称 D6 整类已完成。

## 13. 可直接交给后续开发者的提示词

### 13.1 通用接手与实施

把末尾任务替换成具体范围即可，要求开发者先看文档再核对实际源码，不能只靠此前聊天摘要判断完成度。

```text
你接手的是 4090 上 /home/ai/wangky/physics/bullet_p 的 Bullet/PhysX 融合项目。
PhysX 参照源码在 /home/ai/wangky/physics/PhysX，当前固定提交为
7845321d31fa3619917ebe127ab5e08e73de0bdb。

先阅读 /home/ai/wangky/physics/bullet_p/docs/physx-integration/HANDOFF.md，
按其中第4节阅读清单、参数/对象合同和公共接口，再阅读本任务涉及的类、
btPhysXTgsJointRows.h、btPhysXTgsDynamicsWorld.cpp 和对应专项测试。
以实际源码和测试证据核对状态：八类普通RB的三阶段和共用支撑已补入，
见ordinary-joints-tgs.md与独立结果；Distance两例严格长期对照仍有差异。
接触仍走 Bullet，完整 PhysX Articulation/摩擦和 Kinova 五组实验尚未完成。
外部 SDK Revolute 桥接不等于独立迁移，也不等于同世界混合求解。

本次任务：[填写要迁移的类别/要完成的能力与对象组合]。
先给出简短的现状、缺口和实施顺序，然后继续实施，不要只交方案。
统一按“约束构建（包括行生成）→约束准备（PGS/TGS后端准备）→约束求解”
划分工作；保留 PhysX 参数/状态语义，补齐所需支撑，不能因为 Bullet 缺少就省略。
沿用 Bullet 风格，不覆盖原有类型或写死类别的求解后端。
无外部 PhysX 库的目标路径必须能独立构建，不另下 Bullet，不用 Python PyBullet 仿真。
保留原测试/实测/存档和已冻结协议，新结果写独立目录。

完成后报告：改动文件及所属层、三阶段分别完成什么、使用方式、运行的测试及结果位置、
仍由 Bullet 执行的部分、与源版差异和未完成项；更新 HANDOFF.md 和相应类别/测试说明。
```

### 13.2 继续一个具体关节类别

在通用提示词末尾附加以下内容，选择其中一个任务，按用户本轮明确范围选择，不把未来类别默认为已完成：

```text
本次类别选：[普通刚体对照复查 / 多刚体关节树]。
先读 /home/ai/wangky/physics/bullet_p/docs/physx-integration/prismatic-tgs.md、
/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.cpp、
/home/ai/wangky/physics/bullet_p/src/BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.cpp，
并对照 /home/ai/wangky/physics/PhysX/physx/source/physxextensions/src/ 中
该类别的 Ext*Joint.cpp、公开头和 ExtConstraintHelper.h。

要求构建→准备→迁移TGS求解三阶段打通，复用现有多类别行接口与可选后端。
Prismatic沿用已有专属锚点和硬/软/等界分支，补齐尚缺能力。
Gear/Rack若涉及关节引用，完整核对源版允许类型、方向、比例、连续角/相位状态，
不能只做无位置误差的速度耦合，也不能静默拒绝原生有效引用后宣称全类完成。
新增专项 C++ 测试和与现有约束的同世界耦合测试，并明确 RB/MB 支持矩阵与源版差异。
```

### 13.3 继续 Kinova 的五组对比

```text
继续 /home/ai/wangky/physics/bullet_p/test/6BTest 的 Kinova 推立方体五组实验。
先读 HANDOFF.md 第10～11节，然后阅读 test/6BTest/README.md、correspondence.md、
ALIGNMENT.md、test_kinova.cpp、aligned_initialization.h、prepare_alignment.py、
evaluate_alignment.py，以及 results/Cube_aligned/report.md/validation_checks.json。
上述相对文件全部位于 /home/ai/wangky/physics/bullet_p 下。

先冻结同一套模型、alignment_protocol、控制、dt、测量点和评估设置，保留现有原生
Bullet及存档结果；不要按不同后端各自拟合参数降低测试误差。
核对当前 MultiBody 原生场景与 RB-only TGS 的差距，依次补关节树/TGS响应、
接触法向、PATCH摩擦及共享状态调度；建立独立的原生PhysX参照。
明确第4/5组是切整个接触块还是仅切摩擦，若只切摩擦必须有法向冲量交换合同。
不得用两个独立世界各step一帧伪装同世界混合，不得将外部SDK桥接当成完成迁移。

五组分别输出相同字段/时刻的CSV、独立目录与可复现配置，报告对实测和原SDK的误差、
残差和耗时。保留真实初态/硬件标定/命令时刻未完全已知的限制，不能把所有偏差归因于求解器。
若本轮范围仅限其中一个能力包，完成并验收该包，准确列出其余缺口，不声称五组已完成。
```

## 14. 交接维护约定

本文件是统一导航和状态说明，逐项源合同在 inventory，公式与实现以固定源版及当前代码为准，运行结论以带配置/来源的测试证据为准。遇到三者不一致，先定位差异，更新具体证据和相关说明，不仅修改一句“已完成”。

2026-11-18 本轮实际修改四类普通刚体TGS与共用支撑，新增独立测试和结果目录，更新本文、公共合同及逐ID范围overlay。改前文件在 `build/ordinary-tgs-20261118-v1/before`，当前目录无Git，未声称已提交远端。Kinova/旧实验协议及结果未修改。两例严格rollout失败与源版差异必须在后续交接继续保留，不能只用算子通过覆盖。

Spherical 本轮改前文件位于 `build/spherical-tgs-20261118-v1/before`，新增验证结果见 [Spherical 说明](spherical-tgs.md)。
