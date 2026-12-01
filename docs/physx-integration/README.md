# Bullet / PhysX 融合项目说明入口

**后续开发者先读：[统一接手文档 HANDOFF.md](/home/ai/wangky/physics/bullet_p/docs/physx-integration/HANDOFF.md)。**

核对日期：2026-11-18。当前工作目录为 4090 的 `/home/ai/wangky/physics/bullet_p`，PhysX 参照源码在 `/home/ai/wangky/physics/PhysX`。当前 Bullet 工作目录没有 `.git`；历史 GitHub 分支不能视为已与服务器同步。

当前状态：

- Distance、Fixed、Revolute 已有类别构建与 RB/MB 的 Bullet 求解适配。
- 无外部库的 `btPhysXTgsDynamicsWorld` 已有多类别刚体关节 TGS 原型和逐约束后端选择；Prismatic 已接入 RB 构建与该原型。**这不是完整原生 PhysX TGS，也不覆盖完整 Articulation 和 PhysX 接触摩擦。**
- 可选 Revolute 原生 SDK 桥接是另一条对照路径，依赖外部 PhysX，不能等同于独立迁移或同世界混合。
- 当前真实数据重点场景在 `test/6BTest`，现有 Kinova 正式结果均为 C++ 原生 Bullet；原生 PhysX、完整迁移和两组混合实验尚未在此场景完成。

`HANDOFF.md` 汇总项目目标、术语、实际状态、代码分层、混合调度、复现命令、结果位置、待完成工作和可直接使用的后续开发提示词。类别说明和历史验证继续保留；文档间范围冲突时，按接手文档的日期说明核对实际源码和对应测试证据。

常用材料：

- [完整清单](/home/ai/wangky/physics/bullet_p/docs/physx-integration/inventory/README.md)、[参数合同](/home/ai/wangky/physics/bullet_p/docs/physx-integration/inventory/parameter-contracts.md)、[对象组合](/home/ai/wangky/physics/bullet_p/docs/physx-integration/inventory/object-matrix.md)。
- [公共接口](/home/ai/wangky/physics/bullet_p/docs/physx-integration/public-interfaces.md)、[描述图格式](/home/ai/wangky/physics/bullet_p/docs/physx-integration/description-format.md)。
- [TGS 原型历史说明](/home/ai/wangky/physics/bullet_p/docs/physx-integration/validation/tgs-joint-prototype.md)、[混合机械臂历史说明](/home/ai/wangky/physics/bullet_p/docs/physx-integration/validation/hybrid-arm-push.md)、[Prismatic](/home/ai/wangky/physics/bullet_p/docs/physx-integration/prismatic-tgs.md)。
- [6BTest 入口](/home/ai/wangky/physics/bullet_p/test/6BTest/README.md)、[初态/跟踪点/起点协议](/home/ai/wangky/physics/bullet_p/test/6BTest/ALIGNMENT.md)、[最新原生 Bullet 结果解释](/home/ai/wangky/physics/bullet_p/test/6BTest/results/Cube_aligned/report.md)。

## 历史阶段记录：2026-10-22

以下保留早期“类别适配后由 Bullet 求解”阶段的说明，其中范围不代表后续 TGS 和混合开发的全部现状。

截至2026-10-22，步骤2与步骤3完成；Distance、Fixed、Revolute 三种具体 PhysX 约束分类已经适配。H200 的 Git 开发分支为 `feature/physx-constraint-integration`；4090 的 `/home/ai/wangky/physics/bullet_p` 是当前工作快照，目前不含 `.git`。

- [步骤1基线](baseline/README.md)：固定源码快照；float/double核心库构建及各3个既有测试通过。
- [步骤2完整清单](inventory/README.md)：193条覆盖义务、逐项源码/参数/对象/Bullet落点/测试ID；支持、仅声明及原生拒绝分开登记。
- [步骤3公共接口](public-interfaces.md)：描述、公共参数、坐标/快照、行表示、RB/MB硬行桥接、非刚体operator协议及描述图codec。
- [数据与引用规范](description-format.md)，[验证记录](validation/README.md)。
- [第4步 Distance 距离约束](distance/README.md)：完整分类实现、刚体与 MultiBody 运行适配，以及专项测试。
- [第5步 Fixed 固定约束](fixed/README.md)：六个锁定行、刚体与 MultiBody 运行适配、公共属性、生命周期及专项测试。
- [第6步 Revolute 转动约束](revolute/README.md)：自由铰链、硬/软限位、回弹、速度驱动、freespin、刚体/MultiBody 运行适配及专项测试。

范围保持：扩展 Bullet 分类和必要支撑函数，保留原有具体类型编号及默认物理行为；继续使用 Bullet 动力学和求解流程。Distance、Fixed 与 Revolute 所需的局部响应、MultiBody 同树与混合端点能力已随类别完成。其余分类按清单逐项移植；公共接口的存在不代表其余物理类别已经完成。
