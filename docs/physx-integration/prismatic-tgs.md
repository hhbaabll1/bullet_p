# PhysX Prismatic → Bullet/TGS 接入范围

2026-11-18 更新：四类共用 TGS 支撑、保存恢复及最新证据见 [普通刚体关节说明](ordinary-joints-tgs.md)。

此实现对照 `PhysX/physx/source/physxextensions/src/ExtPrismaticJoint.cpp`、`ExtConstraintHelper.h` 和 `PxPrismaticJoint.h`。它在 Bullet 世界中创建可选 TGS 路径的刚体滑动关节，不链接外部 PhysX 库。

## 构建与调用

`btPhysXPrismaticConstraint` 接受两个刚体，或一个刚体与世界端点。关节帧的局部 X 轴是唯一可平移轴；用户设置帧、`btPhysXPrismaticParameters` 中的上下限及 `m_limitEnabled`，再用 `world.addConstraint(&joint)` 加入 `btPhysXTgsDynamicsWorld`。`getPosition()` 和 `getVelocity()` 返回 A 关节帧 X 方向的有符号位移与速度。`setActorToCom()` 支持演员帧到质心帧的变换；`setFrames()` 可选择 COM、演员或世界帧。

## Prismatic 特有规则

| 规则 | 本实现 |
| --- | --- |
| 自由滑动 | 锁 Y、Z 平移和 X、Y、Z 转动，共 5 行 |
| 限位开关 | `m_limitEnabled`；关闭时不产生 X 轴限位行 |
| 不等上下界 | 硬限位始终生成上、下两行；软限位仅在越界时生成相应行 |
| 相等上下界 | 锁住 X 轴，共 6 个等式行；与 PhysX 一样，不把相等值作为目标位置 |
| 限位响应 | 支持 restitution、bounceThreshold、stiffness、damping；TGS 行保留 keep bias、spring、restitution 标记 |
| 锚点与轴 | 锁定轴投影修正 A 侧锚点；限位行仍使用 B 关节锚点；行的雅可比采用修正后的力臂 |

`btPhysXTgsDynamicsWorld` 的通用后端逐行计算质量与惯量响应、偏置、冲量界和迭代更新。原始构建行保留类别锁轴与限位力臂；TGS 准备统一采用源 solverPrep 输出的 anchor，不能把原始行的不同力臂原样当成 TGS 迭代锚点。公共接口仍允许未来类别显式给出逐行 anchor。

## 验证

`test/PhysXPrismaticConstraint/test_physx_prismatic_constraint.cpp` 覆盖 5/6/7 行构造、上下限方向与顺序、软限位、相等上下界、演员帧、TGS 行标记、刚体仿真，以及 Prismatic 与两个 PhysX Revolute 组成的移动滑车加双摆短程耦合场景。测试使用零外部 PhysX 链接。

本阶段范围是普通刚体 Prismatic 的对象、行构建和现有 TGS 后端接入。PhysX 内部 articulation 的 PRISMATIC 属另一类关节；MultiBody TGS 端点仍不在本轮普通刚体范围。统一 Prismatic 描述 codec 与共用归档现已实现；SDK 同输入算子对照通过，完整长期数值等价未由有限测试证明。
