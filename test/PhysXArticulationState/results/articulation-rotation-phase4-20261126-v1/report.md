# 多刚体顺序 4 树关节验收

2026-11-26 在 4090 验证 `REVOLUTE`、`REVOLUTE_UNWRAPPED` 和 `SPHERICAL` 的树构建、整树准备、独立 CPU TGS 和 Bullet 同世界混合。原生参考是 PhysX 5.6.1 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。 [环境与源码校验和](environment.txt)

| 配置 | 通过 | 原始结果 |
|---|---:|---|
| 双精度 Release，SDK 关闭，含旧 Bullet 与普通关节回归 | 126/126 | [CTest](double/ctest.log) · [命令](double/commands.log) · [JUnit](double/ctest.xml) |
| 单精度 Release，SDK 关闭，树状态、独立 TGS、混合与转动专项 | 29/29 | [CTest](float/ctest.log) · [命令](float/commands.log) · [JUnit](float/ctest.xml) |
| 双精度 Debug，ASan／UBSan | 55/55 | [CTest](sanitizer/ctest.log) · [命令](sanitizer/commands.log) · [JUnit](sanitizer/ctest.xml) |
| 原生 PhysX 对照，含顺序 1、2 回归及本轮新增七项 | 18/18 | [CTest](native/ctest.log) · [命令](native/commands.log) · [JUnit](native/ctest.xml) |

| 专项 | 验证内容 |
|---|---|
| 类型与状态 | 五类逐一遍历六轴 `LOCKED`／`LIMITED`／`FREE` 的 3,645 种组合。回绕转动和累计角双向跨边界，角值相差 4π 时姿态一致。 |
| 球形位置和惯量 | 七种非空活动角轴组合均核对世界角速度所推进的姿态及解析惯量响应。偏心质心产生线／角耦合，armature 按活动轴加入。 |
| 场景状态与归档 | 含五类、八个 link、九个 DOF 的混合拓扑通过 COM 帧、Bullet Jacobian、`BTPXART1`／`BTPXART2`、部分锁轴续步，以及第二活动角轴外力映射测试。 |
| Bullet 外部约束 | 双轴球形与刚体的偏心点约束，两个树角速度分量收敛到 1 和 1.6 rad/s，与刚体锚点速度一致。 |
| Bullet 接触 | 三种新增关节分别通过偏心球体接触。法向冲量均为 1.75 N·s，冲量同时改变树的角速度和刚体线速度。 |

新增原生对照使用含全部五种树关节、三种球形活动轴数及偏心 COM 的同一模型。固定和浮动基座分别校验初始化与多组状态重设。每组广义冲量通过原生 CRB 质量矩阵与 Dense Jacobian 独立求解，按源版 TGS 规则把 armature 加在关节对角。固定及浮动各 49 组，最大分量差分别为 `4.99835e-7` 和 `5.71825e-7`，阈值为 `2e-5`。

独立轨迹分别运行固定基座、浮动基座、浮动基座每位置轮施力，各 180 步。首步最大位置差 `2.40558e-6`，轨迹最大位置差 `2.34536e-5`，最大 link 角速度差 `8.06729e-5`。首步及轨迹阈值分别为 `2e-5` 和 `3e-4`。固定基座比较相同冻结帧的速度，姿态及广义状态按步后结果比较。

Bullet 同世界组使用 Bullet 的外部约束及接触行，以解析输出作为判据。树内 `LIMITED` 的求解、驱动、摩擦及速度上限随对应阶段迁移。 [实现文件、状态合同、用法与源版差异](/home/ai/wangky/physics/bullet_p/docs/physx-integration/articulation-rotation-phase4.md)
