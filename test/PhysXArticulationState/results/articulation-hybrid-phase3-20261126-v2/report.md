# 多刚体顺序 3 同世界混合验收

2026-11-26 在 4090 的 `bullet_p` 运行。顺序 3 的混合组覆盖固定／浮动基座的 `FIX` 与 `FREE PRISMATIC`，使用解析力学、Bullet manifold 回写与状态归档比对。PhysX 源码版本为 5.6.1 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。 [版本和源码校验和](environment.txt)

| 配置 | 通过 | CTest 与原始命令 |
|---|---:|---|
| 双精度、SDK 关闭，含原 Bullet、普通关节、关节树与混合专项 | 120/120 | [CTest](double/ctest.log) · [命令](double/commands.log) · [JUnit](double/ctest.xml) |
| 单精度、SDK 关闭，树状态、独立 TGS 与混合专项 | 23/23 | [CTest](float/ctest.log) · [命令](float/commands.log) · [JUnit](float/ctest.xml) |
| 双精度 Debug，ASan／UBSan，含公共接口、普通关节 TGS 及树专项 | 49/49 | [CTest](sanitizer/ctest.log) · [命令](sanitizer/commands.log) · [JUnit](sanitizer/ctest.xml) |
| 原生 SDK 对照，树位姿、整树响应及独立 CPU TGS | 11/11 | [CTest](native/ctest.log) · [命令](native/commands.log) · [JUnit](native/ctest.xml) |

| 混合专项 | 已验证结果 |
|---|---|
| 原生点约束、armature 和 warm start | subtree 质量 8 加 armature 2，有效质量 10。首次 A/B 冲量幅值 10，两端速度收敛到 2 m/s。下一步从 Bullet 刚体端加反向外力，两端同到 −2 m/s。 |
| 子步载荷与异步次数 | 四次位置子步、七次 Bullet 扫描时 q 与解析位移一致。两棵树以不同位置轮数推进，先结束位置阶段的树仍收到后续冲量，最终速度同为 0.05 m/s。 |
| 同树约束与自碰撞 | 同树点约束和两 link 自碰撞的法向冲量各为 2.4 N·s。自碰撞中的退化切向行保持零冲量和有限残差。 |
| 锁轴、静态与运动学端点 | 刚体锁轴时关节和接触冲量各为 12 N·s。静态锚点固定树的对应轴，运动学平台使树端跟随到 1.5 m/s。 |
| 浮动树与刚体接触 | 点的法向冲量约 4.28571 N·s、切向冲量约 1.86047 N·s。两端均改变线速度与角速度，总线动量为 (15, 10, 0) kg·m/s。 |
| 原生对象与多树共存 | 两棵迁入树与一个原生 MultiBody 通过约束交换冲量，原生 MultiBody 收敛到 1 m/s。同场原生刚体点约束正常执行。 |
| 状态、过滤和移除 | 三个世界子步的树归档与独立 TGS 逐字节一致。COM 帧、外部设置状态后的 AABB、过滤／无接触响应和移除约束与流形均通过。 |

原生对照组验证独立 TGS 及关节树语义。混合结果使用 Bullet 外部行、碰撞、接触及摩擦规则。顺序 3 补齐同世界冲量通信和统一写回，后续仍需迁移其余树关节、内部限位与驱动以及 PhysX 接触和摩擦。 [使用方式、实现文件及源版差异](/home/ai/wangky/physics/bullet_p/docs/physx-integration/articulation-hybrid-phase3.md)
