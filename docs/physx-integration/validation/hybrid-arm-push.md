# 单一 Bullet 世界中按约束选后端：机械臂推箱子

测试源码：`test/PhysXRevoluteConstraint/test_hybrid_arm_push.cpp`。逐帧结果：
`hybrid_arm_push.csv`、`bullet_arm_push.csv`。两份 CSV 各有 360 帧，字段相同。

## 场景与两套路径

两套测试调用同一个 `ArmPushScene` 构造器，共用形状、质量、初始姿态、
重力、碰撞、关节锚点、限位、电机物理目标、时间步及帧数。固定底座通过
Revolute 连接机械臂；工具头作为机械臂复合刚体的末端形状，因此删去 D6
腕部后无需增加替代关节。相机是独立刚体，位于工具头上方，用 Fixed 连接
机械臂。工具头碰撞并推动地面上的箱子。没有 D6，也没有 Distance 安全绳。

| 物理输入 | 两套测试共用的值 |
| --- | --- |
| 模拟时长 | 360 帧 × 1/120 s = 3 s |
| 重力 | (0, -9.81, 0) m/s² |
| 机械臂、相机、箱子质量 | 2、0.15、1 kg |
| 初始机械臂角 | 绕世界 Y 轴 -0.55 rad |
| Revolute 角限位 | [-0.8, 0.8] rad |
| 电机物理目标 | 绕世界 +Y 转动，目标速度 1.2 rad/s，力矩上限 50 N·m |
| Bullet 迭代 | 12 次/帧 |

Bullet 的 `btHingeConstraint` 电机速度约定与本场景匹配的 PhysX 帧
符号相反，因此给 Bullet 接口传 `-1.2`，实际世界转向仍相同。
Bullet 的电机上限单位是冲量，传 `50 × dt`，对应 PhysX 的 50 N·m
力矩上限。这是同一物理参数的接口单位/符号换算。

混合路径：`btPhysXTgsDynamicsWorld`，`btPhysXRevoluteConstraint` 明确选
`BT_CONSTRAINT_BACKEND_PHYSX_TGS`；原生 `btFixedConstraint` 明确选
`BT_CONSTRAINT_BACKEND_BULLET`；箱子与工具、箱子与地面的接触由 Bullet
原生窄相与 Sequential Impulse 处理。纯 Bullet 路径：
`btDiscreteDynamicsWorld`、原生 `btHingeConstraint`、原生
`btFixedConstraint` 和原生 Bullet 接触求解。

## 运行结果

| 指标 | 混合：Revolute TGS + Fixed/接触 Bullet | 全原生 Bullet |
| --- | ---: | ---: |
| 首次工具头–箱子接触帧 | 0 | 0 |
| 工具头–箱子接触帧数 | 25 | 25 |
| 箱子末位置 (x,y,z) m | (2.05836, 0.179996, 0.414619) | (2.04253, 0.180000, 0.421855) |
| 箱子水平位移 m | 0.563192 | 0.545934 |
| 相机 Fixed 最大位置误差 m | 0.003922 | 0.000393 |
| Revolute 最大绝对角 rad | 0.800000 | 0.800000 |
| 混合路径最大 Bullet 接触行数/帧 | 4 | 不适用 |

混合测试每帧检查 Bullet Fixed 准备行不少于 6、TGS Revolute 准备行
不少于 5、两个后端共同参与的迭代不少于 1；至少一帧包含 Bullet 接触行。
两套测试都检查箱子被推动、相机连接误差及角限位。完整项目构建通过，
CTest 80/80 通过。测试程序不链接外部 PhysX 库。

## 调度边界

后端选择按约束实例保存，不按约束类别写死。没有选 TGS 的步长直接调用
Bullet 原生世界步进。混合步中 Bullet SI 构建 Fixed 和接触行、TGS 构建
所选关节行；每轮先解 Bullet 行，随后把当前速度交给 TGS 行，再把 TGS
产生的速度变化回写给 Bullet 的 solver body。位置子步由 TGS 路径推进，
同一刚体状态供两套行共同使用。

这验证了本场景的共享状态与交替迭代，但不是完整 PhysX 原版 TGS
求解器的等价移植。TGS 仍是此前的标量 1D 关节适配实现；接触继续使用
Bullet，且 Bullet 的接触与 Fixed 行每帧只在起始姿态准备一次。
当前混合路径也未验证 MultiBody、运动学刚体、CCD 和大规模岛并行；
这些场景不能从本测试推断为已支持或与 PhysX 等价。

复现：构建启用测试且 `BUILD_PHYSX_NATIVE_REVOLUTE_BRIDGE=OFF` 的 Bullet，
运行 `ctest -R 'HybridArmPush_|PhysXTgsWorld_selectable_backend' --output-on-failure`。
