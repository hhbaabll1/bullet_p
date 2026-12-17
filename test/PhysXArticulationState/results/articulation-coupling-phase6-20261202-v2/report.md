# Articulation 阶段 6 验证报告

2026-12-02 在 4090 上执行。使用 GCC 13.3.0、CMake/CTest 4.4.4。原版对照使用 PhysX 5.6.1 CPU-only release，源码提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。 [构建环境及源码散列](environment.txt)

## 回归结果

| 配置 | 通过 | 范围 | 产物 |
|---|---:|---|---|
| 双精度 Release | 136/136 | Articulation、Bullet Dynamics、公共接口与普通刚体关节 | [命令](double/commands.log) · [CTest](double/ctest.log) · [JUnit](double/ctest.xml) |
| 单精度 Release | 39/39 | Articulation 树、整树响应、内部行、耦合与混合 | [命令](float/commands.log) · [CTest](float/ctest.log) · [JUnit](float/ctest.xml) |
| 双精度 Debug ASan／UBSan | 65/65 | Articulation、普通关节 TGS 和公共约束接口，启用泄漏检测 | [命令](sanitizer/commands.log) · [CTest](sanitizer/ctest.log) · [JUnit](sanitizer/ctest.xml) |
| 双精度 Bullet 对原版 PhysX | 29/29 | 23 项原版回归及新增 6 项树内耦合轨迹 | [命令](native/commands.log) · [CTest](native/ctest.log) · [JUnit](native/ctest.xml) |

首轮 ASan 发现重复赋值带嵌套节点数组的腱描述会泄漏旧节点分配。v2 将拥有节点数组的腱集合改为使用正常元素赋值和析构的 `std::vector`，重复配置、归档恢复和混合更新均已重测。 [保留的 v1 ASan 日志](../articulation-coupling-phase6-20261202-v1/sanitizer/ctest.log)

## 专项证据

- Mimic 解析用例覆盖正负比例、偏移、同链交叉质量项、硬式和柔顺式，以及速度阶段投影。原版对照另含跨分支和同一球形关节的不同轴。
- 固定腱解析用例覆盖上下界、分支、测量为零但仍施力和测量参与但施力为零。原版对照包含非基座反力根、角轴与线轴混合及深层成员施力。
- 空间腱解析用例覆盖不同叶长与上下界、移动中间点和重合末段。原版浮动树对照同时覆盖构造偏移与 COM 偏移，并在第 25 帧修改中间附着点。
- `BTPXART4` 测试含有和没有内部关节参数的两种树归档。归档恢复后逐字节复写，另对照 30 个续步。无效拓扑、同轴自耦合、非法限位与截断归档受控拒绝。
- 混合用例用原生 Bullet `btMultiBodyPoint2Point` 将刚体连到迁入的树，配置 32 轮 Bullet 与 7 轮计划内 TGS 迭代。相同初态下，刚体末速随依次加入 Mimic、固定腱和空间腱分别为 `1`、`0.974079`、`0.956935`。两条被耦合轴的坐标和速度在专项容差内一致。

### 原版独立轨迹

双方各自推进 100 帧，步长 `1/120 s`。比较 link 位姿、线／角速度和关节坐标／速度，下表给出各测试字段的最大比较误差。原始日志保留逐字段数据。首步阈值为 `2e-5`，整段阈值为 `3e-4`。

| 用例 | 首步最大差 | 100 帧最大差 |
|---|---:|---:|
| 硬式 Mimic | 5.168e-7 | 9.577e-6 |
| 柔顺 Mimic | 6.952e-7 | 9.583e-6 |
| 同关节两轴 Mimic | 6.602e-7 | 4.986e-6 |
| 固定腱 | 5.166e-7 | 7.759e-6 |
| 空间腱与附着点更新 | 7.080e-7 | 1.280e-5 |
| 三类并用、阶段 5 内部行和逐子步外载 | 4.186e-7 | 1.666e-5 |

## 修改文件

| 层次 | 文件 |
|---|---|
| 参数、拓扑和归档 | `btPhysXArticulationCouplings.h`、`btPhysXArticulation.h/.cpp` |
| 后端准备和求解 | `btPhysXArticulationCouplings.cpp`、`btPhysXArticulationInternal.cpp`、`btPhysXArticulationTgs.h/.cpp`、`src/BulletDynamics/CMakeLists.txt` |
| 测试 | `test/PhysXArticulationState/CMakeLists.txt`、`test_physx_articulation_couplings.cpp`、`test_physx_articulation_hybrid.cpp`、`test_physx_articulation_native.cpp` |
| 说明 | `HANDOFF.md`、`articulation-coupling-phase6.md` |

## 复现

工程配置、两种入口及 CTest 命令见 [阶段 6 说明](../../../../docs/physx-integration/articulation-coupling-phase6.md)。上表中的命令日志包括四组实际执行的配置、构建与测试命令。独立和混合路径使用同一耦合求解实现。原版以递归延迟传播计算冲量，当前逐组应用既有整树因子。混合中的外部约束和接触仍由 Bullet 求解。
