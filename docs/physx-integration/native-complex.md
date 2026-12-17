# 复核顺序 13 · 复杂场景三路一致性验收

2026-12-15，4090 的 `bullet_p`。开工时项目 HEAD 为 `1840a19d01977375c0039163a05f7e90efe2c2f3`，已有工作区改动。基线采用开工时文件。原版取同机相邻仓库 PhysX 5.6.1 的 `7845321d31fa3619917ebe127ab5e08e73de0bdb`，CPU、TGS、单精度。双精度与单精度指项目构建。

**扩展验收已跑完。项目双路径行为通过，三路严格一致性仍有三场未通过。** 此结论限于下列场景、物理量和精度。原有 33 场与新增 12 场分别出报告。

| 检查 | 双精度 | 单精度 | 判据 |
| --- | ---: | ---: | --- |
| 原 33 场，统一累计冲量阈值 | 33/33 | 33/33 | 3,200 帧/路。66 份 CSV 与顺序 12 基线逐字节一致，198 项两两累计冲量复算无超限 |
| 扩展混合对全 TGS | 12/12 | 12/12 | 混合行为容差 |
| 扩展全 TGS 对原版 | 9/12 | 9/12 | 严格阈值 |
| 扩展混合对原版 | 10/12 | 10/12 | 混合行为容差 |
| 重复运行及项目独立程序复核 | 12/12 | 12/12 | 三路 CSV 重放哈希一致，项目两路与独立程序逐字段相同 |

每个精度每路新增 8,800 帧，三路共 26,400 帧，不计重放。完整回归选集双精度 1,993/1,993、单精度 1,747/1,747、ASan/UBSan 1,588/1,588，关闭几何和 SDK 对照的子集 169/169。前三套各含新增 25 项。严格报告对两精度分别返回 3，见下文。

## 约束构建

共用 [原 33 场协议](native-three-path.md) 的 `Spec`、树、端点、驱动、材料和记录逻辑。以固定根滑块和驱动、刚体 A 与 B、静态挡体为主链。树末端通过 Fixed 或真实接触联到 A，A 和 B 由球铰或同锚点 Bullet 点对点约束连接。额外闭环、载荷变化与扫掠体按场景添加。三个运行实例独立构建，不把任何一路输出当作另一路输入。固定步长 1/128 秒，位置 8 次、速度 2 次，核对帧、时钟、力、力矩及迭代输入。

| 场景 | 帧数 | 实际检查 |
| --- | ---: | --- |
| `cx_loop_same`、`cx_loop_cross` | 各 512 | 球铰闭合同树的两个分支或两棵不同树。检查闭环传力、间隙及树残差 |
| `cx_loop_long` | 4,096 | 同树闭环持续 32 秒，每 32 帧变载。全程间隙 < 0.001，末 128 帧 < 0.0001 |
| `cx_cycle` | 1,152 | 跨树变载，前 8 轮每轮 128 帧，须真正分离超过 0.001 再次受力，最后留 128 帧稳定 |
| `cx_handoff` | 640 | 每 64 帧互换桥接关节和挡体接触的求解后端，10 段、9 次切换。每段都须有同帧受力的关节、link 接触和挡体接触 |
| `cx_patch`、`cx_twist` | 各 512 | 静动摩擦系数 0.75。第 64 帧起交替施加正反力矩，分别考察切向与半径 1/16 的扭转响应和锚点复用 |
| `cx_limit_hit` | 192 | 首帧下限与挡体同时受力。用动量变化扣除外载和最大可能驱动冲量，限位贡献下界及挡体冲量均须 > 0.1 |
| `cx_restore` | 384 | 第 192 帧开始前另建世界，恢复树、刚体和接触状态，逐帧对照连续运行 |
| `cx_ccd_repeat` | 96 | 同世界另加刚体在两挡板间每帧反弹 3 次，合计 288 次，每帧法向冲量和 4,224 |
| `cx_ccd_links`、`cx_ccd_stagger` | 各 96 | 在承载主树上增加两个根子分支，分别在相同或不同碰撞时刻击中同一静态挡板。均须在帧 1 命中，各得 200 的冲量并停止 |

## 后端准备

- 混合模式用 `btPhysXArticulationDynamicsWorld` 加入树、TGS 关节和真实 Bullet 行。通过 `addConstraint` 接入 `btPoint2PointConstraint`，或把挡体对路由给 Bullet。检查受载帧及行归属，切换时保留对象、锚点、时钟和树状态。
- 全 TGS 使用同一世界，接触启用 `setSceneContactGeneration` 和 `setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true)`，桥接球铰由 `addTgsConstraint` 接入。逐帧要求 Bullet 关节和接触求解行均为 0，无回退。两种模式都使用 Bullet 世界、刚体及形状容器和碰撞代理。混合路径保留 Bullet 岛管理及显式 Bullet 行。启用原生场景时，PhysX 接触对从项目内 CPU PABP 获取候选。此处全 TGS 指被测行及其迭代策略。
- 原版另建 `PxScene`，核对 `eTGS`、CPU、CCD 开关与最大迭代次数。使用实际关节、力与力矩、接触回调、`PxArticulationCache` 与 link 世界状态。SDK 无法公开读取的项目路由计数留空。
- `btPhysXContactFrictionImpulse::m_reusedAnchor` 从 PATCH 相关与锚点更新后的真实结果取值。混合和全 TGS 在两精度的切向、扭转场景分别有 353、94 帧在受载时复用锚点。未根据摩擦行数推算。

## 求解、写回与两处修正

**多 link CCD。** 开工代码在一个 link 扫掠命中后，会消耗整树的剩余运动。双精度旧版中，同时撞击时第二个 link 未记到命中，错时撞击时第二个迟到帧 2。现在对固定根且无内部耦合的树按根的第一层子分支处理，截断和标记仅作用于命中分支。CCD 写回保留离散求解的加速度及残差等反馈。两条项目路径在两组输入中均于帧 1 记录到两次命中。浮动根、含耦合的树或同一根子分支内的多 link 仍沿用整体响应策略。这里未覆盖任意耦合拓扑。源版对照见 `PxsCCD.cpp` 中按刚体更新及继续扫掠的逻辑。

**恢复时的 PATCH 缓存。** 旧实现只恢复运动状态时，帧 192 位姿和速度相同，锚点却由 2 变 1、摩擦行由 4 变 2。现在复用已有的相关和失效逻辑。完成受测步骤后，应用可用以下调用保存活动对。

```cpp
btPhysXContactPatchCache patches;
auto saved = world.getContactRouting().saveScenePatchCache(manifold, patches);
```

确认 `saved.isOk()`，保留树的 `writeBinary` 输出、刚体变换与速度、输入时钟和形状配置。新世界中用 `readBinary` 读树，并以相同顺序、形状标识与版本、后端和材料重建接触对，恢复动力学状态。首次求解前执行下列操作。

```cpp
rebuilt.performDiscreteCollisionDetection();
// Find the ordered pair in the new dispatcher before passing rebuiltManifold.
auto restored = rebuilt.getContactRouting().restoreScenePatchCache(rebuiltManifold, patches);
```

检查 `restored.isOk()` 后再步进。接口只在重建后的首次求解前接收匹配的活动 TGS PATCH 对，拒绝空缓存与已步进世界。仅副本重定步号，后续正常检查法线、材料和锚点相关性。缓存由应用持有，属于单接触对的内存状态。它不随树二进制自动保存，也不提供通用世界序列化。

`cx_restore` 的三个独立世界重建后，共 576 个后缀样本逐字段一致，包含原版使用公开关节缓存和刚体状态重建的结果。`cx_patch` 第 256 帧起，项目两路带切向载荷恢复的 512 个后缀样本也逐字段一致。SDK 没有公开的 PATCH 历史导入，本项只验证项目两路。修正前数据及对照在 `diagnostics/`，可用 `python3 "$D/diagnostics/check.py"` 复核。

## 数值判定与剩余差异

沿用原门槛。全 TGS 对原版要求位置及关节坐标峰值、四元数符号无关弦长均 < 1e-4，线速及关节速度、角速峰值均 < 0.002，单帧法向冲量和关节反馈差均 < 0.005，累计冲量归一误差 < 0.001，首次挡体受力同帧，末端加速度差 < 0.25，树位置残差差值 < 0.002。混合相关比较要求位置 < 0.01，姿态 < 0.02，线速及关节速度的帧峰值均方根 < 0.1，角速 < 0.25，累计冲量归一误差 < 0.05，首次受力相差至多 3 帧。两路累计值对每个接触流分别计算 `abs(sum(L)-sum(R))/(1+sum(R))` 后取最大值。另核对 CCD 命中数、单次冲量和物理约束。

| 观测 | 复算结果 | 解释与后续工作 |
| --- | --- | --- |
| 长时闭环 | 末 128 帧最大间隙在混合、全 TGS、SDK 分别为 1.90735e-5、1.06171e-6、1.05798e-6 | 两种精度均通过，闭环实际传力 |
| `cx_twist` | 全 TGS 对原版的姿态误差在双精度帧 281、单精度帧 304 首次超限，峰值分别为 1.53769e-4、1.40217e-4 | 仅姿态门槛未过。帧 9 尚未撞墙，B 绕 X 的角速已为项目 2、原版 2.000010967。应先隔离无接触旋转积分，再分别核对扭转行、力矩与四元数更新，现有数据不能把漂移全归因于摩擦 |
| `cx_ccd_links`、`cx_ccd_stagger` | 两条项目路径对 SDK 的 `q`、`qd` 峰值差 0.5625、100。混合的速度均方根约 10.2062 | 帧 1 两侧实际 link 均在 x ≈ −0.25 停住，两个冲量均为 200。原版公开关节缓存仍给出 1.5625、100，项目已写回位置 1（错时第二个为 1.25）、速度 0。需核对 SDK 碰撞当帧的关节缓存可见时序与项目读回合同 |

两组 CCD 在全程中实际探针世界位置、速度的最大差分别为 4.40479e-5 和 8.39234e-5。除命中帧以外，两个探针关节的坐标和速度最大差也在这两个量级。保留命中帧原始缓存值并纳入判定，未用世界位置反推替换 SDK 样本。项目继续保持树坐标与碰撞体一致。下一轮应分别验收物理状态和对外读回语义，继续保留现有严格报告。

## 修改范围

| 目录 | 本轮文件与用途 |
| --- | --- |
| `src/BulletDynamics/ConstraintSolver/` | `btPhysXContactInput.h`、`btPhysXHardContactTgs.{h,cpp}`。缓存访问及锚点复用反馈 |
| `src/BulletDynamics/Dynamics/` | `btPhysXContactRouting.{h,cpp}`、`btPhysXSceneCcd.inl`。接触对缓存保存恢复、按分支推进 |
| `src/BulletDynamics/Featherstone/` | `btPhysXArticulation.{h,cpp}`、`btPhysXArticulationDynamicsWorld.cpp`。CCD 写回时保留求解反馈 |
| `test/PhysXArticulationState/` | `three_path_fixture.{h,cpp}`、`three_path_native.inl`、`test_physx_articulation_native.cpp` 共用场景和原版构树。`complex_path_fixture.inl`、`complex_path_native.inl` 扫掠探针。`CMakeLists.txt`、`three_path_report.py`、`complex_path_report.py` 注册用例及复算 |
| `docs/physx-integration/` | 本文、接手入口、公共接口、复核顺序、CPU 验收矩阵及三路、扫掠、缓存、PATCH 专题 |

## 在 4090 复现

从 `bullet_p` 根目录执行。以下命令用已编译的双精度程序。将 `double` 改为 `float` 即可跑单精度。首次构建或重做四套回归用末尾的 `reproduce.sh`，它沿用本轮构建目录和相邻的 `baseline`，每次创建新的 `validation-XXXXXX`。完整命令、编译选项和筛选表达式另存于每个配置的 `commands.txt`。

```bash
D=test/PhysXArticulationState/results/native-complex-20261215/validation-tOJuHf
B=build/native-complex-20261215/double
T="$B/test/PhysXArticulationState"
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
O=$(mktemp -d "$(dirname "$D")/repeat-XXXXXX")
"$C/ctest" --test-dir "$B" -R '^PhysXComplex(RouteNative)?_' --no-tests=error --output-on-failure
"$T/Test_PhysXThreePath" cx_handoff "$O/project.csv"
"$T/Test_PhysXArticulationStateNative" route_cx_ccd_links
"$T/Test_PhysXArticulationStateNative" three_cx_loop_long "$O/loop.csv"
python3 -B test/PhysXArticulationState/three_path_report.py --build "$B" --output "$O/base" --uniform
python3 -B test/PhysXArticulationState/complex_path_report.py --build "$B" --output "$O/extended"
```

- `Test_PhysXThreePath cx_...` 独立运行项目两路。`route_cx_...` 增加原版独立运行，核对各路物理事件、项目后端和项目两路行为。`three_cx_...` 还做两项对原版的数值裁决，任一失败返回 1。25 项 CTest 包括 12 项项目双路、12 项含 SDK 的路由与物理验收、1 项六组反例。单看这些 CTest 无法裁决原版轨迹等价。
- 扩展报告脚本每个场景跑两遍完整三路，校验同一输入、逐字节重放、独立项目程序、重建后缀、物理事件和数值。它用原始 CSV 复算各值并核对 C++ 判定，成功返回 0，数据完整但有数值超限返回 3。缺数据、程序异常、路由或复算错误会另行报错。输出目录须不存在。
- 全套命令为 `bash "$D/reproduce.sh"`。每次运行先核对 SDK 源版本及库，完成回归再生成两套报告。脚本最终保留严格验收退出值，本次为 3。不要用 `exit.txt` 代替 `numerical.status`。
- 正式结果在 `test/PhysXArticulationState/results/native-complex-20261215/validation-tOJuHf/`。先看 `test-summary.json`、`new-tests.tsv`、`impulse-audit.log` 及 `diagnostics/before-after.tsv`。各精度下 `traces/` 为原 33 场，`complex/{summary.json,routes.csv,comparisons.csv}` 为扩展场景汇总、每路证据和两两误差。`complex/cx_*.csv` 给出逐帧观测，`.csv.resume` 保存独立后缀，`.log` 与 `.route.log` 分别记录严格和路由检查。帧号从 0 开始。
- `modified-files.tsv` 和 `step13.patch` 仅包含本轮相对开工快照的文件变化，保留开工时已有的工作区内容。证据包 `native-complex-evidence.zip` 含这批文件、基线、命令、用例输出、完整轨迹与校验记录。未改 Kinova、原版 SDK 或以往结果。
