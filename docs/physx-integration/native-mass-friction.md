# 三板块复核顺序 5、6 · 树关节摩擦与已注册 link 的质量属性

2026-12-15 · 4090 · `/home/ai/wangky/physics/bullet_p`

本轮完成 [三板块复核](native-reaudit.md) 的顺序 5 和 6。第 25 行树关节摩擦在原有 0.001 门槛内通过。已注册的固定基座和浮动基座树可以在两次仿真之间修改根或非根 link 的质量、主惯量和质心位姿。[顺序 7、8 的载荷与刚体停用、恢复](native-forces-disable.md)已另行验收，单、双精度轨迹均与本文相同。

项目起点是 `1840a19d01977375c0039163a05f7e90efe2c2f3` 加服务器已有改动。原版对照为同级 PhysX 5.6.1 的 `7845321d31fa3619917ebe127ab5e08e73de0bdb`，Linux CPU Release 单精度 SDK。保留此前实验、原版源码、Kinova 协议和结果。改前快照为 `build/native-mass-friction-20261215/before.tar`。以下路径相对项目根目录。

## 顺序 5 · 消除双精度累计冲量超差

**约束构建**　原样使用 `three_path_fixture.cpp` 的摩擦场景。静摩擦力上限 1、动摩擦力 0.75、黏性系数 0.5。记录 96 帧，其中 74 帧的两路墙面冲量均大于零且滑块速度绝对值均小于 `1e-6`。区分树轴上的摩擦冲量与验收使用的墙面法向冲量。对照 `DyFeatherstoneArticulation.cpp` 的驱动和摩擦计算及 `btPhysXArticulationInternal.cpp`，没有改动摩擦行或材料参数。

**后端准备**　`btPhysXCpuSceneSettings::m_nativeScalarJointPositions` 在启用 CPU 策略时默认开启，由世界把它传入每棵树的公共 TGS 输入。关闭策略时沿用各树自己的输入。独立 `btPhysXArticulationTgsInput` 默认关闭，保持原有 `btScalar` 坐标精度。两条路径共用这个开关。

**求解**　原版 `DyFeatherstoneArticulation.cpp:1180,1581–1642` 在每个位置迭代中以 `PxReal` 算出单轴坐标，再处理限位与子链运动。新选项对平移、旋转、连续旋转关节执行 `float(q) + float(qd) * float(h)`。标量位置的舍入会进入 link 位移，进而改变下一次迭代中滑块和墙面分担的冲量。球关节积分不变。双精度构建下速度状态、质量响应、力与累计冲量仍用双精度。很大坐标上的极小增量可能被单精度舍去。需要保留双精度坐标累计时请显式关闭此项。

### 定位证据

各变体只在独立诊断目录编译。比较量为 `abs(ΣJ项目 − ΣJ原版) / (1 + ΣJ原版)`，验收取墙面与 link 两项的较大值。该场景原版墙面合计 `11.634260967373848`。

| 双精度试验 | 墙面累计法向冲量 | 归一化误差 |
|---|---:|---:|
| 改前 | 11.615188466903367 | 0.001509585762 |
| 只舍入增量 | 11.615188512025691 | 0.001509582190 |
| 只在整帧末舍入位置 | 11.615357501723386 | 0.001496206680 |
| 每个位置子步只舍入结果 | 11.633350970127552 | 0.000072026156 |
| 每个位置子步按原版单轴算术更新 | 11.633502735205226 | 0.000060013971 |

`three_path_fixture.cpp` 已去掉双精度可放宽到 0.002 的分支，常规全 TGS 对原版与 `--uniform` 都要求累计量小于 0.001。混合对比仍按既有 0.05 门槛及路由、传力、姿态与速度检查。未给场景名、静止速度或摩擦力增加求解分支。该结果仍有浮点残差，不能推论任意输入逐位一致。

## 顺序 6 · 已注册 link 动态修改

**约束构建**　使用 `btPhysXArticulationDynamicsWorld::setArticulationLinkMassProperties`。对照 `NpRigidBodyTemplate.h:396–408,419–466`、`NpArticulationLink.cpp:197–224` 和 `ScBodyCore.cpp:98–108`。三个物理量合并为一次提交，单独改一项时传回其他原值。质量与三个主惯量均须有限且严格为正，质心为 actor 局部坐标中的刚性位姿，惯量按新质心主轴表达。可更新 0 号根，固定基座不会因修改质量变成浮动基座。

**后端准备**　与步间改关节帧共用 `prepareLinkChange` 和 `commitLinkChange`。先检查整树，按当前状态重算运动学，用当前注册的关节附加惯量验证质量响应。再发布新属性、入向关节与直接子关节的质心帧和运动轴。保持 actor 位姿、根速度、关节坐标与速度，按新质心重算子链速度。原版对照在写入后调用 `updateKinematic(ePOSITION)`。保留拓扑、关节参数、耦合、待施加载荷和缓存布局。旧 `commonInit` 查询及已开始的分阶段求解失效，上一步的加速度和反力清空。

**求解与反馈**　原位刷新 Bullet 多刚体视图、端点与碰撞体。PhysX 普通关节沿用 `notifyComShift` 和连接器通知。原有碰撞形状保持相对 actor 的位置，碰撞体原点跟随新质心。需要局部偏移时，世界使用一个不拥有原形状的单子项 `btCompoundShape`。重复平移或旋转均从原始安装帧计算。清理旧碰撞算法和场景接触缓存。混合、全 TGS 和缓存查询共享更新后的树。

单精度新增对照曾出现 4 项加速度或入向反力超差。按 `DyFeatherstoneForwardDynamic.cpp:1796–1799`、`DyFeatherstoneArticulation.cpp:524–530,562–595,1003–1023`，在无约束加速度和动量修正完成后清零单独的速度增量，累加各次求解产生的 link 速度变化。读回时用 `a_free + ΣΔv / dt`，避免两个已舍入的大速度相减丢失微小冲量。保留 `1e-4` 对照门槛。复合刚体法的质量矩阵查询不含关节附加惯量，实际前向响应含附加惯量。

### 使用方式

以下片段用于已构造的 `btPhysXArticulationDynamicsWorld& world` 和已初始化的 `btPhysXArticulation& tree`。示例在返回 `bool` 的函数内使用。已经注册的树直接从修改部分开始。修改公开头后要重编调用方。

```cpp
btPhysXCpuSceneSettings cpu;
cpu.m_enabled = true;
cpu.m_nativeScalarJointPositions = true;
if (!world.getContactRouting().setCpuSceneSettings(cpu).isOk()) return false;
btPhysXArticulationTgsInput input;
if (!world.addArticulation(tree, input).isOk()) return false;

// 两次 stepSimulation 之间。link 0 为根。
const int link = 1;
const auto* old = tree.getLink(link);
if (!old) return false;
btTransform com = old->m_comLocalPose;
com.setOrigin(btVector3(.1, 0, 0));
if (!world.setArticulationLinkMassProperties(
        tree, link, 4, btVector3(2,3,4), com, true).isOk()) return false;

btPhysXArticulationDynamics query;
if (!world.commonInit(tree, query).isOk()) return false;
```

- 默认 `autowake=false`，传 `true` 主动唤醒。仿真中、回调中、过期注册、非法索引或非法参数会拒绝修改。缓存对象可继续用，修改后需重新计算质量矩阵等输出。二进制树归档仍沿用已有格式，碰撞形状和世界绑定由调用方重新登记。
- 混合使用 `getArticulationView(tree)`、`addMultiBodyConstraint` 和 Bullet 行。Bullet 自有约束继续解释它自己的质心局部枢轴。需要保持物体空间锚点时，调用方应按新质心转换这类枢轴。PhysX actor 局部帧自动跟随。形状所有权仍属于调用方，更新形状应传原始指针。
- 全 TGS 使用 `getArticulationJointEndpoint(tree, link)` 和 `addTgsConstraint`，按需启用 `setSceneContactGeneration(true)` 和 `setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true)`。CPU 策略开关本身不切换约束后端。世界容器、对象、形状和多刚体视图仍由 Bullet 提供。独立 `btPhysXArticulationTgs::step` 要复现源版单轴精度时，直接设置 `input.m_nativeScalarJointPositions = true`。

## 验收与复现

| 构建 | CTest 通过 | 本轮新增 | 其中直接对照 SDK |
|---|---:|---:|---:|
| Release 双精度 | 1,673 / 1,673 | 45 | 32 |
| Release 单精度 | 1,386 / 1,386 | 45 | 32 |
| Debug 双精度 ASan 与 UBSan | 1,252 / 1,252 | 45 | 32 |
| Release 单精度关闭原生几何与 SDK | 101 / 101 | 12 | 0 |

四种配置共 4,412 次 CTest 执行，按各配置内唯一名称核对 JUnit，无跳过。保留外部无 RTTI SDK 适配目标原有的 vptr 检查例外。单精度将全部 104 项树缓存原版对照纳入正式测试。独立原版 Release 库自身没有重新插桩。

- **三个精度用例**　以可精确表示的增量检查平移、旋转和 CPU 策略覆盖。起始坐标为 1，8 次增量各为单精度该处间距的四分之一，区分逐次舍入和帧末舍入。
- **十个质量属性用例**　非法输入回滚、仿真回调拒绝、睡眠唤醒、旧查询和分阶段求解失效、载荷及归档恢复、单独改变惯量或质心、混合与全 TGS 外接关节、重复改质心与形状替换、Bullet 和原生接触。关闭原生几何时跳过配置阶段的原生接触注册。传力测试中滑块质量从 2 改到 4，附加惯量 2，另一刚体质量 2，初速 3。两条路径均得到共同速度 2.25，且核对了实际求解行。
- **32 项 SDK 对照**　固定／浮动基座与平移／旋转分支交叉，共四种树。注册后逐个修改根和所有子 link，每次核对 actor 与质心位姿、线角速度、坐标、帧和质量属性。随后核对质量矩阵、稠密雅可比、系统质心、重力、科氏力、正向动力学、加速度和入向关节反力。每种精度各比较 2,508 个结果标量，最大归一化误差双精度 `2.04861e-5`，单精度 `9.05555e-5`，均小于 `1e-4`。状态检查最大误差分别为 `9.24666e-6` 和 `5.44234e-6`，均小于 `2e-5`。
- **三路 33 场景**　单、双精度均通过 33/33，每条路径每种精度 3,200 帧。混合有实际 Bullet 行与非零冲量，全 TGS 所测无 Bullet 关节行、接触行或回退。跨进程重放和独立执行文件一致。全 TGS 对原版的最大累计误差均出现在 `friction`，双精度 `6.00139708e-5`，单精度 `3.51156054e-5`。从 CSV 独立重算 198 组比较，按各路径门槛全部通过。双精度混合对全 TGS 的该项误差约 `0.04572`，符合混合门槛。两种求解策略仍有可测差别。
- **前后复核**　改前定向 745/745，严格轨迹单精度 33/33、双精度 32/33。改后原版 SDK 的逐帧输出和三路物理输入与改前完全一致。项目单精度轨迹只有 `tip_accel` 读回变化。双精度逐子步位置策略会影响其他场景的位姿、速度、冲量与反馈，逐字段对照见 `baseline-field-changes.csv`。

在 4090 项目根目录执行以下命令。完整重跑会用 `mktemp` 另建目录，复用本轮构建目录和改前基线。

```bash
cd /home/ai/wangky/physics/bullet_p
D=test/PhysXArticulationState/results/native-mass-friction-20261215/validation-VHoAkZ
bash "$D/reproduce.sh"
```

只复核新增专项与三路场景时可使用已构建的两个 Release 目录。

```bash
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
tag=native-mass-friction-20261215
out=$(mktemp -d "test/PhysXArticulationState/results/$tag/check-XXXXXX")
for prec in double float
do
    B=build/$tag/$prec
    "$C/ctest" --test-dir "$B" -j6 --output-on-failure --no-tests=error \
        -R '^PhysXArticulationCache(Native)?_(mass_|precision_)' \
        --output-junit "$PWD/$out/$prec.xml" || exit 1
    python3 test/PhysXArticulationState/three_path_report.py --build "$B" \
        --output "$out/$prec" --uniform || exit 1
done
```

### 结果和改动位置

正式结果目录为 `test/PhysXArticulationState/results/native-mass-friction-20261215/validation-VHoAkZ/`。原始基线在同级 `baseline/`，各轮开发结果另存。

| 文件 | 内容 |
|---|---|
| `test-summary.json`、`new-tests.tsv`、各构建的 `commands.txt`、日志和 XML | 成功计数、专项逐项误差、构建与运行命令 |
| `{double,float}/traces/`、`impulse-audit.csv`、`{double,float}/friction-split.csv` | 三路逐帧数据、比较、重放哈希与静止段拆分 |
| `diagnostics/` | 位置积分五组隔离试验、子步记录和修正速度增量读回前后的单精度日志。诊断脚本以改前代码为输入 |
| `modified-files.tsv`、`source-after.sha256`、`step5-6.patch`、`patch-check.txt` | 相对改前工作区的文件清单、哈希、增量补丁及双向校验 |
| `native-mass-friction-evidence.zip` | 改动文件、基线、复现脚本、报告和测试证据 |

引擎改动位于 `src/BulletDynamics/` 下的 `Dynamics/btPhysXCpuScene.h` 和 `Featherstone/btPhysXArticulation{,DynamicsWorld,Tgs}.{h,cpp}`。测试改动位于 `test/PhysXArticulationState/` 下的 `CMakeLists.txt`、`test_physx_articulation_cache.cpp`、`articulation_cache_native.inl`、`three_path_fixture.cpp`。文档改动位于 `docs/physx-integration/` 下的本文、`HANDOFF.md`、`native-reaudit.md`、`native-articulation-cache.md`、`native-three-path.md` 和 `native-cpu-tgs-validation.md`。
