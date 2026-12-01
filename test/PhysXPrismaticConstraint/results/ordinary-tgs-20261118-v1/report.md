# 普通刚体四类关节 TGS 实施与验证报告

日期：2026-11-18。项目：4090 的 `/home/ai/wangky/physics/bullet_p`。PhysX 参照：5.6.1，`7845321d31fa3619917ebe127ab5e08e73de0bdb`。

Distance、Fixed、Revolute、Prismatic 的三阶段执行与公共支撑已落地：可与原有 Bullet 约束在同一个世界混合，也可将这四类全部交给迁移的 TGS。生产库无需外部 PhysX SDK。后续普通类别复用同一套准备、响应、子步、反馈和归档，不各写一套。

**验收边界：功能回归与49个同输入SDK算子案例通过；严格独立运行仍有Distance的offset/damping两例失败，因此不能宣称一般长期轨迹或整个原生PhysX场景完全等价。** 本轮未推进Kinova、Articulation或接触迁移。

## 三阶段分别完成什么

| 层次 | 本次实现 |
|---|---|
| 约束构建 | 四类准确的hint/OUTPUT_FORCE/断裂阈值/body0 offset/局部质量与惯量缩放；Distance原生TGS准备锚点；Fixed equality；Revolute硬/软限位、drive/freespin/force与impulse上限，drive不参与原生反力/断裂；Prismatic专属构建几何与TGS准备锚点分离。 |
| 后端准备 | 精确hint排序、质量度量正交化、disablePreprocessing、minResponseThreshold、固定帧惯量响应、运动学速度修正、spring/bounce/drive系数，以及一次force→impulse转换。 |
| TGS求解与回写 | 类别无关内核、位置子步和速度迭代、力臂更新与锁转轴投影、共享q/v、指数四元数推进、外力/阻尼/cap、活动岛与运动学唤醒、原生关节冲量和COM反馈、力/力矩分别断裂。 |
| 生命周期与恢复 | 一个普通关节factory/archive负责四类；Prismatic payload v1，Revolute读旧v1并写含角状态v2；保存actor偏置、TGS设置、backend、enabled/broken；稳定ID解析、引用先后顺序、更新失败回滚、依赖删除、碰撞忽略恢复。 |

共享 `btPhysXTgs1DRow` 保留带符号A/B Jacobian；Rack所需的混合线性/角度行已支持。Spherical/Gear/Rack提供codec注册入口和引用生命周期合同，并用合成行验收了公共扩展；这些未来类别本身没有被冒充为已迁移。

## 修改文件与所属层次

下表路径均相对于 `/home/ai/wangky/physics/bullet_p`；完整29项及改前/改后SHA256在 `source-manifest.json`。服务器当前目录没有 `.git`，没有创建虚假的commit或声称已经推送。

| 文件 | 所属层次与作用 |
|---|---|
| `src/BulletDynamics/ConstraintSolver/btDistanceConstraint.h/.cpp` | Distance帧、TGS行、反馈/断裂接入 |
| `src/BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h/.cpp` | Fixed帧、equality元数据、反馈/断裂接入 |
| `src/BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h/.cpp` | Revolute行标志、drive反馈规则、角状态v2与actor偏置；共用state也影响既有MB适配的drive反馈 |
| `src/BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h/.cpp` | Prismatic行准备、描述codec、反馈/断裂 |
| `src/BulletDynamics/ConstraintSolver/btPhysXTgsJointRows.h` | 共用行hint、OUTPUT_FORCE、响应缩放、设置和原生反馈合同 |
| `src/BulletDynamics/ConstraintSolver/btTypedConstraint.h` | 共用TGS设置与反馈接口 |
| `src/BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h/.cpp` | 共用后端准备、响应、TGS内核、子步与Bullet交替调度 |
| `src/BulletDynamics/ConstraintSolver/btPhysXOrdinaryJointArchive.h/.cpp`（新） | 共用归档/工厂/codec扩展、碰撞和引用生命周期 |
| `src/BulletDynamics/CMakeLists.txt` | 生产源与安装头注册 |
| `test/PhysXPrismaticConstraint/test_ordinary_joint_tgs.cpp`（新） | 11项普通关节与公共支撑回归 |
| `test/PhysXPrismaticConstraint/test_ordinary_joint_native.cpp`（新） | 可选独立SDK oracle，同输入算子、独立rollout、浮点敏感性记录 |
| `test/PhysXPrismaticConstraint/run_ordinary_validation.sh`（新）、该目录`CMakeLists.txt` | 可复现运行、SDK开关、测试注册；拒绝覆盖非空结果目录 |
| `docs/physx-integration/ordinary-joints-tgs.md`（新） | 详细使用、三阶段、格式/所有权与边界 |
| `docs/physx-integration/HANDOFF.md` | 更新当前任务范围、能力、证据、缺口和迁移顺序 |
| `docs/physx-integration/public-interfaces.md`、`description-format.md` | 共用接口与归档格式补充 |
| `docs/physx-integration/prismatic-tgs.md`、`revolute/README.md`、`validation/tgs-joint-prototype.md` | 校正旧阶段的锚点、TGS、序列化和反馈说明 |
| `docs/physx-integration/inventory/ordinary-rigid-tgs-status.json`（新）、`status.json`、`README.md` | 按ID记录本轮普通RB范围与证据，保留原冻结清单历史 |

改前文件逐个备份至：`/home/ai/wangky/physics/bullet_p/build/ordinary-tgs-20261118-v1/before`。源码变更包附带完整新文件、统一diff及SHA256，未包含连接凭据。

## 使用两条路径

用 `btPhysXTgsDynamicsWorld`，将刚体与关节加入同一world后，在步间按实例选择：

```cpp
world.setTgsIterations(8, 2);
world.addConstraint(&migratedJoint);
world.setConstraintBackend(&migratedJoint, BT_CONSTRAINT_BACKEND_PHYSX_TGS);
// 若混合原有Bullet约束：
world.addConstraint(&originalBulletJoint);
world.setConstraintBackend(&originalBulletJoint, BT_CONSTRAINT_BACKEND_BULLET);
// 这四类均选择PHYSX_TGS，即本范围的全普通关节TGS方式。
if (world.stepSimulation(dt, 0) < 0 || !world.getTgsStatus().isOk())
    { /* 必须处理错误 */ }
```

实际代码须检查setter返回的 `btConstraintStatus`。默认后端为TGS，不支持行适配的原有Bullet类别需显式选Bullet；不会静默fallback。四类也可选择Bullet类别适配路径，运行时切换已回归。

共用 `setPhysXTgsSettings` 设置preprocessing/response threshold；`setActorToCom` 与 `setFrames` 管理帧；`getPhysXTgsFeedback` 是最近一次TGS回写，Bullet路径使用类别已有反馈API。`btPhysXOrdinaryJointFactory`拥有其创建关节，应用拥有world、刚体、resolver和codec。

保存时 `factory.capture(records)` → `btPhysXOrdinaryJointArchive::writeBinary`。恢复时，先由应用恢复刚体q/v与相同质量/惯量、world配置，再readBinary/restore。归档是安全步间关节状态，不是整个世界、接触缓存或任意迭代中间快照。完整示例和所有权合同位于服务器 `docs/physx-integration/ordinary-joints-tgs.md`。

## 已运行测试与结果

独立结果根目录：

`/home/ai/wangky/physics/bullet_p/test/PhysXPrismaticConstraint/results/ordinary-tgs-20261118-v1`

构建目录位于：`/home/ai/wangky/physics/bullet_p/build/ordinary-tgs-20261118-v1/{double,float,float-oracle,sanitize}`。

| 检查 | 结果 | 证据文件（相对结果根） |
|---|---:|---|
| 双精度常规回归+SDK同输入算子 | 138/138 | `double.log`、`double.xml` |
| 单精度、SDK关闭回归 | 89/89 | `float.log`、`float.xml` |
| 49个SDK同输入算子，单精度 | 49/49 | `float-operator-parity.log`、`float-oracle.xml` |
| ASan+UBSan（含泄漏检查）公共支撑回归 | 11/11 | `sanitize.log`、`sanitize.xml` |
| 原Bullet核心三个测试 | 3/3 | `bullet-core.log` |
| 安装头C++11编译、无SDK链接检查 | 通过 | `install.log`、`standalone-linkage.txt`；安装smoke对象在double构建目录 |
| SDK独立120帧严格rollout，双精度 | **47/49** | `strict-rollout.log`、`strict-rollout.xml` |
| SDK独立120帧严格rollout，单精度 | **47/49** | `float-oracle.log`、`float-oracle.xml` |
| 交付脚本无SDK/SDK模式、非空目录保护 | 按预期运行；SDK严格对照返回1 | `reproduced-no-sdk/`、`reproduced-sdk/`、`refuse-overwrite.log` |

138 = 78既有专项回归 + 11新公共回归 + 49SDK算子；不是138种约束。新公共回归涵盖行元数据、四类与原有Bullet Fixed混合/运行时切换、运动学、错误拒绝不消耗外力、反馈/断裂、归档续步、codec及引用回滚、睡眠、零响应spring、活动链唤醒、碰撞ignore生命周期。原有接触混合回归也保留并通过。

SDK模式：gravity=0、正质量、各向异性惯量、无碰撞形状的SDK scene，dt=1/120，位置/速度迭代8/2。覆盖hard/soft/bounce、双动态端点、偏心帧、局部响应缩放、preprocessing关闭、自由/等界、外力、阻尼、速度cap、drive/freespin/impulse。某些模式对某类是重复构型，不把标签数当独立规则覆盖数。

同输入算子对照每帧将迁移路径q/v设为SDK当前q/v，比较相同输入的一帧；双端案例同时比较两端刚体。各49组×120帧。它证明已测试输入上的算子接近，不能代替长期独立积分。

双精度同输入全组最大差异：位置约 `1.34e-7 m`、线速度 `4.80e-5 m/s`、四元数范数 `8.81e-7`、角速度 `1.92e-4 rad/s`、力 `0.0116 N`、力矩 `9.11e-4 N·m`。阈值及每组值在 `summary.json`；四元数范数不是角度单位。

### 两项保留差异

| 双精度独立rollout失败模式 | 最大位置差 | 最大线速度差 | 最大角速度差 | 四元数范数差 |
|---|---:|---:|---:|---:|
| Distance / offset | 0.00953435 m | 0.293503 m/s | 1.57159 rad/s | 0.0438880 |
| Distance / damping | 0.000783972 m | 0.188364 m/s | 0.330708 rad/s | 0.00459040 |

两种精度都未过严格判据，不能将其全部归咎于double/float差别。另做原SDK对原SDK的一float ULP初始位置扰动：offset最大位置/角速度差约 `0.00673 m / 1.28531 rad/s`，damping约 `0.000695 m / 0.259618 rad/s`。这支持数值放大是重要因素，**不能据此证明剩余差异全无实现问题**；CSV/日志与`sensitivity.json`均保留。

独立rollout最早还尝试逐帧最大力差阈值，Distance bounce等对冲量时序敏感；本轮独立rollout的力指标改为累计线冲量差，同时继续报告原始最大力差，严格的位置/速度/角速度/四元数判据仍保留。初始失败日志单独保留为 `rollout-initial-failures.log`。没有删除失败、改为逐帧重置后冒充独立轨迹，或把所有CTest称为全通过。

## 复现命令

```bash
cd /home/ai/wangky/physics/bullet_p
export CMAKE_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/cmake
export CTEST_BIN=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
# 新目录；ON=double，OFF=float。默认SDK关闭。
bash test/PhysXPrismaticConstraint/run_ordinary_validation.sh \
  "$PWD/build/my-ordinary-double" \
  "$PWD/test/PhysXPrismaticConstraint/results/my-ordinary-double" ON
# SDK oracle单独开；需要该SDK现成的release静态库。
PHYSX_SOURCE_ROOT=/home/ai/wangky/physics/PhysX \
bash test/PhysXPrismaticConstraint/run_ordinary_validation.sh \
  "$PWD/build/my-ordinary-oracle" \
  "$PWD/test/PhysXPrismaticConstraint/results/my-ordinary-oracle" ON
# SDK脚本会因已保留的strict rollout失败返回1，须查看对应日志。
```

针对服务器现有最终build：

```bash
B="$PWD/build/ordinary-tgs-20261118-v1/double"
"$CTEST_BIN" --test-dir "$B" --output-on-failure -R '^OrdinaryJointTgs_'
"$CTEST_BIN" --test-dir "$B" -V -R '^OrdinaryJointNativeOperator_'
"$CTEST_BIN" --test-dir "$B" --output-on-failure -L strict-rollout-parity
ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1 \
"$CTEST_BIN" --test-dir "$PWD/build/ordinary-tgs-20261118-v1/sanitize" \
  --output-on-failure -R '^OrdinaryJointTgs_'
```

构建选项在 `build-configs.json`，各构建目录保留configure/build日志。sanitizer编译使用 `-fsanitize=address,undefined -fno-omit-frame-pointer`，链接同样启用sanitizer。

## 仍由Bullet执行、源版差异与未完成项

1. 接触/摩擦和原有Bullet关节仍由SI负责，碰撞/过滤/岛激活与对象管理仍用Bullet。全部四类选择TGS，也不会把接触变成PhysX接触。使用一份共享状态、按轮交换速度，有限迭代混合不是独立PhysX scene等价物。
2. 标量btScalar执行、冻结帧world-angular变量替代SDK SIMD/momocity布局，不复制原SDK ABI/batch/GPU；没有性能等价证明。Body cap当前为world级配置；CCD、完整PhysX mobility/stabilization/睡眠协议未全部迁移。
3. 两例Distance严格长期对照仍是未关闭差异。完整逐步数值等价或任意长期稳定性不能由本次测试保证。
4. Spherical/Gear/Rack具体几何、参数合法组合、引用类型、比例/方向、相位与跨周状态仍需各自迁移、对照。公共合同和合成测试已准备；不把它们列成已完成物理类。
5. MultiBody/Articulation TGS及后续腱、耦合、接触、车辆按既定顺序另做。本轮没有改6BTest场景、协议、数据与已有结果。
6. 归档为项目自有格式；旧`.bullet`导入器不会自动创建新类别；body/world/接触缓存由应用保存。新增结构/虚方法要求应用重编译。

HANDOFF、公共接口、格式文档、Prismatic/Revolute说明、旧原型说明和逐ID状态overlay均已更新。29项源码/文档变更与独立结果可核对，未将原193项清单整体关闭。
