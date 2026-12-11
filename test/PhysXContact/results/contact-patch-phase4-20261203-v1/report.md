# 刚体 PATCH 切向摩擦验收

2026-12-03，4090。构建与结果使用独立目录 `contact-patch-phase4-20261203-v1`。原版参照为 PhysX 5.6.1 CPU TGS，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。 [工具链与被测源码摘要](environment.txt)

| 构建 | 通过 | 验证范围 |
|---|---:|---|
| 双精度 Release | 169/169 | 7 项新增 PATCH 与已有 162 项回归。 [日志](double/ctest.log) · [命令](double/commands.log) |
| 单精度 Release | 72/72 | 7 项新增 PATCH 与已有 65 项回归。 [日志](float/ctest.log) · [命令](float/commands.log) |
| ASan／UBSan Debug | 98/98 | 7 项新增 PATCH 与已有 91 项回归。 [日志](sanitizer/ctest.log) · [命令](sanitizer/commands.log) |
| 原版 PhysX SDK | 41/41 | 3 项新增 PATCH 对照与已有 38 项回归。 [日志](native/ctest.log) · [命令](native/commands.log) |

前三组关闭 SDK 桥接及对照。各组保存配置、构建、CTest 日志和 JUnit XML。已核对顺序 3 的测试名称在对应构建中全部保留。

## 独立求解和运行世界

| 用例 | 验收 |
|---|---|
| `coulomb` | 粘着速度和位移符合源版递推。滑动时法向冲量为 2，切向冲量长度为 0.8，方向与滑速相反。禁用摩擦后生成零切向行。 |
| `anchor_layout` | 锚点筛选使用严格距离界。双锚点各用 0.4 的滑动界，最远锚点来源索引为 2。已聚集的历史锚点随 patch 扩展重建。 |
| `cache_lifecycle` | 持久锚点对横向漂移产生纠正。覆盖滑移失效、revision、目标速度及重复步写回的事务性。 |
| `target_velocity` | 运动学切向速度 0.5 与明确目标速度 1 合成切向目标。验证目标流跳过旧锚点，同时可向后续帧保留新锚点。 |
| `patch_rigid` 和 `patch_articulation` | 同一共享刚体分别接收 Bullet 与迁入 PATCH 接触冲量。两套世界均测得 TGS 法向冲量 3、切向冲量长度 1.2。Bullet 原生地面仍产生自己的切向摩擦，并核对两个动态体的动量。 |
| `patch_cache` | 在持续流形中复用锚点，位置修正约 −0.004993。切换、显式失效、分离及重建流形后按新接触相关。 |

## 原版同输入对照

新增 11 个独立单步工况，覆盖静动摩擦、材料级和流级禁用强摩擦、锚点阈值、双锚点、各向异性惯量、质量缩放、点目标速度、动态和运动学配对、不同法线和材料的分组。历史工况连续运行 9 步，覆盖锚点漂移、目标流开关、滑移、材料禁用，以及沿法线分离和旋转引起的匹配失效。

平面序列共 48 步，每步两侧使用同一接触点流与外力。分别验证每步使用同一刚体初态，以及两个求解器各自连续推进刚体。两组都保留各自的锚点缓存。

| 工况 | 最大 COM 位置误差 | 最大角速度误差 | 最大单行法向冲量误差 | 最大逐锚点切向冲量误差 | 最大合切向冲量误差 |
|---|---:|---:|---:|---:|---:|
| 11 个单步 | `5.6633126e-9` | `2.62941128e-7` | `9.06171355e-7` | `2.23445009e-6` | `3.86006298e-7` |
| 9 步锚点历史 | `5.62387428e-9` | `1.72498948e-8` | `5.11095837e-8` | `1.3597707e-8` | `2.65764912e-8` |
| 48 步，同一刚体初态 | `6.98845202e-8` | `3.16506292e-6` | `4.1986888e-6` | `1.05610652e-4` | `3.32103359e-6` |
| 48 步，各自推进刚体 | `2.20393615e-7` | `3.52049833e-6` | `1.14455642e-5` | `1.05550091e-4` | `2.99448853e-6` |

位姿、速度、法向冲量和合切向冲量使用 `5e-5` 门限。长序列两锚点间的分配差大于合冲量差，逐锚点分量使用独立的 `2e-4` 门限。单步和 9 步历史的逐锚点门限仍为 `5e-5`。上表向量误差为差值长度，单行法向冲量为绝对差。SDK 对照的单 patch 流直接读取原版逐锚点反馈。多 patch 流比较刚体状态和逐行法向写回，因为该版标量路径会按 patch 重用同一切向输出槽。完整误差及每步诊断见 `patch_parity=` 和 `patch_history_step=`。 [原版对照日志](native/ctest.log) · [原版切向写回源码](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyContactPrep.cpp#L805)

## 修改文件与层次

| 层次 | 文件 |
|---|---|
| 接触构建与生命周期 | `src/BulletDynamics/ConstraintSolver/btPhysXContactInput.cpp` 修正目标速度帧的新锚点保留。 `src/BulletCollision/NarrowPhaseCollision/btPersistentManifold.h/.cpp` 提供运行时流形身份。 |
| 准备、TGS 求解及反馈 | `src/BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h/.cpp` 共用法向分组、质量响应和子步，添加 PATCH 锚点与切向求解。 |
| 世界接入 | `src/BulletDynamics/Dynamics/btPhysXContactRouting.h/.cpp` 供两个运行世界启用 PATCH、读写锚点及查询切向反馈。 |
| 验证 | `test/PhysXContact/CMakeLists.txt`、`test_physx_patch_contact_tgs.cpp`、`test_physx_contact_hybrid.cpp`、`native_contact_fixture.h/.cpp`、`test_physx_contact_native.cpp`。 |
| 接手与使用 | `docs/physx-integration` 下的 `contact-patch-phase4.md`、`HANDOFF.md`、`contact-input-phase1.md`、`contact-hard-normal-phase2.md`、`contact-hybrid-phase3.md`、`public-interfaces.md`、`inventory/classification-matrix.md`，以及本报告。 |

## 重跑专项

```bash
CTEST=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
BUILD=/home/ai/wangky/physics/bullet_p/build/contact-patch-phase4-20261203-v1
"$CTEST" --test-dir "$BUILD/double" -V -R '^(PhysXPatchContactTgs_|PhysXContactHybrid_patch_)' --no-tests=error
"$CTEST" --test-dir "$BUILD/native" -V -R '^PhysXContactNative_patch_(match|history_match|rollout)$' --no-tests=error
```

世界碰撞和其他路由的接触继续由 Bullet 提供。TGS 选中对可按需附加 PATCH 切向求解，保持顺序 3 的纯硬法向调用方式。扭转、柔顺、树 link 接触及原版场景几何、PCM 和 CCD 属于后续阶段。 [配置与接口](../../../../docs/physx-integration/contact-patch-phase4.md)
