# 接触公共合同与固定输入对照验收

2026-12-02，4090。原版为 PhysX 5.6.1 CPU TGS，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。 [工具链与源码摘要](environment.txt)

| 构建 | 通过 | 验证范围 |
|---|---:|---|
| 双精度 Release | 148/148 | 接触合同 4 组、普通关节、关节树、公共接口及 Bullet 动力学。 [结果](double/ctest.log) · [命令](double/commands.log) |
| 单精度 Release | 51/51 | 接触合同与关节树回归。 [结果](float/ctest.log) · [命令](float/commands.log) |
| ASan／UBSan Debug | 77/77 | 接触合同、关节树、公共接口与普通关节 TGS。 [结果](sanitizer/ctest.log) · [命令](sanitizer/commands.log) |
| PhysX CPU SDK 对照 | 37/37 | 接触 7 组与既有关节树 30 组。 [结果](native/ctest.log) · [命令](native/commands.log) |

每组保留配置、构建、CTest 日志和 JUnit XML。三组生产合同构建均关闭 SDK 对照与原版桥接。

## 固定输入工况

- **端点与硬法向**。动–静质量 2 的入射速度 −3 产生法向冲量 6。动–动和运动学端点与解析速度匹配。物体上限 0.75、逐点覆盖 2 和零上限分别得到 0.75、2 和无接触块。局部质量与惯量缩放、法向目标速度和去穿透限速均独立核对。
- **回弹与预测**。以 `restDistance` 为零间隙时，入射速度 −4、回弹系数 0.5 的源版有限子步末速度为 1.98719978，与 4+4 迭代的递推相符。正间隙未闭合工况冲量为零。闭合工况在 0.01 的间隙边界制停。
- **PATCH 与扭转**。粘着工况的两轴速度和位移匹配加上强摩擦偏置的有限迭代递推。滑动工况切向速度从 (3, 4) 降为 (2.52, 3.36)。单锚点最小扭转半径 0.2 将角速度 4 降至 3.84。双锚点工况对半径开关输出一致。
- **柔顺与历史缓存**。力式弹簧的轻、重体末速分别为 0.0501652 和 −0.231494。加速度式在两种质量下都得到约 0.0501652。持久锚点在人为引入 0.006 的漂移后产生切向纠正。显式目标标记使历史锚点失效。

原版工况均使用固定接触点及刚体状态。原版位姿、速度、法向冲量、接触块大小和缓存状态见 native CTest 日志的 `native_case=` 记录。生产合同的 Articulation 端点与有序键已做结构验收，动态扩展行对照属于接触顺序 7。

## 修改文件

| 层次 | 文件 |
|---|---|
| 构建与公共输入 | `src/BulletDynamics/ConstraintSolver/btPhysXContactInput.h/.cpp` 和 `src/BulletDynamics/CMakeLists.txt` |
| 后端公共状态 | 同一实现中的 `btPhysXContactPatchState` 和 `btPhysXContactPatchCache` |
| 求解层对照与测试 | `test/PhysXContact/native_contact_fixture.h/.cpp`、`test_physx_contact_input.cpp`、`test_physx_contact_native.cpp`、`CMakeLists.txt`，以及 `test/CMakeLists.txt` |
| 接手与使用 | `docs/physx-integration/HANDOFF.md`、`public-interfaces.md`、`contact-input-phase1.md` |

## 重跑

```bash
CTEST=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
BUILD=/home/ai/wangky/physics/bullet_p/build/contact-contract-phase1-20261202-v1
"$CTEST" --test-dir "$BUILD/double" --output-on-failure -R '^PhysXContactInput_' --no-tests=error
"$CTEST" --test-dir "$BUILD/native" -V -R '^PhysXContactNative_' --no-tests=error
```

运行世界的接触仍由 Bullet 构建、准备与求解。迁入的硬法向算子将在顺序 2 消费同一份公共输入，并与本轮固定输入的 SDK 基准比较。 [合同和用法](/home/ai/wangky/physics/bullet_p/docs/physx-integration/contact-input-phase1.md)
