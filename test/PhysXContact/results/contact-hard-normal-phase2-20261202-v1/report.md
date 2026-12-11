# 刚体硬法向接触迁移验收

2026-12-02，4090。源版为 PhysX 5.6.1 CPU TGS，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。本轮使用独立的构建与结果目录。 [工具链与被测文件摘要](environment.txt)

| 构建 | 通过 | 验证范围 |
|---|---:|---|
| 双精度 Release | 153/153 | 5 项硬法向专项与 148 项接触合同、普通关节、关节树、公共接口及 Bullet 动力学回归。 [日志](double/ctest.log) · [命令](double/commands.log) |
| 单精度 Release | 56/56 | 硬法向、接触公共合同和关节树。 [日志](float/ctest.log) · [命令](float/commands.log) |
| ASan／UBSan Debug | 82/82 | 硬法向、接触公共合同、关节树、公共接口及普通关节 TGS。 [日志](sanitizer/ctest.log) · [命令](sanitizer/commands.log) |
| PhysX CPU SDK 对照 | 38/38 | 接触 8 项及既有关节树 30 项。 [日志](native/ctest.log) · [命令](native/commands.log) |

各构建目录对应的结果子目录含配置日志、编译日志、CTest 日志及 JUnit XML。双精度、单精度和 ASan／UBSan 构建关闭 PhysX SDK 对照和桥接。

## 刚体硬法向专项

| CTest 用例 | 核对内容 |
|---|---|
| `PhysXHardContactTgs_endpoints` | 动–静、动–动、动–运动学端点的解析法向冲量分别为 6、16/3、8。 |
| `PhysXHardContactTgs_prediction` | 0.01 间隙的慢速接近冲量为零，快速接近在间隙边界停止。去穿透上限 0.2 影响位置推进，速度阶段移除该位置偏置。 |
| `PhysXHardContactTgs_limits` | 零上限剔除，逐点覆盖上限和物体默认上限分别写回 1 和 0.25。覆盖 0 次速度迭代、空点流，以及拒绝柔顺输入后的输出完整性。 |
| `PhysXHardContactTgs_staged` | 两对接触逐轮交换中间刚体速度，位置轮结束统一推进，两对法向冲量都为 3。重复超额求解及刚体重初始化后的旧块均拒绝。 |
| `PhysXHardContactTgs_patch_layout` | 非相邻点段关联后源索引顺序为 2、0、1。覆盖 32 组容量和超过单组行数上限的错误状态。 |

## 源版同输入对照

`PhysXContactNative_hard_normal_match` 对照 15 个独立单步工况，步长为 1/60 秒，按工况测试 1 至 12 个位置子步及 1 至 4 个速度迭代。包含静态、动态、运动学带角速度和目标速度端点，未闭合及闭合的正间隙，数种回弹门限、去穿透上限、点限幅和剔除、旋转各向异性惯量、接触重排、offsetSlop 及零响应。原有 7 项 SDK 接触用例继续按原工况运行。

另有一段 24 步平面接触序列。每步先从源版帧初位姿取得点流，两个后端消费同样的点流，并在输入速度中各自应用同样的重力增量。各自的位姿／速度连续传到下一步，接触点流为共享输入。单步与序列工况都隔离了摩擦求解。

| 比较量及误差度量 | 15 个单步和 24 步序列的最大误差 | 24 步序列的最大误差 |
|---|---:|---:|
| COM 位置差的长度 | `5.3946828e-08` | `5.3946828e-08` |
| 旋转矩阵逐列差的长度 | `3.54718627e-08` | `8.43184446e-09` |
| 线速度差的长度 | `1.14907855e-06` | `1.30602347e-08` |
| 角速度差的长度 | `1.47984557e-06` | `7.79407719e-08` |
| 逐行法向冲量绝对差 | `1.14907855e-06` | `3.33786011e-08` |

所有工况的断言阈值为 `5e-5`。逐工况的结果见 SDK 日志里的 `hard_parity=` 记录。 [SDK 日志](native/ctest.log)

## 修改文件与层次

| 层次 | 文件 |
|---|---|
| 约束构建 | 复用顺序 1 的 `btPhysXContactInput.h/.cpp` 和源索引，硬法向入口消费已有接触帧。 |
| 后端准备、子步求解及写回 | `src/BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h/.cpp`，注册在 `src/BulletDynamics/CMakeLists.txt`。 |
| 测试及 SDK 对照 | `test/PhysXContact/test_physx_hard_contact_tgs.cpp`、`contact_test_fixture.h`、`native_contact_fixture.h`、`test_physx_contact_native.cpp`、`CMakeLists.txt`。 |
| 用法与接手 | `docs/physx-integration/contact-hard-normal-phase2.md`、`contact-input-phase1.md`、`public-interfaces.md`、`HANDOFF.md`，以及本报告。 |

## 重跑专项

```bash
CTEST=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
BUILD=/home/ai/wangky/physics/bullet_p/build/contact-hard-normal-phase2-20261202-v1
"$CTEST" --test-dir "$BUILD/double" --output-on-failure -R '^PhysXHardContactTgs_' --no-tests=error
"$CTEST" --test-dir "$BUILD/native" -V -R '^PhysXContactNative_hard_normal_match$' --no-tests=error
```

源版对照通过 PhysX Immediate Mode 使用单精度标量接触块，迁入算子使用 `btScalar`。两个运行世界仍由 Bullet 负责碰撞和接触。顺序 3 接入接触对路由与同世界速度交换，后续阶段接入摩擦、柔顺、Articulation 接触及原版几何和 PCM。 [API 和源版差异](../../../../docs/physx-integration/contact-hard-normal-phase2.md)
