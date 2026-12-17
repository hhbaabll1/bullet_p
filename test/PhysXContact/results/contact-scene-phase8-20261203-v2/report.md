# 顺序 8 场景原生接触构建验收

4090，2026-12-03。PhysX 5.6.1 基准的提交为 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。CMake、编译器、源代码摘要及 vendored 文件清单摘要见环境记录。 [environment.txt](environment.txt)

## 结果

| 配置 | 通过 | 原始记录 |
|---|---:|---|
| Release 双精度，无 SDK | 197/197 | [命令](double/commands.log) · [CTest](double/ctest.log) · [JUnit](double/ctest.xml) |
| Release 单精度，无 SDK | 100/100 | [命令](float/commands.log) · [CTest](float/ctest.log) · [JUnit](float/ctest.xml) |
| Debug 双精度，ASan 与 UBSan | 126/126 | [命令](sanitizer/commands.log) · [CTest](sanitizer/ctest.log) · [JUnit](sanitizer/ctest.xml) |
| 原版 PhysX SDK 对照 | 48/48 | [命令](native/commands.log) · [CTest](native/ctest.log) · [JUnit](native/ctest.xml) |
| 关闭原生几何模块 | 20/20 | [命令](disabled/commands.log) · [CTest](disabled/ctest.log) · [JUnit](disabled/ctest.xml) |

## 场景证据

- 两球表面初始正间隙 `0.18`，两端 contactOffset 和 restOffset 分别合成 `0.22` 和 `0.05`。狭相生成一点并进入 TGS，超过 `0.22` 后移除。
- 同一刚体同时参与 Bullet 和 TGS 接触时，两种法向各一行。切换到全合格对 TGS 后，Bullet 为零行，TGS 为两行。Articulation 世界覆盖 link 自主场景接触，以及同一个刚体与 link 的原生接触和与地面的 Bullet 接触。
- 投机 CCD 分别产生 `0.2` 的线速度扩张与 `0.173205` 的角速度扩张。两种情况下静止偏移保持作者参数。
- 盒与三角网格边角的 12 个源点均进入准备与求解。Bullet 调度标记含四点，完整反馈有 12 个冲量索引。回调能读取原四个三角形的材料索引。
- 胶囊的轴、非零平面常数、凸包 cooking 与高度场三角形路径均由场景驱动。两种柔顺法向、PATCH 和扭转使用同一条场景输入路径。
- 修改回调验证目标速度、质量／惯量缩放、逐点 cap、忽略和非法参数拒绝。Trigger 使用 overlap 生成进入和离开，不支持的 Trigger 几何对不会产生接触行。
- SDK 用同一组盒位姿独立运行 `PxGenerateContacts`。24 帧中有 4 帧无接触，保留 80 点。位置、法线和分离的最大绝对差为 `2.98023e-07`。原版 TGS 接触和关节树对照纳入同一组回归。

## 复跑与边界

构建 `Test_PhysXContactScene` 后运行 `ctest -R '^PhysXContactScene_'`。独立原版测试构建 `Test_PhysXContactSceneNative`，运行 `ctest -R '^PhysXContactSceneNative_'`。每列命令日志含完整 CMake 和 CTest 参数。本次仅在 4090 Linux 验证。

首轮 sanitizer 在两个网格释放用例定位了源版 `RefCountableExt` 的向下转换问题。内置源码现通过实际 `PxRefCounted` 对象访问同一字段，保持原引用计数和析构行为。最终组再次运行相同 sanitizer，保留了首轮原始日志。 [首轮 CTest](../contact-scene-phase8-20261203-v1/sanitizer/ctest.log)

Bullet 提供世界、宽相、岛和所选 Bullet 接触／约束。支持的离散形状对可完全通过源版 CPU PCM 构建和迁入的 TGS 准备、求解。PhysX sweep CCD、专用高度场逻辑、ConvexCore、自定义几何、原版 SIMD 求解块及完整 `PxScene` 报告协议仍有差异。 [使用方式和完整边界](../../../../docs/physx-integration/contact-scene-phase8.md) · [测试源码](../../test_physx_contact_scene.cpp)
