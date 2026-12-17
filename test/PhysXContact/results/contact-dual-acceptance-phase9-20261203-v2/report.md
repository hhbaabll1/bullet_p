# 接触双路径正式验收

4090，2026-12-03。覆盖第 38–41 行当前迁入的 CPU 接触路径。PhysX 参照为 5.6.1 提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。项目场景固定 1/128 s，TGS 使用 8 次位置与 2 次速度迭代，混合路径的 Bullet 使用 10 轮。源版对照以相同初态独立积分。 [配置与 SHA-256](environment.txt) · [覆盖矩阵和边界](../../../../docs/physx-integration/contact-dual-acceptance-phase9.md)

## 结果

| 构建 | 通过 | 原始记录 |
|---|---:|---|
| 双精度 Release，无 SDK | 208/208 | [命令](double/commands.log) · [日志](double/ctest.log) · [JUnit](double/ctest.xml) |
| 单精度 Release，无 SDK | 110/110 | [命令](float/commands.log) · [日志](float/ctest.log) · [JUnit](float/ctest.xml) |
| 双精度 Debug，ASan／UBSan | 136/136 | [命令](sanitizer/commands.log) · [日志](sanitizer/ctest.log) · [JUnit](sanitizer/ctest.xml) |
| 固定 PhysX SDK 对照 | 51/51 | [命令](native/commands.log) · [日志](native/ctest.log) · [JUnit](native/ctest.xml) |
| 关闭场景几何模块 | 21/21 | [命令](disabled/commands.log) · [日志](disabled/ctest.log) · [JUnit](disabled/ctest.xml) |

双精度与单精度包含五组场景各自的两种项目路径。SDK 组新增三个独立 `PxScene` 用例，并复跑阶段 8 的 PCM 与固定输入算子。正式轨迹共核对 32,788 条逐步记录。首轮结果继续保存在独立目录，本次复跑将 JUnit 输出固定为绝对路径。 [首轮双精度日志](../contact-dual-acceptance-phase9-20261203-v1/double/ctest.log)

本轮源码改动集中在验收层。 `contact_acceptance_fixture.h/.cpp` 共用场景和构建、行、冲量探针， `test_physx_contact_acceptance.cpp` 跑项目两种路径， `test_physx_contact_scene_oracle.cpp` 跑独立源版。CTest 注册及复跑入口位于同目录。 [共享夹具](../../contact_acceptance_fixture.h) · [项目专项](../../test_physx_contact_acceptance.cpp) · [源版专项](../../test_physx_contact_scene_oracle.cpp) · [CTest 注册](../../CMakeLists.txt)

## 实测

| 指标 | 混合 | 全 TGS |
|---|---:|---:|
| 三箱堆叠 768 步的最大接触穿透 | 3.979 mm | 0.271 mm |
| 三箱堆叠尾段平均地面载荷 | 30 N | 30 N |
| 堆叠同时执行 Bullet／TGS 的步数 | 766/768 | 0/768 |
| 运动学平台与负载的最大锚点误差 | 0.871 mm | 0.486 mm |
| 跨树根接触首步冲量 | 1 N·s | 1 N·s |
| 同树根与非相邻滑动 link 首步冲量 | 0.666667 N·s | 0.666667 N·s |

两条路径的快速入射回弹峰值为 2.65078 m/s，远间隙球先进入预测接触而未触发回弹，两点均与独立 PhysX 场景一致。两种柔顺参数保持来源语义，力式与加速度式的尾段平均高度约 0.45942 m 与 0.48444 m，平均法向载荷均约 20 N。单锚扭转阶段累计约 1.4 N·m·s，与球的初始轴向角动量一致。滚动中出现第二个锚点后，继续求切向约束。 [混合材料数据](double/traces/materials-mixed.csv) · [全 TGS 材料数据](double/traces/materials-full.csv)

Articulation 场景覆盖三棵树及独立刚体接触。两种配置均验证同树、跨树身份和整树线动量。树二进制归档恢复并重新登记形状后，在相同闭合初态重建了同树接触和 0.666667 N·s 的冲量。接触场景缓存由运行世界重建。 [混合树轨迹](double/traces/articulation-mixed.csv) · [全 TGS 树轨迹](double/traces/articulation-full.csv)

生命周期用例确认相同对象对按实配从 TGS 切到 Bullet 再切回 TGS。目标速度、强摩擦门控、逐点 cap、质量缩放和触发器事件均有断言。 [混合反馈](double/traces/lifecycle-mixed.csv) · [全 TGS 反馈](double/traces/lifecycle-full.csv)

## 独立 PhysX 场景

| 用例 | 子步数 | 全 TGS 与源版最大位置差 |
|---|---:|---:|
| 正静止偏移 | 256 | 3.82×10⁻⁸ m |
| 三箱堆叠 | 768 | 4.32×10⁻⁴ m |
| 硬／柔材料 | 512 | 1.57×10⁻⁴ m |

三箱堆叠接触存在性逐帧一致。冲击瞬态的峰值差达到约 0.091 m/s 和 0.159 N·s，尾段支撑载荷的最大均值差约 0.00012 N。原始日志保留分物体的误差及判定。源版 CSV 中切向、扭转及求解行内部计数为占位值，应用对照读取姿态、速度及公开回调给出的法向冲量。 [静止偏移](native/traces/rest_offset-source.csv) · [堆叠](native/traces/stack-source.csv) · [材料](native/traces/materials-source.csv)

## 复跑

```bash
cd /home/ai/wangky/physics/bullet_p
TOOLS=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
export CMAKE_BIN="$TOOLS/cmake" CTEST_BIN="$TOOLS/ctest"
export PHYSX_SOURCE_ROOT=/home/ai/wangky/physics/PhysX CONTACT_BUILD_JOBS=5
bash test/PhysXContact/run_contact_acceptance.sh test/PhysXContact/results/contact-dual-recheck build/contact-dual-recheck
```

已有构建可直接运行 `ctest --test-dir <build> -R '^PhysXContactAcceptance_'`，独立源版用例使用 `ctest --test-dir <sdk-build> -R '^PhysXContactAcceptanceNative_'`。对应目标是 `Test_PhysXContactAcceptance` 和 `Test_PhysXContactAcceptanceNative`。 [验收脚本](../../run_contact_acceptance.sh)

验收覆盖当前支持的 CPU 场景接触。Bullet 负责宽相、岛、休眠、所选 Bullet 接触／约束和 sweep CCD 回退。PhysX sweep CCD、专用高度场、ConvexCore、自定义几何及原版 SIMD／GPU 与完整场景调度仍是源版差异。原版 `PxScene` 独立积分对照覆盖刚体；Articulation 由项目场景和源版固定输入对照提供证据。 [完整边界](../../../../docs/physx-integration/contact-dual-acceptance-phase9.md)
