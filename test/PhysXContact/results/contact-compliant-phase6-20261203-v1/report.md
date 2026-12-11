# 两种刚体柔顺法向接触　顺序 6 验收

2026-12-03 在 4090 验收。原版 PhysX 5.6.1 固定为 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。力式、加速度式和硬法向共用刚体响应、子步状态与冲量写回，PATCH 复用法向载荷。 [编译器与源码校验和](environment.txt) · [接口与源版合同](../../../../docs/physx-integration/contact-compliant-phase6.md)

## 通过结果

| 配置 | CTest 通过 | 新增 | 构建和测试证据 |
|---|---:|---:|---|
| 双精度 Release，无 SDK | 179/179 | 5 | [命令](double/commands.log) · [CTest](double/ctest.log) · [XML](double/ctest.xml) |
| 单精度 Release，无 SDK | 82/82 | 5 | [命令](float/commands.log) · [CTest](float/ctest.log) · [XML](float/ctest.xml) |
| 双精度 Debug，ASan／UBSan | 108/108 | 5 | [命令](sanitizer/commands.log) · [CTest](sanitizer/ctest.log) · [XML](sanitizer/ctest.xml) |
| 原版 PhysX SDK，含接触与 Articulation 对照 | 45/45 | 2 | [命令](native/commands.log) · [CTest](native/ctest.log) · [XML](native/ctest.xml) |

四个配置均按测试名覆盖顺序 5 的对应套件。新增无 SDK 用例覆盖材料混合、两种质量响应、预测阻尼的严格闭合边界、位置和速度轮、冲量限幅、溢出失败保持写回，以及两个世界分别混用与全合格对走 TGS。既有路由资格测试增加了 Bullet 流形负回弹的回退检查。ASan／UBSan 日志无诊断。 [顺序 5 结果](../contact-torsional-phase5-20261203-v1/report.md) · [本次双精度日志](double/ctest.log)

解析算例中，两种质量的力式末速度分别为 `−0.345283` 和 `−0.790332`，加速度式均为 `−0.363380`。随入射速度跨过预测闭合阈值，分离状态的有效阻尼从 `0` 切换到 `16`。四次位置迭代加三次速度迭代的未限幅累计冲量为 `1.41253`，加 `0.3` 的点上限后，冲量限在 `0.3`。同世界用例用法向动量账目验证 PhysX 柔顺接触与原生 Bullet 柔顺地面确实影响同一刚体，另检查切向、扭转界均使用柔顺法向载荷。 [解析与混合数值](double/ctest.log)

SDK 对照有十二组法向单步、两组带 PATCH 与扭转的单步，以及两种柔顺各一组 48 步轨迹。法向单步最大位置差约 `2.10e−9`、线速度差 `1.74e−7`、角速度差 `1.16e−7`、法向冲量差 `1.80e−7`。连续轨迹的最大位置差约 `1.16e−6`，最大角速度差约 `4.29e−5`，处于沿用的 `5e−5` 阈值内。连续测试每步从参考端的步首位姿提供同一接触点流，双方分别积分自己的刚体状态。 [原版对照日志](native/ctest.log)

## 文件和层次

| 层次 | 改动 |
|---|---|
| 约束构建 | 复用 `btPhysXContactInput` 既有有效材料、分离量、源点索引和冲量上限合同。世界在逐对设置中接收柔顺材料，沿用 Bullet 流形。 [btPhysXContactRouting.h](../../../../src/BulletDynamics/Dynamics/btPhysXContactRouting.h) · [btPhysXContactRouting.cpp](../../../../src/BulletDynamics/Dynamics/btPhysXContactRouting.cpp) |
| 后端准备 | 将力式和加速度式转换为行速度乘子、分离量偏置系数及 patch 上界。复用冻结质量、惯量和锚点。 [btPhysXHardContactTgs.h](../../../../src/BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h) · [btPhysXHardContactTgs.cpp](../../../../src/BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.cpp) |
| 求解和回写 | 在同一法向迭代更新软冲量并将载荷交给 PATCH。新增完整固定输入法向入口及分阶段准备方法，两个世界通过共用路由用同一求解块。文件同上。 |
| 测试 | [固定输入与分阶段](../../test_physx_hard_contact_tgs.cpp) · [同世界](../../test_physx_contact_hybrid.cpp) · [原版对照](../../test_physx_contact_native.cpp) · [CTest 注册](../../CMakeLists.txt) |
| 文档 | [HANDOFF](../../../../docs/physx-integration/HANDOFF.md) · [公共接口](../../../../docs/physx-integration/public-interfaces.md) · [分类矩阵](../../../../docs/physx-integration/inventory/classification-matrix.md) · [参数合同](../../../../docs/physx-integration/inventory/parameter-contracts.md) · [硬法向](../../../../docs/physx-integration/contact-hard-normal-phase2.md) · [同世界](../../../../docs/physx-integration/contact-hybrid-phase3.md) · [PATCH 切向](../../../../docs/physx-integration/contact-patch-phase4.md) · [扭转摩擦](../../../../docs/physx-integration/contact-torsional-phase5.md) · [柔顺法向](../../../../docs/physx-integration/contact-compliant-phase6.md) |

## 在 4090 重跑专项

```bash
CTEST=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
BUILD=/home/ai/wangky/physics/bullet_p/build/contact-compliant-phase6-20261203-v1
for mode in double float sanitizer; do
    "$CTEST" --test-dir "$BUILD/$mode" -V --no-tests=error \
        -R '^PhysX(HardContactTgs|ContactHybrid)_compliant_'
done
"$CTEST" --test-dir "$BUILD/native" -V --no-tests=error -R '^PhysXContactNative_compliant_'
```

完整回归的配置、构建和执行命令见上表。独立构建关闭 SDK，参考组开启 `BUILD_PHYSX_CONTACT_ORACLE` 并链接固定 SDK。文档中的固定输入与同世界示例在无 SDK 构建重新编译并执行。 [交付验证](handoff-verification.log)

## Bullet 路径和后续范围

Bullet 继续负责碰撞检测、流形、默认材料，以及分到 Bullet 的刚体和树 link 接触求解。Bullet 原生刚度／阻尼或定制 CFM／ERP 保留相应 Bullet 路径。刚体 TGS 使用明确配置的有效 PhysX 柔顺材料。原版场景狭相、材料采样、PCM、CCD、SIMD 批布局，以及含树 link 的柔顺准备与整树接触响应，属于后续范围。 [可用模式与边界](../../../../docs/physx-integration/contact-compliant-phase6.md)
