# Articulation 扩展接触　顺序 7 验收

2026-12-03 在 4090 验收。PhysX 5.6.1 固定为 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。本次覆盖迁入树与动态／静态／运动学刚体、同树 link 和跨树 link 的标量 CPU TGS 扩展接触。硬法向、力式／加速度式柔顺、PATCH 切向及扭转共用现有接触合同与整树响应。 [构建环境与校验和](environment.txt) · [合同与接口示例](../../../../docs/physx-integration/contact-articulation-phase7.md)

## 结果

| 配置 | CTest 通过 | 新增 | 完整证据 |
|---|---:|---:|---|
| 双精度 Release，无 SDK | 186/186 | 7 | [命令](double/commands.log) · [CTest](double/ctest.log) · [XML](double/ctest.xml) |
| 单精度 Release，无 SDK | 89/89 | 7 | [命令](float/commands.log) · [CTest](float/ctest.log) · [XML](float/ctest.xml) |
| 双精度 Debug，ASan／UBSan | 115/115 | 7 | [命令](sanitizer/commands.log) · [CTest](sanitizer/ctest.log) · [XML](sanitizer/ctest.xml) |
| 原版 PhysX SDK，接触和 Articulation | 47/47 | 2 | [命令](native/commands.log) · [CTest](native/ctest.log) · [XML](native/ctest.xml) |

逐测试名核对四组均覆盖此前对应回归。原有 `articulation_bridge` 用例现在显式把它验证的 link–地面对配置为 Bullet，继续验收原来的混合路径。ASan／UBSan 日志无诊断。 [顺序 6 结果](../contact-compliant-phase6-20261203-v1/report.md)

- **固定输入。** 固定树与浮动树跨树冲量 `5.3319`，使用两端较大 link CFM `0.0125`。同树固定链的接触块反馈 `3.84`，两端空间冲量一起提交后整树动量和根位置保持。法向限幅 `0.05` 的扩展 PATCH 按预测载荷下界 `0.97561` 得到切向冲量 `0.390244` 和扭转角冲量 `0.0780488`。另核对运动学端点、迭代时钟与树步骤过期。 [双精度固定输入日志](double/ctest.log)
- **混合与全合格对 TGS。** 弹簧滑块 link 台架中，刚体–link 的 TGS 法向冲量为 `3`。混合方式的 Bullet 地面冲量为 `2`，全 TGS 方式的地面冲量为 `3`，两类约束共用滑块速度。跨树柔顺用不同的树迭代配置，运行世界选择 `3+3`，与固定输入逐步计算一致。开启和关闭同树碰撞后，流形按需创建、清除并重新创建。 [运行世界日志](double/ctest.log)
- **原版对照。** Immediate Mode 用同一固定点流验收十组工况，包括可动关节同树响应、跨树、运动学、逐端点缩放、回弹、两种柔顺及扩展 PATCH。对比两端和所有参与树 link，最大位置差约 `1.85e−8`，最大线速度差 `3.39e−6`，角速度差 `1.82e−7`，法向冲量差 `6.78e−6`，切向冲量差 `4.02e−8`。法向最大的差出现在运动学端点加 slop 的用例。扭转响应通过角速度和解析冲量界核对。 [原版固定输入日志](native/ctest.log)

## 修改文件与层次

| 层次 | 改动 |
|---|---|
| 约束构建 | 沿用有效接触帧与材料。运行世界解析已注册 collider 的树 ID 和 link，支持同树碰撞的步间开关。 [btPhysXContactRouting.h](../../../../src/BulletDynamics/Dynamics/btPhysXContactRouting.h) · [btPhysXContactRouting.cpp](../../../../src/BulletDynamics/Dynamics/btPhysXContactRouting.cpp) · [btPhysXArticulationDynamicsWorld.h](../../../../src/BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h) · [btPhysXArticulationDynamicsWorld.cpp](../../../../src/BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.cpp) |
| 后端准备 | 接触块添加 link 端点、扩展单位响应、CFM、预测载荷下界和扩展摩擦系数。内部关节和扩展接触共用 link CFM，按步缓存。 [btPhysXHardContactTgs.h](../../../../src/BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.h) · [btPhysXHardContactTgs.cpp](../../../../src/BulletDynamics/ConstraintSolver/btPhysXHardContactTgs.cpp) · [btPhysXArticulationInternal.cpp](../../../../src/BulletDynamics/Featherstone/btPhysXArticulationInternal.cpp) |
| 求解与写回 | 共用法向和 PATCH 迭代，整树接收块内累计空间冲量，同树同时处理两个端点。位置和速度轮共享树运动与 Bullet 行速度交换。 [btPhysXArticulationTgs.h](../../../../src/BulletDynamics/Featherstone/btPhysXArticulationTgs.h) · [btPhysXArticulationTgs.cpp](../../../../src/BulletDynamics/Featherstone/btPhysXArticulationTgs.cpp) |
| 固定输入、混合与 SDK | [固定输入夹具](../../extended_contact_fixture.h) · [独立验证](../../test_physx_extended_contact_tgs.cpp) · [世界回归](../../test_physx_contact_hybrid.cpp) · [原版 SDK 夹具声明](../../native_contact_fixture.h) · [原版 SDK 夹具实现](../../native_contact_fixture.cpp) · [原版同输入验收](../../test_physx_contact_native.cpp) · [CTest 注册](../../CMakeLists.txt) |
| 接手与合同 | [HANDOFF](../../../../docs/physx-integration/HANDOFF.md) · [公共接口](../../../../docs/physx-integration/public-interfaces.md) · [分类矩阵](../../../../docs/physx-integration/inventory/classification-matrix.md) · [对象合同](../../../../docs/physx-integration/inventory/object-matrix.md) · [扩展接触](../../../../docs/physx-integration/contact-articulation-phase7.md) |
| 既有文档导航 | [硬法向](../../../../docs/physx-integration/contact-hard-normal-phase2.md) · [接触路由](../../../../docs/physx-integration/contact-hybrid-phase3.md) · [PATCH](../../../../docs/physx-integration/contact-patch-phase4.md) · [扭转](../../../../docs/physx-integration/contact-torsional-phase5.md) · [柔顺](../../../../docs/physx-integration/contact-compliant-phase6.md) · [多刚体同世界混合](../../../../docs/physx-integration/articulation-hybrid-phase3.md) |

## 在 4090 重跑专项

```bash
CTEST=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
BUILD=/home/ai/wangky/physics/bullet_p/build/contact-articulation-phase7-20261203-v1
for mode in double float sanitizer; do
    "$CTEST" --test-dir "$BUILD/$mode" -V --no-tests=error \
        -R '^(PhysXExtendedContactTgs_|PhysXContactHybrid_extended_)'
done
"$CTEST" --test-dir "$BUILD/native" -V --no-tests=error -R '^PhysXContactNative_extended_'
```

完整配置、构建和回归命令均在各组 `commands.log`。SDK 只用于独立原版对照。文档的固定输入和同世界示例在无 SDK 的双精度库上实际编译并运行。 [交付验证](handoff-verification.log)

## Bullet 路径和后续范围

运行世界以 Bullet 做碰撞检测、材料默认值、流形、过滤和 Bullet 后端行。迁入的 Articulation 环境可逐对使用扩展 TGS。普通 Bullet MultiBody、带本地柔顺或 CFM／ERP 的 Bullet 流形及 CCD 对仍保留 Bullet 路径。固定输入对照复用同一接触流，源版几何生成、PCM／CCD、过滤器与场景材质采样、SIMD 批布局属于后续范围。 [扩展接触用法与范围](../../../../docs/physx-integration/contact-articulation-phase7.md)
