# 接触实施顺序 9 · 完整双路径验收

> 2026-12-15 同场景三路复核见[顺序 17](native-three-path.md)。33 个场景共用输入，混合与全 TGS 的求解路由均已核验。按统一累计冲量阈值，单精度全 TGS 对原版通过 33/33，双精度通过 32/33，剩余树关节摩擦近静止段的差异。

> 2026-12-15 更新。两个集成世界已接入 CPU sweep CCD。场景／对象／接触对开关、多轮推进、重扫、修改和事件见[缺项顺序 13](native-sweep-ccd.md)。下文有关 sweep 缺项的说明属于当时的验收范围。

> 2026-12-15 更新。原生 CPU 场景现支持 PCM 与非 PCM 两种狭相。创建选项、局部缓存失效及独立 SDK 对照见[缺项顺序 12](native-contact-legacy.md)。下文保留原阶段记录。

> 2026-12-14 更新。逐叶设置和过滤见[缺项顺序 10](shape-pair-lifecycle.md)，原生高度场、ConvexCore、Custom、SDF 网格与双路径验收见[缺项顺序 11](native-contact-geometry.md)。下文保留原阶段的验收记录。

本轮验收范围为分类表第 38–41 行的刚体与迁入 Articulation CPU 接触，包括硬法向、两种柔顺法向、PATCH 切向及扭转。项目端分别运行同世界混合和所有合格对使用迁入 CPU TGS。独立对照使用 PhysX 5.6.1 固定提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb` 的 `PxScene` CPU TGS。 [场景输入合同](contact-scene-phase8.md) · [结果与日志](../../test/PhysXContact/results/contact-dual-acceptance-phase9-20261203-v2/report.md)

## 测试协议

每个项目场景使用相同几何、材料、惯量、初态与时间步。固定步长为 1/128 s，迁入 TGS 使用 8 次位置迭代和 2 次速度迭代，参与混合的 Bullet 使用 10 轮。业务对象从同一个世界步进；普通刚体路径的 Bullet 行数与 TGS 行数分别核对。平台的混合路径使用原生 Bullet Fixed，全 TGS 路径使用已迁入的 Fixed，两者使用相同锚点。定量场景保持动态对象活跃。 [测试场景](../../test/PhysXContact/test_physx_contact_acceptance.cpp) · [共享初态和探针](../../test/PhysXContact/contact_acceptance_fixture.h)

| 场景 | 子步数／每路径 | 判定 |
|---|---:|---|
| 三层箱堆 | 768 | 逐帧核对 Bullet／TGS 行和回写，记录最大穿透、尾段高度、速度及平均支撑载荷。混合路径的地面接触为 Bullet，层间为原生 PCM 与 TGS。 |
| 硬与柔顺材料 | 512 | 预测闭合与未闭合两种回弹输入，力式与加速度式平衡高度、法向载荷、切向冲量和扭转角动量。单锚时存在扭转行，转为双锚后继续解 PATCH 切向。 |
| 运动学平台与普通关节 | 256 | 验证运动学端点进入接触帧，平台摩擦带动连有负载的刚体。检查关节后端、锚点误差、切向冲量和最终速度。 |
| Articulation 场景 | 64 加 1 次恢复步 | 同树非相邻 link 与跨树根 link 使用原生场景接触。独立刚体支撑对提供 Bullet 混用。核对树身份、传递冲量、整树动量及归档重建后的接触。 |
| 生命周期 | 5 | 带有效几何修改、质量缩放、cap 和目标速度的接触，在接触期间切 TGS→Bullet→TGS。核对事件、Trigger 纯检测、响应与强摩擦参数恢复。 |

源版跑相同的静止偏移、三层箱堆和材料输入，各自独立积分。逐帧对照位置、符号不变的四元数差范数、线／角速度、法向冲量和接触出现时刻。三层堆叠允许初期各自解算顺序带来的瞬态差异，并以全程位姿界与尾段平均载荷验收。柔顺材料还比较平衡高度和末段自旋。源版公开接触回调读取法向冲量，切向与扭转的数值证据来自项目反馈、姿态／速度对照和既有固定输入专项。 [独立 SDK 测试](../../test/PhysXContact/test_physx_contact_scene_oracle.cpp) · [源版接触报告](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/docs/AdvancedCollisionDetection.html#extracting-contact-information)

## 三层的验收证据

| 层次 | 证据 |
|---|---|
| 约束构建 | 检查场景帧的两端身份、原始点序、修改后的坐标／法线／分离和报告生命周期。顺序 8 的 CTest 保留正间隙、投机 CCD、网格／面材料、复合形状和全点流用例。 |
| 后端准备 | 检查逐对后端、活跃流形唯一性、法向行数、冲量上限、切向锚点数和扭转行门限。全 TGS 场景检查 Bullet 行及回退数，主动测试后端切换的窗口按实际配置判定。 |
| 求解与回写 | 检查 TGS 完整点流的反馈与可见标记一致，记录两种后端共享刚体、地面载荷、滑动和自旋、关节锚点、整树动量。另有原版场景独立积分及旧 Immediate Mode 固定点流回归。 |

## 接触条目覆盖

下表记录本轮综合场景和同次构建执行的既有专项。完整用例名见 CTest/JUnit。 [分类矩阵](inventory/classification-matrix.md)

| 条目 | 场景或专项 |
|---|---|
| K-NORMAL | 堆叠载荷、Articulation；`HardContactTgs_endpoints`、`Native_hard_normal_match`、`Native_extended_endpoint_match` |
| K-FRICTION-STATIC | 运动学平台、堆叠；`PatchContactTgs_coulomb`、`PatchContactTgs_anchor_layout` |
| K-FRICTION-DYNAMIC | 材料场景的滑动与冲量平衡；`Native_patch_match`、`Native_patch_rollout` |
| K-RESTITUTION | 材料场景及原版的两种回弹初态；`Native_restitution_prediction` |
| K-COMPLIANT-FORCE | 力式平衡高度、法向载荷；`HardContactTgs_compliant_damping`、`Native_compliant_match` |
| K-COMPLIANT-ACCEL | 加速度式平衡高度、法向载荷；`HardContactTgs_compliant_modes`、`Native_compliant_patch_match` |
| K-COMBINE | `ContactInput_materials` 的组合优先级与刚柔分支、`Scene_mesh_stream` 的逐面材料、场景硬回弹与两种柔顺 |
| K-DISABLE-FRICTION | 硬回弹无切向冲量；`ContactInput_materials`、`PatchContactTgs_coulomb` |
| K-STRONG-FRICTION | 生命周期目标开关；`PatchContactTgs_cache_lifecycle`、`Native_patch_history_match` |
| K-TORSIONAL | 单／双锚有效行、角动量；`Native_torsional_match`、`Native_extended_patch_match` |
| K-OFFSETS | 原版正静止偏移、场景正间隙及两种回弹；`Scene_positive_gap`、`HardContactTgs_prediction` |
| K-TARGET | 生命周期有序相对目标；`PatchContactTgs_target_velocity`、`ContactHybrid_kinematic_params` |
| K-MODIFY | 生命周期的位置、法线、分离和参数修改；`Scene_modify_filter` 的非法输入拒绝 |
| K-IMPULSE | 生命周期逐点 cap；`Scene_modify_filter` 的忽略和校验、`HardContactTgs_limits` 的上限 |
| K-MASS-SCALE | 生命周期两端有效质量／惯量；`ContactInput_endpoints`、`Native_hard_normal_match` 与 `Native_extended_endpoint_match` |
| K-CCD | `Scene_speculative_ccd`、`Scene_fallback`。原版投机距离接入，sweep 使用 Bullet 回退。 |
| K-FILTER | 生命周期事件、Trigger 和切换；`Scene_trigger`、`ContactHybrid_extended_self_collision` |

## 复跑与范围

4090 上整套复跑使用 [run_contact_acceptance.sh](../../test/PhysXContact/run_contact_acceptance.sh)。输入一个新的结果目录和构建目录。完整命令和五种配置的日志位于正式结果目录。只跑新增的两种无 SDK 路径时，在已配置 `BUILD_PHYSX_SCENE_GEOMETRY=ON` 的构建中编译 `Test_PhysXContactAcceptance`，运行 `ctest -R '^PhysXContactAcceptance_'`。源版场景对照使用 `BUILD_PHYSX_CONTACT_ORACLE=ON` 与固定 SDK，编译 `Test_PhysXContactAcceptanceNative`，运行 `ctest -R '^PhysXContactAcceptanceNative_'`。 [正式报告与复跑命令](../../test/PhysXContact/results/contact-dual-acceptance-phase9-20261203-v2/report.md)

Bullet 负责世界、宽相、岛、休眠及指定的 Bullet 接触和约束。未支持的形状或响应按顺序 8 的策略由 Bullet 处理。源版 sweep CCD、专用高度场、ConvexCore、自定义几何、SIMD／GPU 和完整 `PxScene` 报告调度仍是差异项。树归档保存拓扑和动力学状态。场景形状与后端由应用重新登记，PCM 和 PATCH 缓存重新构建。本轮独立场景对照覆盖刚体，Articulation 数值对照使用既有源版固定输入专项。 [支持范围和回退合同](contact-scene-phase8.md)
