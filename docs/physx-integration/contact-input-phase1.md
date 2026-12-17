# 接触迁移顺序 1：公共合同与固定输入对照

覆盖《约束分类_标红》C38–C40 的公共输入。本阶段基准为 PhysX 5.6.1 CPU TGS，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。

## 约束构建

`btBuildPhysXContactFrame` 接收已生成的接触点、两个有序端点和步序号。构建结果独立拥有输入和保留点到原始点的索引。检查失败时保留原输出。端点标识复用 `btConstraintObjectRef`，可表示静态、动态和运动学刚体，以及树根与 link。调用方以同一步序号通过已有 `btConstraintFrameSnapshot` 提供端点状态。

| 字段 | 合同 |
|---|---|
| 形状 ID 与 revision | 每个端点通过对象引用、稳定 shape ID 及 revision 标识。复用对象或修改其形状、材料和接触策略时，推进 revision 或显式使缓存失效。法线和局部锚点跟随有序端点。 |
| 位置、法线、分离量 | 世界坐标接触位置及从端点 1 指向端点 0 的单位法线。有符号分离量使用源版符号。为预测接触或输入覆盖保留正分离量。形状特征索引为可选的无符号整数。 |
| 偏移和半径 | 两个 contactOffset 求和用于接触距离，两个 restOffset 求和用于求解基准距离。两个扭转半径字段与 offsetSlop 分别取端点较大值。偏移、分离量和半径均为长度单位。 |
| 冲量和响应 | 无逐点覆盖时取两个物体级冲量上限的较小值。显式逐点上限替换这个默认值，零上限剔除该点。保留端点独立逆质量与逆惯量缩放、最大去穿透速度及推测接触分离上限。 |
| 材料 | `btCombinePhysXContactMaterials` 兑现形状／面材料的四种组合模式和各字段优先级。负 restitution 表示刚度。硬／柔材料选负 restitution 和较大阻尼，力／加速度两种柔顺配对时选加速度式刚度和阻尼。支持已合成的逐点材料直接输入。 |
| 目标速度和摩擦 | 目标速度为世界向量。目标速度标记属于整个流，未创建行的点仍可带来该标记。显式零目标也可设标记。该流的历史强摩擦锚点随之禁用。 |
| 准备参数 | 默认回弹速度阈值为 `0.2 * speedScale`。摩擦激活距离和关联距离分别为 `0.04 * lengthScale` 和 `0.025 * lengthScale`。回弹阈值的公共表示为正幅值，对照入口按源版以负值传入。 |

```cpp
btPhysXContactPairInput input;
input.m_step = 1;
input.m_endpoints[0].m_type = BT_PHYSX_CONTACT_DYNAMIC;
input.m_endpoints[0].m_shape = btPhysXContactShapeRef(1, btConstraintObjectRef(100, BT_CONSTRAINT_RIGID_BODY));
input.m_endpoints[1].m_shape = btPhysXContactShapeRef(2);
btPhysXContactPoint point;
point.m_normal.setValue(0, 1, 0);
point.m_separation = 0;
input.m_points.push_back(point);
btPhysXContactFrame frame;
const btConstraintStatus status = btBuildPhysXContactFrame(input, frame);
```

## 后端准备的数据与缓存

`btPhysXContactPatchCache` 保存每对接触可供下步相关匹配的记录。每条包含有效材料、每端 COM 局部法线、至多两个 COM 局部锚点、相对姿态和滑移失效标记。容量基准为源版的 256 点输入缓冲区和 32 个摩擦 patch。点缓冲容量与单个求解 patch 的行数由不同层管理。

同一有序键相邻步的 `previousPatches` 返回历史数据。分离、当前流禁用强摩擦、换序、revision 变化和步号跳过都使旧记录失去资格。求解成功后调用 `commit`，它过滤滑移、没有锚点、材料禁用摩擦或禁用强摩擦的记录，并拒绝旧步或重复提交。非法提交保留已有记录。当前流有目标速度时会跳过旧锚点并关闭锚点偏置。本帧新建的有效锚点可供下一帧读取，取决于下一帧的流标志。移除端点或切换后端时可在步间调用 `invalidate`。 [PATCH 相关与冲量算子](contact-patch-phase4.md)

## 求解层的固定输入基准

可选的 `Test_PhysXContactNative` 以同一个 `btPhysXContactFrame` 作为输入，使用原版的 `PxConstructSolverBodiesTGS`、`PxBatchConstraintsTGS`、`PxCreateContactConstraintsTGS`、`PxSolveConstraintsTGS` 与 `PxIntegrateSolverBodiesTGS`。夹具持有前一步的 SDK 摩擦缓冲，允许冷开始和持久 patch 用同样输入比较。覆盖三类刚体端点、逐点限幅、目标速度、质量／惯量缩放、去穿透、预测与回弹、PATCH 粘滑、扭转和两种柔顺模式。参考工况以刚体为端点，原版 Articulation 接触行的动态交叉对照在扩展接触阶段接入。

参考步使用 1/60 秒、4 个位置子步及 4 个速度迭代。输出包括位姿、速度、法向冲量、参考接触块大小和 patch 缓存状态。原版写回的冲量按原版 patch 顺序记录。共用接触帧的 `m_sourceIndices` 用于映射剔除前的点。参考测试对有限迭代的回弹和粘着按子步递推做数值验证。

生产库中的公共合同可在关闭 SDK 对照的构建中使用。独立硬法向、同世界路由和 PATCH 切向摩擦共用同一份接触帧。 [刚体硬法向 TGS](contact-hard-normal-phase2.md) · [同世界接触路由](contact-hybrid-phase3.md) · [PATCH 切向摩擦](contact-patch-phase4.md)

## 复现

已构建的结果可用以下命令重跑。完整配置与构建命令分别保存在验收目录中的 `commands.log`。

```bash
CTEST=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin/ctest
BUILD=/home/ai/wangky/physics/bullet_p/build/contact-contract-phase1-20261202-v1
"$CTEST" --test-dir "$BUILD/double" --output-on-failure -R '^PhysXContactInput_' --no-tests=error
"$CTEST" --test-dir "$BUILD/native" -V -R '^PhysXContactNative_' --no-tests=error
```

[正式验收报告](/home/ai/wangky/physics/bullet_p/test/PhysXContact/results/contact-contract-phase1-20261202-v1/report.md) · [原版 Immediate Mode 准备与求解](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/immediatemode/src/NpImmediateMode.cpp#L1386) · [原版接触提取和缓存读取](https://github.com/NVIDIA-Omniverse/PhysX/blob/7845321d31fa3619917ebe127ab5e08e73de0bdb/physx/source/lowleveldynamics/src/DyContactPrepShared.h)
