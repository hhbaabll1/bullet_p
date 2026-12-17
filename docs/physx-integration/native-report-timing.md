# 顺序 14 · 接触和断裂报告时序

> 2026-12-15 更新见[三板块复核顺序 9、10](native-events-capacity.md)。原有断裂、触发和接触顺序保持。预览在本页断裂报告前，休眠、唤醒在接触报告后。接触报告容量和固定上限影响可发送的记录，求解冲量不受影响。

2026-12-15，4090 的 `bullet_p`。依据 PhysX 5.6.1 CPU，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。入口覆盖 `btPhysXTgsDynamicsWorld` 和 `btPhysXArticulationDynamicsWorld`。公共结构、回调虚表和世界成员有变化，库和调用方都要重编。

## 每个实际子步发生什么

一次 `stepSimulation` 可以包含零个或多个固定子步。这里把一个实际子步对应到一次原版 `simulate / fetchResults`。报告只在有对应事件时发出。

| 顺序 | 项目实现 | 固定版依据 |
|---|---|---|
| 1. 约束构建 | `beginSceneReports` 记录子步序号以及运行策略施加外力前的刚体速度。离散检测记录叶子和 actor 身份、接触位姿、通知位及需要的额外数据。 | `ScShapeInteraction.cpp`、`ScContactStream.h` |
| 2. 后端准备 | 通过既有路由选择 Bullet 或 PhysX。保留源点索引，关联 TGS 反馈。关节树复用 link 的 COM 局部帧。普通刚体通过 `notifyComShift` 提供 actor 到 COM 的变换。 | `PxFiltering.h`、`PxSimulationEventCallback.h` |
| 3. 求解及采样 | 保留既有离散行、CCD 冲量和关节断裂判定。在 CCD 改写速度前按订阅条件采集离散 POST。各 CCD 轮独立记录碰前、碰后及撞击位姿。 | `ScCCD.cpp`、`PxsCCD.cpp` |
| 4. 过滤结算 | 写回后复制订阅的接触点和法向冲量，再轮询 `statusChange`。即使本轮抑制使流形被释放，已采集的点和冲量仍可用。 | `ScScene::endSimulation` |
| 5. 断裂 | 对本子步新断裂的每个约束分别调用一次 `onConstraintBreak`，参数 `count == 1`。自定义 connector 在通知阶段解析外部引用。 | `ScConstraintBreakage.cpp` |
| 6. 触发器 | `onTrigger` 收到本子步的触发器批次。触发器位于槽 0，移除位随槽位重排。 | `NpSceneFetchResults.cpp`、`ScScene::fireTriggerCallbacks` |
| 7. 接触 | 每个 actor 对一次 `onContact`，同一 actor 对内先处理离散新增，再处理离开，并保留 CCD 轮次。最后调用一次兼容接口 `onSceneEvents`，逐叶原始顺序不变。 | `ScScene::fireQueuedContactCallbacks`、`ScShapeInteraction::processUserNotificationAsync` |

两个世界复用一套分发逻辑。没有打开原生几何时仍可接收断裂通知。零子步不发报告，也不沿用上次的查询结果。失败子步不发布其未完成的接触批次。未启用原生场景时，如果导入的流形不满足 TGS 条件但已回退给 Bullet 求解，路由仍返回诊断，世界保留完成的子步与断裂事件。使用应用层对象时，在步进之外执行重绑、删除、切换后端或修复。

## 使用方法

场景接触需要 `BUILD_PHYSX_SCENE_GEOMETRY=ON`。以下监听器演示如何订阅并读取本子步数据。监听器生命周期必须覆盖注册期。

```cpp
#include "BulletDynamics/Dynamics/btPhysXContactRouting.h"
#include "BulletDynamics/Dynamics/btPhysXConstraintLifecycle.h"

struct Reports : btPhysXContactSceneCallbacks, btPhysXConstraintBreakListener
{
    int breaks = 0, triggers = 0, contactHeaders = 0;
    btScalar normalImpulse = 0;

    unsigned int filterPair(const btPhysXContactSceneShape&,
                            const btPhysXContactSceneShape&, bool trigger) override
    {
        if (trigger) return BT_PHYSX_SCENE_TRIGGER_DEFAULT;
        return BT_PHYSX_SCENE_CONTACT_DEFAULT | BT_PHYSX_SCENE_DETECT_CCD |
               BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_PERSISTS |
               BT_PHYSX_SCENE_NOTIFY_LOST | BT_PHYSX_SCENE_NOTIFY_CCD |
               BT_PHYSX_SCENE_NOTIFY_CONTACT_POINTS |
               BT_PHYSX_SCENE_PRE_SOLVER_VELOCITY | BT_PHYSX_SCENE_POST_SOLVER_VELOCITY |
               BT_PHYSX_SCENE_CONTACT_EVENT_POSE;
    }
    void onConstraintBreak(const btPhysXConstraintBreak*, int count) override
    {
        breaks += count;
    }
    void onTrigger(const btPhysXContactSceneEvent*, int count) override
    {
        triggers += count;
    }
    void onContact(const btPhysXContactReport& h) override
    {
        ++contactHeaders;
        for (int i = 0; i < h.m_pairCount; ++i)
        {
            const auto& e = h.m_pairs[i];
            for (int j = 0; j < e.m_reportPointCount; ++j)
                normalImpulse += e.m_reportPoints[j].m_impulse.length();
        }
    }
};

template<class World>
bool configure(World& world, Reports& listener, btCollisionObject& moving)
{
    auto& r = world.getContactRouting();
    btPhysXContactSceneParameters p;
    p.m_enableCcd = true;
    p.m_ccdMaxPasses = 3;
    if (!r.setSceneContactGeneration(true, p).isOk()) return false;
    if (!r.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true).isOk()) return false;
    btPhysXCcdBodySettings body;
    body.m_enableCcd = true;
    if (!r.setSceneCcdBodySettings(moving, body).isOk()) return false;
    r.setSceneCallbacks(&listener);
    return world.getConstraintLifecycle().setBreakListener(&listener).isOk();
}
```

- **合格接触对全 TGS**。新世界按上例配置，`moving` 为已注册动态刚体或 link 碰撞对象。已有世界需要清理原先设置的逐对 Bullet 覆盖。各关节的后端仍独立配置。
- **同世界混合**。另外用 `r.setPairBackend(a,b,BT_CONSTRAINT_BACKEND_BULLET)` 指定保留的 Bullet 对。该对继续通过 Bullet 流形读取，不另发一份 PhysX 接触报告。迁入的关节切换至 Bullet SI 适配时仍可收到断裂通知。
- 只需离散报告时可关闭 CCD。使用 `setSceneFilter` 时由有状态过滤器的 `filterShader` 或 `pairFound` 提供完整配对位。只查询不注册回调时，内置过滤的 `m_ccdPairFlags` 支持通知与额外数据位。自定义过滤完整替代内置位。
- `route.getSceneContactReports()` 查看最近一次完成的子步。`getSceneEvents()` 及 `onSceneEvents` 保留逐叶兼容流。两种视图来自同一批数据，统计时选一种，避免重复计数。`getBreakEvents()` 累计本次 `stepSimulation` 中各子步已发生的断裂。跨步保存时复制数值，勿保存借用指针。单独调用离散检测不分发求解后回调。

## 数据语义及实测差异

1. `m_substep` 从 0 开始。`m_contactPass` 的 0 为离散，1 至 N 为 CCD。`m_ccdContact` 仍是原命中数组索引，命中数组内 `m_pass` 从 0 开始。`m_pairFlags` 是请求位，`m_eventFlags` 是实际发生的通知位。CCD 首次接触同时标记 FOUND 和 CCD。固定版 CPU 的 `CONTACT_REPORT_EVENTS` 不含单独的 CCD 位，只设置 `NOTIFY_CCD` 不建立报告对。通常应同时订阅 FOUND 和 CCD。
2. 每个 actor 对只为每轮第一条请求额外数据的形状对记录一次索引，用 `h.m_pairs[h.m_extraDataIndices[k]]` 读取。`m_actorPose` 为世界 actor 位姿，`m_eventPose` 保留项目原来的世界 COM 位姿。按 `m_extraData` 检查数据有效位。触发和 LOST 不携带新点和速度采样。复合形状切换接触叶时，原版与项目均先报新叶 FOUND 再报旧叶 LOST，整个 actor 对保持接触。
3. 当场景开启 CCD，且有离散事件同时请求 POST 和 CCD 检测时，先保存离散报告的求解后速度。对照场景中，物体以 256 运动，先接触支撑面再撞墙，支撑面 POST 为 256，撞墙后为 0。支撑面去掉 CCD 检测位且无其他离散事件请求提前采样时，支撑面 POST 为 0。两种情况均与 SDK 相符。
4. 固定版 `PxsCCDContext::updateCCDEnd` 在达到配置的最后一轮时清空 `mCCD`。`postCCDPass` 读取 `getPreSolverVelocities()` 时得到零。项目的 `onContact` 和 `getSceneContactReports()` 保留这一行为。需要真实撞击前速度时读取 `getSceneCcdContacts()` 的 `m_preLinear` 和 `m_preAngular`，或逐叶兼容事件。三轮反弹的原版与项目均得到两个 actor 对报告，第一次和第三次撞击同一面墙，额外数据索引为 0 和 1。
5. `NOTIFY_CONTACT_POINTS` 控制点快照。每个点含位置、法向、分离量、面号、源索引及作用在槽 0 的法向冲量向量。离散点来自有效求解帧，按源索引配对，未求解的点冲量为零。专项用七个接触点验证流形标记数量不会截断报告，并单独验证三角网格面号。PATCH 锚点和扭转反馈仍经原查询接口读取。
6. `btPhysXConstraintBreak::feedback` 是断裂子步的反馈副本。Distance、Fixed 和其他普通关节共用 Bullet SI 行反馈发布。断裂后仅解除这条关节持有的碰撞屏蔽，其余约束或显式忽略仍生效。`repair()` 是项目扩展，原有普通关节屏蔽在下一实际子步检测前恢复。主动移除、替换或重新绑定会使相关借用记录失效。
7. 不同 actor 对间的绝对回调顺序和同一子步内多条断裂相互之间的次序不作为稳定 ID。删除与重新加入同一地址的 actor 使用不同的场景身份。回调阶段仅允许读取。没有实现 SDK 二进制压缩流、固定容量报告缓冲区溢出策略、异步分段 `fetchResults` 或 GPU 任务调度。固定版接触力阈值通知限定于 CPU PGS，未为 TGS 添加该功能。Bullet 继续管理世界、对象、离散宽相、岛和用户明确选定的 Bullet 行。

## 文件与验收

源文件位于 `src/BulletDynamics/`。`Dynamics/btPhysXContactScene.{h,cpp}` 和 `btPhysXContactRouting.{h,cpp}` 管理订阅、快照、分组和通知，`btPhysXSceneCcd.inl` 保留逐轮数据。`btPhysXConstraintLifecycle.{h,cpp}` 处理断裂通知、引用和屏蔽。`btPhysXTgsDynamicsWorld.cpp` 与 `Featherstone/btPhysXArticulationDynamicsWorld.cpp` 连接子步。`ConstraintSolver/btTypedConstraint.h`、`btDistanceConstraint.cpp`、`btPhysXFixedConstraint.cpp` 和 `btPhysXOrdinaryRigidJoint.cpp` 负责 SI 反馈。

`test/PhysXContact/` 中的 `report_fixture.h`、`test_physx_reports.cpp`、`test_physx_reports_native.cpp` 和 `CMakeLists.txt` 提供专项。原版对照单独创建 SDK CPU TGS 场景，比较回调类别顺序、数量、首末接触、移除、事件组合、点数、法向冲量大小、额外数据索引及运动轴速度和位置。不同 actor 对的内容按类别对齐。位置和速度绝对容差为 2×10⁻⁵，冲量总量为 0.002。

结果目录为 `test/PhysXContact/results/native-report-timing-20261215/validation-OPDd2g/`。原版与项目的逐场景输出并列保存在 `double/reports-native.log`。本轮首轮回归在 `validation-5Cir1f` 的 `PhysXContactHybrid_eligibility` 发现回退提示影响步进返回值。修复后已在两个世界的 `standalone_break` 中加入同子步回退与断裂共存检查。该次试跑和其他中间结果保留在各自目录，与正式验收、顺序 13、Kinova 历史结果分开保存。

| 验收范围 | 通过数 |
|---|---:|
| 改动前定向回归 | 376/376 |
| 报告专项，含 101 个项目用例和 25 个 SDK 原版对照 | 126/126 |
| 双精度 Release | 1234/1234 |
| 单精度 Release | 949/949 |
| ASan 和 UBSan | 786/786 |
| 关闭原生场景几何 | 59/59 |

专项已计入相应回归组。单精度报告程序独立链接。原版 SDK 不提供 RTTI，SDK 驱动沿用关闭 vptr 的设置，项目库仍接受消毒器检查。

在服务器 `bullet_p` 根目录复验。

```bash
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-report-timing-20261215/double
"$C/cmake" --build "$B" --target Test_PhysXReports Test_PhysXReportsNative -j6
"$C/ctest" --test-dir "$B" --no-tests=error -R '^PhysXReports(Native)?_' --output-on-failure
"$B/test/PhysXContact/Test_PhysXReportsNative" before_ccd
"$B/test/PhysXContact/Test_PhysXReportsNative" handover
bash test/PhysXContact/results/native-report-timing-20261215/validation-OPDd2g/reproduce.sh
```

最后一条命令重新配置和运行四组测试，创建新的 `validation-*` 目录。原始数据见 `double/reports-native.log`、各组 `commands.txt`、构建日志、JUnit、单精度符号表和链接记录。`test-summary.json` 按测试名称核对数量，`files.tsv` 和 `source-after.sha256` 记录本轮文件，`step14.patch` 相对本轮开始时的工作树生成。
