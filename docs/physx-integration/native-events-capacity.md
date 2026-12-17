# 三板块复核顺序 9、10 · 状态通知、姿态预览与接触报告容量

2026-12-15 · 4090 · `/home/ai/wangky/physics/bullet_p`

本轮为[补齐顺序](native-reaudit.md)的第 9、10 项。两个集成世界共用刚体状态通知和接触报告分发。原版依据是 Linux x86-64 PhysX 5.6.1 CPU，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。项目改前 HEAD 为 `1840a19d01977375c0039163a05f7e90efe2c2f3`，增量以服务器本轮开始前的实际文件为准。未改原版 SDK、历史实验与 Kinova 协议。

## 1. 接收通知

`btPhysXTgsDynamicsWorld` 和 `btPhysXArticulationDynamicsWorld` 都通过 `getConstraintLifecycle()` 使用。先安装监听器再添加刚体，可以接收初始状态。已注册对象的订阅可在步间修改。以下示例把姿态复制进应用自己的数组。

```cpp
struct Listener : btPhysXActorEventListener
{
    btAlignedObjectArray<btTransform> poses;
    int awakeEvents = 0, sleepEvents = 0;
    void onAdvance(const btPhysXActorEvent* events, int count) override
    {
        for (int i=0; i<count; ++i) poses.push_back(events[i].m_actorPose);
    }
    void onSleep(const btPhysXActorEvent*, int count) override { sleepEvents += count; }
    void onWake(const btPhysXActorEvent*, int count) override { awakeEvents += count; }
};
```

```cpp
// log 是应用持有的 Listener 对象，body 是尚未注册的动态刚体。
auto& api = world.getConstraintLifecycle();
if (!api.setActorEventListener(&log).isOk()) return false;
world.addRigidBody(&body);
const unsigned flags = BT_PHYSX_SEND_SLEEP_NOTIFIES |
                       BT_PHYSX_ENABLE_POSE_INTEGRATION_PREVIEW;
// 需要源版的休眠能量判据时，动态刚体还要开启运行状态。
const bool ready = api.setActorNotificationFlags(body, flags).isOk() &&
                   body.setPhysXRuntimeSettings(btPhysXRuntimeSettings());
const int steps = ready ? world.stepSimulation(dt, 0) : 0;
api.setActorEventListener(nullptr);
return steps == 1;
```

- `setActorEventListener` 借用监听器。应用负责让它覆盖全部回调，释放前解除登记。所有回调按只读使用。步进、过滤或报告期间拒绝切换监听器及订阅。预览开始前即锁定接触过滤器与场景回调，避免在同一轮中途替换接收者。原有 `setBreakListener` 和 `setSceneCallbacks` 不变。状态通知可独立于原生场景几何使用。
- 刚体订阅按位组合，用 `getActorNotificationFlags` 查询或传 0 关闭。两个标志分别沿用 `PxActorFlag::eSEND_SLEEP_NOTIFIES` 的位 2 和 `PxRigidBodyFlag::eENABLE_POSE_INTEGRATION_PREVIEW` 的位 5。静态对象不接收。运动学对象通过 `setPhysXKinematicTarget` 发布目标。禁用模拟期间不发，恢复时按重新加入模拟处理，移除前尚未发出的状态不再发布。
- 已注册树可用 `api.setActorNotificationFlags({tree,1}, BT_PHYSX_ENABLE_POSE_INTEGRATION_PREVIEW)`，索引 0 是根。原版 `ScBodySim` 将活动 link 加入预览，排除逐 link 的睡眠和唤醒回调。树休眠时不预览，移除树时撤销该次注册的订阅。换用 `btPhysXActorTarget` 后，原有 `btPhysXForceTarget` 保留为同类型别名。
- `btPhysXActorEvent` 提供 `m_body` 或 `m_tree + m_link`、当前外层调用内从 0 开始的 `m_substep` 以及世界系 `m_actorPose`。刚体通过已有的 `notifyComShift(body,actorToCom)` 登记质心偏置，回调按 `comWorld * actorToCom.inverse()` 转换。树使用该 link 的 `m_actorWorld`。事件所指对象由应用拥有。预览数组可读到下一次实际物理步开始，跨步使用时复制所需数据。
- `onAdvance` 只采集已订阅、活动且未冻结的对象，包括速度为零但仍活动的对象。运动学目标结算的最后一步仍有姿态预览，随后才报告休眠。睡眠与唤醒以最后一次转换为准，同一步内先休眠再唤醒，即使相邻两次观察都处于唤醒状态，仍会发出一次唤醒。未订阅期间的历史不会在以后重放。

### 回调时序

一次实际物理子步对应一次原版 `simulate / fetchResults`。位置与速度迭代内部不重复通知。零子步不发通知，失败子步不发布未完成的批次。

| 时点 | 回调或操作 |
|---|---|
| 求解、积分、CCD 与状态写回之后 | 对活动的订阅对象发出一批 `onAdvance` |
| 过滤结算及已有断裂报告 | 采样并检查过滤变化，逐个 `onConstraintBreak` |
| 触发和接触 | 一批 `onTrigger`，各 actor 对的 `onContact`，兼容接口 `onSceneEvents` |
| 同步结果可见后 | 先一批 `onSleep`，再一批 `onWake`，空批次省略 |

复现日志中 A、B、T、C、S、W 依次代表预览、断裂、触发、接触、休眠、唤醒，竖线分隔实际子步。对照中的完整事件顺序为 `ABTCW|`，接触缓冲区只有 1 字节时为 `ABTW|`。运动学六步序列为 `S|AW|A|AS||AW|`。

## 2. 配置接触报告容量

创建原生接触场景时指定，以下选用固定的 8192 字节。默认开启自动扩容。场景几何已启用时，原值可以重复设置，修改这两个字段需要重新创建场景。

```cpp
auto& routing = world.getContactRouting();
btPhysXContactSceneParameters p;
p.m_contactReportStreamBufferSize = 8192;
p.m_disableContactReportBufferResize = true;
if (!routing.setSceneContactGeneration(true,p).isOk()) return false;
// 按已有流程设置形状、配对通知、回调和后端，然后步进。
if (world.stepSimulation(dt,0) != 1) return false;
const auto stats = routing.getContactReportBufferStats();
if (stats.overflowed()) {
    // 可记录 stats.m_droppedPairs 和 stats.m_droppedExtraData。
}
```

| API 或字段 | 含义 |
|---|---|
| `getContactReportStreamBufferSize()` | 原版大小查询，返回创建时指定的字节数，未启用场景时返回 0。合法配置为 1 到 UINT32_MAX。 |
| `getContactReportBufferStats()` | 查询最近一次子步的容量、占用、扩容次数、无效或不完整的 actor 对数、丢弃的形状对及额外数据次数。零子步清除本次统计，保留已经增长的容量。 |
| `m_capacityBytes / m_usedBytes / m_growthCount` | 当前容量、该步已占字节及倍增次数。容量不足时逐次加倍，直到可容纳申请的空间。 |
| `m_invalidActorPairs / m_droppedPairs` | 首次预留失败，整组不发。已有组追加形状对失败，保留之前的记录，丢弃放不下的记录。 |
| `m_incompleteActorPairs / m_droppedExtraData` | 追加失败的组和缺失的额外采样数。若仍有形状对槽位，保留基本接触，清除缺失的可选数据。可分别查询报告 `m_incomplete` 和事件 `m_extraDataDropped`。 |
| `flushContactReportStream()` | 步间释放报告数组并恢复初始容量。保留接触缓存、待处理的移除事件以及 CCD 碰撞诊断。此接口仅处理接触报告流。 |

容量在原生场景离散检测、移除、过滤变化和多轮 CCD 的公共报告入口核算。拒绝的记录不会通过兼容的叶事件流重复出现。触发器、断裂、唤醒及姿态预览独立分发。求解接触、摩擦、CCD 碰撞响应和轨迹保留。报告丢失本身不会触发后端回退或使物理步失败。

**字节规则**　新 actor 对先预留两个形状对槽位，连续接触以刚发出的数量和额外数据估计下一步。每个槽位 72 字节。额外区首次写入有 4 字节头，每一轮的第一次请求另有 4 字节索引，求解前、求解后速度各占 52 字节，双端事件姿态占 60 字节。额外区与新分配起始地址按 16 字节对齐。普通增长按 `n + (n >> 1) + 1`，末块能原地扩展，非末块保留原占用再分配。触发、点数据与冲量有效载荷不计入这组描述符。

- 无额外数据时首次分配需 144 字节。仅一种速度时需 208 字节，仅姿态时需 224 字节。两种速度和姿态全开时需 320 字节。下一步持续的单形状对需 248 字节。
- 3 个形状对从 2 槽扩展到 4 槽，全额外数据需要 464 字节。锁定在 463 字节时保留前 2 个。三轮 CCD 的非末块追加用例在 1135 字节时缺一组额外数据，1136 字节时全部保留。
- 128 对独立接触各需 320 字节。锁定 8192 字节时发出 25 对，丢弃 103 对。允许增长时容量达到 65536 字节，全部发出。

## 3. 代码职责和原版边界

以下路径相对 `bullet_p/src/BulletDynamics/`。

| 层次 | 文件和职责 |
|---|---|
| 约束构建和对象状态 | `Dynamics/btPhysXConstraintLifecycle.h`、`btPhysXRuntimeState.{h,cpp}`、`btRigidBody.h` 定义目标、通知、转换计数和订阅。运行快照恢复按实际状态变化更新转换计数。订阅、监听器和通知队列归对象或世界管理。 |
| 后端准备 | `Dynamics/btPhysXContactScene.h`、`btPhysXContactRouting.h` 和 `btPhysXContactScene.cpp` 定义容量、检查参数、预留 actor 对、决定可发送内容并保留有效采样。`Featherstone/btPhysXArticulationDynamicsWorld.cpp` 在移除树时撤销 link 登记。 |
| 求解和写回 | `Dynamics/btPhysXConstraintLifecycle.cpp`、`btPhysXSceneRuntime.cpp`、`btPhysXContactScene.cpp`、`btPhysXSceneCcd.inl` 在公共子步边界采样、分批通知及处理多轮 CCD 报告。继续使用刚体／树 TGS 和可选的 Bullet 约束行。 |

- 原版通知对照见 `PxActor.h:80`、`PxRigidBody.h:125`、`PxSimulationEventCallback.h:864–954`、`ScBodySim.cpp:440–497`、`ScPipeline.cpp:2738–2801`、`ScScene.cpp:2088–2182,2734–2783` 和 `NpSceneFetchResults.cpp:117–200`。
- 原版报告流见 `PxSceneDesc.h:162–169,846–860,1062,1117`、`NpScene.cpp:3344–3348`、`ScContactReportBuffer.h:83–158`、`ScContactStream.h:48–65,110–164,241–274`、`ScShapeInteraction.cpp:267–405`、`ScNPhaseCore.cpp:1220–1259` 和 `ScScene.cpp:2006–2035`。SDK 测试以编译期断言核对类型大小和通知标志。
- 两个世界继续使用 Bullet 对象、宽相代理、步长累积与混合求解调度。关节和接触沿用既有对象级路由。全 TGS 场景选择 `BT_CONSTRAINT_BACKEND_PHYSX_TGS`，混合场景可把选定行保留在 `BT_CONSTRAINT_BACKEND_BULLET`。通知和容量配置独立于路由。原生接触报告仍以启用原生场景为前提。
- 项目同步调用监听器，保留早期预览和结果通知的相对顺序。没有照搬 PhysX 的异步工作线程或全套 `flushSimulation`。容量按固定 SDK 的逻辑流字节执行，底层沿用项目的类型化数组与映射，因此进程实际内存占用还包括宿主对象、索引、碰撞数据及临时存储。未验证 GPU 或其他 ABI。公开结构有变化，需同步重编 BulletDynamics 和使用方。

## 4. 验收

正式目录为 `bullet_p/test/PhysXArticulationState/results/native-events-capacity-20261215/validation-8tAF5d/`。改前基线 1,255/1,255。相对上轮新增 100 项项目专项与 42 项原版对照。

| 配置 | CTest 通过 | 通知专项 | 容量及交叉时序专项 | 其中原版对照 |
|---|---:|---:|---:|---:|
| Release 双精度 | 1883/1883 | 33 | 109 | 42 |
| Release 单精度 | 1637/1637 | 33 | 109 | 42 |
| Debug 双精度 ASan + UBSan | 1478/1478 | 33 | 109 | 42 |
| 关闭原生几何与 SDK 对照 | 164/164 | 24 | 0 | 0 |

- 单精度扩大了原有原版报告对照范围，额外纳入上轮已存在的 25 项。每套按 JUnit 名称核对，无跳过或重复。四套合计 5,162 次执行，同一案例在不同构建中会重复。检查构建沿用外部无 RTTI SDK 适配目标的 vptr 例外，SDK Release 库自身未插桩。
- 通知 24 项项目测试，涵盖两个世界、初始批次、最后转换、订阅切换、移除与恢复、快照恢复、固定多子步、运动学结算、冻结、旋转质心偏置、原生 Bullet 约束和迁入的 TGS 关节。另有 9 项独立 SDK 场景，各跑 6 步，对照回调序列与预览位置，包含树根和子 link。该组的世界坐标位置最大差为 0。
- 容量及交叉时序 76 项项目测试，对相同载荷下的受限和宽裕配置核对末速度、末位置及其他通知。33 项独立 SDK 对照核对事件顺序、接触数量、接触标志、点数、冲量和适用的额外数据。覆盖阈值上下 1 字节、两种速度、姿态偏置、复合形状、部分写入、扩容、触发、断裂、移除、连续溢出、恢复、重复 CCD 及有无接触报告时的预览。128 对压力、最大参数值与手动回收另由项目用例验证。
- 两种精度各 33/33 个场景通过统一门槛。混合、全 TGS、原版每精度每条路径各 3,200 帧。相对[顺序 7、8](native-forces-disable.md)的正式结果，66 个场景轨迹 CSV 的 SHA-256 均未变化。独立复核 198 组累计冲量，无超限。全 TGS 与 SDK 最大累计误差仍为摩擦场景的双精度 6.00139708e-5、单精度 3.51156054e-5。该结果限于本轮实际测试矩阵。

在 4090 项目根目录复跑。第一条 CTest 命令只跑 142 个新增项目与原版案例。完整脚本创建独立结果目录，沿用固定 SDK 和本轮 `baseline/`。

```bash
cd /home/ai/wangky/physics/bullet_p
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
B=build/native-events-capacity-20261215
D=test/PhysXArticulationState/results/native-events-capacity-20261215/validation-8tAF5d
"$C/ctest" --test-dir "$B/double" -j6 --no-tests=error --output-on-failure \
  -R '^PhysX(Runtime(Native)?_events_|Reports(Native)?_((rigid|tree)_)?capacity_)'
bash "$D/reproduce.sh"
```

正式目录中的 `test-summary.json`、`new-tests.tsv`、各构建的 `callback-sequences.json`、`commands.txt` 和 JUnit XML 可逐项核对。单精度原版日志在 `float/sdk/`。逐帧结果在 `{double,float}/traces/`，独立复算见 `impulse-audit.log`。修改清单、前后哈希和可逆性检查分别见 `modified-files.tsv`、`source-after.sha256`、`patch-check.txt`。补丁为 `step9-10.patch`，归档为 `native-events-capacity-evidence.zip`。

新增测试源在 `test/PhysXArticulationState/actor_events.inl`、`actor_events_native.inl` 和 `test/PhysXContact/report_capacity.inl`。其余改动为两个目录的 `CMakeLists.txt`、运行状态与原版测试入口、接触报告的公共场景及原版测试。后续按原编号从顺序 11 的旧闭环逆动力学接口继续。
