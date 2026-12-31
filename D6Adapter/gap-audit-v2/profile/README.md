# B04 与 L02 补验

在 4090 上使用顺序 22 的环境变量运行 `bash "$Z/profile/run.sh"`。构建产物进入 `$W/profile`，证据进入 `$R/profile`。依赖顺序 21.5 原始 fixture、正式 points.csv 及 SDK。运行前确认结果目录尚未封存。

## 观察方式

使用同一份驱动里的 advanced 模式，8 个独立受力组，每组 1 个外部 D6 X 锁定行。方式一及两个三方组合包含原生 Point2Point，方式二及两个三方组合包含迁入 Fixed。单精度、双精度各执行 4 种路由、3 种测量、5 个独立重建的世界、每次 40 帧。每 8 帧反向，时间步长 1/128 秒。物理比较包括预热的前 8 帧，统计耗时使用后 32 帧。

- off 直接调用 host.step，无新增观察器。
- hooks 经 btRunWithSolverHooks 包裹同一个 host.step。按登记的实际约束对象和源行编号建立稳定标识，只读，不改种子、冲量和行内核，退出回调后检查批次令牌失效。
- detail 在同样载荷下独立调用 D6X_PREVIEW，记录外部构行预览及调用开销，再通过 D6K.step 推进一次并获取准备行，D6C 只捕获和预测，不应用种子。此项逐行核对 hooks 中末次各阶段 RHS、对角和最终冲量。每个世界只有一个步进入口。

## 统计口径

- timings.csv 中 step_ns 是该帧的驱动调用耗时，单位纳秒。PREVIEW 单独计费，不加进 step_ns。
- until_first_prepared_ns 包含从驱动入口到首个可见 PREPARED 的世界前处理、构行、准备和分派。分岛或双后端场景的后续批次准备不在此区间内。
- si_sweeps_ns 与 tgs_sweeps_ns 是相同 batch group 的每个 BEFORE 回调退出到 AFTER 回调入口的区间和，含求解器内部工作及事件触发成本。after_last_writeback_ns 是最后 WRITEBACK 回调退出到步进返回的尾段，含其他写回、反馈、生命周期及返回成本。
- batch_callbacks_ns 为 batch 回调内部探测时间，other_ns 为其余调度、其他批次准备、交错、写回等未分离时间。只有 hooks 测试才记录事件区间，其他测量方式的对应列置零。phases.csv 逐列取中位数，分项中位数不能相加还原整帧。vs_off_pct 仅供本轮诊断，不作正式性能提升判定。
- signatures.csv 对照冻结的逐帧 X 位移、速度散列及物理峰值、冲量、行数和交错数。events.csv、rows.csv、cache.csv 保留首个样本的所有帧。rows.csv 包括一个源行映射到一个活动行的样例，使用 (precision, route, frame, id, slot) 关联，不推断全部 20 行上限场景均已覆盖。

本测试使用公开事件边界。它不等同于原仓 PHYSX_BRIDGE_PROFILE_PREP 的内部细分计时，亦不据此宣称所有原版计时点均通过相同粒度的复验。
