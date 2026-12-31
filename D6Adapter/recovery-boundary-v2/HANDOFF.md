# 顺序 18 交接与验收说明

根目录为 4090 的 /home/ai/wangky/physics/D6Adapter。新增 recovery-boundary-v2。正式构建位于 build/d6-recovery-step18-20261221-01，正式证据位于 results/d6-recovery-step18-20261221-01/accepted。父目录中 release、qualified、开发过程中使用的 log 与 CSV 保留为排查资料。判定只用 accepted 下有清单与门禁的最终记录。上一份交接为 cache-boundary-v2/HANDOFF.md。本轮没有修改 D6、bullet_p、PhysX 的源文件或旧交付，也没有 Git 提交和推送。

## 维护入口

- 构建层复用原版 FP32、D6O、D6U、D6OC 和宿主的外部 D6 构行与稳定身份，无新关节类型。worker.py 在顺序 17 隔离副本上派生世界，只标记是否进入原生 internalSingleStepSimulation。原先一旦公开步抛错就清空读数。旧版 37 个拒绝样本重现丢失，修复后保留完整状态。已进入物理子步的失败遵循原版清理。group.cmake、group.inc 和 group18.cpp 只在测试工作进程中注入故障，量产 D6 类型没有替换。
- 后端准备层用 host.py 生成私有副本。host.h 提供 d6lr_query 和 d6r_protect。transaction.inc 和 attempt.hpp 复用已验证的生命期 Image 和 Wire，按子步保存可能被覆盖的一个样本，整次请求保存完整有界历史。复用参数、稳定 ID、反馈、断裂、载荷、睡眠、时钟、连续角度和 Gear/Rack 相位。reorder.inc 在解析现有 D6L 文件前校验位置映射，按归档槽做原有语义校验，再还原到目标对象。曾观察到三 A 下一步 X 速度从 0.046927142 变成 0.052460996，源于固定迭代次数下的约束扫描顺序。恢复成功时同步发布源约束顺序后，测量值相同。失败时不重排。没有更换原归档格式。
- 求解层保留宿主 SI、迁入 TGS、交错方式和原版 TwoPhasePGS。actors.inc 恢复内部断裂事件和休眠唤醒列表并丢弃无效求解工作区。scene.inc 保存逻辑接触对身份、触摸计数和 CCD 编号，失败时释放投机 manifold、清理命中与报告，后续重新生成冷接触。真实多岛回调中止曾使重试报 duplicate motion capture。已在私有 BulletCollision 的 btSimulationIslandManager.cpp 异常分支清空岛临时列表。btDiscreteDynamicsWorld.cpp 的私有副本在受保护期间阻止增加刚体、碰撞对象、切换求解器或修改 action，复用现有移除守卫。btPhysXTgsDynamicsWorld.cpp 的私有副本保证回调异常后退出模拟忙态。补丁记录见 release.patch。必须使用包内相互匹配的 Host、Dynamics 和 Collision。

## 可复验的边界

1. 原版 scalar、simd、checked 三个构建各跑 6 项既有 CTest。final/normal.csv 有 218 条，final/fault.csv 有 14 条。topology/test.csv 含 60 组失效，每组与显式清理对照再推进三次。覆盖 unit、scaled、stored，两座真实独立岛，setup、位置、速度、finish 前后，整步保护开关和运行中删约束被拒绝。paired.log 对照原仓独立世界和 D6O 工作进程，110 对世界、680 成功步、94132 字段。原版拒绝 CCD、非零碰撞过滤等不支持的回滚输入。关闭回滚后不保证已完成的物理变化撤销。
2. final-release 和 final-san 都含单、双精度，每组 40 项 CTest。每种精度各测 96 次多组中止，三个独立动态分量按真实 SI 或 TGS 批次记录。方式一三座 SI 岛，交错和 TGS 不假设每个分量都是单独求解组。另有 96 次历史容量和第 1、3、6 子步中止，8 个逆序重建。反馈、修复、平台、耦合、普通恢复及顺序 16 特殊接触回归都保留。
3. 每种精度 48 次真实 CCD 中止配 48 次重试。方式二、三 B 测非法修改、修改回调抛错、接触和断裂回调抛错。核对命中身份、TOI、响应、先前历史、冷重试与独立对照。方式一、三 A 验证显式双阶段对非零 CCD 阈值的拒绝。没有向这些路由添加新的 sweep 功能。four18 的 917 对、605 个拒绝样本、11184 帧及 215712 个事件与固定对照一致。
4. 诊断读回计时在 topology/diagnostic.csv，每组交替运行七对，比较 128 步，在相同物理状态下测客户端查询开销。原生诊断数组仍由原内核填写。这个小样本不能替代顺序 21 的正式性能专项。ASan/UBSan 仅覆盖本次编译的接口、私有修改单元与测试，固定的原始静态库没有全面重编插桩。
5. D6LR_REQUEST 用于 d6x::World 的 V2 驱动入口。直接基类调用、TreeWorld 自有子步事务、任意自定义对象的私有数据、外部 I/O、已发送通知、越过 API 直接改内存或销毁对象不属于整步保证。模型不兼容时拒绝。恢复自身失败会增加 failed，整步驱动停止接收新步。需要重建场景。恢复后按历史读取旧提交，临时读取和碰撞热启动不承诺原样延续。接触对身份的证据来自上列场景，未推断任意第三方过滤器副作用可撤销。

在 D6Adapter 根目录运行 `bash recovery-boundary-v2/run.sh` 复建到新目录，或 `python3 -B recovery-boundary-v2/gate.py results/d6-recovery-step18-20261221-01/accepted` 离线核对。USAGE.md 有安装和调用示例。下一项为顺序 19 原版历史求解分支及回退机制。
