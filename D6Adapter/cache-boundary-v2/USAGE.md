# D6OC V2 使用方法

## 选择库

本次交付用于原版外部 D6O 的 FP32 TwoPhasePGS 进程。Linux x86_64 使用 scalar17，支持 SSE4.1、XSAVE 和 FMA 的目标机还可使用与原仓 linux_all 配置配对的 simd。两套使用相同的公开结构，各自按原仓相同编译配置进行数值比较。链接、运行期间保持同一目录内的 libD6Original.so.2、d6-original-fp32、libD6Prep.so.1.0.0 配套，不能用早期工作进程替换当前文件。

```bash
mkdir d6oc
tar -C d6oc -xzf D6OC-Linux-x86_64.tar.gz
cd d6oc
bash replay.sh scalar17
# 在支持对应指令集的机器上
bash replay.sh simd
```

脚本校验 SDK 清单，在新目录中编译 C11 示例、公开接口测试和换基测试，逐项比较 normal.csv、basis.csv。需要 CMake 3.21+、C11 和 C++17 工具链。代码见 consumer/example.c。包内不带测试专用的故障工作进程或受控构行工具。

使用 CMake 传入 -DCMAKE_PREFIX_PATH=/absolute/path/to/scalar17 或对应的 simd 目录。

```cmake
find_package(D6Original 2 CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE D6O::Original)
```

## 使用场景

| 目标 | 选项与行为 |
| --- | --- |
| 仅获取源行两阶段冲量 | joint.options 包含 D6O_SNAPSHOT，不启用 D6O_CACHE |
| 只观察缓存，保持原轨迹 | 启用 D6O_CACHE，world.flags 不含 D6O_WARM |
| 应用位置阶段热启动 | 启用 D6O_CACHE 和 D6O_WARM |
| 速度阶段独立应用历史 | 在上项基础上启用 D6O_RESTART。关闭重启时沿用位置阶段结果，不再次注入 |
| 质量或惯量使用非单位倍率 | 对需要的缩放热启动另加 D6O_SCALED。没有许可的组合可能在求解预检时整步拒绝 |
| 混合预处理 | HardOrthogonalize 或 ImprovedSlerp 的缓存需 D6O_MIXED |
| 移动预测 | D6O_MOVING。移动混合基底另需 D6O_MIXED 和 D6O_MOVING_MIXED |
| 已认证准备行历史及换基 | D6O_PREPARED。换基另需 D6O_BASIS_CHANGE。秩、条件数和双阶段可表示性仍须满足原版规则 |
| 已存冲量差分 | D6O_STORED 控制 PGS 内核，不会自行开启跨步复用 |

原版带原生接触的冷启动组合要求独立分岛与速度重启，禁止 D6O_WARM。保持 solver_mode 不含 Bullet 自带热启动和随机排序，不开启 split impulse。D6O 的世界位与 D6_REUSE_* 策略位有各自的定义。不得按数值直接复制。

## 新的缓存查询与清除

使用已获取的 D6XApiV2、session、world、joint_id。在世界的所属线程、步进之外执行。每次调用检查返回值。示例中的 ok 表示检查 D6_OK。

```c
#include <d6oc/cache.h>
D6OCCacheV2 cache = {0};
D6OCHistoryV2 history = {0};
ok(api.extension(session, D6OC_EXT_CACHE, D6X_ABI_V2, sizeof cache, &cache));
ok(cache.read(world, joint_id, &history, sizeof history));
if (history.cache_valid && history.admission == D6_REUSE_READY) {
    unsigned position = history.applied[0];
    unsigned velocity = history.applied[1];
    /* Each set bit names a prepared row, including accepted zero seeds. */
}
/* Only when deliberately clearing this joint's history */
ok(cache.discard(world, joint_id));
```

- read 在一次工作进程往返中读取当前策略、参数修订号、世界已完成子步、源快照和缓存报告。world_flags 表示查询时的配置，history.admission 和 capture 属于 cache_substep。快照有效时，source 数组含 kind、axis、两端线角雅可比及两个阶段冲量。只开内部缓存时不泄露未授权的源快照。需要完整准备行和 T 矩阵时同时使用原有 D6XOriginalV2.result。
- applied[0]/[1] 是位置和速度两个阶段的准备行位掩码。nonzero 只统计确实应用且不为零的位。例如 applied=3 且 nonzero=1 表示两条准备行都已注入，第二条数值为零。观察模式可以产生有效候选，此时 applied 仍为零。
- 只有 cache_valid 为真才能解释 admission 和 capture。前者说明上一份历史是否适合本步，后者说明本步能否留下有效历史。首步通常是 NoHistory 与 Ready。失败时不能拿未提交候选继续注入。
- discard 调用原版关节的共享失效钩子。该关节的缓存、瞬时反馈、冲量快照及行读数同时失效。参数、端点、启用状态、持续断裂事件与其他关节保持不变。下一成功步重新采集历史。没有提供直接篡改缓存或重复提交种子的接口。
- 不足一个子步或 dt 为零时仍调用原生世界，保留累计时间和力的原生行为。没有新的物理提交时保留上次的行和运动样本。整份配置原样 update 保留历史，显式 set_parameters 会前进修订号。替换端点采用 remove_joint 和 add_joint，即使复用业务 ID 也从冷状态开始。

## 已有四条宿主路径

方式一和三 A 中的 D6 走宿主 PGS，方式二和三 B 中的 D6 走迁入的 TGS。继续使用已有 D6C、D6J、D6W、D6T 接口。TGS 接触使用顺序 16 的 D6S。D6S_COLD 控制 PATCH 锚点，与关节缓存分开。单阶段 PGS、两阶段重启 PGS、TGS 的种子注入时刻各自沿用原合同。四路没有改用 D6O 的独立工作进程。
