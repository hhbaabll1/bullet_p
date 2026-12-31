# 顺序 10 · 外部 D6 公共冲量缓存与复用

4090 上的独立工程为 `/home/ai/wangky/physics/D6Adapter/cache-v2`。从顺序 9 的冻结工程构建。原仓 D6 的变换、历史准入、预测、限幅及条件检查仍由既有提供库执行，公共缓存负责接入实际的刚体求解步骤。PGS 和 TGS 共用同一份关节历史。

## 接入方法

使用本版成套安装目录，重新编译应用。CMake 调用 `find_package(D6Construction 2 CONFIG REQUIRED)`，按精度链接 `D6B::Host_float` 或 `D6B::Host_double`，加载 `D6B::Provider` 对应的动态库。应用仍需对应版本的 bullet_p 头文件、BulletCollision 和 LinearMath。进程内只链接一份 Dynamics。本版私有准备行接口为 `0x00020001`，旧版准备行布局不同。公共 V2 函数表通过新增扩展查询，原有表不扩长。

安装目录中的 `share/d6k/example/motor.cpp` 演示观察。以下片段展示如何启用实际注入。前提是已经申请 `D6X_ADVANCED` 会话，用 `d6x::World::bind`、`track` 绑定世界和刚体，并填好 `D6XJointV2 desc`。约束的创建、销毁由调用者负责，`host` 是已有的 `D6XHostV2`。

```cpp
#include <d6c/host.h>
D6KHostV2 k{};
D6CHostV2 c{};
D6Status rc = api.extension(session, D6K_EXT_HOST, D6K_ABI_V2, sizeof k, &k);
if (rc) return rc;
rc = api.extension(session, D6C_EXT_HOST, D6C_ABI_V2, sizeof c, &c);
if (rc) return rc;
D6XHandle j = 0;
desc.backend = D6X_PGS;   // 方式二、三 B 使用 D6X_TGS
rc = k.create(session, world, &desc, sizeof desc, 0, &j);
if (rc) return rc;
D6COptionsV2 options{D6C_ABI_V2, sizeof options,
    D6C_SNAPSHOT | D6C_CACHE | D6C_APPLY, 0};
rc = c.configure(world, j, &options, sizeof options);
D6XStepV2 tick{D6X_ABI_V2, sizeof tick, 1, 0, 1.0/128};
for (unsigned i = 0; i < 2 && !rc; ++i) {
    rc = host.step(world, &tick, sizeof tick);
    D6CReportV2 d{};
    D6CSnapshotV2 s{};
    if (!rc) rc = c.report(world, j, &d, sizeof d);
    if (!rc) rc = c.snapshot(world, j, &s, sizeof s);
    // 查看 d.admission、d.capture、d.candidate、d.nonzero_seed_rows 和 s.map
}
D6Status release = host.destroy(world, j);
return rc ? rc : release;
```

示例中的权限值 0 适合单位倍率、固定基底、普通刚体和 Legacy 或 SortOnly。若使用其他策略，应按下面的合同显式许可。若关节已存在，只需查询扩展并对 `k.create` 返回的句柄执行 `configure`。普通 V1 及 `host.create` 入口没有本版的逐行准备合同。关节未配置时保留以前的行为。配置后由公共缓存独占该关节的自动初值，即使安装过旧缓存求解器也不会重复注入。

| flags | 行为 |
| --- | --- |
| 0 | 关闭公共历史与自动注入，清除此前记录 |
| D6C_SNAPSHOT | 只发布阶段快照，可读取不能逆向复用的行 |
| D6C_CACHE | 只发布准入、捕获报告并保留可复用历史，下一步预测，求解初值不变 |
| D6C_SNAPSHOT 加 D6C_CACHE | 观察上述两种结果 |
| D6C_CACHE 加 D6C_APPLY | 允许使用已准入且满足当前界限的初值，可另加快照 |

按位或组合。单独申请 APPLY、未知位或传入自动管理的策略位会返回 D6_INVALID。重复设置相同选项保留历史。更换选项或 `c.clear(world,j)` 使历史与当前报告失效，clear 保留配置。未采样、失败、跳步休眠、禁用或断裂后不能读取上一份有效报告，查询返回 D6X_NO_SAMPLE。旧 `host.impulses` 输出的是 D6CacheV1 兼容缓存，两个旧查询均依赖成功捕获。独立快照请用 `c.snapshot`，可复用历史用 `host.impulses(...,D6X_READ_REUSABLE,...)`。

## 复用条件

`reuse_flags` 使用下列 D6_REUSE_ 前缀常量，权限只允许尝试，仍需满足源版的数值与语义检查。

| 标志后缀 | 作用 |
| --- | --- |
| ALLOW_SCALED | 许可非单位质量或惯量倍率的实际初值。SI 对同一组中的缩放关节也执行此检查 |
| ALLOW_MIXED | 允许 HardOrthogonalize、ImprovedSlerp 混合预处理的历史 |
| ALLOW_PREPARED | 允许保存及复用省略行后的准备行布局，搭配 ALLOW_MIXED |
| ALLOW_BASIS_CHANGE | 允许准备行换基，搭配前两项。矩形 QR 检查秩、可表示性、残差和条件数上限 256 |
| ALLOW_MOVING | 在连续运动中允许原版支持的基底变化 |
| ALLOW_MOVING_MIXED | 在前述运动和混合许可下允许运动混合行。准备行换基还要有相应的换基许可 |
| KINEMATIC_ANCHORS | 允许运动学端点参与实际初值，外部瞬移仍失效 |

接触和摩擦相关策略位用于保持策略身份，改变时失效。这里只管理外部 D6 的非接触行。SINGLE_STAGE、WARM_START、STORED_DELTA 由实际入口决定。RESTART_VELOCITY 未在宿主调度中开放，不能由配置虚报。底层 `D6XPolicyV2` 可以独立执行 capture 与 predict，检查全部 17 个策略位。原仓独立 FP32 后端仍保留完整原始调度。

## 三层行为与读数

1. **约束构建**。沿用原版构行和顺序 7 的预处理计划。复用过程中不重新构行、排序或预处理。若准备行满足 J准备 = T J源，源冲量按 T 的转置回映。反馈先在活动行按输出标志筛选，再回映。
2. **后端准备**。由实际的 SI 或 TGS 准备行记录顺序、响应、边界、位置和速度预算。首次访问时检查整组活动行，再交给宿主。身份、纪元、参数版本、子步连续性、步长、端点位姿、质量、主惯量、精度路径和迭代策略决定能否使用历史。行拓扑、限位状态、基底和目标等由原版继续检查。非法或不相容的历史冷启动，当步成功后可重新捕获。
3. **求解与提交**。首轮前同时施加累计冲量和对应的两端速度变化。外部用户已为同一行提供种子或自定义更新时，冲突会中止本次求解并使历史失效。按物理子步提交，每次查询取最后一次完成的子步。失败不会发布新历史，已完成的其他子步与外部副作用不提供整步回滚。

| 方式 | 外部 D6 | 初始值 |
| --- | --- | --- |
| 一 | 普通 SI 与 Bullet 约束共用 | 单阶段取 velocity。显式分段时取 position |
| 二 | 迁入的 PhysX TGS | 物理子步开头只施加一次 position |
| 三 A | 交错 SI，同世界另有 TGS | 从首个位置阶段施加 position，交错轮不重复 |
| 三 B | 交错 TGS，同世界另有 SI | 与方式二同一规则 |

`report.admission` 表示对上一步的判定，`capture` 表示这一步的历史能否留下。首步 NO_HISTORY 和当步 READY 可以同时出现。candidate 是原版预测，seed 是许可后按真实界限再次夹紧的初值。position_seed_rows、velocity_seed_rows、nonzero_seed_rows、clamped_rows 都是活动行位掩码。零值种子与没有种子可区分。空批次的 route、phases 和迭代计数均为 0，不承接旧历史。报告中的迭代数是实际阶段预算，兼容层上下文在非空批次对缺席阶段以 1 占位。

`snapshot.map` 按 SINGLE、POSITION、VELOCITY 三个位选择下标 0、1、2。active 为活动行累计值，source 为源行累计值，filtered 为反馈筛选值。两阶段总值有重叠，不能相加。仅有位置预算时只发布位置阶段。TGS 弹簧跳过速度求解时，其总值延续到最终采样。双精度宿主保留实际边界和步长检查，原版冲量映射和复用策略仍为 FP32。该接口用于运行期缓存，跨进程恢复另验。

## 复验

```bash
A=/home/ai/wangky/physics/D6Adapter
run=step10-check-$(date +%Y%m%d-%H%M%S)
bash "$A/cache-v2/tools/test.sh" "$A/results/$run" "$A/build/$run" normal
bash "$A/cache-v2/tools/test.sh" "$A/results/$run-san" "$A/build/$run-san" sanitized
prefix="$A/build/$run/install"
cmake -S "$prefix/share/d6k/example" -B "$A/build/$run/example" -DCMAKE_PREFIX_PATH="$prefix"
cmake --build "$A/build/$run/example"
ctest --test-dir "$A/build/$run/example" --output-on-failure
```

使用新目录。构建依赖 4090 上的两个只读项目、冻结的前序外部工程与原版对照程序。只在构建副本中生成桥接补丁。见 [接口](include/d6c/host.h)、[缓存](src/cache.inc)、[宿主扩展](src/overlay.py)、[策略测试](tests/basis.cpp)、[四路实测](tests/routes.cpp)、[原仓对照](tests/worker.cpp)、[生命周期](tests/lifecycle.cpp) 和 [多行比较](tests/compare.py)。
