# 顺序 9 · 外部 D6 的原版 PGS 行更新

工程位于 `/home/ai/wangky/physics/D6Adapter/row-v2`。本版沿用顺序 8 的刚体高级入口，在普通和交错 SI 共用的非接触循环中执行原版行更新。使用本版完整安装目录，重新编译消费程序，进程内只链接一套 Dynamics。

## 如何使用

CMake 采用 `find_package(D6Construction 2 CONFIG REQUIRED)`，按宿主精度链接 `D6B::Host_float` 或 `D6B::Host_double`，加载同版 `D6B::Provider` 对应的库。安装包中的 `share/d6k/example/motor.cpp` 可直接编译。示例沿用顺序 8 的世界绑定、刚体句柄与参数合同。消费端仍需对应版本的 bullet_p 头文件、BulletCollision 和 LinearMath。构建源工程另需 4090 上只读的前序适配器和两个原项目。

以下代码假设已通过 `D6X_ADVANCED` 取得会话，并通过 `d6x::World::bind` 和 `track` 完成场景与刚体注册。`host` 为已有 `D6XHostV2`，`desc` 为已填好的 `D6XJointV2`。

```cpp
#include <d6r/host.h>
D6KHostV2 k{};
D6RHostV2 r{};
D6Status rc=api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k);
if(rc) return rc;
rc=api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r);
if(rc) return rc;
rc=r.set_stored(world,1);             // 0 为原仓默认。1 开启 StoredImpulseDelta
if(rc) return rc;
D6XHandle joint=0;
desc.backend=D6X_PGS;
rc=k.create(session,world,&desc,sizeof desc,0,&joint);
if(rc) return rc;
D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,1./128};
rc=host.step(world,&step,sizeof step);
if(rc) return rc;
D6RTraceV2 trace{};
rc=r.read(world,joint,&trace,sizeof trace);
if(rc) return rc;
for(unsigned i=0;i<trace.count;++i){
    const D6RRowV2& update=trace.rows[i];
    // kernel, variant, calls, position_calls, velocity_calls,
    // previous, total, stored_delta, residual, linear0, linear1
}
rc=host.destroy(world,joint);
```

- 本版 `k.create` 的 PGS 行自动参与派发。原有 `D6XHostV2.create`、`D6BHostV2.create_source` 继续使用旧行为。原版独立 TwoPhasePGS 仍在 `original-v2`。
- `r.set_stored` 对该 V2 世界中已创建和以后创建的高级对象生效。只接受 0 或 1，步间在绑定线程调用。重复设置相同值保留缓存，改变策略会使旧的行记录和冲量缓存失效。已经开启的普通 SI 缓存会从下一次成功求解重新积累。该开关本身不启用热启动。
- 需要准备数据和行映射时，使用 `k.step` 替换 `host.step`。两者均推进世界。随后调用的 `r.read` 只读，不推进时间，返回最近一次成功物理子步的活动行，顺序与 `trace.map.plan.active` 相同。拿不到有效行时返回 `D6X_NO_SAMPLE`，例如 TGS、零行、未运行、失败或刚切换策略。旧对象返回 `D6_UNSUPPORTED`。读取失败时缓冲区保持原值。
- `positionSweeps=0` 保留普通单阶段，有明确偏置切换需求时可填小于总迭代数的正值。交错求解按实际 TGS 世界阶段切换。每次行更新都读取同一对求解刚体的最新速度增量。

## 约束构建 → 后端准备 → 求解

1. 顺序 6–7 提供原版构行、预处理、行身份及回映。顺序 8 提供 PGS 两套 RHS、逆对角、CFM、约束上下界和角响应。沿用原来的 TGS 准备及几何更新，接入过程中不再重建约束行。
2. [宿主扩展生成器](src/overlay.py) 只处理新构建目录里的副本。普通 SI 和交错 SI 分别在准备后构建一次按非接触池编号索引的表。遍历启用的高级 PGS 关节做组级判定，包括有非单位倍率但本次零活动行的关节。迭代根据乱序后的实际池编号派发。公共扩展 [btRowProgram.h](src/btRowProgram.h) 不包含 D6 参数或对象，作用域按线程和当前求解器隔离。原有 Bullet 接触和摩擦的循环保持原状。
3. [外部内核](src/kernel.cpp) 与 [原版代码提取器](src/kernel.py) 使用冻结的 `btPhysXMassSolver.cpp`、`btPhysXStoredImpulse.cpp`、`btPhysXStoredImpulseKernels.h`。检查 SHA-256 并核实两个项目标量原生函数相同。把原仓对象访问替换为显式参数，保留算术与浮点顺序。构建产物 `row-source.patch` 提供对应差异。适配器的 [行回调](src/program.inc) 负责总值、两端速度与有符号残差。最终的扫描、收敛、状态同步、积分和反馈仍由宿主处理。
4. 两种缩放路径均直接使用精确输入倍率，同步处理宿主已有的普通 SI 缓存和通用初始冲量接口。角响应准备时已经乘过惯量倍率。极小正响应仍要求 `allow_small_scaled_response`、合法原生响应、有限正的可逆响应以及源版系数检查。直接存储倍率可避免 `1 + (scale - 1)` 的舍入损失。
5. [公共接口](include/d6r/host.h) 及 [V2 绑定](src/api.inc) 仅暴露数值和句柄。每个受测关节保持自己的参数和反馈，旧接口布局不变。若同一行被通用回调再次选择为自定义内核，当前求解会拒绝冲突。开启存储差分后不接受未知的单位响应回调。更新抛错或生成非有限结果时，恢复本行调用前的总冲量和两端线、角速度增量，按宿主错误通道返回失败。已完成的其它行、子步、回调外部副作用和整步状态不在本地恢复范围内。

| 组内条件 | kernel | 行为 |
| --- | --- | --- |
| 所有相关倍率为 1 且开关关闭 | D6R_NATIVE | 调用实际选中的 Bullet 原生函数。未触界时实际增量可能与存储总值之差不同 |
| 所有相关倍率为 1 且开关开启 | D6R_STORED | 保留原生投影及夹紧。标量使用实际函数算出新总值、恢复临时速度，再通过固定边界施加总值差 |
| 有启用的高级 PGS 关节带非单位倍率 | D6R_SCALED | 组内全部高级 PGS 行都走原版缩放内核，开关不改变该选择。每行使用其自身倍率 |

`previous`、`total`、`residual` 记录最后一次行调用，`stored_delta` 表示按宿主精度计算的两次存储值之差。标量存储差分的残差保留原版乘双精度倒数的表达式，缩放分支保留原版除法。内核路径由 `kernel` 和 `variant` 共同判定。4090 的现有 Linux 构建选中标量，测试中设置 SOLVER_SIMD 也不代表实际执行了 SSE2 或 FMA。

## 混合方式与边界

| 方式 | 外部 D6 | 同世界其它约束 |
| --- | --- | --- |
| 一 | D6X_PGS，执行本版行更新 | 原生关节、接触、摩擦由 SI 求解 |
| 二 | D6X_TGS，沿用顺序 8 | 已迁入的 PhysX 约束由 TGS 求解 |
| 三 A | D6X_PGS，交错 SI 执行本版行更新 | Bullet SI 与 PhysX TGS 交换共享刚体状态 |
| 三 B | D6X_TGS，沿用顺序 8 | Bullet SI 与 PhysX TGS 交换共享刚体状态 |

此处的组按宿主实际 SI 求解组界定，只有选中本版高级入口的 PGS 刚体关节参与。原仓的全局注册表和配对世界在外部独立后端保留。此阶段未给 TGS 增加 PGS 内核，也未把原版两阶段积分调度、速度重启、全部跨步缓存、整步回滚、直接 link 连接或性能等价计入验收。

## 复验

```bash
A=/home/ai/wangky/physics/D6Adapter
run=step09-check-$(date +%Y%m%d-%H%M%S)
bash "$A/row-v2/tools/test.sh" "$A/results/$run" "$A/build/$run" normal
bash "$A/row-v2/tools/test.sh" "$A/results/$run-san" "$A/build/$run-san" sanitized
prefix="$A/build/$run/install"
cmake -S "$prefix/share/d6k/example" -B "$A/build/$run/example" -DCMAKE_PREFIX_PATH="$prefix"
cmake --build "$A/build/$run/example"
ctest --test-dir "$A/build/$run/example" --output-on-failure
```

使用全新目录。详细命令在 `commands.log`。原版 FP32 头文件和静态库只在独立的 `vector_reference` 中使用，原版场景由另一进程中的固定 worker 运行。ASan、UBSan 针对本次编译单元，原有预编译依赖沿用原件。测试输入与判定可见 [逐行对照](tests/vector.cpp)、[双 D6 舍入](tests/pair.cpp)、[混合世界](tests/mixed.cpp)、[边界](tests/boundary.cpp) 及 [开启策略的场景对照](tests/stored.py)。
