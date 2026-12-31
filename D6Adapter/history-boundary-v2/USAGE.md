# D6History19 使用说明

本包用于 Linux x86-64。历史 D6 的原版 Bullet 和物理计算使用 FP32。标量和 SIMD 是两套固定编译配置，各自包含客户端、工作进程和构行提供库。SIMD 配置要求 CPU 和操作系统支持本次的 SSE4.1、XSAVE、FMA 等编译选项。每次进程只使用一套目录的库和句柄。

## 直接运行

在解压后的 D6History19 目录运行以下命令。复测需要 C11、C++17、CMake 和常用 Linux 命令，输出写入新临时目录。没有原版工程依赖。

```bash
bash replay.sh
base="$PWD/simd"  # 也可以选 scalar
out=$(mktemp -d)
cmake -S "$base/share/d6history/example" -B "$out" -DCMAKE_PREFIX_PATH="$base"
cmake --build "$out"
ctest --test-dir "$out" --output-on-failure
```

CMake 使用 `find_package(D6History CONFIG REQUIRED)`、`D6History::Client` 和 `D6History_PROVIDER`。完整接口示例见 examples/check59.cpp 的 World 与 inspect，轻量用法见 examples/edge59.cpp。另有 examples/native59.cpp、examples/group59.cpp。libexec/d6-history-newton 中保留独立单阶段驱动、耦合、摩擦、热启动、分离冲量、压力和基准程序。运行基准时指定全新输出目录。

## 选路

| 场景 | 入口 | 特性 |
|---|---|---|
| 独立原版行式 PGS | scene.create 或 hist.create 配 D6H_PGS | TwoPhasePGS 依原约束行求解。无矩阵事件，常规行诊断沿用 D6O |
| 独立矩阵 PGS | hist.create 配 D6H_MATRIX_PGS | btSolveProjectedGaussSeidel，记录最小二乘残差和阈值。返回成功和满足阈值分别检查 |
| 独立半光滑 Newton | hist.create 配 D6H_NEWTON | btSemismoothNewtonSolver，原版容差、线性求解和回溯。自定义参数需完整填写，见 check59.cpp |
| bullet_p 同世界 | 原宿主 D6Adapter 世界入口 | 一、三 A 的外部 D6 走 PGS，二、三 B 走迁入的 PhysX TGS。宿主不创建历史 MLCP 世界 |

矩阵模式下 world.flags=0，装配可选 D6H_FAST 和 D6H_MULTIPLY。创建世界时固定后端和装配。D6 桥接组遵守原版对 split、暖启动、随机次序和接触的限制。原生组的 split 单独记录。启用 opt.reduce 只允许原版认可的对向硬限位成对约简。正交化等变换仍需原有证书和 allow_pair_reduction。未符合条件时使用完整矩阵。转入 SI 的依据是原求解器执行结果。

## 步进与读回

以下片段沿用 examples/check59.cpp 中的检查宏、变量和已配置世界。会话从同一 libD6History 的 d6h_query 获取，api.open 使用 lib/libD6Prep.so.1.0.0 的绝对路径。先获取原有 D6X_EXT_ORIGINAL、D6H_EXT_HISTORY，再按需查询新扩展。

```cpp
#include <d6hf/fallback.h>
D6HFApiV2 hf{};
OK59(api.extension(session,D6HF_EXT_FALLBACK,D6HF_ABI_V2,sizeof hf,&hf));
// opt.capture=1 在 hist.create 时设置
D6OStats normal{};
D6Status rc=scene.step(w,&req,sizeof req,&normal,sizeof normal);
if(rc==D6_OK || rc==D6H_FALLBACK){
    D6HFOutcome o{};
    OK59(hf.outcome(w,&o,sizeof o));
    CHECK59(o.status==rc && o.completed_call);
    for(uint32_t i=0;i<o.stored;++i){
        D6HFEvent e{};
        OK59(hf.event(w,o.generation,i,&e,sizeof e));
        if(e.rows_valid && e.full_rows){
            D6HFRow first{};
            OK59(hf.row(w,o.generation,i,0,&first,sizeof first));
            // first.applied 为实际采用的冲量
        }
    }
    // 时间推进以 o.stats.completed 和 total 为准，并记录 o.dropped 等计数
}
```

- 进程按世界隔离。创建线程持有世界，按 scene.destroy、api.release、api.close、api.can_unload 的顺序释放。
- 返回 37 即 D6H_FALLBACK 时原始步进已经返回，原版可在当前阶段采用普通 SI 或质量缩放 SI。用 outcome.stats 读取完成子步和累计数，用 scene.state 读取最终刚体。禁止因 37 自动再推进同一步。常规 step 的输出缓冲在非零返回时保持不变。旧的逐行及运动采样失效，反馈、快照、缓存等另行检查各自的有效位和序号。
- 预检拒绝保留上一代。成功零步开启无事件的新一代。执行中抛异常时 completed_call=0，只有已知完成量可信，ABORTED 表示阶段中止。按代号和返回值判断本次数据。工作进程断开时遵循原版失联处理，不能假定失败即已回滚。
- 事件下标、矩阵下标从 0 开始，substep 和非空 group 从 1 开始。bridge=1 时 phase=0、1 对应位置和速度。bridge=0 的原生组只占一个事件，split_called 表示额外分离求解。矩阵 mask 的低三位依次表示 D6H_ORIGINAL、D6H_BACKEND、D6HF_SPLIT 可读。原有 hist.cell 保留末次调用语义。
- hf.cell 的 BACKEND.solution 是后端返回的候选向量，可能来自约简空间或失败调用。hf.row 的 seed 是完整行初值，proposed 是原版接受检查之后的完整向量，拒绝时可保持旧值。applied 来自求解行，已包含真实回退。原生分离值另读 split_*。joint 为世界内 ID，未关联关节时返回 0，local_row 为同一关节在当前矩阵的连续行序号，不能当作构行前的轴号。
- 默认 capture=0 保留事件和汇总。每次公开步最多存储 512 个事件、65,536 条完整行和 2,097,152 个矩阵单元，每张诊断矩阵沿用 2,048 行限制。计数继续累计。检查 dropped、missing_rows、missing_matrices、rows_valid 和 matrix_mask。未采集返回 D6H_NO_CALL，过期代号返回 D6X_STALE。诊断有复制、进程通信和内存开销。

本包不附带故障注入工作进程。原标量场景的历史断言差异见同批交付的 HANDOFF.md 和结果目录。
