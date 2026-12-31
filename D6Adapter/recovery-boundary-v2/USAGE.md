# D6Adapter 顺序 18 使用说明

本包在 Linux x86-64 上提供两类互相独立的入口。宿主侧是 float 或 double 的 D6B Host、Dynamics、Collision、LinearMath 和构行库。原版侧是独立客户端及 FP32 工作进程，提供 scalar 和配对 SIMD 两个构建。不要在同一进程混链不同版本的静态库，也不要把原版进程的指针当成宿主对象。

## 解包验证

在空目录解开 `D6LR-Linux-x86_64.tar.gz`，保持内部目录结构。机器需要 Linux、CMake 3.21 以上、C++17、C11 及兼容的运行库。SIMD 版要求原构建所用的 x86 特性，包括 SSE4.1、AVX 保存支持和 FMA，其他机器请设置 D6LR_SCALAR_ONLY=1。用未存在的输出目录。

```bash
bash replay.sh "$PWD/replay-$(date +%s)"
```

脚本先校验 SDK 文件，然后重新编译消费者、跑 40 个 CTest、验证 C11 头文件、逐字节对照 6 份新专项 CSV 和所选原版工作进程的结果。生产包不含故障工作进程。原版和宿主版的测试样例分别在 worker/original18.cpp 和 tests 下。

## 宿主注册与调用

CMake 传入 `-DCMAKE_PREFIX_PATH=/解包位置/release/install`，用 `find_package(D6Construction 2 CONFIG REQUIRED)`，链接 `D6B::Host_double` 或 `D6B::Host_float`。构行库取 `D6B::Provider` 指向的 libD6Build.so.2。完整的模块打开、世界绑定、对象创建、步进和释放可看 tests/atomic18.cpp 及 tests/fixtures/rollback.cpp、world_fixture.hpp。三种方式的路由保持不变。

| 路由 | 外部 D6 | 共同求解 | 入口 |
| --- | --- | --- | --- |
| 一 | D6X_PGS | Bullet SI | D6THostV2.step，D6T_NATIVE |
| 三 A | D6X_PGS | SI 加迁入 TGS 交错 | 同上加 D6T_INTERLEAVED |
| 二 | D6X_TGS | 迁入 TGS | D6XHostV2.step |
| 三 B | D6X_TGS | 迁入 TGS 加活动 SI 行 | D6XHostV2.step |

在原有绑定和构行流程后按世界选择保护模式。在世界所属线程、物理回调之外操作。示例中的 h、w、j 分别为已初始化的宿主表、世界句柄和关节句柄，OK 检查 D6_OK。

```cpp
#include <d6lr/host.h>
D6LRHostV2 guard{};
D6LHostV2 life{};
OK(d6lr_query(D6LR_ABI_V2,sizeof guard,&guard));
OK(d6l_query(D6L_ABI_V2,sizeof life,&life));
OK(life.capacity(w,j,128));
OK(guard.protect(w,D6LR_REQUEST));  // 也可直接 d6r_protect(w,D6LR_REQUEST)
D6XStepV2 step{D6X_ABI_V2,sizeof step,4,0,1./128};
D6Status rc=h.step(w,&step,sizeof step); // 方式二或三 B
D6LStatsV2 stats{};
OK(life.stats(w,&stats,sizeof stats));
if(rc!=D6_OK && stats.failed) { /* 停止推进，按模型重建世界 */ }
```

- D6LR_OFF 默认关闭。D6LR_SUBSTEP 只撤销失败子步。旧 life.protect(w,1) 仍选择后者，传 0 关闭。D6LR_REQUEST 将一次 V2 drive 调用作为提交单位。第三子步失败时，前两步也撤销。计数单位始终为实际尝试的物理子步。未进入物理步的参数拒绝不会制造回滚计数。查询选项用 guard.mode。
- 步长 dt 是单个子步时间。整步模式先保留有界完整历史，沿用最多 262144 个历史槽的总预算。失败恢复后从 life.history 读取此前提交的数据，临时行、热种子、追踪表和失败步报告失效。下一步重新构行、冷启动。保护会增加时间和临时存储开销。
- 读到断裂后，先 D6X_REPAIR，调整阈值，再 D6X_ENABLE。重绑、切换后端、修改容量和释放均在回调外进行。被 Gear 或 Rack 占用的关节须先解除引用。参见 tests/fixtures/feedback.cpp 和 coupling.cpp。
- 应用层若需要通知也随整次调用提交，请在自己的回调中深拷贝有效字段，缓存到调用返回成功后才发布。不能保留短寿命的点、接触头或回调指针。失败后丢弃应用候选事件。回调直接执行的外部操作无法由求解器撤销。

## 归档和重建

同一模型、同精度、相同顺序仍用 life.save / life.restore。顺序相异时先创建对象，依据应用保存的稳定 ID 组装两个零基排列。每个元素为归档该槽位在目标世界中的当前下标。映射包含全部刚体和全部约束，包括宿主原生约束。目标参数、形状、端点、稳定关节 ID、路线和耦合仍必须匹配。例为两个刚体和两个约束均反向注册。

```cpp
uint32_t bodies[]={1,0},constraints[]={1,0};
OK(guard.restore_mapped(w,"arm.d6l",bodies,2,constraints,2));
```

恢复成功后关节枚举顺序回到归档顺序，世界刚体数组、对象地址和外部句柄保留。再次恢复需按当前顺序重新生成映射。重复槽、越界、文件错误及不兼容配置会拒绝。相同形状和物性的匿名刚体仍需应用正确区分。文件不包含场景资源、回调或所有自定义约束的内部数据。不会从任意项目的档案自动生成整个世界。

## 原版独立入口

用 scalar 或 simd 目录的 include、lib/libD6Original.so 及同目录 d6-original-fp32、libD6Prep.so.1.0.0。启动与查询见 worker/original18.cpp 和 public.cpp。将 D6O_ROLLBACK 加入 D6OWorld.flags 才请求原版公开步保护。原版的对象、运行时、碰撞过滤和 CCD 准入条件全部保留，预检拒绝直接返回错误。诊断按需调用 o.result，关闭客户端读取只能省去这次读回和 IPC。原版内部仍会为求解填写其诊断数组。
