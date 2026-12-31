# 顺序 20　外部 D6 性能与等精度验收

本目录为 4090 上 D6Adapter 的独立增量工程。D6 原仓、bullet_p、顺序 1 至 19 的工程与结果继续按既有清单校验。CMake 使用服务器上的固定依赖。验收包里的源码能在这套基线上复验，未打包两个原仓。不同平台需自行匹配编译器、ABI、依赖与 CPU 亲和性。

## 运行与查阅

在 4090 运行。默认生成新的 d6-step20-replay-日期-时间 子目录，已存在的名称会被拒绝。请避免同时在 CPU 2 运行其他测试。

```bash
cd /home/ai/wangky/physics/D6Adapter/performance-v2
sha256sum -c --quiet SOURCE.sha256
bash tools/replay.sh
```

本轮已建好的运行环境如下。每套测试会自行创建结果子目录，请勿用现有目录覆盖重跑。

```bash
A=/home/ai/wangky/physics/D6Adapter
R=$A/results/d6-external-v2-step20-20261219-0346
W=$A/build/d6-external-v2-step20-20261219-0346/release
BASE_TREE=$A/build/d6-external-v2-step19-20261219-0319/tree
export D6Q_PREFIX="$W/batch/install"
```

- 共享世界继续用 `$W/tree/install`。用 `find_package(D6Construction 2 CONFIG REQUIRED)` 和 `D6B::Host_float` 或 `D6B::Host_double`，模块路径为 `$W/tree/install/lib/libD6Build.so.2`。同一可执行文件只链接一套匹配的宿主动力学库。已有世界和关节接口不变。高级 PGS 和 TGS 会自动使用本次外部实现的改动。
- 仅在本进程反复单独调用公共构行与转换接口时，建议用 `$W/public2/install` 作为 CMAKE_PREFIX_PATH。这套安装仍使用同一组 D6B::Host 目标。在同一个可执行程序中只选一个安装前缀，不同时链接两套 Host 库。公共构行版本对外发布时复用 Session::prepare，适配器物理步内仍走私有缓冲区。仅 loader.cpp、adapter.cpp、core.cpp 使用 GCC 的 `-mstringop-strategy=libcall`。可用 `transfer/public.sh` 和 `transfer/check.sh` 单独复验。该配置是构行专项的受测版本，整世界性能及跨进程数据分别属于上、下两套独立构建。
- 独立原版 FP32 进程用 `$W/batch/install`。客户端、工作进程与头文件成套使用，保留旧单条入口。外部库通过 `d6x_query` 所在的 D6X_ENTRY 获取 API。单次加载后复用会话。新协议的进程握手使用独立签名，请勿只替换客户端。
- 方式一由外部 D6 和 Bullet 约束走 PGS。方式二由外部 D6 与迁入约束走 TGS。方式三 A 把外部 D6 分给 PGS，方式三 B 把它分给 TGS。三 A 和三 B 同时保留 Bullet PGS 与迁入 TGS，并在同一组动态体上交错。构建、绑定、施力、反馈、回收和选路见 [共享世界示例](routes/fixture.cpp)。[等精度示例](cost/) 另含普通 PGS、高级 PGS、TGS、双阶段 PGS 和缓存选项。

## 批量力与力矩

只用于独立原版后端。已有的 D6OChange 仍需填写版本、结构体大小、刚体 ID 和 D6O_FORCE。空间单位和累积顺序沿用原版。下面的 session 和 world 分别是该客户端的会话和已创建世界。完整可编译实例在 [ipctest/loads.cpp](ipctest/loads.cpp)。

```cpp
#include <d6q/loads.h>
D6Status submit(const D6XApiV2& api, D6XHandle session, D6XHandle world,
                const D6OChange* loads, uint32_t n, uint32_t& done) {
    done = 0;
    D6QApiV2 batch{};
    auto rc = api.extension(session, D6Q_EXT_LOADS, D6X_ABI_V2, sizeof batch, &batch);
    if (rc != D6_OK) return rc;
    return batch.apply(world, loads, sizeof(D6OChange), n, &done);
}
```

扩展查询可在会话创建时做一次，再保存函数表。旧客户端未提供扩展时，调用者可以在提交前改用 o.change。数组按原序分包，单次调用锁定对应世界，零条允许空数组。done 必须指向独立内存。参数错误时，done 给出已成功施加的前缀，失败条及后续未施加，前缀不会回滚。传输断开时只能确认已应答的包，应销毁该世界，从有效状态恢复。禁止从头重发已施加的载荷。该接口不包含 step，仍需按原配置单独步进。

## 实现边界

1. [宿主构建副本](src/overlay.py) 只更新独立临时树中的 v1/src/state.hpp、world.cpp 及 v2/src/host.cpp、core.cpp。每个关节最多保留一块闲置阶段记录，再用前清空。只有活动记录能被读取。原有断裂记录、回滚、失效和有效性检查不变。为阶段容器预留空间，预检时每约束只查询一次后端。刚体到锚点的臂向量和锁定修正每个批次计算一次。公共 V2 prepare 在私有临时行上验证后才发布，内部直接使用与 Session 相同的 provider 入口。
2. [独立原版后端](ipc/overlay.py) 在构建目录复制 original-v2 后修改客户端、工作进程和私有协议。只增加可选操作码，D6XOriginalV2、既有归档和原求解器未改。新接口声明见 [loads.h](ipc/loads.h)。原工作进程 Body::apply 逐条执行同样的浮点运算。原始预处理、力限、缓存、种子和双阶段求解沿用原静态库。
3. 原版 PGS 与已迁入的 TGS 继续按各自语义工作。进程间批量提交的收益不适用于宿主内存中的约束。完整性校验见 [tools/identity.sh](tools/identity.sh)，构行、准备和求解的细节见报告中的证据表。

## 计时与裁决

- A 组用 238 个姿态、459 行分别走构行动态库直调、Session、V2 和 BulletAdapter。每组 10 个镜像区块。prepare 的口径为单姿态摊销，P95 以整轮 238 个姿态计。open_acquire 为世界创建之前的模块加载和会话取得。same.py 固定相同的库路径与进程参数，先验证新旧库二进制相同。
- [B 和 D 组](routes/README.md) 对比四条混合路线及不创建外部 D6 的宿主。附加 [分配诊断](allocation/) 只统计当前线程在步进内可拦截的 C++ operator new。事件诊断覆盖主动清除连续状态、后端切换、无效后端、错误 ID 和下一步。计时区不记录这些诊断。
- [C 组](fixed/README.md) 复跑原仓矩阵。另以首样本 40 帧的完整状态与阶段冲量、全部样本的逐帧单精度投影摘要与种子计数作对照。1 与 256 关节的压力点仅作边界诊断。
- [E 组](cost/README.md) 以 8 关节受载链比较同误差下的计算成本。protect.py 用顺序 1 的 [既有基线](cost/step01.tsv) 固定要保护的对手与路线，再用本轮扫描的获胜预算进行独立配对。
- 单项脚本的 3 表示原始判据未满足，以日志为准。tools/analyze.py 的 3 为与原版有差异，4 为性能排查线触发，其他非零需查明测试或数据失败。相对速度比的方向见各组说明，assessment 统一以新耗时除以旧耗时。阈值不随测量结果调整。物理误差门槛、统计波动和性能排查线单列。可以在解压后的结果包中用 `python3 -B performance-v2/tools/analyze.py . replay-check` 复核原始统计。保留原退出码，包括已知的双精度差异。

## 复核诊断

本次首次分配探针在无分配的原生帧上错误地提前退出。修正后以同一二进制的双阶段帧作为阳性对照。旧报告在 allocation 和 clean/allocation，重测文件在 checked/allocation，最终统计以 checked/assessment 为准。全新运行 tools/replay.sh 直接使用修正探针，默认在 clean/allocation 和 assessment 下生成结果。离线工具自动区分两者。

构行客户端的中间试验仅作诊断。transfer/test.sh 的第三个参数为不同的结果目录名，其后的选项传给 GCC。transfer 用 -mstringop-strategy=libcall，link 用 -flto -ffat-lto-objects，inline 在 link 基础上再加 -finline-limit=1200 -fno-partial-inlining。measure/layout.sh 改变调用程序布局，transfer/lean.sh 只链接无世界的通用入口。public 只复用公共会话。最终 public2 同时复用会话并调整复制策略，以 confirm 的独立样本复核。上述试验均未替换原项目文件。
