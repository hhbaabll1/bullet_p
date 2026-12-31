# 顺序 21.1 至 21.5 使用与复测

## 在 4090 上使用

新库采用顺序 21 的独立混合宿主 SDK，包括原有的逐关节后端选择、事件订阅、双阶段、缓存、接触选项和回滚。原版工作进程以及顺序 19、20 的独立应用保持原有入口。静态链接的客户需要重新链接。只选一个匹配的宿主版本与一种精度。

```bash
cd /home/ai/wangky/physics/D6Adapter
export A=$PWD Z=$PWD/host-cost-pgs-v2
export J=$A/build/d6-host-cost-step21-pgs-20261222-01/final
export O=$A/results/d6-host-cost-step21-pgs-20261222-01/final
export I=$J/release/install
python3 -B "$Z/gate.py" "$O"
```

现有 CMake 客户端用 `-DCMAKE_PREFIX_PATH="$I"` 配置全新构建目录。安装布局中 release/install 和 deps 的相对位置要保持一致。示例中的 app 是已有的可执行目标。

```cmake
find_package(D6Construction 2 CONFIG REQUIRED)
target_link_libraries(app PRIVATE D6B::Host_double)
target_compile_features(app PRIVATE cxx_std_17)
target_compile_options(app PRIVATE -ffp-contract=off)
```

单精度使用 D6B::Host_float。程序加载同一安装树下的 lib/libD6Build.so.2。无需添加性能开关。只有计数测试编译了 D6HC_INSTRUMENT，发布库中没有 d6hc_trace、pgsLevel、pgsHits 或 pgsMark。guard.cpp 和 profile_si.py 中的切换仅供诊断。原接口、常量和结构体布局不变。

同世界接入示例见 transition.cpp 及包内 client/world_fixture.hpp。运行顺序包括加载会话、bind、内置约束、多子步、注册观察者、拒绝和重试、未知派生类、外部 PGS、切 TGS、禁用、恢复、再切换、销毁及解绑。四种混合方式共用原接口，具体示例在包内 client/four.cpp。

## 从离线包验证

在 Linux x86-64 上使用兼容 GCC C++ ABI、CMake 3.21 以上和 Python 3。仅运行离线客户端不需要原始工作区。包中包含发布 SDK、依赖头文件与必要静态库。未附带原版机器人模型、策略或顺序 19 的独立程序。

```bash
job=$(mktemp -d)
tar -xzf "$O/D6HostCost21-PGS-linux-x86_64.tar.gz" -C "$job"
bash "$job/HostCost21/replay.sh"
```

脚本先核对包内文件哈希，然后在新的临时目录通过 find_package 构建客户程序。执行 8 个 CTest、两套精度切换轨迹与双精度四路回归。调用者如果只使用原始 bullet_p 且从不接入外部模块，可以保持原有构建。

## 核对性能

```bash
python3 -B "$Z/measure.py" "$O"
python3 -B "$Z/gate.py" "$O"
```

measure.py 从逐帧计时重算区块、状态签名、配对比、P95 和合并置信区间。gate.py 额外核对清单、原宿主重新链接的测试、四路、SDK 旧版比较、消毒器、安装包与下游示例。Python 3.12 已在 Linux 和 Windows 上验证。结果以 summary.json、residual.csv 和 performance.csv 为准。核对通过时显示 PGS_RESIDUAL_CLEARED，任一加长试验的四项关键区间上界为正或正式矩阵合并区间上界为正均会失败。不要使用 -O 或在已封存目录内生成 Python 缓存。

在 4090 原构建依赖仍在时，可运行下列命令新建独立结果目录并复测全部步骤。

```bash
bash "$Z/rebuild.sh"
```

脚本依赖顺序 1 原宿主静态库、双精度顺序 13 的私有叠加层与 compile_commands.json、顺序 18 的 SDK 和依赖、顺序 21 的 host-cost-v2 及 build、results 下 d6-host-cost-step21-20261222-01/final（包括 official 的冻结对照程序）、bullet_p/build/native-complex-20261215 的原测试对象、现有完整性检查工具。先核对冻结输入，在新的私有副本构建，再运行诊断、原安装对照、两轮加长试验和两个正式计时批次。保持 CPU 2 可用，计时期间不要并发编译。浮点选项沿用既有协议。之后执行各自的功能回归、受控计数、ASan/UBSan 和离线重定位。所有试验都在 D6Adapter/build 与 results 内新建路径。

单独重跑计时可在上述 J 和 O 设置好的 shell 中运行。输出目录必须尚不存在。

```bash
dest="$O/../repeat-$(date +%s)-$$"
taskset -c 2 python3 -B "$Z/run.py" "$dest" "$J/official"
```

归档文件的生产部署只使用 release/install。san 使用 ASan/UBSan 检查本轮新编译代码及测试，原版未插桩的静态对象仍按其原设置链接。trace 只用于验证分支实际命中情况。旧的 SDK、源码和测试目录均保留。
