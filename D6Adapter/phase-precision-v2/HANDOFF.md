# 双精度专项顺序 8 接手说明

4090 工作根目录为 `/home/ai/wangky/physics/D6Adapter`。新增外部工程 `phase-precision-v2`。本次构建位于 `build/d6-fp64-step08-20261220-0002`，正式结果位于 `results/d6-fp64-step08-20261220-0002`。源文件和结果各自保留一份本说明。结果目录下有 [专项报告](REPORT.md)、[判定数据](gate.json)、[逐项对照](phase-comparison.csv) 和 [安装包](D6Adapter-Phase-Linux-x86_64.tar.gz)。原 D6、bullet_p、以前各阶段的工程和归档未改动，未提交或推送。

## 接入已有程序

请成套使用本次 Linux x86-64 包内的头文件和库。应用通过 CMake 的 `find_package(D6Construction 2 CONFIG REQUIRED)` 和 `D6B::Host_double` 链接，已有程序若只调用 `D6THostV2.step`，保留兼容行为。双精度专项要求在绑定世界、跟踪刚体及取得 D6X_ADVANCED 会话后使用下列入口。示例中 `d` 是填好刚体、帧和轴配置的 D6XJointV2，`w` 是世界句柄，`OK` 需要检查返回值并在错误时停止。纯外部 PGS 可照此使用。

```cpp
#include <d6h/host.h>
D6JHostV2 rows{};
D6WHostV2 warm{};
D6HHostV2 phase{};
OK(api.extension(session, D6J_EXT_HOST, D6J_ABI_V2, sizeof rows, &rows));
OK(api.extension(session, D6W_EXT_HOST, D6W_ABI_V2, sizeof warm, &warm));
OK(api.extension(session, D6H_EXT_HOST, D6H_ABI_V2, sizeof phase, &phase));
d.backend = D6X_PGS;
D6XHandle j{};
OK(rows.create(session, w, &d, sizeof d, 0, D6J_HOST64, &j));
D6COptionsV2 c{D6C_ABI_V2, sizeof c, D6C_SNAPSHOT | D6C_CACHE | D6C_APPLY, 0};
OK(warm.configure(w, j, &c, sizeof c));
D6TOptionsV2 o{D6T_ABI_V2, sizeof o, 4, 2, D6T_WARM | D6T_RESTART, 0};
D6XStepV2 tick{D6X_ABI_V2, sizeof tick, 1, 0, 1.0 / 128.0};
OK(phase.step(w, &o, sizeof o, &tick, sizeof tick));
D6HTraceV2 trace{};
OK(phase.read(w, j, &trace, sizeof trace));
```

每个物理步调用一次 `phase.step`，不要再对同一物理步调用普通 step。上例的 4 和 2 是位置、速度扫描次数。保留一次外力处理和一次物理积分。修改为 `D6T_WARM` 会延续位置阶段的总冲量。只设置 `D6T_RESTART` 表示冷重启。无需缓存时可省去 warm.configure，同时关闭 D6T_WARM。使用后按已有宿主顺序销毁关节、解除刚体跟踪、解绑世界并释放会话。完整可运行代码见 `client/fp8phase.cpp`、`client/fp8feedback.cpp`、`client/fp8cross.cpp`。

| 场景 | 编程约定 |
| --- | --- |
| 方式一，外部 D6 与 Bullet PGS | 添加原生约束，设置 D6T_NATIVE。若混合接触，再按现有协议添加 D6T_CONTACTS，采取冷重启，关闭 D6T_WARM |
| 方式三 A，外部 D6 与 Bullet PGS、迁入 PhysX TGS | 添加 D6T_NATIVE 和 D6T_INTERLEAVED，位置次数与世界有效 TGS 位置次数一致。速度次数可独立配置。重启只移除受控部分，保留原生和 TGS 响应 |
| 方式二、三 B，外部 D6 自身走 TGS | 继续使用既有 TGS 调度和顺序 7 接口。D6H 不把 TGS 改成双阶段 PGS |

沿用现有 SI 前置条件。使用顺序冲量求解器，关闭 split impulse、随机排序和 Bullet 自己的暖启动。所有参加双阶段的外部关节均由 D6J 创建。启用缓存时用 D6W.configure，旧 D6C 配置不能直接混入该步。更换 D6T 与 D6H 入口后重新判定历史，首次不复用。舍入模式须为就近取偶，禁用 FTZ 和 DAZ。非法环境被现有时间步检查拒绝，调用者的浮点环境保持不变。

## 读取证据

`trace.phase` 与 D6T.read 共享已提交的行结果。查看 position_initial、position_total、velocity_initial、velocity_total、position_rhs、velocity_rhs 以及两阶段种子位图。读取 `body[0]`、`body[1]` 前先检查 mask 的对应位。每个槽的前 3 列为线量，后 3 列为角量。0 是基础速度，1 是外力和力矩引起的速度增量，2、3 是位置初末增量，4 是重启后且尚未加入速度种子的增量，5、6 是速度初末增量。槽 2 至 6 不含基础速度和外力。静态端或无求解行的端点可能没有采样。多子步返回最后一次提交。单阶段交错 P=0 不得请求重启，其有效槽为 0、1、5、6。反馈宽度见 feedback_bytes，共享端点运动宽度见 body[k].bytes。

## 验证与复现

从结果目录验证制品，或在独立新目录复现。交付包的 verify.sh 可在解包后单独验证，参数为尚不存在的构建路径。

```bash
A=/home/ai/wangky/physics/D6Adapter
cd "$A/results/d6-fp64-step08-20261220-0002"
sha256sum --quiet -c bundle.sha256
ctest --test-dir "$A/build/d6-fp64-step08-20261220-0002/final" -R '^fp8' --output-on-failure
bash "$A/phase-precision-v2/replay.sh"
```

replay.sh 使用 4090 上固定的项目布局和既有基线，输出新的构建与结果目录。脚本先审计再按全轨迹标准返回状态。本次专项通过，全轨迹仍超差，因此完整重放预期最终状态为 1。请查看 gate.json 的 phase_contract、all_original_tolerances 及各 profile，勿用单个退出码代替分项判定。安装包可以脱离服务器使用，源码重建仍需固定依赖。原交接文件保持冻结，本文件作为顺序 8 的增量交接。

## 下一步建议

保留本次结果，继续追踪 limit_pair 第 11 帧 SOURCE32 的首个行右端项差异，逐步核对上一帧姿态积分、局部帧变换、下一帧间距与速度投影。MIXED64、HOST64 也需检查 lock_x_pair。另查 96 组矩阵中的 40 个位置超差组与 256 关节压力项。原版和双精度宿主各自的输入、状态与算术边界需要分别记录。现有证据尚不能把全部差异归于某一个运算。
