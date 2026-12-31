# 双精度专项顺序 7 接手说明

本轮独立工程在 4090 的 `/home/ai/wangky/physics/D6Adapter/cache-precision-v2`。正式结果在 `D6Adapter/results/d6-fp64-step07-20261219-2243`，构建在 `D6Adapter/build/d6-fp64-step07-20261219-2243`。接手时使用本版匹配的库与头文件。原 D6、bullet_p 和历次交付保留原状。无提交或推送。[专项报告](REPORT.md) 和 [判定汇总](gate.json) 位于结果根目录。

## 在现有场景使用

按顺序 6 绑定世界、跟踪刚体，取得 D6X_ADVANCED 会话与 D6XHostV2。双精度程序链接 `D6B::Host_double`。下例使用全双精度的 PGS 准备、行运算和缓存。OK 表示检查返回 D6_OK。请在关节创建后、步进前调用 configure。

```cpp
#include <d6w/host.h>
D6JHostV2 rows{};
D6WHostV2 warm{};
D6CHostV2 legacy{};
OK(api.extension(session, D6J_EXT_HOST, D6J_ABI_V2, sizeof rows, &rows));
OK(api.extension(session, D6W_EXT_HOST, D6W_ABI_V2, sizeof warm, &warm));
OK(api.extension(session, D6C_EXT_HOST, D6C_ABI_V2, sizeof legacy, &legacy));

D6XHandle joint = 0;
desc.backend = D6X_PGS;
OK(rows.create(session, world, &desc, sizeof desc, 0, D6J_HOST64, &joint));
D6COptionsV2 options{D6C_ABI_V2, sizeof options,
    D6C_SNAPSHOT | D6C_CACHE | D6C_APPLY, 0u};
OK(warm.configure(world, joint, &options, sizeof options));
OK(host.step(world, &step, sizeof step));
OK(host.step(world, &step, sizeof step));
D6WTraceV2 trace{};
OK(warm.read(world, joint, &trace, sizeof trace));
if (trace.admission == D6_REUSE_READY) {
    // 用 position_seed_rows 和 velocity_seed_rows 区分实际注入和预测
}
OK(legacy.clear(world, joint));
OK(host.destroy(world, joint));
```

- 仅需要快照时选 D6C_SNAPSHOT。需要保存并预测但不注入时选 D6C_SNAPSHOT | D6C_CACHE。实际注入还需 D6C_APPLY。双阶段另要求 D6T_WARM，开启 D6T_RESTART 时才给速度阶段重新注入。速度阶段沿用位置累计值时，不能再叠加速度种子。
- 需要缩放、混合预处理、矩形缓存、换基或运动基底时，按原项目条件显式设置 reuse_flags 中的 D6_REUSE_ALLOW_SCALED、ALLOW_MIXED、ALLOW_PREPARED、ALLOW_BASIS_CHANGE、ALLOW_MOVING 和 ALLOW_MOVING_MIXED 等对应标志。上述示例适用于普通静态基底。没有放宽运动学锚点或接触准入。
- 精度沿用创建时的 D6J 策略。D6J_SOURCE32 使用原版 FP32 缓存和原版换基，支持两种宿主。D6J_MIXED64 使用 FP32 准备系数和 FP64 缓存，D6J_HOST64 使用 FP64 准备系数和缓存，两者限双精度宿主。TGS 原生浮点开关独立，选择原生 FP32 TGS 会在应用种子时遵守该后端宽度。需要双精度宿主标量 TGS 时设置 `world.setTgsNativeFloatArithmetic(false)`。
- D6W.configure 只接收由 D6J 创建的关节。D6C.configure 会切回兼容缓存。两个入口之间切换使已有历史失效。原 D6C.clear 可清除两种缓存。D6L 存档沿用原结构，区分缓存策略，合法恢复后重新冷启动，临时种子不写入存档。
- live read 的 active、source、filtered 记录刚完成的物理子步，槽 0、1、2 分别对应单阶段、位置和速度。candidate、seed 对应本步开始时的预测和实际注入，槽 0 为位置，槽 1 为速度或单阶段。先看 phases、count、candidate_count 及两种 seed_rows 位掩码。预测就绪不等于已经应用。
- D6C.snapshot 和 D6C.report.candidate 继续提供兼容视图，真正的高精度候选和两阶段种子读 D6W.read。超出原格式范围时检查 legacy_snapshot 和 legacy_candidate。D6W.replay 可独立验证既有两套计划的换基，输入为旧步总冲量和新旧上下文。D6_OK 表明完成调用，只有 why 为 D6_REUSE_READY 才有输出。拒绝时保持调用者的输出不变。

## 编译复验

解压完整证据包后，在 Linux x86-64 上可使用 SDK 独立验证。需要 CMake、C/C++ 编译工具和全新输出目录。

```bash
sha256sum -c --quiet SHA256SUMS
tar -xzf D6Adapter-Cache-Linux-x86_64.tar.gz
bash sdk/verify.sh "$PWD/verify-cache7"
```

服务器全套复跑命令如下。保留原版依赖、顺序 1–6 的参考与脚本。每次生成新目录，完整数据生成后若原版严格轨迹仍超差，replay.sh 最终返回 1。应同时查看 gate.json 的 cache_contract 与 all_original_tolerances。

```bash
cd /home/ai/wangky/physics/D6Adapter/cache-precision-v2
sha256sum -c --quiet SOURCE.sha256
bash replay.sh
```

分步执行时，先创建全新 R、W 并指定为绝对路径。完整审计还需 replay.sh 中的 before、after 和对应状态码文件。

```bash
bash test.sh "$R/final" "$W/final" normal
bash test.sh "$R/checked" "$W/checked" sanitized
bash ../precision-v2/validate.sh "$R" "$W"
python3 -B ../row-precision-v2/experiments.py "$W" "$R" phases
python3 -B grid.py "$W" "$R"
python3 -B compare7.py "$W" "$R"
python3 -B ../row-precision-v2/xyz.py "$W" "$R"
python3 -B package7.py "$W" "$R"
```

## 接下来检查

使用 final/warm、checked/warm、worker7check 和三套 *-grid 的正式记录。probe、probe2、extra、worker7 为试编译或首轮诊断。顺序 7 已核对两阶段的缓存种子与对应速度增量。下一步继续沿原计划核查双阶段求解的速度重启、组内清零、阶段末速度及共享状态交换，再核查积分和下一帧限位 RHS。重点保留 limit_pair 第 9 至 11 帧和 256 关节长链。不要用原版数值覆盖运行中的物理状态。
