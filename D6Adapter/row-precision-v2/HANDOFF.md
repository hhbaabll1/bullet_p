# 双精度专项顺序 6 接手说明

4090 上的正式实现位于 `/home/ai/wangky/physics/D6Adapter/row-precision-v2`。本次独立结果目录为 `D6Adapter/results/d6-fp64-step06-20261219-2156`，同名构建目录位于 `D6Adapter/build`。原 D6、bullet_p、历次交付、基线与验收阈值保持原状。未提交或推送。详见 [报告](REPORT.md)。

## 选择哪一种精度

需要全双精度准备和 PGS 行计算时，链接 `D6B::Host_double` 并用 `D6J_HOST64`。需要复现原始 D6 标量行时选 `D6J_SOURCE32`。定位行运算和系数转换各自的影响时，加入 `D6J_MIXED64`。后两者沿用兼容准备系数。单精度宿主只支持 SOURCE32。使用旧入口不会自动启用严格标量运算。

在已绑定世界、取得 D6X_ADVANCED 会话并配置 D6XJointV2 后，可按下例创建。用法与 `client/fp6live.cpp` 一致。示例中的 OK 要求调用返回 D6_OK。

```cpp
#include <d6j/host.h>
D6JHostV2 ext{};
OK(api.extension(session, D6J_EXT_HOST, D6J_ABI_V2, sizeof ext, &ext));
D6XHandle joint = 0;
desc.backend = D6X_PGS;
OK(ext.create(session, world, &desc, sizeof desc, 0, D6J_HOST64, &joint));
D6JInfoV2 info{};
OK(ext.info(world, joint, &info, sizeof info));
OK(ext.capture(world, joint, 64)); // 只在诊断时需要
OK(host.step(world, &step, sizeof step));
// 本例假定存在至少一条活动 PGS 行
D6JSampleV2 t{};
OK(ext.read(world, joint, 0, &t, sizeof t));
D6JResultV2 repeat{};
OK(ext.evaluate(&t.input, sizeof t.input, &repeat, sizeof repeat));
OK(ext.capture(world, joint, 0));
OK(host.destroy(world, joint));
```

- `create` 的第 5 个参数沿用 D6K 的 sweeps 语义，取值上限为 0xfffffe。它不是双阶段迭代次数。双阶段按原 D6T 的 options 设置，普通和交错采用现有宿主步进接口。示例用完后仍需按原 API 释放世界、会话和模块。
- `capture` 默认关闭。重新指定容量会清空旧记录。每个关节最多保留最近物理子步的前 4096 次更新。检查 recorded 和 total 后再按索引读取。超界返回 D6_CAPACITY，未记录返回 D6X_NO_SAMPLE，已销毁返回 D6X_STALE。call 和 row 从 0 起。切到 TGS 后行策略休眠。存档沿用原格式并区分策略，改变策略需重新创建关节。不要把调试样本当作缓存存档。
- `D6JInputV2` 使用预备行的正负号，B 端不再取反。angular_component 已含惯量响应，scale 只用于 SCALED 线性响应。结果为行局部计算值。双精度世界采用 SOURCE32 时，只向共享状态发布局部变化，不能把记录中的局部最终速度直接覆盖到共享刚体。
- 显式使用逐步舍入，要求最近偶数舍入并保留次正规数。适配器不会改写调用方浮点环境。主机构建禁止 fast-math，使用 `-ffp-contract=off`。TGS 的 `setTgsNativeFloatArithmetic` 仍由原世界设置单独控制。

## 验证与复跑

在 Linux x86-64 解压交付目录内的 SDK 后，以下验证不依赖原仓。输出目录需为新目录。

```bash
sha256sum --quiet -c SHA256SUMS
tar -xzf D6Adapter-PGS-Linux-x86_64.tar.gz
bash sdk/verify.sh "$PWD/verify-6"
```

服务器上从头复现使用以下命令。保留顺序 1–3 的 trace 构建、命令和原版数据，顺序 5 的 vector_reference.csv 和 native 结果，以及先前项目的编译依赖。原始工程保持只读。脚本创建全新构建与结果目录。末尾退出码 1 表示严格轨迹仍有超差，须结合 gate.json 区分数值结果和脚本故障。

```bash
cd /home/ai/wangky/physics/D6Adapter/row-precision-v2
sha256sum --quiet -c SOURCE.sha256
bash replay.sh
```

下列是脚本中的核心测试命令。R 和 W 表示另外创建的全新结果和构建根目录。执行完整性检查与打包请直接使用 replay.sh。

```bash
bash test.sh "$R/final" "$W/final" normal
bash test.sh "$R/checked" "$W/checked" sanitized
bash ../precision-v2/validate.sh "$R" "$W"
python3 -B experiments.py "$W" "$R" phases
python3 -B experiments.py "$W" "$R" grids
python3 -B xyz.py "$W" "$R"
python3 -B package6.py "$W" "$R"
```

## 后续排查

先读 gate.json、phase-comparison.csv、source32/ops.json 和 source32-grid/trials.csv。三种策略每种都测过 96 组及 1、256 关节压力。grid.rc 和 numeric.rc 是物理判定，外层 phases.rc 和 gridvalid.rc 是运行状态。正式结果为 final、checked、row-tree、row-public2、xyz、三种精度及其 grid。probe、probe2、probe3、grids 和 sdk6 仅作中间调试。probe2 的测试类型名和 grids 的 ABI 检查已修复，均重新执行。

后续保留 SOURCE32 与 HOST64 两组对照，单列热启动冲量复用、换基、双阶段速度重启、积分与缓存捕获。在 limit_pair 第 9 至 11 帧跟踪积分前速度、位姿和限位偏差，再跟踪下一步构行和两阶段 RHS。不得用原版状态覆盖运行中间量。长链应检查位置及积分误差，种子计数一致不能代替种子值检查。当前没有关于严格标量相对 SIMD 性能的结论。
