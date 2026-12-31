# 双精度专项顺序 9 接手说明

4090 根目录为 `/home/ai/wangky/physics/D6Adapter`。本次新增 `integration-precision-v2`。构建在 `build/d6-fp64-step09-20261220-01`，结果在 `results/d6-fp64-step09-20261220-01`。本说明是增量交接，旧版 `D6Adapter/phase-precision-v2`、原 D6、bullet_p 及先前结果保持原样。没有 Git 提交或推送。

结果目录内的 [专项报告](REPORT.md)、[逐项比较](phase-comparison.csv)、[验收判定](gate.json)、[实际补丁](final/continuous/continuous.patch) 与 [安装包](D6Adapter-Integration-Linux-x86_64.tar.gz) 对应同一构建。

## 如何选入口

- 需要重现原 D6 单精度演进时，在双精度进程中选 D6J_SOURCE32，并用 D6V.step 代替 D6H.step。必须通过 D6J 创建参与本次双阶段的外部关节。用 D6W.configure 开启缓存和种子应用。
- 追求连续状态的双精度保真时用 D6J_HOST64。希望保留原宽准备系数且按双精度求解时用 D6J_MIXED64。两者都保留宿主双精度积分。Host_float 只支持 D6J_SOURCE32。
- D6T、D6H 原有入口继续可用。D6V 的时间步、迭代选项和状态读取沿用顺序 8。切换入口会使旧缓存重新判定。D6V.read 只读取本入口已提交的最后一个物理子步。D6H.read 和 D6T.read 也可读对应阶段结果。
- 方式一使用 D6T_NATIVE 与原生 Bullet 约束混用。方式三 A 使用 D6T_NATIVE 和 D6T_INTERLEAVED，位置预算匹配有效 TGS 位置次数。沿用接触准入、接触冷重启和现有三方交错限制。方式二、三 B 中 D6 自身走 TGS，继续使用既有 TGS 调度，不经本次的 PGS 位姿预测器。

## 最小接入示例

使用 SDK 的匹配版本头文件与库。双精度程序链接 `D6B::Host_double`。以下假定已获取 D6X_ADVANCED 会话、绑定世界、跟踪刚体并填好 D6XJointV2 参数 d。OK 代表检查 D6_OK，遇到错误停止本次调用。世界需使用顺序冲量求解器，关闭 split impulse、Bullet 自身的暖启动和随机排序。

```cpp
#include <d6v/host.h>
D6JHostV2 rows{};
D6WHostV2 warm{};
D6VHostV2 motion{};
OK(api.extension(session, D6J_EXT_HOST, D6J_ABI_V2, sizeof rows, &rows));
OK(api.extension(session, D6W_EXT_HOST, D6W_ABI_V2, sizeof warm, &warm));
OK(api.extension(session, D6V_EXT_HOST, D6V_ABI_V2, sizeof motion, &motion));
d.backend = D6X_PGS;
D6XHandle joint{};
OK(rows.create(session, w, &d, sizeof d, 0, D6J_SOURCE32, &joint));
D6COptionsV2 c{D6C_ABI_V2, sizeof c, D6C_SNAPSHOT | D6C_CACHE | D6C_APPLY,
               D6_REUSE_ALLOW_MOVING};
OK(warm.configure(w, joint, &c, sizeof c));
D6TOptionsV2 o{D6T_ABI_V2, sizeof o, 4, 2, D6T_WARM | D6T_RESTART, 0};
D6XStepV2 tick{D6X_ABI_V2, sizeof tick, 1, 0, 1.0 / 128.0};
OK(motion.step(w, &o, sizeof o, &tick, sizeof tick));
D6VTraceV2 v{};
OK(motion.read(w, joint, &v, sizeof v));
```

无需缓存时可省略 configure，并清除 D6T_WARM。D6_REUSE_ALLOW_MOVING 需按既有运动基底准入语义选择。每个物理步仅调一次驱动，不再追加 host.step 或自行修正姿态。多子步中的 tick.dt 是每个物理子步的时长。外力按宿主每步消费，需要持续加载时按物理步施加。结束后依次销毁关节、解除跟踪、解绑世界、释放会话和模块。SDK 的 client/fp9motion.cpp、fp9shared.cpp、fp9state.cpp 可直接编译。

## 观测合同

`v.paired.phase` 包含两个阶段的行数据、运动速度、最终速度以及反馈。每个 `v.paired.body[k]` 保留七组速度采样。检查 `v.body[k].valid` 后读取已积分动态端。bytes 是运动精度字节数。before 与 after 以世界质心坐标 xyz 开头，后九项为按行展开的旋转矩阵。inverse 是完成本步时实际世界逆惯量的九个元素。before 在关节本子步准备时记录，after 在宿主完成积分与后回调时读取。多个子步只返回最后一次提交。无动态积分结果时不要把零填充字段解释成有效位姿。

## 测试和复现

```bash
A=/home/ai/wangky/physics/D6Adapter
T=d6-fp64-step09-20261220-01
cd "$A/results/$T"
sha256sum --quiet -c bundle.sha256
ctest --test-dir "$A/build/$T/final" -R '^fp9' --output-on-failure
bash "$A/integration-precision-v2/replay.sh"
```

完整复现依赖服务器固定的原仓、历史工程和参考数据，脚本生成新的独立目录。安装包可单独解压，执行 `bash sdk/verify.sh /path/to/new-build`，测试两套安装。完整复现保留最严格的三策略联合判定，预期脚本末尾返回 1。判定文件的 integration_contract 和 source32_accepted 均为 true，all_original_tolerances 为 false。请检查独立状态与输出文件，区分正常测量到的超差和程序本身执行失败。

## 后续顺序 10

继续在相同拓扑、绝对坐标和相对坐标分别受控的场景中，对 1、8、32、64、128、256 关节链与独立岛补做高精度参考。保留本轮三套矩阵与 256 关节压力项，不用 512 步的自由轴解析例替代完整约束链基准。重点追踪双精度路径的局部锚点、相对速度、几何残差与世界位置差。当前没有改动原始阈值，也没有基于本轮进行性能收益声明。
