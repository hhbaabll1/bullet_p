# D6Adapter 双精度专项 5 交接

工程根目录为 `/home/ai/wangky/physics/D6Adapter`。新增 `response-v2`，只依赖现有项目和顺序 4 的 `precision-v2`，不覆盖之前的文件。4090 本次标签为 `d6-fp64-step05-20261219-2123`。

## 入口与约束

- 先读 [报告](REPORT.md)、[验收状态](gate.json)、[变化清单](changes.csv)。前序归因见 `precision-audit-v1/REPORT.md` 与 `precision-v2/REPORT.md`。原有两个仓库、SDK、顺序 1–4 的目录指纹保持原协议。本轮没有 Git 提交和推送。
- 构建根目录为 `build/d6-fp64-step05-20261219-2123`，结果根目录为 `results/d6-fp64-step05-20261219-2123`。只使用 final、checked 和正式 SDK。trial 是早期试编译。compat、phase、nativegrid 等外层脚本码只记录程序是否执行完。严格物理判定见 `native/numeric.rc`、`native_matrix.rc` 和 gate.json。
- 入口为 `include/d6e/host.h`。高精度以关节为单位，使用匹配的 `D6B::Host_double`、`D6X_ADVANCED` 会话和 `D6E_NATIVE` 显式创建。单精度请求该模式返回 D6_UNSUPPORTED。不要运行时篡改 State 标志。后端切换沿用旧接口并保留创建精度。需要改变准备策略时重新创建关节。
- 对于受控 PGS 行，真实响应读 `D6KTraceV2.rows[i].response`。同一调用中的 `map.plan.response[i]` 保留原版 FP32 预处理结果。对齐时区分这两处。D6N 描述的是旧策略载体和一般数值边界，D6E.info 单独报告所选 PGS 系数宽度。
- TGS 保留自身速度、子步、限位和动态惯量更新。要求宿主标量算术时显式 `world.setTgsNativeFloatArithmetic(false)` 并查看实际 `map.native_float`。此设置作用于世界，精度选择本身不替调用方改变世界配置。TGS 的 interleaved 观察标志固定为真，需要同时检查 Bullet 准备行数及真实交错次数。
- `D6L` 复用原存档结构。兼容关节保留原布局值，新策略在原有 sweeps 签名的未使用值域内标识。跨策略及跨位宽存档不能直接互换。未增加运行时策略切换或对历史缓存的隐式转换。

## 重跑

```bash
cd /home/ai/wangky/physics/D6Adapter/response-v2
sha256sum --quiet -c SOURCE.sha256
bash replay.sh
```

脚本为每轮创建新目录。需要上轮构建、SDK、原版输入和压力客户端保持可读。先做历史完整性、常规与清理器回归，再做兼容和新策略的两个数值实验，随后打包、重定位、测试。所有证据生成后，仍有原版数值超差时脚本最终返回 1。参见 `replay.sh` 中的分步命令。打包和运行通过不改变物理验收结论。

在已创建的全新 R 和 W 下可分别执行以下专项步骤。

```bash
bash test.sh "$R/final" "$W/final" normal
bash test.sh "$R/checked" "$W/checked" sanitized
bash ../precision-v2/validate.sh "$R" "$W"
python3 -B native.py "$W" "$R"
python3 -B fp5matrix.py "$W/final/install" "$R/native_matrix"
```

## 继续顺序 6

先核对 [两阶段明细](native/double.phase.csv) 与 [原版](numeric/source.phase.csv) 的 lock_x_pair 前五帧、limit_pair 第九帧起的有效行。固定本次两套准备系数，分开测试后续点积、乘加顺序、限幅、累计冲量和写回增量。不要用将高精度状态整体降为 FP32 的方式清除原版残差。保持原版轨迹对照和独立物理参考两套标准，继续保留后续缓存、重启、积分和长链专项。
