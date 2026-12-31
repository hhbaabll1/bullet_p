# 双精度专项 11 接手说明

本轮独立目录在 4090 的 /home/ai/wangky/physics/D6Adapter。固定结果目录为 results/d6-fp64-step11-20261220-01，构建在 build/d6-fp64-step11-20261220-01，测试源和本说明在 route-validation-v2。请在结果根目录读取 [专项报告](REPORT.md)、[验收数据](gate.json) 与 [行掩码记录](four/events.csv)。该说明接续 spatial-precision-v2/HANDOFF.md。保留了此前的接手文档和交付清单。

## 调用方式

依赖顺序 10 的 D6Construction 2 安装目录，客户端用 C++17 链接 D6B::Host_double 和 dl，加载同包 libD6Build.so.2。完整示例见 [four.cpp](route-validation-v2/four.cpp)。会话按 D6X_ADVANCED 获取，绑定世界、跟踪刚体，再从 D6J.create 选择行策略。D6W.configure 设置缓存，D6W.read 与 D6C.report 对照种子、阶段总冲量和真实路由。

| 路由 | D6XJointV2.backend | 同伴注册 | 推进 |
|---|---|---|---|
| 一 | D6X_PGS | addBulletPGS | D6V.step 或 D6Z.step，设 D6T_NATIVE |
| 二 | D6X_TGS | addPhysXTGS | D6X.step |
| 三 A | D6X_PGS | addBulletPGS 与 addPhysXTGS | 同一，再加 D6T_INTERLEAVED |
| 三 B | D6X_TGS | addBulletPGS 与 addPhysXTGS | D6X.step，由宿主交错 |

D6Z_RELATIVE64 适用于外部 PGS 的 MIXED64 与 HOST64。不要对混合场景请求 GRID32。PGS 需要热启动时选 D6T_WARM，双阶段速度重启再选 D6T_RESTART。TGS 由宿主调度，走缓存配置，保留 TGS 语义。每个物理步只走一个入口。运行中变更外部后端使用 D6X.reroute。解绑前移除同伴、销毁关节、取消跟踪并释放会话。主程序设为双精度宿主、禁用原生 SI 随机排序和 split impulse。完整接触场景的额外标志见 fixtures/fixtures.patch 和原专项，不宜直接套用无碰撞主场景。

## 复验命令

仅复跑四路客户端时以下脚本新建唯一命名的子目录，使用已存在的顺序 11 常规安装树。

```bash
cd /home/ai/wangky/physics/D6Adapter
key=d6-fp64-step11-20261220-01
tag=rerun-$(date -u +%Y%m%d-%H%M%S)-$$
bash route-validation-v2/four.sh "$PWD/build/$key" "$PWD/results/$key" "$tag"
```

完整重放需要原服务器的 D6、bullet_p、原 SDK、历史回归夹具与顺序 10 的安装包、构建目录和结果。请保留旧目录。完整脚本会自行创建新的 build 和 results 目录。

```bash
cd /home/ai/wangky/physics/D6Adapter
bash route-validation-v2/replay.sh
```

脚本按独立任务组织。此次实跑采用相同任务分组，部分构建并发执行。replay.sh 将其串行化，经过 Bash 语法检查，未另做第二次从零串行全量重建。每一步的标准输出及状态见同名 log 与 rc 文件。原版数值脚本的实际退出码在 original_numeric.status。audit11.py --check 仅核验记录，完整打包退出 3 表示严格数值仍有差异，完整性断言异常则中止。审计脚本按冻结版本验收，后续改进数值结果后需复核预期数量，不能通过放宽容差来消除差异。

在结果目录执行 `sha256sum --quiet -c bundle.sha256`。下载的 ZIP 解压后执行 `sha256sum --quiet -c SHA256SUMS`。离线包保留四份帧表与事件表的摘要，逐字节相同的原始表仅含一份。安装包继续沿用顺序 10，未重复打包。

## 文件及数据说明

- four.cpp、CMakeLists.txt、four.sh 和 asan11.py 构建只读观测客户端。fixtures11.py 将既有 15 个夹具分别绑定到两套双精度策略，原文件不变。controls11.py 运行接触选项和额外迭代预算对照。analyze11.py 独立核对逐轮记录、移除同伴、注册顺序及平移。audit11.py 验证版本、数值和完整性，replay.sh 编排全套重放。
- four/frames.csv 里的 route 取 1、2、3、4，后两者表示三 A、三 B。policy 取 1、2、3，对应 SOURCE32、MIXED64、HOST64。driver 的 0、1 为冷启动，2、3 为热启动并在 PGS 上重启速度，4、5 为仅热启动。奇数在 PGS 上选择相对坐标。切换到 TGS 时以实际 relative 和 restart 列为准。a、b、c 已减整体平移量。external、point、fixed 为各自反馈力乘步长。
- four/events.csv 里的 backend 为 1 时是 SI，2 时是 TGS。iteration 是统一轮次，raw_iteration 为宿主原始编号。after 为 0 或 1 分别表示求解前后。d6、p2p、fixed 代表按各自后端最新观测更新的冲量账目。当前批次有效行以 mask 为准。analysis/translation_cases.csv 中的 id 与 ref 可直接关联两张原始表查首个超限帧。analysis/routes.csv 中常驻组数不含 20 组动态切换。
- 本轮早期 probe 调试记录只留在服务器用于追溯，反映观测端对迭代编号、分组重启和原生浮点子步的初始假设。正式验收以 four、four_tree、four_public2、four_checked 及分析脚本为准。未通过放宽冻结门槛改变结论。
