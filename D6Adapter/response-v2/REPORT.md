# 双精度专项顺序 5　质量、惯量、有效响应与后端准备系数

**双精度准备专项通过。与原版 FP32 的全量数值一致性仍未通过。** 在 4090 的独立 D6Adapter 中实现按关节选择的高精度准备。旧入口保留原行为，单精度与双精度宿主的四条既有路由继续可用。没有修改 D6、bullet_p 两个原项目或推送 Git。完整复跑方法见 [交接文档](HANDOFF.md)。

## 实际合并位置

| 层次 | 新增内容 | 复用与范围 |
|---|---|---|
| 构建 | 版本化 D6E 外部表、只读模式查询、创建时确定精度。新策略要求双精度宿主及高级会话 | 保留原 D6 构行、D6N 输入、行身份、符号、预处理变换、质量倍率和源版微小响应准入规则。原版参数、预处理计划仍是 FP32 |
| 准备 | 当前两端质量、世界逆惯量、真实矩臂与行方向参与计算。倍率分别作用于线性与角向响应。动态端计算响应，静态及运动学端不增加响应。初速含运动学与已安排的力、力矩作用，排除本轮求解增量 | 原有 PGS 受控行写入真实 `m_rhs`、`m_jacDiagABInv`、`m_cfm`、冲量上下界与两阶段常数。普通 SI 的微小倍率特例也调用相同双精度核心。原接口继续走原版系数函数 |
| 求解 | PGS 双阶段和单阶段均读取实际准备结果，D6K 可查看初始与当轮值。TGS 按世界设置使用原有标量或 native-float 算术，保留其独立子步公式 | 沿用已有行更新、热启动、Velocity Restart、缓存、反馈、积分及写回。Bullet 继续负责世界、刚体、原生 SI/PGS 约束与共享调度。已迁入的 TGS 负责其路由的约束。本轮未改 Articulation 的树内响应或接触求解器 |

### 计算方法

对当前活动约束行，两端各自贡献 `sL × invMass × (Jv·Jv) + sA × Jw·(Iworld⁻¹ Jw)`。加总得 G，另计不带倍率的响应。世界逆惯量直接取宿主当前张量，矩阵乘积复用于角向速度响应与行准备。调用方提供的诊断张量须对称、半正定。源版预处理计划只提供行、变换和源版准入信息，不再把其中已经舍入的响应作为高精度系数输入。

- 硬等式使用 `1/G` 和当前初速。限位沿用原版恢复阈值、间隙方向、KEEP_BIAS 及速度阶段偏置规则。
- 对弹簧，设 `a = dt² k + dt d`，`b = dt (d target − k error)`。力弹簧使用 `x = 1/(1+aG)`，加速度弹簧使用 `x = 1/(1+a)` 并将作用项除以 G。CFM 直接保留 x，避免由已舍入的冲量乘子二次相减。激活的驱动力上限按物理 dt 换算一次。
- 新路径从原版 FP32 活动行的物理参数出发，保留主机的有效响应、实际 dt 和初速的 FP64 位数。按原版许可检查极小弹簧和极小倍率，不降低拒绝门槛。物理模型一致，浮点舍入位置有意不同。
- 独立 `evaluate` 提供单行的 PGS 系数与断裂裁剪前的上下界。实际受控行仍接受宿主响应阈值、行合法性和断裂裁剪。该接口不替代构行或求解，也不能恢复进入原版 FP32 预处理之前丢失的位数。

## 使用方式

4090 上的源码在 `/home/ai/wangky/physics/D6Adapter/response-v2`。正式安装前缀为 `/home/ai/wangky/physics/D6Adapter/build/d6-fp64-step05-20261219-2123/final/install`。独立 SDK 解压后可直接执行 `bash sdk/verify.sh /tmp/d6e-新目录名`。选 tree 或 public2 中的一套，链接同一 ABI 的 D6B::Host_double。示例见 [四路由](response-v2/fp5routes.cpp)、[生命周期](response-v2/fp5life.cpp) 和 [旋转惯量](response-v2/fp5spin.cpp)。

原有 D6K 创建入口维持原版系数。在已有的高级会话、宿主世界和有效描述符上，可改为以下调用。示例中的 check 要求返回 D6_OK。

```cpp
#include <d6e/host.h>
D6EHostV2 e{};
check(api.extension(session, D6E_EXT_HOST, D6E_ABI_V2, sizeof e, &e));
D6XHandle joint = 0;
check(e.create(session, world, &desc, sizeof desc, 0, D6E_NATIVE, &joint));
D6EInfoV2 info{};
check(e.info(world, joint, &info, sizeof info));
```

- `D6E_COMPAT` 沿用原版 PGS 系数。`D6E_NATIVE` 开启双精度准备，单精度宿主明确拒绝。第 5 个参数 0 表示受控 PGS 行不额外指定位置轮数。非零轮数沿用 D6K 规则，`D6E_ORDINARY` 专供普通宿主模式，常规 SI 行仍用宿主准备。
- 方式一和三 A 选择 D6X_PGS，方式二和三 B 选择 D6X_TGS。其余约束仍按原协议注册。后续通过 host.step、D6K.step 或原有两阶段入口运行。需要 TGS 标量路径时，由应用对双精度世界调用 `setTgsNativeFloatArithmetic(false)`。新扩展不会擅自改变整个世界的设置。
- 选择跟随关节生命周期。普通更新、后端重路由不改变策略。旧存档的布局值保持原样，高精度对象使用原有布局签名保留值域识别策略。异策略恢复被拒绝，既有世界不被覆盖。

## 验证结果

| 验收 | 结果 |
|---|---|
| 双精度独立 long double 参考 | 38 组正例，304 个字段，最大相对误差约 3.67×10⁻¹⁶。20 组拒绝均保持输出不变 |
| 真实两体等式 | 响应 1.5 时，原系数 0.66666668653488159，新路径 0.66666666666666663 |
| 真实旋转惯量 | 旋转、改质量和主惯量前后，响应分别为 1.3069266184803825、0.66008899245818253。与主轴独立参考相符。源版计划分别为 1.3069266080856323、0.6600890159606934 |
| 四路由与生命周期 | 单双精度各四路由真实传力，独立核对 Bullet 行、TGS 行和交错轮次。PGS→TGS→PGS 重路由、动态质量、存档拒绝、普通微小响应、TGS 算术开关往返通过 |
| 完整回归 | [常规](final/ctest.log) 与 [ASan、UBSan、泄漏检查](checked/ctest.log) 各 159/159。V1 两精度各 55/55。重定位安装 [tree](fp5-tree.tests.log) 和 [public2](fp5-public2.tests.log) 各 57/57 |
| 原版构行及预处理 | 7,696 输入、51,319 行、1,129,018 次比较差异为零。61,432 份计划无差异 |
| 默认兼容模式 | 两种交付配置各 16 份冻结数值结果逐字节一致，196 条轨迹、7,840 帧与历史宿主相同。未重测性能 |

见 [实际准备输出](final/effective/live.log)、[原版构行](final/oracle.log)、[预处理](final/corpus.log)、[汇总](gate.json)。

### 原版严格数值比较仍有差异

保留原场景和容差。重新运行高精度双精度客户端，参考端沿用本轮新生成且通过摘要校验的原版 D6 和 SDK 数据。两套比较程序均保留实际退出码 1。

| 阶段字段 | 兼容模式 | D6E_NATIVE |
|---|---:|---:|
| lock_x_pair 位置 RHS | 3 | 4 |
| lock_x_pair 速度 RHS | 4 | 0 |
| limit_pair 位置 RHS | 23 | 23 |
| limit_pair 速度 RHS | 23 | 23 |
| 两阶段累计冲量和上下界 | 0 | 0 |
| 合计 | 53 | 50 |

原第 2 至 5 帧的 4 个锁定速度 RHS 差异消失。第 2 帧新增一个锁定位置 RHS 差异。新路径首帧位置、速度累计值均为 2，第二帧无需继续修正。原版位置累计为 1.9999998807907104，第二帧位置 RHS 为 1.1920928955078125×10⁻⁷。限位最大 RHS 差仍约 5.742×10⁻⁶。实际变化见 [逐字段清单](changes.csv) 与 [两套对照](native/compare.csv)。

新路径单独对比原版 FP32 的 96 组仍为 **56/96**。40 个超差配置未换组，最大 X 方向差约 5.770×10⁻⁵ m。1 关节压力点通过，256 关节链位置差约 6.066×10⁻⁵ m，仍超过 10⁻⁵ m。种子计数未漂移。见 [高精度矩阵](native_matrix/summary.json) 和 [逐组数据](native_matrix/trials.csv)。没有用兼容模式下的历史轨迹复现率代替对原版的数值通过率。

## 变更和未完成项

`CMakeLists.txt`、`apply.py`、`include/d6q/revision.h` 继承顺序 4 构建，仅更新独立生成副本。具体涉及 v1 的 state.hpp、advanced.cpp、world.cpp 和 v2 的 internal.hpp、core.cpp、host.cpp，见 [补丁](final/effective/effective.patch)。`host.h`、`effective.hpp`、`effective.inc` 实现公共接口、计算和绑定。fp5 系列测试、client.cmake、native.py、test.sh、package5.py、replay.sh、audit5.py 与两份说明负责验收和交付。

下一阶段先处理行更新的运算与舍入顺序。后续仍需检查冲量复用、重启、积分和缓存捕获。此次没有通过改变共享刚体精度、强制舍入或调整容差消除超差。
