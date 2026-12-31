# 双精度专项顺序 10 接手说明

4090 根目录为 `/home/ai/wangky/physics/D6Adapter`。新增 `spatial-precision-v2`。本轮固定结果在 `results/d6-fp64-step10-20261220-01`，构建在 `build/d6-fp64-step10-20261220-01`。请从结果包打开 [专项报告](REPORT.md)、[分项验收](gate.json)、[实际构建补丁](final/spatial/spatial.patch) 和 [安装包](D6Adapter-Spatial-Linux-x86_64.tar.gz)。代码仅加在独立适配工程和它的构建副本，无原仓改动、提交或推送。

## 选择入口

| 需求 | 创建参数 | 每个物理步的调用 |
|---|---|---|
| 双精度下保留小运动，抑制整体平移造成的相对几何误差 | 优先 D6J_HOST64，也可 D6J_MIXED64 | D6Z.step 最后参数 D6Z_RELATIVE64 |
| 使用双精度行求解，位置写回与原 D6 的世界坐标网格对照 | D6J_HOST64 或 D6J_MIXED64 | D6Z.step 最后参数 D6Z_GRID32。只限外部 D6 PGS |
| 重现原版单精度行、载荷和积分路径 | D6J_SOURCE32 | 原有 D6V.step |
| 保持顺序 9 的旧双精度绝对坐标行为 | D6J_HOST64 或 D6J_MIXED64 | 原有 D6V.step |

D6Z 的两个选项是逐步显式选择的。应用应在同一路径上保持选择稳定。策略变化会让不匹配的热启动失效。GRID32 不用于世界大坐标微小运动的保真测试。D6Z 在单精度宿主以及活动外部 PGS 关节为 SOURCE32 时返回 D6_UNSUPPORTED。建议统一使用同一份完整 SDK 的头文件和库。宿主单精度和双精度的库不得交叉链接。

## 接入示例

安装版链接 `D6B::Host_double`。示例已假定完成 D6X_ADVANCED 会话、世界绑定、刚体跟踪和 D6XJointV2 参数设置。OK 检查返回值为 D6_OK。使用顺序冲量求解器，关闭 split impulse、随机排序及 Bullet 自身的热启动。示例为独立外部 PGS 关节，速度重启和缓存已开启，质量倍率为默认值。

```cpp
#include <d6z/host.h>
D6JHostV2 rows{};
D6WHostV2 warm{};
D6VHostV2 motion{};
D6ZHostV2 spatial{};
OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof rows,&rows));
OK(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof warm,&warm));
OK(api.extension(session,D6V_EXT_HOST,D6V_ABI_V2,sizeof motion,&motion));
OK(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof spatial,&spatial));
D6XHandle joint{};
d.backend = D6X_PGS;
OK(rows.create(session,w,&d,sizeof d,0,D6J_HOST64,&joint));
D6COptionsV2 c{D6C_ABI_V2,sizeof c,D6C_SNAPSHOT|D6C_CACHE|D6C_APPLY,
               D6_REUSE_ALLOW_MOVING|D6_REUSE_ALLOW_MIXED|D6_REUSE_ALLOW_MOVING_MIXED};
OK(warm.configure(w,joint,&c,sizeof c));
D6TOptionsV2 o{D6T_ABI_V2,sizeof o,4,1,D6T_WARM|D6T_RESTART,0};
D6XStepV2 tick{D6X_ABI_V2,sizeof tick,1,0,1.0/128.0};
OK(spatial.step(w,&o,sizeof o,&tick,sizeof tick,D6Z_RELATIVE64));
D6ZInfoV2 z{};
D6VTraceV2 v{};
OK(spatial.read(w,joint,&z,sizeof z));
OK(motion.read(w,joint,&v,sizeof v));
```

- 每个物理步只能调用一个驱动。多子步的 tick.dt 仍是单个物理子步的时长。读数对应最后提交的子步。z.error 按原始行顺序，v.paired.phase.rows 按准备后的有效行顺序。零行时 z.order 为 UINT32_MAX。z.gap 为未投影的世界轴锚点差，z.position_bytes 为位置运算字节数。
- 带质量倍率且有暖启动或重启的独立组遵循原有准入规则。同时设置 D6T_WARM、D6T_ALLOW_SCALED 及 D6_REUSE_ALLOW_SCALED，使用 D6W。参考 client/fp10reference.cpp。需要释放时依次销毁关节、取消跟踪、移除刚体、解绑世界、释放会话和模块。
- 方式一在 RELATIVE64 下仍可加 D6T_NATIVE，方式三 A 继续配合 D6T_INTERLEAVED 和原有预算、接触准入。GRID32 拒绝 D6T_NATIVE、D6T_INTERLEAVED 与 D6T_CONTACTS。方式二及三 B 的外部 D6 自身走宿主 PhysX TGS，继续用此前接口。本次没有改变 TGS 求解器。
- 构行接口的帧参数、源行、源行误差和外部提供方仍为 FP32。新路径能保留运行中两刚体间的小位移。输入到 FP32 参数前已丢失的初始精度无法恢复。对于大坐标建议使用实际刚体与 COM 相对锚点。只依赖两个旧 FP32 世界位姿无法重建本次高精度相对输入，诊断应同时读取 z 和 v。
- 应用端完整样例有 client/fp10shared.cpp、fp10state.cpp、fp10reference.cpp 和 fp10geometry.cpp。原版使用的 Jacobian 与冲量标志经过统一转换，未另建一套 PGS 后端。

## 文件与复现

`host.h` 安装为 `include/d6z/host.h`。`extend10.py`、`relative.inc` 和 CMakeLists.txt 在独立构建树复用顺序 9 的工具，接入坐标策略、缓存区分、D6Z 读数与预测。构建树内变更涉及 v1 的 state、advanced 与 world，v2 的 internal、core 与 host，隔离宿主的 btBackendPreparation 和 btPhysXTgsDynamicsWorld。没有向两个原项目写入文件。

试验使用 grid10.py、large10.py、measure.inc、routes10.py、tests10.py、sanity10.py 和 fp10*.cpp。打包与审计可查 client10.cmake、fp10layout.c、package10.py、test.sh、replay.sh、audit10.py。原始依赖及顺序 9 仓内脚本由清单校验。

```bash
A=/home/ai/wangky/physics/D6Adapter
T=d6-fp64-step10-20261220-01
R="$A/results/$T"
W="$A/build/$T"
cd "$R"
sha256sum --quiet -c bundle.sha256
python3 -B "$A/spatial-precision-v2/audit10.py" "$W" "$R" --dry
cat gate.json
```

在新的空目录验证已交付的安装包，使用可提供 CMake 和兼容 C++ 编译器的 Linux x86-64 环境。

```bash
tmp=$(mktemp -d)
tar -xzf "$R/D6Adapter-Spatial-Linux-x86_64.tar.gz" -C "$tmp"
bash "$tmp/sdk/verify.sh" "$tmp/build"
```

在服务器做全量复现可执行 `bash "$A/spatial-precision-v2/replay.sh"`。脚本创建新的构建和结果目录，需要保留冻结的原版对照输入、上一轮结果和前序工程。全量复现由顺序 10 的分项验收决定返回值，可附加 `--all-original` 请求所有路径均通过原版的更严格判定，当前该判定返回 1。本次各阶段分批执行并校验产物，同一轮未重复执行整个 replay.sh。

## 当前结论及后续

GRID32 两个行策略均通过原 96 组、两个压力项和扩展 192 组。RELATIVE64 在受测 544 组平移对照中保持位置及真实锚点差在 6e-12 m 内，独立长双精度模型共 192 组通过。原 FP32 轨迹标准下 RELATIVE64 的 40/96 组与 256 链仍超差。后续按顺序 11 继续四条混合路由。保留原有双精度阶段 RHS 的独立跟踪，继续区分原版兼容性与高精度物理精度。没有重新宣称 540 格最终验收完成。
