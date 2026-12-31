# D6Adapter 双精度专项 13　接手说明

本次产物可独立用于 Linux 消费测试和数值复核。后续工作保留原版 FP32 对照、双精度物理模型、四路共享世界与等精度计算成本四类判据。不要用其中一项的通过替代另一项。详见[最终报告](REPORT.md)、[使用说明](GUIDE.md)和[证据摘要](review/summary.json)。

## 交付内容

- [SDK](D6Adapter-FP64-SDK-Linux-x86_64.tar.gz) 含 tree、public2、原版工作进程、库、插件、头文件、依赖、许可、客户端和 verify.sh。SDK 可离开原仓编译消费程序。Linux tar 解压时保留文件权限和共享库链接。
- [外部适配器源码](D6Adapter-FP64-source.tar.gz) 含冻结的原适配器、两轮集成和专项脚本、测试及文档。校验清单见 [source.sha256](source.sha256)。不含两个原仓的工作树、历史安装树与原版 SDK 工具链。重建全套实验需要下述服务器基线。请解到新目录。
- [交付脚本](delivery-precision-v2/replay.sh) 与 [离线检查器](delivery-precision-v2/offline13.py) 位于服务器 `/home/ai/wangky/physics/D6Adapter/delivery-precision-v2`。`results/d6-fp64-step13-20261221-01` 保存完整运行证据，构建与测试隔离在 `build/d6-fp64-step13-20261221-01`。压缩包保留主要数据、主副本、对照摘要与检查命令。
- 已有接手说明留在各自的冻结目录。此文件为双精度专项的交接入口。无 Git 提交或推送。

## 使用和复验

在解压后的交付目录执行。离线验收使用 Python 3.10+ 标准库。第一条成功退出 0 表示文件、逐行矩阵和性能证据一致。第二条本版应退出 3，表示严格判据仍有未通过项。其他非零值表示脚本或证据检查失败。不要使用 Python -O。

```bash
python3 -B delivery-precision-v2/offline13.py .
python3 -B delivery-precision-v2/offline13.py . --strict
```

单独使用二进制 SDK 时，在 x86-64 Linux 建立一个空的临时目录。需要 GNU C++ ABI、CMake 3.21+、C11/C++17、Python 3 及相容的系统运行库。服务器上的动态依赖与版本记录见 [dependencies.csv](clean/dependencies.csv)。

```bash
work=$(mktemp -d)
tar -xzf D6Adapter-FP64-SDK-Linux-x86_64.tar.gz -C "$work"
bash "$work/sdk/verify.sh" "$work/test"
"$work/test/tree/fp13_four" "$work/sdk/tree/install/lib/libD6Build.so.2" "$work/frames.csv" "$work/events.csv"
```

从 [four.cpp](client/four.cpp) 开始查看四种调用方式。确定要复现原版舍入还是保留宿主精度，再选 D6J 策略。用 [C++ 调用](client/abi13.cpp) 与 [C 布局](client/abi13.c) 检查 ABI。若采用任意自定义几何、预算或接触选项，请以新场景实测为准。

如需在原服务器复验，确认有足够空间容纳新的构建。完整构建实测约 12 GiB，另需结果、临时文件及系统余量。复验使用新时间戳，不覆盖原有记录。脚本需要现有 D6、bullet_p、D6Adapter 的冻结目录以及外部集成顺序 20、21 和双精度前序基线。`replay.sh` 按依赖顺序执行，末尾严格检查应返回 3。首次交付按依赖并行执行各命令并复测，串行脚本另做了 Bash 语法校验。

```bash
cd /home/ai/wangky/physics/D6Adapter
bash delivery-precision-v2/replay.sh
```

## 文件职责和后续顺序

| 层次 | 入口 | 说明 |
|---|---|---|
| 构行及求解观测 | probe13.py | 复制既有场景并采样构行结果，检测错误选项拒绝及帧状态 |
| 接口消费 | abi13.c、abi13.cpp、abi13.cmake | 跨语言布局、表长度、错版、精度、释放与重载 |
| 准备、求解及状态验收 | measure13.py | 校验原审计脚本指纹，复用原判据，验证精度、阶段、缓存与坐标 |
| 验收证据 | matrix13.py | 从冻结表和原始结果复建 540+16+16 记录，保留历史理由 |
| 交付 | sdk13.py、source13.py、assemble13.py | 双配置 SDK、白名单源码、验收归档和完整性清单 |
| 复验 | offline13.py、replay.sh | 离线检查，或在原服务器从新目录逐步骤重现 |

下一阶段从原版参数域、归一化和原子更新开始。其后处理连续运动及近奇异、TGS 接触选项、缓存边界、生命周期与 CCD 中止、历史回退、应用与跨平台、宿主开销、剩余矩阵补验和项目总验收。在准备和求解专项中保留四类数值失败样本，先定位首帧冲量与次帧几何误差，再按原阈值复验。不得把兼容模式扩大到不支持的路由。
