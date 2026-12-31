# 外部 D6 接手说明

本轮为顺序 21，首次验收目录是 `D6Adapter/results/d6-external-v2-step21-20261219-0428`。交付对象是 Linux x86-64 的外部库和匹配的宿主依赖。独立安装和四条路线的受测用例通过。**原版严格一致性仍未通过**。详细判据与剩余工作见同目录 `REPORT.md`。重放后请读新目录的 `review/gate.json`，本文描述首次交付。

## 在新目录编译和使用

准备 Linux x86-64、GNU C/C++、CMake、Python 3、GNU tar 和 coreutils。复验环境使用 Ubuntu glibc 2.39、GCC 13.3、CMake 4.4.4、Python 3.12。客户端要求 C11、C++17、CMake 3.21 以上。已测到 GLIBC_2.38 和 GLIBCXX_3.4.32 符号需求。请使用兼容的运行库。本轮未验证 Windows、其他架构或老版 libc。

在 Linux 上用 tar 保留执行位和相对软链接。以下命令的参数填下载的 tar.gz 的绝对路径。应用只需主 SDK，无需另装历史包或访问原仓。

```bash
archive=/absolute/path/to/D6Adapter-Linux-x86_64.tar.gz
root=$(mktemp -d)
tar -xzf "$archive" -C "$root"
sdk="$root/sdk"
bash "$sdk/verify.sh" "$root/check"
provider="$sdk/tree/install/lib/libD6Build.so.2"
for route in 1 2 3A 3B; do
  "$root/check/tree/mixed_float" "$provider" "$route"
done
"$root/check/tree/routes_double" "$provider" 3 3 1
"$root/check/tree/drive" "$sdk/batch/install/lib/libD6Prep.so.1.0.0"
```

`verify.sh` 要求传入尚未创建的目录。它核验文件和链接，清除外部查找路径，再为 tree、public2 各编译并运行 45 项测试。也可以按 `sdk/client/README.md` 单独编译。两个安装配置择一使用，避免链接两套宿主或混用 btScalar 精度。不要额外链接 stock BulletDynamics 或原仓内的第二套 Bullet。

| mixed 参数 | 外部 D6 实际路径 | 同一个宿主世界内的对照对象 |
|---|---|---|
| 1 | 宿主 Bullet PGS | Bullet Point2Point |
| 2 | 宿主迁入的 PhysX TGS | 迁入的 Fixed |
| 3A | 宿主 PGS，PGS 与 TGS 交错 | Point2Point 走 PGS，Fixed 走 TGS |
| 3B | 宿主迁入的 TGS，PGS 与 TGS 交错 | Point2Point 走 PGS，Fixed 走 TGS |

- **共享世界**。以 `sdk/client/mixed.cpp` 为最小示例。CMake 将 D6Construction_DIR 指向选定前缀的 `lib/cmake/D6Construction`，由 `find_package(D6Construction 2 CONFIG REQUIRED)` 找到 `D6B::Host_float` 或 `D6B::Host_double`。运行时指定同一前缀的构行插件。按组件能力查询后创建会话、跟踪共享刚体、注册其余约束、创建关节并由宿主推进。读完反馈后按依赖顺序释放关节、端点、世界、会话和插件。宿主静态链接，动态卸载仅涉及插件。
- **高级策略**。`routes_float` 或 `routes_double` 依次接受插件、数字路线 1 至 4、策略、重复次数。策略 1 用高级准备。PGS 路线 1、3 可用 2 双阶段或 3 速度重启。上例为三 A 的速度重启。关闭外部模块的独立程序为 `closed_double - 3 0 1`。PGS 双阶段策略受宿主调度，三 A 重启仅撤销 D6 自身贡献。
- **原版独立执行**。`sdk/client/drive.c` 链接 `D6O::Original`，查询 `D6X_EXT_ORIGINAL`，启动配套 FP32 进程。`loads.cpp` 演示批量力与力矩。保持 batch/install/lib 中程序和库相邻。这个世界不与宿主交换逐轮约束冲量。
- **构行专项**。优先使用 tree 运行共享世界。单测构行可使用 public2，切换时同时更换客户端和插件。其 GCC 编译选项、实测用途与限制见 `delivery-v2/evidence/step20/REPORT.md`。
- **历史入口**。审计 ZIP 中的 `history/install.tar.gz` 是顺序 19 冻结安装，使用独立前缀。解压后运行以下命令。历史用例的严格失败另见报告。

```bash
h=$(mktemp -d)
tar -xzf history/install.tar.gz -C "$h"
cmake -S "$h/install/share/d6history/example" -B "$h/use" \
  -DD6History_DIR="$h/install/lib/cmake/D6History"
cmake --build "$h/use" -j2
ctest --test-dir "$h/use" --output-on-failure
cmp "$h/use/result.csv" history/consumer.csv
```

## 复核与复建

1. 审计 ZIP 在独立目录解压。在根目录执行 `python3 -B delivery-v2/tools/offline.py /absolute/path/to/sdk.tar.gz`。它检查交付清单、SDK 文件与链接、历史安装档、精简证据并重新生成 540 格表。省略参数只核验审计包。退出 0 表示档案可复核，严格结论仍读取 `review/gate.json`。Python 建议 3.12，最低 3.10。不要启用 -O。
2. `external-source.tar.gz` 仅包含 D6Adapter 在顺序 21 前的外部工程代码，配合 ZIP 中的 `delivery-v2` 使用。核对源码时在空目录解压，并从解出的 D6Adapter 目录执行 `sha256sum -c /path/to/external-source.sha256`。不覆盖现有源树。上游 D6、bullet_p 和原版 SDK 源码、全量旧构建与 20 个历史完整包不包含在内。许可证见主 SDK 的 licenses 目录。
3. 4090 完整复验需保留同级 D6、bullet_p、原 SDK、顺序 1 冻结输入和归档、40 目录退役后的基线检查器、顺序 17 至 20 构建依赖与结果。执行 `cd /home/ai/wangky/physics/D6Adapter && bash delivery-v2/tools/replay.sh`。脚本生成带时间和进程号的新 build 与 results 目录。返回 3 表示交付核验已执行但严格判据未满足。其他异常先查对应 .rc 和 .log。需要重新跑原平台矩阵或计时时分别按 acceptance-v2 和 performance-v2 的说明使用新目录。完整复建依赖服务器，SDK 应用编译已脱离这些输入。
4. 修改前从 `review/matrix/acceptance.csv` 的编号、入口和理由定位问题。当前专项实证见 `review/matrix/current.csv`。旧证据编号到 `delivery-v2/evidence/step19/features/evidence.csv` 查询，精简版没有收录的原始帧到 `delivery-v2/evidence/steps.csv` 指向的原目录查。请保留已有阈值、失败证据、实验协议及目录。

本轮所有实现和文档均位于独立 D6Adapter，未改写 D6、bullet_p 或原有接手文档，未提交或推送 Git。
