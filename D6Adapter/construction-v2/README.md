# 顺序 6 · 原版 D6 参数、对象与约束构建

4090 独立源码 `/home/ai/wangky/physics/D6Adapter/construction-v2`。本次只在新目录和临时构建副本编译。原版 D6、bullet_p、旧 D6Adapter、external-v2、original-v2 与 host-hooks-v1 保留现状。原仓固定为 c5565bdba89be4ca04ba24e51b066f710b6dd704。逐项范围见 [coverage.csv](coverage.csv)。

## 选择入口

| 目的 | 入口 | 使用约定 |
| --- | --- | --- |
| 只构建原始约束行 | [d6b_query](include/d6b/prep.h) 和 D6BApiV2 | C11，直接链接 D6B::Provider 或动态加载 libD6Build.so.2。输入输出均为原有 V1 值结构，浮点数用 float。模块在函数表使用期间须保持加载 |
| 使用现有混合世界 | [D6BHostV2](include/d6b/host.h) 和已有 D6XHostV2 | C++17，链接 D6B::Host_float 或 D6B::Host_double。使用匹配的头文件和同一版宿主。通过 api.open 传入 libD6Build.so.2 绝对路径。宿主静态库已含 V1 适配器、V2 绑定，勿重复链接旧适配器或原仓 Bullet |
| 运行原仓双阶段求解 | 已交付的 original-v2 | 单独运行原仓，继续使用顺序 4 接口。混合世界不会加载原仓 Bullet |

## 在 4090 复现

```bash
P=/home/ai/wangky/physics
A=$P/D6Adapter
S=$A/construction-v2
W=$A/build/d6-external-v2-step06-20261218-1743/r05
I=$W/install
export PATH="$HOME/.local/bin:$PATH"
D=$(mktemp -d "$A/build/build6-user.XXXXXX")
cmake -S "$I/share/d6b/example" -B "$D" -DCMAKE_PREFIX_PATH="$I"
cmake --build "$D" --parallel 3
(cd "$D" && ctest -V)
"$D/families"
"$D/motor_float" "$I/lib/libD6Build.so.2" 1
"$D/motor_double" "$I/lib/libD6Build.so.2" 2
```

直接运行上面的电机示例时，末尾 1 选择宿主 PGS，2 选择迁入的 TGS。两种情况下都是一根世界端 X 驱动行，单位质量刚体在 1/128 秒后得到 0.0625 的 X 速度。示例不额外推进第二个世界。安装包自带示例源文件。移到其他路径后，可通过 D6B_HOST_ROOT 和 D6B_HOOK_PREFIX 指定匹配的 bullet_p 根目录与顺序 5 的安装目录。只用 C 构行不依赖这两个宿主路径。

```cmake
find_package(D6Construction 2 CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE D6B::Host_double)
```

## 七个原生入口

先调用 defaults(family, axis, &in, sizeof in)，再修改被该族支持的参数。前 3 项的 axis 为 0、1、2，后 4 项固定传 0，由输入的掩码和槽位控制。capacity(family) 返回原生最大行数。批次始终分配整个 D6BatchV1。调用方容量允许 0 到 20，实际行数超出时返回 D6_CAPACITY，失败不发布部分结果。未提供的字段保持族默认位型。不同族不能静默吞掉额外设置。

| family | 原版函数 | 最大行数 | 重要行为 |
| --- | --- | ---: | --- |
| D6B_DRIVE | prepareLinearDrive | 1 | 默认目标位置 2、刚度 100、阻尼 20。刚度和阻尼同时为 0 时合法零行 |
| D6B_HARD | prepareLinearLock | 1 | 选定轴硬锁 |
| D6B_LIMIT | prepareLinearLimit | 2 | 严格 lower 小于 upper，先上界后下界 |
| D6B_LINEAR3 | prepareLinear3 | 9 | 三轴独立驱动、区间和锁定。零宽硬区间保留双向单边行，锁定产生一条等式 |
| D6B_D6_LOCK | prepareD6Lock | 12 | 叠加角锁、单独摆动锁及扩展角 |
| D6B_D6_LIMIT | prepareD6Limit | 16 | Twist、Cone、Pyramid、硬软及反弹 |
| D6B_D6_DRIVE | prepareD6Drive | 20 | 完整 D6 原始行，包含径向距离、各驱动槽和质量倍率 |

前 3 项原版函数没有行 ID 和掩码。接口按指定轴与原始输出顺序推导。其余直接保留源码 ID，数组下标为源序号。前三项的锚点按标量乘法计算，多轴按原版 SIMD 帧运算计算，body0_world_offset 为锚点 B 减质心 A。源行使用 J0·v0 − J1·v1 约定。此处不翻转 B、不做排序或预处理，也不在构行时乘 dt。

```c
#include <d6b/prep.h>
int build_x(D6BatchV1 *out) {
    D6BApiV2 api;
    D6InputV1 x;
    int rc = d6b_query(D6B_ABI_V2, sizeof api, &api);
    if (rc) return rc;
    rc = api.defaults(D6B_D6_DRIVE, 0, &x, sizeof x);
    if (rc) return rc;
    x.desc.axis[0].motion = D6_LOCKED;
    return api.prepare(D6B_D6_DRIVE, 0, &x, sizeof x, out, sizeof *out, 20);
}
```

## 对象接口与状态

[完整电机示例](example/motor.cpp) 展示绑定、注册、构建、设种子、求解、读取和释放。[四路测试](tests/objects.cpp) 展示 P2P 与迁入 Fixed 的同世界接法。外部 D6 的 backend 选 D6X_PGS 或 D6X_TGS。其它关节照常用 addBulletPGS 和 addPhysXTGS 加入同一世界。六个早期入口在本步提供原生构行，持久混合关节统一使用完整 D6 对象。

```cpp
D6BHostV2 ext{};
auto rc = api.extension(session, D6B_EXT_HOST, D6X_ABI_V2, sizeof ext, &ext);
if (rc != D6_OK) return rc;
rc = ext.create_source(session, world, &desc, sizeof desc, &joint);
```

- host.create 保留已有严格帧和相对连续模式。可以用 ext.seed_relative 指定相对角种子。ext.create_source 选择原对象模式。该模式在创建及 host.update 时检查两个帧和角目标的 isSane，再各做一次归一化。原始构行仍按原版严格输入规则验证。两种模式都支持原有 get、update、rebind、reroute、control、step、destroy。
- 原对象模式开启 extended_limits 时，调用 ext.set_pair 传入两个当前 COM 的有符号世界四元数。对世界端使用单位姿态。原生规则要求单位四元数，绝对点积至少 1−1e−6，逐端选择与历史连续的符号。绝对点积小于等于 1e−6 时拒绝半周歧义。get_pair 返回当前姿态。预览不提交历史。清空、重新绑定、切换扩展角模式后应重新设种子。普通参数或后端切换保持两端历史。原版允许双端单独连续，即使相对变化超过半周也不应按相对角翻号。
- 执行 host.control(world,joint,D6X_CLEAR_CONTINUITY) 清空。双端状态不写入旧归档，重建时使用本接口另行保存、恢复。通过 get 读取的描述符是已解析的当前值。COM 改动后应重新 get，再改参数。提交旧的 actor_in_com 会失败。
- ext.sample 的 D6X_PREVIEW 主动预览当前帧，D6X_LAST_BATCH 取得最近成功构行的原始输入和原始行，不重构。返回值含对象 id、revision、input、batch。非法更新不会发布新对象值或污染原有行及反馈。成功变更后在新一帧产生之前不得把旧快照当作新状态。
- 按物理轴，角度 3/4/5 分别为 Twist、Swing1、Swing2。driving 掩码中的 3/4/5/6/7 则表示 Swing、Twist、SLERP、Swing1、Swing2。切勿把角度编号直接当作驱动槽。保留 Legacy、SwingTwist 和 Slerp 各自的合法性及锁轴规则。

## 重建与证据

```bash
A=/home/ai/wangky/physics/D6Adapter
S=$A/construction-v2
(cd "$S" && sha256sum --quiet -c SOURCE.sha256)
for mode in normal sanitized; do
  tag=build6-$mode-$(date +%Y%m%d-%H%M%S-%N)
  bash "$S/tools/test.sh" "$A/results/$tag" "$A/build/$tag" "$mode"
done
```

完整复测依赖服务器冻结源码、顺序 1 原版静态库、V1 验收对象和顺序 5 安装。每次使用新目录，原生对照文件采用独占创建。编译期脚本 src/extend.py 将修改限制在构建树的 overlay/v1 与 overlay/v2 内，输出 binding.patch 供审阅。七个原版 Prep 单元直接引用 D6 目录。仅独立对照程序链接原版的求解环境。宿主只连接顺序 5 的 Dynamics 库和原 bullet_p 配套的 Collision、LinearMath。原有 V1 诊断程序保留原链接探针，新的构行及混合程序不依赖它们。

结果在 `$A/results/d6-external-v2-step06-20261218-1743`。正式 r05，预验收 r04，消毒器 r03。results.xml、oracle.log、rows、setter.log、replay_*.log、v1-*.log、consumer.log 和 commands.log 分别给出用例、原版逐字段、双端与参数、V2 回放、旧版兼容、消费和命令证据。消毒器覆盖本次编译的代码，既有静态依赖保留冻结版本。
