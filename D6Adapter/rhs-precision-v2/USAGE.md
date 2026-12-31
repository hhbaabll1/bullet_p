# D6Adapter 22.1 双精度宿主的原版行兼容入口

本包面向 Linux x86_64，与顺序 21.5 的宿主接口配套。使用包内同一套头文件、静态库、动态构行库和宿主依赖重新链接。不要混用另一套 Bullet ABI。原来的 D6V、D6T、D6J 和世界默认步进没有自动改用新策略。

## 编译和运行

在解包后的 D6Adapter-RHS22.1 目录执行

```bash
sha256sum --quiet -c SHA256SUMS
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 3
ctest --test-dir build --output-on-failure
```

工程引用 `D6B::Host_double`，用 `$<TARGET_FILE:D6B::Provider>` 作为运行时加载路径。示例 `example/free.cpp` 包含建世界、设置物体、申请扩展、建关节、步进、拒绝后重试以及释放。双端点限位和锁定见 `example/paired.cpp`。方式一的点对点关节用法见 `example/peer.cpp`。角驱动和自由旋转验证见 `example/spin.cpp`。

## 接入已绑定的世界

复用持有 `D6X_ADVANCED` 的 session，已绑定世界 w、两端已追踪的关节描述 q。以下与示例相同，用 OK 检查每个返回值。

```cpp
#include <d6x/host.hpp>
#include <d6z/host.h>
#include <d6m/host.h>

D6JHostV2 rows{};
D6ZHostV2 spatial{};
OK(api.extension(session, D6J_EXT_HOST, D6J_ABI_V2, sizeof rows, &rows));
OK(api.extension(session, D6Z_EXT_HOST, D6Z_ABI_V2, sizeof spatial, &spatial));
q.backend = D6X_PGS;
D6XHandle joint = 0;
OK(rows.create(session, w, &q, sizeof q, 0, D6J_SOURCE32, &joint));
D6TOptionsV2 opts{D6T_ABI_V2, sizeof opts, 4, 1, 0, 0};
D6XStepV2 tick{D6X_ABI_V2, sizeof tick, 1, 0, 1.0/128.0};
OK(spatial.step(w, &opts, sizeof opts, &tick, sizeof tick, D6Z_RHS32));
D6ZInfoV2 info{};
OK(spatial.read(w, joint, &info, sizeof info));
```

- 每帧调用一次 `spatial.step`，内部执行真实双阶段求解和写回。不要再次手动积分或对同一帧调用世界步进。
- 普通 Bullet 关节共同参与时，在构造 opts 后、调用 step 前加入 `opts.flags |= D6T_NATIVE`，启用原版速度重启时加入 `D6T_RESTART`。沿用已有 SI 许可，关闭 split impulse、宿主 warm-start 及随机排序。运行时从 D6V.read 或 D6T.read 读取实际位置与速度阶段记录。
- 本模式仅对双精度宿主中的 D6J_SOURCE32 外部 PGS 关节开放。关节创建时固定行策略，已有 HOST64 和 MIXED64 关节不能通过换一个步进入口暗中切换。需保留纯双精度语义时继续使用原入口。FP32 宿主沿用旧库，未知模式返回 D6_INVALID。双精度的不支持配置返回 D6_UNSUPPORTED。
- D6Z_RHS32 对受约束轴使用原版精度。自由运动保留宿主 double。世界轴对齐的有效直线行按刚体合并掩码。纯轴向角行只有在角速度沿受约束轴时才使用原版旋转预测。原生关节相邻的共享体按宿主积分。开放 D6T_NATIVE 时不单独收窄速度阶段的角速度。D6ZInfoV2.position_bytes 为 8，reserved 的第 0–2 位和第 3–5 位分别表示 A、B 的 XYZ 平移掩码，第 6、7 位表示对应端的轴向旋转预测。
- 不能从世界轴单方向测试推断任意斜轴、耦合运动均逐值等价。此入口不支持 interleaved、外部 TGS、CCD 或接触模式。三 A、二、三 B 和原有接触场景仍用原来的路径。带原生邻接的场景按共享体传力及宿主精度验收，不作为独立 D6 场景的原版数值对照。
