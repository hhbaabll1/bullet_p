# D6Adapter 22.2 独立 D6 关节链与岛

本包在顺序 22.1 的 Linux x86_64 SDK 上增加 `D6Z_ISLAND32`。普通双精度世界只需使用已有 D6J 和 D6Z 扩展。使用本包的头文件和库重新链接，保持相同的 Bullet 双精度 ABI。编译目标为 `D6B::Host_double`。

## 快速验证

在解包目录 `D6Adapter-Island22.2` 执行

```bash
sha256sum --quiet -c SHA256SUMS
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 3
ctest --test-dir build --output-on-failure
```

`example/island.cpp` 使用 `example/free.cpp` 中的公共世界初始化与清理。它检查精度切换、姿态和位置跟踪、缓存重新建立、不支持的配置、重试与多子步。原四个示例保留上一版入口。

## 原版位置复现

在已绑定世界 w、获取 D6X_ADVANCED 会话 session 和设置好刚体及帧的 q 后，申请扩展一次，按下列方式注册每个关节。链中前一刚体和后一刚体相连，独立岛中静态根分别连接动态体。所有启用的外部关节选择相同的行策略。OK 表示检查每个返回值并在出错时停止。

```cpp
#include <d6x/host.hpp>
#include <d6z/host.h>
D6JHostV2 rows{};
D6ZHostV2 spatial{};
OK(api.extension(session, D6J_EXT_HOST, D6J_ABI_V2, sizeof rows, &rows));
OK(api.extension(session, D6Z_EXT_HOST, D6Z_ABI_V2, sizeof spatial, &spatial));
D6XHandle joint = 0;
q.backend = D6X_PGS;
OK(rows.create(session, w, &q, sizeof q, 0, D6J_SOURCE32, &joint));

D6TOptionsV2 opts{D6T_ABI_V2, sizeof opts, 4, 1, 0, 0};
D6XStepV2 tick{D6X_ABI_V2, sizeof tick, 1, 0, 1.0 / 128.0};
OK(spatial.step(w, &opts, sizeof opts, &tick, sizeof tick, D6Z_ISLAND32));
D6ZInfoV2 info{};
OK(spatial.read(w, joint, &info, sizeof info));
```

每个物理步对整个世界调用一次 step。循环内施加各刚体载荷后调用一次即可。不要对每个关节分别步进。按现有方式配置 D6W 缓存，并可使用 D6T_WARM、D6T_ALLOW_SCALED 和 D6T_RESTART。沿用双阶段 SI 的约束设置，关闭 split impulse、宿主 warm start 和随机排序。

## 策略选择

| 目标 | 行策略 | 步进策略 |
|---|---|---|
| 独立 D6 链和岛复现原版 FP32 世界积分 | D6J_SOURCE32 | D6Z_ISLAND32 |
| 仅轴对齐的受约束方向使用原版舍入 | D6J_SOURCE32 | D6Z_RHS32 |
| 远离原点保留微小位移、以局部几何减小平移敏感性 | D6J_HOST64 或 D6J_MIXED64 | D6Z_RELATIVE64 |
| 保持上一版既有坐标策略 | 原有行策略 | 原有 D6V / D6Z 入口 |

新模式会将整个受力动态端的运动量、旋转和三轴位置按原版单精度更新，包含该刚体的自由方向。无关刚体仍采用宿主双精度。模式值为 4，D6ZInfoV2.position_bytes 为 4。原版 FP32 在大坐标处可能舍掉微小位移。需要保留这些位移时，请选 RELATIVE64。

范围为双精度宿主的独立外部 D6 双阶段 PGS。本模式拒绝原生约束混入、TGS 交错、接触及启用 CCD 的受测端。需要原生关节、接触、三方混合或外部 TGS 时沿用原有路由，不能据本模式的结果推断那些路由逐值相同。原 HOST64/MIXED64 关节不能在步进时暗中转换行策略。
