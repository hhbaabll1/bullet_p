# D6Adapter 顺序 22.3 使用说明

本包面向 Linux x86_64、C++17。外部 D6 的构行插件、宿主适配器和求解依赖一起提供。使用随包同精度的静态宿主，避免把两个版本的 BulletDynamics 链接到同一个进程。保留 22.2 的单独双阶段精度选项。本次只为普通刚体的三方交错求解开放显式开关。

## 从解压目录验证

```sh
sha256sum --quiet -c SHA256SUMS
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
./build/coupled_double ./release/install/lib/libD6Build.so.2 3 3 2
```

最后三个参数依次为路线、策略、重复次数。示例固定使用路线 3 即三 A。策略 0 是内置 PGS D6 对照，1 是外部高级 PGS，2 是外部双阶段 PGS，3 增加 Velocity Restart。每个用例包含 8 个独立受载三元组。输出包括状态哈希、位移峰值、最大间隙、速度峰值、三种冲量、行数和交错轮数。

## 在自己的程序中启用

见 `example/coupled.cpp`。CMake 链接 `D6B::Host_double` 或 `D6B::Host_float`，使用 `D6B::Provider` 对应的构行动态库。以下片段假定已有世界 w，Bullet 迭代数设为 6，关闭随机化和分裂冲量，TGS 迭代数为 4 和 2，TGS 原生浮点算术开关为 false。外部 D6 的后端为 D6X_PGS，原生 Point2Point 使用 Bullet，迁入 Fixed 使用 PhysX TGS。

```cpp
#include <d6block/solve.hpp>
// 在执行同步步进的线程中，w 的生命周期要覆盖 opt。
d6block::Scope opt(w);
OK(phases.step(world, &optPhase, sizeof optPhase, &step, sizeof step));
const auto hits = opt.counts.blocks;
```

其中 optPhase 对应示例内的 D6TOptionsV2，包含 D6T_NATIVE 与 D6T_INTERLEAVED，可加 D6T_RESTART。高级单阶段仍调用 host.step。Scope 退出后自动恢复上一层开关，仅栈顶世界生效。未创建 Scope 的旧客户端保持原行为。按步比较 counts.blocks 的增量即可确认是否命中。累计值按轴和阶段计算，重启时会再计算一次。统计只用于观测，抛错或回滚时不作为成功步数凭证。

## 适用边界

- 只在非 CPU 分区的标量交错循环启用。要求纯平移、轴对齐、全线性响应、无偏心、无接触、无自定义行、无种子。SI 中只接受 D6 和点约束，TGS 中只接受 Fixed，纯角行由 TGS 自行处理。非单位质量可以使用。
- 每个动态连通轴块支持 3 至 12 条方程，必须包含 D6、点约束与单条末端 TGS 平移方程。静态物体不连通独立岛。病态矩阵和不符合结构的块跳过。出现可能跨轴耦合的行时整批跳过。
- 未命中时继续原求解。不要据此承诺任意接触、链、软驱动、限位、关节树或任意初始误差在六轮内满足所测门槛。计算包含额外矩阵准备成本。
