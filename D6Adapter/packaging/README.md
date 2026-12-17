# D6Adapter 1.9.0 · Linux x86-64 二进制开发包

供项目内部开发、联调和验收使用。发行包带有匹配的 bullet_p 头文件与静态库、外部 D6 构行插件、静态适配库及许可证。这里的 SDK 指 D6Adapter 开发包。独立用于对照的 NVIDIA SDK 不参与这个包的运行。

## 快速运行

在解包目录执行以下命令。使用 CMake 3.21+、GNU C++、Make、Bash、GNU coreutils。验收机使用 Ubuntu x86-64、GCC 13.3、CMake 4.4.4。建议先用同类系统验证运行环境。

```bash
sha256sum --quiet -c SHA256SUMS
bash smoke.sh
```

脚本把构建目录打印在第一行，按 float 和 double 依次构建、运行测试，结果保存在各自的 results.xml。也可以传入一个尚不存在的目录。先选择一个精度的独立程序可用以下命令。

```bash
cmake -S examples -B demo64 -DD6Adapter_DIR="$PWD/cmake" -DD6_PRECISION=double -DCMAKE_BUILD_TYPE=Release
cmake --build demo64 -j4
./demo64/three "$PWD/lib/libD6Prep.so.1.0.0"
```

## 编译自己的程序

```cmake
cmake_minimum_required(VERSION 3.21)
project(sim LANGUAGES CXX)
find_package(D6Adapter CONFIG REQUIRED)
add_executable(sim main.cpp)
target_link_libraries(sim PRIVATE D6Adapter::D6Adapter)
```

配置时给出 `-DD6Adapter_DIR=/绝对路径/cmake -DD6_PRECISION=float` 或 double。每个构建目录只用一种宿主精度，不要重复链接其它 Bullet。目标传递头文件、所需宏、动态加载器和线程依赖。可将 `examples/three.cpp` 作为 main.cpp，将插件绝对路径作为 argv[1]，CMake 中该路径由 `D6Adapter_PLUGIN` 提供。迁移安装目录后请重建消费程序的构建目录。运行时插件通过 Module::open 加载，所有关节销毁并释放 Session 后再关闭模块。

| 示例 | 约束注册和求解 |
| --- | --- |
| pgs | 外部 D6 使用 Backend::PGS，原生约束由 addBulletPGS 注册 |
| tgs | 外部 D6 使用 Backend::TGS，迁入关节由 addPhysXTGS 注册 |
| three | 两类宿主邻接约束同时在场，切换外部 D6 的 PGS / TGS |
| mixed | 四条路由对比内置 D6 |
| checkpoint | write 和 read 分进程恢复普通刚体关节 |
| installed、advanced、articulation | 坐标引用、高级会话、扩展 TGS 端点 |

D6 原版行保持 FP32。double 选择宿主 ABI。各向异性摩擦仍用 Bullet SI，直接连接 link 要用基本会话及扩展 TGS。原仓 TwoPhasePGS、整阶段速度重启和 StoredImpulseDelta 在完整验收包中独立保留。详细源版差异、使用边界与重建脚本见完整包的 D6Adapter/README.md 和 docs/STEP13.md。
