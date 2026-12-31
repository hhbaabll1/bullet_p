# D6Adapter 22.5 的独立使用方法

## 解包、构建和检查

适用于 Linux x86_64。需要兼容的 GNU C++17 工具链、CMake 3.21 或更新版、Python 3、GNU tar 和 sha256sum。建议使用与验证机相近的 GCC 13 运行环境。预编译库有平台和运行库版本要求。为解包、编译和 CSV 结果预留至少 300 MiB 空间。

从仓库根目录运行 `bash D6Adapter/sdk-22.5/verify.sh`。每次创建独立目录，校验外层归档及包内清单，编译并运行 four、far、order4、order16、contract_double 和 contract_float。最后用 check.py 验证结果。运行结束会显示 SDK 及结果路径。重新使用时可直接保留这份解包目录。

只需要 SDK 时，可以从本目录下载压缩包、SHA256SUMS 和 verify.sh，保持相对位置。解压时保留软链接和完整的 `deps/`、`release/install/` 布局。编译自有应用时把 CMAKE_PREFIX_PATH 指向解包后的 `release/install`。

```cmake
find_package(D6Construction 2 CONFIG REQUIRED)
target_compile_features(my_app PRIVATE cxx_std_17)
target_link_libraries(my_app PRIVATE D6B::Host_double dl)
```

上例假设已定义 my_app 目标。单精度选择 D6B::Host_float。构行动态库路径通过 CMake 表达式 `$<TARGET_FILE:D6B::Provider>` 传给客户端。使用同包的宿主、插件、头文件和静态库，避免重复链接 BulletDynamics。库许可说明在解包目录的 `release/install/licenses/`。

## 如何读代码

- [four.cpp](reference/client/four.cpp) 是归档内的示例源码。World 构造函数注册刚体和约束，neighbours 选择同伴，Driver::run 选择步进入口。一次物理步只调用一个入口。
- 方式一和三 A 使用 D6X_PGS，双阶段示例设置 D6T_NATIVE，三 A 再设置 D6T_INTERLEAVED。方式二和三 B 使用 D6X_TGS，由宿主调度。普通刚体的 PGS 选项和直接连接多刚体 link 的扩展 TGS 有各自的使用条件。
- [稳定编号](../constraint-order-v2/USAGE.md)、[坐标原点](../world-space-v2/USAGE.md)、[三方耦合](../coupled-budget-v2/USAGE.md)、[独立链与岛](../island-precision-v2/USAGE.md) 和 [RHS 精度](../rhs-precision-v2/USAGE.md) 均有具体启用条件。历史版本的示例程序名称以各自文档为准。
- [验收摘要](summary.json) 和 [测试清单](relocated.xml) 来自 22.5 原始交付。重跑产生的结果在新目录。通过四路用例仅说明这些场景和判据通过。

## 源码和历史数据范围

仓库根目录仍是 bullet_p。D6Adapter 下保留独立适配器、扩展源文件、生成脚本、专项测试及说明。外部 D6 原始依赖版本为 [c5565bd](https://github.com/joesalanjoset-jpg/physx-bullet/tree/c5565bdba89be4ca04ba24e51b066f710b6dd704)。使用预编译包运行示例无需克隆原仓。

`reference/` 收录实际构建中的关键生成源码，方便定位源码层次。base 保存接口绑定基线，precision 保存精度实现，float 和 double 保存逐精度覆盖，overlay/src 保存带公共扩展的宿主源文件。它们与项目源码分开，保留生成环境中的原始引用。此目录用于阅读和对照，未提供从空目录重建全部历史阶段的入口。

历史 replay.sh、绝对路径和环境完整性检查适用于原实验环境，依赖相邻源码、旧的构建树和完整结果。分支省略这些大目录、维护备份、原始日志及大部分历史输出。旧的独立原版工作进程另有构建入口，见 [original-v2](../original-v2/README.md)。22.5 包用于宿主混合路径，不包含该进程。

为便于在精简分支校验源码，delivery-v2、applications-v2 和 native-win 的校验清单只列入本分支实际提供的文件。原始实验数据及完整清单保留在原环境。
