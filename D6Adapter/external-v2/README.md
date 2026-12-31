# D6External 2.0.0　顺序 3 接口与交接

本次在 4090 的 `/home/ai/wangky/physics/D6Adapter/external-v2` 建立独立 CMake 工程。保留 D6Adapter 1.9 的头文件、构建和原有调用，复用原版构行库、策略表与宿主包装。D6 和 bullet_p 都是只读依赖。没有向宿主添加 D6 专用类型或链接依赖，也没有应用宿主补丁。

## 选入口

| 用途 | CMake 目标和入口 | 需要的环境 |
| --- | --- | --- |
| 只构行、调用预处理与缓存策略 | `D6X::Runtime`，`d6x_query`，或用 `d6x/library.h` 动态加载 | Linux x86-64，V1 构行提供者。运行库不依赖 Bullet 动态库 |
| 与宿主共同求解 | `D6X::Host_float` 或 `D6X::Host_double`，`d6x_host_query` | C++17，和宿主相同的编译器 ABI、btScalar 精度及编译选项。一个可执行程序只选一种精度 |

`find_package(D6External 2 CONFIG REQUIRED)` 后链接选定目标。宿主目标包含 V2 核心，复用同一份 V1 适配器和 Bullet。入口按精度展开为 `d6x_host_query_f32` 或 `d6x_host_query_f64`。宿主静态库与独立运行库不交换句柄，跨库不传 Bullet 对象、STL 容器或分配器。调用方拥有世界、刚体、其他关节和输出存储。只有同 ABI 的 C++ 包装进行对象注册。无需启动另一个物理世界。

## 最短复现

在 4090 使用本次正式构建。示例代码在 [raw.c](examples/raw.c)、[mixed.cpp](examples/mixed.cpp) 和 [CMakeLists.txt](examples/CMakeLists.txt)。

```bash
cd /home/ai/wangky/physics/D6Adapter
B="$PWD/build/d6-external-v2-step03-20261218-1623/r07"
P="$PWD/build/step13-20261215-094250Z-verified/install/prep/lib/libD6Prep.so.1.0.0"
"$B/consumer/raw" "$P"
"$B/consumer/mixed_float" "$P" 1
"$B/consumer/mixed_double" "$P" 2
"$B/consumer/mixed_float" "$P" 3A
"$B/consumer/mixed_double" "$P" 3B
```

示例把外部 D6 电机连接到动态刚体 A，按路由加入 A–B 的 Bullet Point2Point 和 A–C 的迁入 Fixed。驱动受 8 N 力限，物理子步为 1/128 秒。每次步进前施加不同外力，输出两帧速度、驱动力和热启动标志。独立测试还检查各约束实际冲量、共享速度与受力关系。

## 从构建到求解

1. 按 [api.h](include/d6x/api.h) 调用 `query(D6X_ABI_V2, sizeof api, &api)`。V2 版本为 0x00020000，保留 V1 输入、行、批次和策略数据布局。表、结构体和字节数应与头文件完全一致，预留字段置零。用 `api.open` 传可信构行库绝对路径及长度，长度不含终止符。用 `api.acquire` 创建会话，基础会话传 0，要求策略时传 `D6X_ADVANCED`。
2. `api.capabilities` 以会话、路由、宿主字节数和必需能力位做准入检查。独立运行库填 0，宿主填 `sizeof(btScalar)`。该查询描述所选组合的能力，调用方仍需按路由注册约束并选择后端。缺少必需项返回 `D6_UNSUPPORTED`，不会改用别的求解器。
3. **约束构建**　通过 `defaults` 取得 V1 默认值，修改六轴参数和帧，再调用 `prepare`。保留原始行顺序、标识、Jacobian、误差、目标、上下界、标志及质量倍率。源计算为 FP32。双精度宿主仍使用 FP32 构行，`convert` 允许有限舍入，拒绝非有限值、越界及非零值下溢为零。行容量和结构体字节数分开检查，合法零行可以返回成功。
4. **后端准备**　`extension(D6X_EXT_POLICY)` 返回 `D6XPolicyV2`。用 `transform` 调用 Legacy、SortOnly、HardOrthogonalize 或 ImprovedSlerp，`coefficients` 查询原版系数，`capture/predict` 做缓存采样和候选预测。检查函数状态和单独的复用原因。策略预测成功不代表求解器已施加冲量。在宿主直接创建关节时由既有路径构行和准备，调用方无需再手工构行。
5. **求解**　`extension(D6X_EXT_HOST)` 返回 [D6XHostV2](include/d6x/host.h)。在 [d6x::World](include/d6x/host.hpp) 上 `bind`，添加刚体后 `track`。端点 0 表示固定世界。选 actor、COM 或 world 帧，填写唯一非零 ID 和 `caps.backend`，用 `create` 创建。原生约束用 `d6::addBulletPGS`，迁入约束用 `d6::addPhysXTGS`。按每个物理子步的时长设置 `dt`，`substeps` 取 1 到 65535。调用 `step` 后读 `info`。连续载荷按示例逐步施加。若中途失败，已完成的子步可能仍然有效。
6. **运行管理**　`get/update` 读写配置，`reroute` 改后端，`rebind` 重绑端点，`control/thresholds` 控制启停、修复、睡眠、唤醒、连续角与断裂阈值。用 `frame/rows/plan/impulses` 读帧、原始行、策略计划和冲量记录。预览会单独构行，追踪实步用 `D6X_LAST_BATCH`。力和力矩按世界轴、质心口径，仅在 `feedback_valid` 时读取。
7. **释放**　在绑定线程销毁关节，注销刚体并解绑世界，移除其余约束和刚体，再 `release` 会话、`close` 模块。动态加载方在所有调用结束后用 [d6x_library_close](include/d6x/library.h) 检查并卸载。活动引用会返回 `D6_BUSY`，过期句柄返回 `D6X_STALE`。用 `message` 读取状态。调用方需串行管理库的打开和关闭，不能绕过检查强制 dlclose，不能在求解回调中析构世界或提前释放已注册对象。

## 能力边界

以下基于冻结的高级提供者和当前宿主。快照、可复用历史和实际注入须分别检查。

| 路由 | 外部 D6 后端 | 同世界其他约束 | 当前逐行能力 |
| --- | --- | --- | --- |
| 1 | Bullet PGS | Bullet PGS | 可读快照。启用 enablePgsCache 和 SOLVER_USE_WARMSTARTING，满足准入时可热启动 |
| 2 | 迁入 PhysX TGS | 迁入 PhysX TGS | 有反馈，未开放 TGS 逐行热启动 |
| 3A | Bullet PGS | Bullet PGS 和迁入 TGS | 可读最终快照，交错 SI 未开放准备后注入 |
| 3B | 迁入 PhysX TGS | Bullet PGS 和迁入 TGS | 有反馈，未开放 TGS 逐行热启动 |

`D6X_EXT_ORIGINAL`、`D6X_EXT_PHASES`、`D6X_EXT_TRANSACTION` 是保留编号。独立原版 TwoPhasePGS 执行、阶段控制、Velocity Restart、StoredImpulseDelta、宿主准备后的可写行和整步回滚均未作为 V2 可用能力发布。顺序 4 继续接入隔离的原版执行，后续宿主通用扩展须独立审查。原有 V1 的其他接口仍可按 V1 文档使用。

## 编译与验收

依赖 4090 上冻结的 `D6Adapter/build/step13-20261215-094250Z-verified` 和 `bullet_p/build/native-complex-20261215`。宿主安装配置引用这两处的头文件或静态库，换机器需准备匹配的依赖并重新配置。外部源码副本可通过 CMake 变量 `D6_ADAPTER_ROOT`、`D6_VERIFIED`、`D6_PROVIDER` 和 `HOST_ROOT` 指定路径。仅构建基础运行库可设 `D6X_BUILD_HOST=OFF` 和 `BUILD_TESTING=OFF`，仍需 V1 的加载器源码与头文件。

```bash
cd /home/ai/wangky/physics/D6Adapter
ID="d6x-retest-$(date +%Y%m%d-%H%M%S)-$$"
bash external-v2/tools/test.sh "$PWD/results/$ID" "$PWD/build/$ID" normal
bash external-v2/tools/test.sh "$PWD/results/$ID-raw" "$PWD/build/$ID-raw" raw
bash external-v2/tools/test.sh "$PWD/results/$ID-san" "$PWD/build/$ID-san" sanitized
```

每次使用新目录。正式批次在 `results/d6-external-v2-step03-20261218-1623`。r04 为关闭宿主的构建，r05 为预验收，r06 为 ASan、UBSan 和泄漏检查，r07 为正式源码安装及独立调用。消毒器覆盖本次编译的模块和测试，既有静态依赖沿用冻结二进制。各轮 `results.xml` 记录断言和输出，`runtime.symbols`、`runtime.dynamic`、`*.exports` 记录符号和依赖，`consumer.log` 记录安装后示例。原版和 V1 回放独立统计，不能据此推断新接口的性能。
