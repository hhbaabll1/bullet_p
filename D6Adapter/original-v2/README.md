# D6 独立原版求解后端 · 顺序 4 交接

本工程位于 4090 的 `/home/ai/wangky/physics/D6Adapter/original-v2`。它提供 Linux x86-64、单线程、FP32 的原版独立后端。D6 原仓固定在 `c5565bdba89be4ca04ba24e51b066f710b6dd704`。同一台服务器上的 D6、bullet_p、D6Adapter 1.9 和顺序 3 的 external-v2 都按只读依赖使用。

## 运行方式

应用程序链接 `D6O::Original`，或通过顺序 3 的 `d6x_library_open` 指定 `libD6Original.so.2` 的绝对路径。该库实现 `d6x_query@@D6X_2.0`。要同时使用顺序 3 的独立运行库时，用两个局部加载句柄分别查询并保持表与会话配对。每个独立世界会启动一个同目录的 `d6-original-fp32` 子进程。每个进程私有一套原仓 Bullet，通信使用本机 Unix 套接字，不需要网络服务。计算中没有物理对象指针跨进程传递。

[最小 C11 示例](examples/drive.c) 演示创建世界、加刚体和 D6、反转驱动、读取两阶段冲量、卸载。[原仓示例对照](tests/example_match.cpp) 展示 D6 和专用 P2P 的组合。

```bash
cd /home/ai/wangky/physics/D6Adapter
B="$PWD/build/d6-external-v2-step04-20261218-1650/r07"
P="$B/install/lib/libD6Prep.so.1.0.0"
"$B/app/drive" "$P"
"$B/example_match" "$P" restart
"$B/example_match" "$P" scaled --reverse
```

独立发行包解压后在含有 install 的目录执行下列命令。保持动态库、构行提供者和可执行文件的相对位置，使用 Linux tar 保留符号链接与执行权限。

```bash
cmake -S install/share/d6original/examples -B app -DCMAKE_PREFIX_PATH="$PWD/install"
cmake --build app
./app/drive "$PWD/install/lib/libD6Prep.so.1.0.0"
```

## 接口合同

[original.h](include/d6x/original.h) 定义 `D6XOriginalV2` 以及所有命令与输出。固定结构传入版本、字节数，预留字段置零。只使用可信且同版本的库和可执行文件。调用方在查询入口后按顺序操作。

1. `api.open` 指向 V1 构行库，路径长度不含终止符。`api.acquire` 可取基础会话或 D6X_ADVANCED。调用 `capabilities` 时路由为 D6X_ROUTE_ORIGINAL，host_scalar_bytes 为 0，source_scalar_bytes 为 4，后端为 D6X_PGS。以 D6X_ORIGINAL_SOLVE 和 D6X_TWO_PHASE 区分原版 PGS 与宿主 SI。
2. 通过 `api.extension(session,D6X_EXT_ORIGINAL,D6X_ABI_V2,sizeof ext,&ext)` 取得函数表。校验 size、scalar_bytes、各结构的字节数和 supported_context_flags。旧运行库仍会拒绝该扩展，调用方应明确选用本工程的库。
3. `ext.defaults` 同时填写世界、刚体和关节。默认零重力，位置 4 次、速度 1 次，关闭原生暖启动、随机行序和分离冲量。默认刚体为不会自动休眠的单位质量小球，惯量为 (1,1,1)，关闭碰撞掩码、陀螺和附加功能。接触须明确设置双方 group、mask、材料和许可。零质量表示静态体，运动学体另加 D6O_KINEMATIC。
4. `create` 绑定会话与独立世界。在创建线程维护世界。用 `add_body` 和 `add_joint` 注册非零 ID，刚体与关节各自的 ID 在本世界内唯一。关节端点 0 表示固定世界，局部帧相对质心，四元数按 xyzw 排列。给定 D6O_D6、D6O_P2P 或 D6O_NATIVE_P2P。原生 P2P 在独立求解岛可用，和 D6 同组应选 D6O_P2P。
5. `configure/get_world` 管理求解设置。`change` 设置姿态、运动学目标、线角速度、力和力矩、冲量、质量及主惯量或睡眠状态。质量在线修改限定动态体到动态体。跨动静类型切换需先解除关节，再移除和重新登记刚体。`get_joint/update` 读取与更新用户提交的配置。改变关节类型、端点或碰撞抑制需移除后重建。扩展角在运行前通过 `control(D6O_SET_QUAT)` 给出与两端质心姿态相符的两个有符号四元数。断裂后先 D6O_RESET_BREAK，再 D6O_ENABLE。
6. `step` 对应一次原仓 `stepSimulation(dt,max_substeps,fixed_dt)` 调用。dt 是此次公开步时长，max_substeps 为 0 时按可变步运行。requested 是原版返回的未截断子步数，completed 是已完成量，total 是累计完成量。position_phases 和 velocity_phases 是本次各求解组的阶段次数。零步可能清除外力。调用失败时输出参数保持不变，用 `last_error` 读取最近一次工作进程错误，并重新读取实际状态。
7. `state` 读取质心、姿态、基矩阵列、速度、力、惯量和插值状态。motion_valid 有效时，position_linear、position_angular 记录积分采用的速度，final_linear、final_angular 记录速度阶段的结果。仅保存最近成功物理子步的两阶段样本。`result` 的 rows_valid、snapshot_valid、feedback_valid、p2p_valid、cache_valid 与 event_valid 分别判断有效性。各类历史有独立子步编号。力和力矩沿用原仓口径，D6 以 body0 符号和锚点偏移计算，专用 P2P 输出两端的质心力矩。
8. 优先按关节、刚体、世界的顺序释放。直接 destroy 世界也将回收其全部对象并等待子进程退出。再 release、close，最后卸载运行库。活跃世界会阻止会话释放。D6O_DISCONNECTED 表示进程或协议错误，此时销毁该世界后重新创建。客户端应保留标准子进程回收语义，禁止外部 waitpid 代管该子进程。

## 三层执行与功能范围

- **约束构建**　[src/map.cpp](src/map.cpp) 复用 V1 字段映射，把原始局部帧交还给原仓 setter 做归一化和校验。独立关节直接使用原版 btPhysXD6DriveConstraint。六轴、Distance、角度限位、Cone、Pyramid、Swing/Twist、SLERP、力限与各项 D6 参数均沿用 D6DescV1。原仓负责调用 prepareD6Drive。每步无需再调用 V1 prepare。
- **后端准备**　[src/joints.hpp](src/joints.hpp) 直接读取原仓的 source、prepared、origin、index、weights、omitted 与 20 行诊断容量。支持原版 Legacy、SortOnly、HardOrthogonalize、ImprovedSlerp、质量倍率、微小响应、零行策略及缓存准入。专用 P2P 按原版只暴露响应、初速、两个 RHS、两个冲量，其余诊断槽为零。
- **求解**　[src/worker.cpp](src/worker.cpp) 使用配对的 TwoPhaseContext、TwoPhasePGS、TwoPhaseWorld。位置阶段保存积分速度，再由原仓处理速度续算或从零重启、反馈提交和写回。客户端 [src/client.cpp](src/client.cpp) 负责版本、会话、进程、错误与生命周期。它不链接另一套 Bullet。原版四个静态库的 SHA-256 在 CMake 配置阶段逐个核对。

| 世界选项 | 行为 |
| --- | --- |
| RESTART、WARM、STORED、SCALED | 速度重启、桥接热启动、已存冲量差分、质量缩放组热启动 |
| MIXED、PREPARED、BASIS_CHANGE、MOVING、MOVING_MIXED | 混合预处理基底、压缩后行、基底变换与运动中预测 |
| ISLANDS、KINEMATIC_ANCHORS | 分岛求解与运动学锚点 |
| CONTACTS、KINEMATIC_CONTACTS、TORSION、CONTACT_MOTION、ANISOTROPIC、ANISOTROPIC_ROLLING | 冷接触、运动平台、扭转与滚动、传送带、两种各向异性 |
| ROLLBACK | 原版限定条件下的公开步失败回滚 |

表中选项均加 D6O_ 前缀。原版 MLCP 的 reduceOpposedLimits 不属于这套 PGS 后端。热启动还需关节设置 D6O_CACHE，观察 position_seed_rows、velocity_seed_rows 和实际非零 candidate 值。速度续算沿用本步位置阶段的累计量，不能再次注入历史速度冲量。移动中的行可能需要 MOVING 许可。普通 SI 和迁入 TGS 的热启动接口与本进程互相独立。

混合冷接触要求分岛、冷速度重启、禁用热启动，运动学、扭转、各向异性与传送带另行授权。传送带以第一端点相对第二端点的切向运动为正方向，需启用缓存摩擦方向。提供球、盒及静态平面，暴露陀螺和碰撞设置不代表原仓允许桥接组 CCD。保留原版对不支持组合的拒绝。回滚限原版允许的无碰撞、标准 D6、无外部运动状态等场景，失败会使反馈和冲量缓存失效，普通失败没有整步恢复承诺。

## 编译、复测与交接

```bash
cd /home/ai/wangky/physics/D6Adapter
ID="d6-original-$(date +%Y%m%d-%H%M%S)-$$"
bash original-v2/tools/test.sh "$PWD/results/$ID" "$PWD/build/$ID" normal
bash original-v2/tools/test.sh "$PWD/results/$ID-san" "$PWD/build/$ID-san" sanitized
```

本批编号为 `d6-external-v2-step04-20261218-1650`。服务端正式结果在同编号 results 的 r07，消毒器在 r06。原仓编译依赖使用 step01-20261215-122702-3tByYx/d6 中的 libPhysXPrepBridge.a、BulletDynamics、BulletCollision 和 LinearMath。换机编译源码需配置 D6_ADAPTER_ROOT、FROZEN、ORIGINAL、PROVIDER，运行已打好的 Linux 发行包不需要宿主静态库。

故障注入只编入测试专用工作进程，正式安装不包含它。消毒器检查新编译的接口、工作进程包装及测试程序，冻结静态库沿用原有编译结果。验收覆盖单线程原版路径。进程启动和同步通信会产生开销，本轮没有验证端到端性能等价。四种宿主混合路由在原 external-v2 继续使用，独立后端不向它们跨进程同步刚体。下一步是顺序 5 的同世界通用求解扩展。
