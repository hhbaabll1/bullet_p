# D6Adapter 双精度独立 SDK · 专项 13

目标为 x86-64 Linux。使用 GNU C++ ABI、CMake 3.21+、C11/C++17、Python 3。保留 tar 中的相对链接与可执行位。解压后进入 sdk 目录，在全新目录验证。

```bash
work=$(mktemp -d)
bash verify.sh "$work/tests"
"$work/tests/tree/fp13_four" "$PWD/tree/install/lib/libD6Build.so.2" "$work/frames.csv" "$work/events.csv"
```

完整 SDK 以此版本为准。tree 和 public2 是两种安装配置，每种均提供 float 与 double，每份 102 个 CTest。旧章节中的数量记录当时的阶段。可参考 [调用说明](client/README.md) 和 [扩展沿革](client/HISTORY.md)。示例、完整外部项目和客户程序的编译设置见 client/CMakeLists.txt。一个进程选择一种宿主精度和一种安装配置。保留相邻 deps、batch、licenses。原版 TwoPhasePGS 通过 batch 工作进程独立运行。宿主混合链路使用构行插件及宿主扩展。

## 从 client/four.cpp 复用

1. 使用 D6B::Host_double，链接 dl，关闭浮点收缩。通过 d6x_host_query 校验 ABI 和表尺寸。open 加载对应配置的 libD6Build.so.2，acquire 取得会话，extension 查询 X、J、C、W、V、Z。client/abi13.cpp 与 abi13.c 演示 C 与 C++ 交叉调用、长度保护和拒绝路径。
2. 构建时创建同一世界的共享物体，设置外部 D6 参数、局部帧、行后端及 D6J 策略。原 D6 构行和原始参数为 float。需要精确对齐原求解中的单精度边界时选 SOURCE32。MIXED64 与 HOST64 保留不同的宿主双精度运算。扩大已有 float 行无法补回构行前损失的信息。
3. 准备时按 client/four.cpp 的 World 示例配置质量响应、约束排序、缓存与子步。D6W 管理热启动。D6Z_RELATIVE64 只对受支持的外部 PGS 路由使用。独立 D6 PGS 选择 GRID32 会舍弃小于位置间距的运动。不得把它作为混合或 TGS 的默认开关。
4. 求解时四种组合按例程的 route 选取。1 为外部 PGS 加 Bullet SI，2 为外部和迁入约束同走 TGS，3 为三 A，外部 PGS 和 Bullet SI 与迁入 TGS 交错，4 为三 B，外部和迁入 TGS 与 Bullet SI 交错。按示例每帧只步进一次。读取冲量、阶段状态与最终速度，解除绑定后释放会话、关闭模块并检查可卸载。测试器自动跑完整矩阵，命令行只传入插件和两个输出文件。
5. 双阶段与重启见 client 中 fp8 系列，连续积分见 fp9，坐标精度见 fp10。逐行预处理及缓存测试均在同一 CMake 工程。外部 PGS 的双阶段、缓存和重启受路由限制。独立原版、混合求解与 TGS 不能互换数值结论。

此包可独立编译消费程序，包含从原项目提取的必要依赖及许可。完整重建适配器、复算原版和性能对照时仍需原始工程、冻结基线和相同工具链。验收包另附 REPORT.md、HANDOFF.md、矩阵及核验器。不得将本 SDK 的消费测试通过解读为所有双精度结果严格一致或全场景性能优势。
