# D6U 参数扩展 • Linux x86-64

本包给原版独立 D6O 进程增加两个 V2 函数。它保留批量载荷扩展 D6Q，并沿用原版 FP32 TwoPhasePGS。解压后保持 lib 下的客户端、工作进程、构行库及符号链接在同一目录。请使用本包的库和工作进程配对运行。既有 V2 客户端无需改变结构体。不要用旧进程替换本包的工作进程。

## 最小调用

在解压后的 D6U 目录执行下列命令。C11 示例仅依赖本包和系统 C 编译器、CMake。

```bash
sha256sum -c SHA256SUMS
cmake -S example -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build -V
```

如需运行 381 个参数用例及原版四元数对照，再配置一个新目录并传入 `-DPHYSX_INCLUDE=/path/to/D6/physx/include`。这个 C++17 测试只包含 PhysX 的数学头文件。

`example/abi14.c` 展示创建、预览、提交和释放。首先调用 `d6x_query`、`open` 和 `acquire`。取得 `D6X_EXT_ORIGINAL` 创建世界及关节，同一会话上再取 `D6U_EXT_PARAMETERS`。从关节的原始描述符副本开始修改。

```c
D6UParametersV2 u = {0};
D6UPreviewV2 v = {0};
D6Status rc = api.extension(s, D6U_EXT_PARAMETERS, D6X_ABI_V2, sizeof u, &u);
if (rc == D6_OK)
    rc = u.preview(w, id, &raw, sizeof raw, &v, sizeof v);
if (rc == D6_OK)
    rc = u.set_parameters(w, id, &raw, sizeof raw);
```

预览可省略。预览返回本次候选的单次归一化描述、当前未续接符号的 COM 姿态、行掩码和原始行。它依照原版设置参数时的构行检查，不能预测推进后的下一批行。提交时传原输入，不能传已经归一化的 `v.input.desc`。在同一世界的所属线程、求解之外操作。预览与提交分开调用时，提交会按当时的状态重新校验。

- `D6XOriginalV2.update` 用于编辑完整配置，重复提交相同配置保留已经求出的行。只改选项按原版选项语义失效，参数修订号不变。
- `set_parameters` 显式设置参数。每次成功都推进修订号并使旧行、冲量历史和反馈失效，触发原生唤醒。只在切换扩展限位模式时清除连续四元数种子。
- `get_joint` 仍返回调用方配置。参数错误时检查返回码，旧关节和预览输出保持原状。独立进程断开或进程被终止时的恢复不在参数原子更新保证内。
- 可选头文件 `d6u/sdk.hpp` 用于直接调用 PhysX 的独立编译单元，需要另外提供匹配的 SDK 和有效、可写的 PxD6Joint。调用 `d6u::setLocalPose`、`d6u::setDrivePosition` 或 `d6u::setPoses` 可在 Release 下预拒非法姿态。组合调用在首次写入前检查三个姿态，不提供跨线程或 SDK 内部异常的事务。
- 四种宿主混用仍用双精度专项顺序 13 的 D6B/D6J 包。请勿将 D6O 独立求解器加载到宿主 PGS/TGS 行循环中。
