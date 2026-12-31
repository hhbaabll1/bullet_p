# 顺序 15 独立包使用说明

目标平台为 4090 的 Linux x86-64。SIMD 原版进程与本次对齐库按 SSE4.1、FMA 编译。目录保留为独立单元，同名的原版客户端不能同时用常规动态链接方式切换版本。

| 需要的行为 | 使用入口 |
| --- | --- |
| 与原 D6 标量编译的 TwoPhasePGS 一致 | scalar 下的 D6O、D6Q、D6U |
| 与原 D6 linux_all SIMD 编译的 TwoPhasePGS 一致 | simd 下的同一套 V2 接口 |
| 以原版 D6 行为输入，按 PhysX CPU PGS 规则独立推进 | motion 下的 D6Y C 接口 |
| 四种原有混用方式 | 继续用顺序 13 的 D6B 和 D6J 宿主包，不需要替换宿主库 |

请保持每个原版构建的 libD6Original.so.2、d6-original-fp32、libD6Prep.so.1.0.0 来自同一目录。原版 D6O 创建和更新示例见 example/abi14.c。原版速度重启和已存冲量差分分别通过 D6O_RESTART、D6O_STORED 显式选择。默认库和历史归档没有被覆盖。

## 独立编译示例

在解压出的 D6Motion 目录中运行。示例只需要系统 C 编译器和 CMake，无需设置 LD_LIBRARY_PATH。

```bash
sha256sum -c SHA256SUMS
cmake -S example -B demo-build -DCMAKE_BUILD_TYPE=Release
cmake --build demo-build
ctest --test-dir demo-build -V
```

## D6Y 单步调用

完整示例是 example/demo.c。将 motion/include 加入包含目录，链接 motion/lib/libD6Motion.so。接口只导出 d6y_query。每步通过数组提交刚体、原始描述符、连接关系与载荷。位置和转动惯量均以质心和主轴为基准。世界端使用单独的零逆质量、零逆惯量、零速度和零载荷刚体。

```c
D6YApi api = {0};
D6Status rc = d6y_query(D6Y_VERSION, sizeof api, &api);
if (rc == D6_OK)
    rc = api.step(&s, sizeof s, states, body_count, traces, joint_count);
```

- 描述符用 api.defaults 初始化，再修改所需字段。每步传入原始局部姿态。刚体位姿要求已满足单位四元数检查。跨步直接使用上一步返回的 pose、linear、angular，勿再次积分。
- 输入 force、torque 为世界空间合力和合力矩。调用方管理跨步保留或清零。本接口不隐式添加重力或阻尼。仅做自由刚体和 D6 行，未提供碰撞世界、运动学目标、热启动、断裂、关节树或 CCD。使用这些能力时保留原有对应入口。
- free_linear/angular 是载荷更新后的自由速度。position_linear/angular 用于积分，linear/angular 为最终写回速度。position_state、velocity_state 是经过惯量平方根坐标变换的角增量，不能直接当作物理角速度。D6YTrace 返回准备后的系数及两阶段冲量。
- restart 取 D6Y_CONTINUE 时从位置阶段继续。D6Y_RESTART 保留位置积分用的运动快照，清零求解增量和行冲量后进入速度阶段。默认 SDK 场景采用续算。dynamic_first 为 1 时按稳定顺序先计算两端均动态的关节，0 时按输入次序。前者复现本次 1 至 2 个关节矩阵，不模拟任意 PxScene 的分岛与并行调度。
- 未提供输出 trace 时同时传 NULL 和容量 0。输出数组应互不重叠。任何返回错误均不提交部分输出。D6Y_TINY 和 D6Y_CONTRADICTORY 分别为微小正响应和零 Jacobian 非零误差。不要放宽门槛重试，可修改描述后重试。
- 专用路径不支持 MLCP 对向限位缩减、极小缩放响应豁免及部分行被零行压缩的组合。超出能力返回错误。它不启用原版 Native、StoredImpulseDelta 内核，原版历史求解仍在两个 D6O 包内。
