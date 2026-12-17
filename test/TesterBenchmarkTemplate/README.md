# `bullet_p` 测试人员多约束场景基准示例工程 (`TesterBenchmarkTemplate`)

本目录是专为项目组测试人员提供的**真实多约束（A、B、C、D 四个约束 + 多刚体地面接触与 PATCH 摩擦）跨引擎固定时间/固定帧数评测参考工程**。完整使用指南与 URDF/MJCF 转换规约请见：
- `/home/ai/wangky/physics/bullet_p/docs/physx-integration/TESTER_GUIDE.md`

## 1. 场景组成（曲柄-连杆-导轨滑块-三维摆锤推物块机构）

- **约束 A（转动驱动 `Revolute`）**：静态基座 `base` ↔ 曲柄 `crank`，绕世界 `+Z` 轴连续转动（目标角速度 `3.0 rad/s`，最大驱动力矩 `35 N·m`）。
- **约束 B（定长推拉连杆 `Distance`）**：曲柄末端 `crank` ↔ 滑块 `slider`，往复推拉滑块在地面运动。
- **约束 C（平面导轨约束 `D6`）**：基座 `base` ↔ 滑块 `slider`，`X` 轴硬限位 `[-0.8, +0.8] m`，**`Y` 轴自由放开**（使滑块在重力与连杆分力下真实压紧地面产生法向载荷与滑动摩擦），`Z` 轴与三转动轴锁定。
- **约束 D（锥限位球铰 `Spherical`）**：滑块 `slider` ↔ 三维摆锤 `pendulum`（椭圆摆锥限位半角 `0.5 rad`），随滑块往复加减速摆动。
- **多对地面接触与摩擦**：`slider–ground`、`cargo–ground` 以及滑块推动前方自由物块 `slider–cargo`（有效摩擦系数 `0.4`）。

## 2. 包含文件

| 文件 | 说明 |
|---|---|
| `bench_abcd_bullet_p.cpp` | `bullet_p` 多模式基准程序：支持 `--mode bullet_pgs`（组 1：Bullet 原生 PGS）、`--mode full_tgs`（组 6：`bullet_p` 完整迁移 PhysX TGS + CPU PCM + PATCH，无外部 SDK 依赖）、`--mode hybrid`（组 7：`bullet_p` 同世界混用，支持 `--backends T,B,T,B` 任选 16 种 A/B/C/D 后端组合） |
| `bench_abcd_physx_native.cpp` | 同一物理场景的原生 PhysX 5.6.1 SDK 对照程序：支持 `--solver pgs`（组 2：PhysX 原生 PGS）与 `--solver tgs`（组 3：PhysX 原生 TGS） |
| `urdf_mjcf_conversion_helpers.h` | 供测试人员直接复用的 C++ 转换头文件：MJCF `(w,x,y,z)` 四元数、URDF 外旋 `rpy`、非对角 $3\times 3$ 惯量张量主轴对角化、任意关节 `axis` 到 `bullet_p` 局部 `+X` / Bullet Hinge 局部 `+Z` 旋转帧生成 |
| `build.sh` | 一键独立构建 `bullet_p` 静态库（本地 `build_bullet/`，不影响其他目录）并编译上述两个可执行文件 |
| `run_example.sh` | 按固定总时间 `T=5.0s`、固定总帧数 `N=1000` 一键跑出 5 组 CSV 轨迹到 `results/sample_run/` |

## 3. 一键编译与运行

```bash
cd /home/ai/wangky/physics/bullet_p/test/TesterBenchmarkTemplate
./build.sh
./run_example.sh
```

自定义总时间、总帧数或混用组合示例：

```bash
# 固定总时间 10 秒、总帧数 4000 帧 (dt = 0.0025s)，A/B 走 TGS、C/D 走 Bullet：
./bench_abcd_bullet_p --mode hybrid --backends T,T,B,B --total-time 10.0 --frames 4000 --pos-iters 8 --vel-iters 2 > my_hybrid.csv
```
