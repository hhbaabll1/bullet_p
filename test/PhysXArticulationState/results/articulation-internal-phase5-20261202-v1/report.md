# Articulation 阶段 5 验证报告

2026-12-02 在 4090 上执行。对照为 PhysX 5.6.1 CPU-only release，源码提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。使用 GCC 13.3.0 和 CMake/CTest 4.4.4。版本与源码散列记录于 [environment.txt](environment.txt)。

## 执行结果

| 配置 | 通过 | 范围 | 记录 |
|---|---:|---|---|
| 双精度 Release | 131/131 | Articulation 树、响应、混合、转动及内部行，Bullet 和普通关节回归 | [命令](double/commands.log) · [CTest](double/ctest.log) · [JUnit](double/ctest.xml) |
| 单精度 Release | 34/34 | Articulation 全部迁移路径专项 | [命令](float/commands.log) · [CTest](float/ctest.log) · [JUnit](float/ctest.xml) |
| 双精度 Debug ASan／UBSan | 60/60 | Articulation、公共约束接口和普通关节 TGS | [命令](sanitizer/commands.log) · [CTest](sanitizer/ctest.log) · [JUnit](sanitizer/ctest.xml) |
| 双精度 Bullet 对原版 PhysX | 23/23 | 旧源版对照 18 项及新增内部行轨迹 5 项 | [命令](native/commands.log) · [CTest](native/ctest.log) · [JUnit](native/ctest.xml) |

### 专项覆盖

- 限位覆盖 `PRISMATIC`、`REVOLUTE`、`REVOLUTE_UNWRAPPED` 和部分球形的预测上下界。原版测试还包含步初越界的角轴。
- 驱动验证隐式力式、加速度式、COM 线冲量响应修正后的 CFM、力和冲量上界、性能包络、轴速度限制及非对齐球形关节帧。
- 摩擦验证静止粘着、动摩擦、黏性项、传统子树传递力与力矩，以及整步和逐位置子步施加外力。
- `BTPXART3` 的参数、球形残余和状态可逐字节往返。归档恢复后的 30 个续步一致。旧格式由原专项覆盖。
- 混合用例同时使用迁入的平移关节和原生 Bullet `btMultiBodyPoint2Point`，包含 2 个位置迭代、1 个速度迭代和 12 轮 Bullet。限位触发后，Bullet 刚体残余速度为 `5.64503e-6`。步间修改原关节驱动和摩擦后沿用绑定，观察到耦合驱动速度 `0.0165213`。

### 原版独立轨迹

两侧各自推进 90 帧，步长为 `1/120 s`。比较 link 位姿、线/角速度和关节坐标/速度。表中数值为各用例所有比较字段的最大绝对差，逐字段数据见 [原版日志](native/ctest.log)。

| 用例 | 首步 | 90 帧 | 首步门槛 | 轨迹门槛 |
|---|---:|---:|---:|---:|
| 硬限位 | 7.1995e-6 | 7.1995e-6 | 2e-5 | 3e-4 |
| 浮动树驱动 | 3.9142e-7 | 1.6359e-5 | 2e-5 | 3e-4 |
| 逐子步包络及外加关节力 | 5.9102e-7 | 4.4866e-6 | 2e-5 | 3e-4 |
| 整步外力下的关节摩擦 | 3.1643e-7 | 4.2696e-6 | 2e-5 | 3e-4 |
| 逐子步外力下的关节摩擦 | 6.6619e-7 | 3.2986e-6 | 2e-5 | 3e-4 |

原版对照用于独立关节树。混合的外部约束、碰撞和接触继续使用 Bullet。原版递归延迟冲量与当前即时应用整树响应的实现成本仍需单独比较。

## 复现

工程入口为 [阶段 5 说明](../../../../docs/physx-integration/articulation-internal-phase5.md)。各组的 CMake 配置、构建和 CTest 命令保存在对应的 `commands.log`。已有构建可用以下命令复跑阶段 5。

```bash
ctest --test-dir "$BUILD_DIR" --output-on-failure -R '^PhysXArticulation(Internal_|Hybrid_internal_rows$)'
ctest --test-dir "$ORACLE_BUILD_DIR" --output-on-failure -R '^PhysXArticulationInternalNative_'
```
