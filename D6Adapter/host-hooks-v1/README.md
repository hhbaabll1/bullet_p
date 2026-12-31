# 宿主公共求解扩展 v1 · 顺序 5

这套 C++ 接口让使用同一个 btPhysXTgsDynamicsWorld 的程序在关节行准备后读写受限状态、选择逐行求解函数并跟踪阶段和写回。沿用原有世界、碰撞、积分和反馈。普通 PGS、交错 PGS 和刚体 1D TGS 都能使用。每次调用显式启用，之后恢复普通调用。头文件和补丁不需要外部关节的类型或运行库。

4090 工程在 `/home/ai/wangky/physics/D6Adapter/host-hooks-v1`。构建和测试写入 `D6Adapter/build/d6-external-v2-step05-20261218-1716/r11`、`D6Adapter/results/d6-external-v2-step05-20261218-1716/r11`。补丁只在隔离目录重现。保留原 bullet_p、D6、V1、external-v2 和 original-v2 的现用版本。若将来要合入原宿主，单独审查并确认补丁。既有可执行程序要重新链接才会具备这个入口。

## 直接使用

1. 选择单一精度，将安装目录 include 加入搜索路径。双精度调用者同时定义 BT_USE_DOUBLE_PRECISION。使用和宿主相同的编译器 ABI，启用 C++ 异常。宿主例子使用 C++11，已有 V2 外部接口使用 C++17。
2. 将程序原有链接清单中的 libBulletDynamics.a 替换成安装目录 lib/float 或 lib/double 下同名库。BulletCollision、LinearMath 和外部适配器保持原来匹配的版本。不要同时链接两份 Dynamics。旧版 D6X::Host_* 的传递依赖仍指向原宿主，参照 tools/test.sh 中 v2libs 的显式顺序使用。
3. 定义 btSolverHooks 子类，按自己的对象登记表映射稳定 ID。不订阅的行返回空键。用下面的任一入口推进一次。调用完成后可使用自己复制的值。
4. 若需关闭，直接按原方式调用 world.stepSimulation 或 host.step。

```cpp
#include <BulletDynamics/ConstraintSolver/btSolverHooks.h>
// observer 为应用自己实现的 btSolverHooks
int n = btStepWithSolverHooks(world, observer, dt, 1, dt);
```

已有步进控制器也可以保留原来的参数检查和句柄管理。让同步函数返回成功的步数或失败的 -1，调用 `btRunWithSolverHooks(world, observer, driver, &args)`。driver 在同一线程推进指定世界，必须原样传递失败。只调用一个入口，不能再额外推进同一帧。[V2 实例](tests/v2.cpp) 中 Call::advance 调用原有 host.step，DriveObserver 只跟踪唯一的外部电机。测试中已知另外两个关节的地址。应用有多个外部关节时，要逐个建立可靠的对象映射。

### 在 4090 编译纯宿主示例

```bash
P=/home/ai/wangky/physics
A=$P/D6Adapter
W=$A/build/d6-external-v2-step05-20261218-1716/r11
export PATH="$HOME/.local/bin:$PATH"
D=$(mktemp -d "$A/build/hooks-example.XXXXXX")
for p in float double; do
  cmake -S "$A/host-hooks-v1/example" -B "$D/$p" \
    -DHOOK_PREFIX="$W/install" -DBULLET_ROOT="$P/bullet_p" -DPRECISION="$p"
  cmake --build "$D/$p"
  (cd "$D/$p" && ctest -V)
done
```

[示例](example/main.cpp) 只订阅 P2P 的 X 行。两物体质量均为 1，入射速度分别为 1 和 0。准备后放入 -0.125 的累计冲量，首轮应读到同一值。收敛后冲量为 -0.5，速度均为 0.5。示例无需加载任何 D6 模块。

## 契约

公共头文件见 [btSolverHooks.h](api/btSolverHooks.h)。内部文件不供应用访问。此版本为和宿主同编译选项的 C++ 扩展，不改变既有 C ABI 或世界对象布局。

| 入口或事件 | 时点与约束 |
| --- | --- |
| identify | SI 使用 convertJoints 为当前对象生成的连续块序号，早于随机迭代顺序。TGS 使用预处理排序前的源行 index。调用者返回非零的 owner 和 row。两个零表示跳过。单个子步内强制对象和 owner 一一对应，键不能重复。序号只用于查表。换基、限位增删行后要重新核对其物理含义。 |
| PREPARED | 一批准备完成，iteration 为 -1。读取准备状态并可提交一次 seed 或 select。seed 是累计冲量总值，统一校验后才施加。此回调读到的仍是提交前的值。旧缓存已写非零冲量时拒绝二次注入。 |
| PHASE | 初次进入或切换阶段。普通 SI 用 SINGLE。交错 SI 显示当前调度阶段。TGS 按实际位置和速度阶段通知，CPU 分岛使用局部迭代计划。可以再次 select 或 select(i,false) 交回宿主。 |
| BEFORE 和 AFTER | 每轮实际迭代前后。子步和组号从 1 开始，迭代从 0 开始。组号仅标识这次调用中的批次。行副本包含雅可比、当前速度、角速度、上下界、累计冲量及后端系数。 |
| solve | 只有被选中且实际参与本轮求解的行才调用。回传新的累计冲量，宿主校验范围，以差值更新两端速度。没有选中的行保持原内核。阶段中跳过的弹簧行不会被强制执行。 |
| WRITEBACK | 当前批次写回前的最后观察点。分岛可能已有其他批次完成写回。外部缓存宜暂存到 complete 成功时再发布。 |
| complete | 已进入的驱动调用结束通知一次。失败给出 false 和 -1。递归、空驱动和忙状态在进入前拒绝。完成通知不能撤销写回。 |

SI 的 rhs 已包含初始速度，标量公式使用 deltaVelocity 和 deltaSpin，见 [独立内核对照](tests/standalone.cpp)。TGS 的 rhs 和 velocityMultiplier 由本轮几何、偏置及响应得到，速度投影沿用后端自己的运动学折算和掩码。不同后端的冲量和系数不能直接互换。原生浮点路径按 float 边界和实际精度检查。接触、摩擦、树内行及扩展 link 行不开放此逐行改写。

批次令牌只在当前线程的该次 batch 调用中有效。可以保存 read 复制出的值，不能保留回调参数的引用或修改世界结构。内核选择和冲量提交不会跨批次存储。非法编辑、非有限值、重复身份、拒绝或异常都会中止该步。回调拒绝会恢复本子步动态刚体的运动状态并清掉临时求解器引用。之前成功的子步、其他岛已发出的反馈、外力消耗、时间累积、接触流形和外部副作用不保证撤回。涉及复杂场景的应用应自行设置存档边界。

## 构建、复测与证据

```bash
A=/home/ai/wangky/physics/D6Adapter
S=$A/host-hooks-v1
(cd "$S" && sha256sum --quiet -c SOURCE.sha256)
for mode in normal sanitized; do
  tag=hooks-$mode-$(date +%Y%m%d-%H%M%S-%N)
  bash "$S/tools/test.sh" "$A/results/$tag" "$A/build/$tag" "$mode"
done
```

- generate.py、si.py、world.py、tgs.py 和对应 inc 文件生成隔离宿主源码及 solver-hooks.patch。对实际源码只做 git apply --check。另在私有副本应用补丁，逐文件比对生成结果。编译三个翻译单元，替换宿主静态库副本中的相应成员。安装库不包含测试故障注入。
- 使用原有 bullet_p/build/native-complex-20261215、D6Adapter/build/step13-20261215-094250Z-verified、顺序 3 的 r07 和顺序 2 的 r04 轨迹。完整复测需要这些冻结输入及原测试对象。安装包示例只需要匹配的宿主头文件和另外两个静态库。
- matrix.cpp 比较关闭、只读、计数、拒绝、内置构行熔断。看各精度的 read/events.csv、off/frames.csv、counted/provider.csv、failure、trip.log 及 symbols。edit.cpp 检查质量倍率、CPU 策略、越界、重复、时点、异常和冷重试。rotation.cpp 检查非单位惯量、角冲量与阶段交回。v2.cpp 检查 V2 原步进调用和连续两帧。工具只在旧版诊断回归中保留它们原来的链接探针，扩展和新验收进程不依赖这些探针。
- sanitizer 编译覆盖新翻译单元和新 C++ 测试。原有静态对象与预编译依赖沿用冻结产物。正式版的 v1.log、v2.log 和 example.log 另验证旧调用和安装消费。
- 本阶段建立公共操作。V2 示例在固定轴单行上复用前帧值。一般 D6 语义映射、完整缓存失效、换基、专用 PGS 内核、Velocity Restart、双阶段调度和等精度性能比较属于后续任务。原版隔离执行仍使用 original-v2。
