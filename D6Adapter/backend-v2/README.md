# 顺序 8 · 外部 D6 的 PGS 和 TGS 后端准备

本工程在 4090 的 `/home/ai/wangky/physics/D6Adapter/backend-v2`。基于顺序 5–7 和固定原仓构建。版本为 D6 `c5565bdba89be4ca04ba24e51b066f710b6dd704`、bullet_p `1840a19d01977375c0039163a05f7e90efe2c2f3`。工作区原件、已有静态库和先前工程均只读。

**启用方式**　使用本版安装目录的 `D6B::Host_float` 或 `D6B::Host_double`、对应 `D6B::Provider` 和 [D6KHostV2](include/d6k/host.h)。旧 `host.create` 和 `D6BHostV2.create_source` 继续走原有行为。需要新准备能力的对象请从 `D6KHostV2.create` 创建。该入口使用高级会话和顺序 6 的原版参数校验、双端四元数与帧处理，适用有类型的外部刚体 D6。宿主现有对象更新、重绑、反馈、修复和释放继续用 `D6XHostV2`。同一关节可在 PGS 和 TGS 之间切换。

## 最小用法

完整示例位于安装目录 `share/d6k/example/motor.cpp`。以下节选假设已绑定 `d6x::World`，已通过 `track` 取得刚体句柄，并填好 `D6XJointV2 desc`。所有函数均检查版本、大小和返回值。

```cpp
#include <d6k/host.h>
#include <d6x/host.hpp>
D6KHostV2 k{};
D6XHandle joint=0;
D6Status rc=api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k);
if(rc) return rc;
desc.backend=D6X_PGS; // D6X_TGS 选择宿主的 PhysX TGS
rc=k.create(session,world,&desc,sizeof desc,0,&joint);
if(rc) return rc;
D6XStepV2 step{D6X_ABI_V2,sizeof step,1,0,1./128};
D6KTraceV2 trace{};
rc=k.step(world,&step,sizeof step,&joint,1,&trace,sizeof trace,1);
if(rc) return rc;
for(unsigned i=0;i<trace.map.plan.active.count;++i){
    const D6KRowV2& prepared=trace.rows[i];
    // prepared.slot 是后端槽位，trace.map.plan.origin[i] 是源行身份
}
rc=host.destroy(world,joint);
```

`session` 必须通过 `api.acquire(module,D6X_ADVANCED,&session)` 取得。`k.step` 会推进世界一次，输出按物理子步优先、关节请求顺序次之，容量以记录数计。需要多步时为 `substeps * joint_count` 个 `D6KTraceV2` 分配堆内存。不需要详细记录时直接调用 `host.step`，不要在同一物理步再推进一次。旧的 `D6PHostV2.step` 仍可读取映射。新入口错误时不发布部分输出，已经完成的物理子步不自动回滚。

| 场景 | 设置 | 由谁求解 |
| --- | --- | --- |
| 一 | 外部关节用 `D6X_PGS`，同一世界用 `d6::addBulletPGS` 注册原生约束 | Bullet SI / PGS |
| 二 | 外部关节用 `D6X_TGS`，用 `d6::addPhysXTGS` 注册已迁入的刚体关节 | bullet_p 的 PhysX TGS |
| 三 A | 两类宿主关节同时存在，外部 D6 用 `D6X_PGS` | 交错 SI 为外部 D6 求解，随世界切换 RHS |
| 三 B | 两类宿主关节同时存在，外部 D6 用 `D6X_TGS` | 交错世界的 TGS 为外部 D6 求解 |
| 独立原版 | 继续使用 `original-v2` 和独立 FP32 worker | 原仓 TwoPhasePGS，本次也用作逐行对照 |

## 约束构建

顺序 6、7 的原版构行、质量倍率、世界逆惯量、四种预处理、精确零行省略、行身份及 T 转置回映均沿用。读取本物理子步的同一份 `D6PolicyPlanV1`。原来供线性锁使用的投影锚点和未修正锚点均保留。没有在后端重跑原始构行或正交化。普通关节的主体仍是外部 `btPhysXD6Constraint` 派生对象。

## PGS 准备与求解

[pgs.inc](src/pgs.inc) 在 SI 的 `finalizeExtensionRow` 取得实际自由速度、两个角响应和质量倍率。只为明确选用的行跳过通用 ERP 系数组装。计算未缩放响应与实际缩放响应，后者采用缩放后角响应与角 Jacobian 点积。自由速度包含外力和力矩的一次增量，排除求解器迭代增量。通过已有 `policy()->coefficients` 调用原版 `computeD6DriveConstants` 与小弹簧检查。驱动力限按原版 float 物理 dt 乘一次，再写入宿主精度并应用断裂阈值。

[si.py](src/si.py) 生成通用阶段切换代码。只有已注册准备记录的行参与。`create` 的倒数第二个参数 `positionSweeps` 控制普通 SI。0 保持单阶段位置 RHS，大于 0 时需小于 SI 总轮数。在第 n 轮位置迭代后切换为速度 RHS，保留累计冲量。提前收敛不能跳过所请求的第一次速度轮，不额外增加总轮数。交错 SI 始终使用世界的真实阶段。建议交错使用 0，并给世界足够的 SI 迭代预算。未调整世界 ERP，普通 Bullet 行、接触与摩擦继续走各自内核。

`response` 为行的单位冲量响应，`inverse_diagonal` 为实际迭代系数，弹簧下两者未必互为倒数。PGS 的 `initial_speed` 包含运动学速度，`kinematic_speed` 单列其贡献。`position_rhs` 和 `velocity_rhs` 已折入起始速度。`last_position_rhs` 和 `last_velocity_rhs` 为实际执行值，结合两个计数字段判断有效性。普通 SI 的底层事件仍是 SINGLE，分段冲量请读 `position_impulse` 与 `velocity_impulse`。这只是偏置切换，未自动启用速度重启、重新加载冲量或原仓的整套双阶段调度。

## TGS 准备与求解

[reference.inc](src/reference.inc) 从当前活动行的 T 权重构成每端的未修正力臂 `arm`、锁定修正量 `correction`、修正方向合力 `locked` 和纯角投影 `spin`。B 端按宿主符号进入计算。刚体行按实际槽位排序，投影数据始终跟随该活动行。

[tgs.py](src/tgs.py) 在标量与原生浮点两条内核中，使用初始活动角 Jacobian 加上两项旋转增量。用 r、d、q、K 表示上述四个量，用 L 表示该端活动线性 Jacobian，Δr、Δd 表示随姿态旋转后的变化。

```text
角 Jacobian(t) = 角 Jacobian(0) + Δr × L + Δd × q
位移投影 = L · (Δx + Δr) + q · Δd + K · Δθ
```

原生浮点内核使用与其角运动一致的惯量归一化坐标。受力反馈使用完整初始活动角 Jacobian，再由宿主完成关节原点换算。普通和 CPU 场景延用宿主的物理 dt、位置子步 h、目标速度、回弹、偏置限幅和质量响应。TGS 的 `initial_speed` 只计动态项，运动学速度单列并折入目标。`initial_bias`、`bias_scale`、`max_bias`、`velocity_multiplier` 是 TGS 准备量。`position_rhs` 和 `velocity_rhs` 是初始几何下的等效值，实际迭代会随运动改变。弹簧只执行位置更新。TGS 的 `cfm` 置零，柔顺性由自身的弹簧系数表达。`trace.map.final_total` 是最后写回的累计值，不要把两个阶段累计冲量相加。

## 独立性与支持边界

- [generate.py](src/generate.py) 和 [binding.py](src/binding.py) 只处理新构建目录里的副本。通用 [btBackendPreparation](src/btBackendPreparation.h) 只交换 1D 行数据。正式包的 `host` 子目录包含配套的单、双精度 Dynamics 副本和公共扩展头。CMake 为当前进程只选一套 Dynamics。没有向两个原项目写入补丁。旧的 Dynamics 不能单独支撑新接口。
- 既有极小响应条件继续适用。仅 PGS 显式授权、经缩放且原生响应足够大、实际响应可逆、线性倍率经 `1+(scale−1)` 可表示时接收极小正响应。极小弹簧另需开关及原版合法性检查。原版 PGS 专用小响应选项未扩展至 TGS。不具备表达能力的配置拒绝。高级刚体路径仍要求宿主线性、角度因子均为 1。
- 本次覆盖刚体 D6 两后端准备。直接 articulation link、MLCP 成对消元、StoredImpulseDelta、跨步缓存、重启、整步回滚和性能等价仍按各自计划与既有能力处理。TGS 混合几何采用外部源行的力臂分解，专项检查对照逐源行旋转重建。没有独立原仓 D6 TGS 求解器作为逐行对照。
- 完成步进后使用本步记录。改变质量、帧、后端等应重新步进取得新记录。保留顺序 7 的 `transform_status`，当步可回映不代表下步允许复用。

## 构建和复验

安装消费者使用 `find_package(D6Construction 2 CONFIG REQUIRED)`，显式指定本版安装前缀。不要再链接旧适配器、其他 Dynamics 或原仓 Bullet。仍需 4090 上的匹配 `bullet_p/src`、BulletCollision 和 LinearMath，跨机器使用需配置同版 `D6B_HOST_ROOT`。原版 worker 只用于对照。

```bash
A=/home/ai/wangky/physics/D6Adapter
run=step08-check-$(date +%Y%m%d-%H%M%S)
bash "$A/backend-v2/tools/test.sh" "$A/results/$run" "$A/build/$run" normal
bash "$A/backend-v2/tools/test.sh" "$A/results/$run-san" "$A/build/$run-san" sanitized
prefix="$A/build/$run/install"
cmake -S "$prefix/share/d6k/example" -B "$A/build/$run/example" -DCMAKE_PREFIX_PATH="$prefix"
cmake --build "$A/build/$run/example"
ctest --test-dir "$A/build/$run/example" --output-on-failure
```

每次使用全新目录。普通构建含安装示例和 V1 兼容重链接。ASan、UBSan 覆盖本次编译单元，封存预编译库及独立 worker 沿用原件。`results.xml` 保存测试日志，`numeric/summary.csv` 是原 12 场景、32 帧、两端体与封存 SDK 和原版数据的差异。`oracle_*.csv` 记录运行原版 PGS worker 的逐行结果，`paths_*.csv` 为新入口四路，`routes_*.csv` 为旧入口回归。`geometry_*.csv`、`guards_*.csv`、`time_*.csv`、`kinematic_*.csv` 分别对应运动几何、隔离、步长和端点。`solver-hooks.patch`、`preparation.patch`、`binding.patch`、`mapping.patch`、`backend.patch` 按层保留可审阅差异。
