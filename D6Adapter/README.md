# D6Adapter

独立 Linux x86-64 工程，宿主适配器 1.9.0，构行库 1.0.0。工程位于 4090 的 `/home/ai/wangky/physics/D6Adapter`。两个只读依赖分别是同级的 `D6` 和 `bullet_p`。顺序 1 固定的宿主工作区含未提交修改，请保留该工作区。外仓版本是 `c5565bd`，宿主 HEAD 是 `1840a19`。构建要求 CMake 3.21 以上、GNU C/C++ 11 或兼容编译器和既有宿主静态库。验收使用 GCC 13.3、CMake 4.4.4。

## 顺序 13 最终交付

[验收报告和完整复测命令](docs/STEP13.md) · [二进制开发包指南](packaging/README.md) · [四路示例](examples/mixed.cpp)

正式批次为 `step13-20261215-094250Z-verified`。预编译开发包解压后在其根目录执行 `bash smoke.sh`，支持两种宿主精度。完整 ZIP 解压后执行 `bash D6Adapter/tools/replay.sh`，可单独复放原仓、官方 SDK 和宿主轨迹。两项操作均无需原仓检出目录。重新构建适配器本身或重做全部基线验收所需的外部依赖见报告。

三种混用方式和四条路由均已验收。同后端对照的普通刚体场景中，外部和内置 D6 均达到报告容差。默认 Bullet PGS 与 SDK PGS 在三组硬限位存在可测差异，ERP 单因素对照及整世界设置的影响见报告。

## 运行已验收的程序

```bash
cd /home/ai/wangky/physics/D6Adapter
W="$PWD/build/step13-20261215-094250Z-verified"
SO="$W/install/prep/lib/libD6Prep.so.1.0.0"
"$W/float/d6_example" "$SO"
"$W/double/d6_example" "$SO"
"$W/off-double/host_only"
"$W/double/pgs_example" "$SO"
"$W/double/native_pgs" "$SO" ContactFriction
"$W/double/tgs_example" "$SO"
"$W/double/tgs_pairs" "$SO" Gear
"$W/double/tgs_observed" "$SO" ContactFriction --trace
"$W/double/three_example" "$SO"
"$W/double/three_replay" "$SO" all
"$W/double/articulation_example" "$SO"
"$W/double/articulation" "$SO"
"$W/double/complex_contacts" "$SO"
"$W/double/platform_ccd" "$SO"
"$W/double/rolling" "$SO"
"$W/double/endurance" "$SO"
"$W/double/advanced_example" "$SO"
"$W/double/policy_host" "$SO"
"$W/double/warm" "$SO"
"$W/original_two_phase"
"$W/policy_oracle" "$SO"
P=$(mktemp -d "$PWD/results/demo09-XXXXXX")
"$W/double/checkpoint_example" "$SO" write "$P/motor.d6"
"$W/double/checkpoint_example" "$SO" read "$P/motor.d6"
```

两个宿主进程使用同一个显式传入绝对路径的动态库。生产环境只加载可信的本地文件。应用主动创建和持有模块，调用完成后释放关节和所有会话，再关闭模块。已有应用无需安装或加载此库。升级至 1.9.0 时须用匹配的头文件和静态库重新编译 C++ 调用方，C 构行 ABI 保持 V1。

## 自行编译

请在原仓以外使用新的构建目录。CMake 在读取项目文件之前可能已经创建构建目录，务必让 -B 位于外部。本工程不调用原仓的构建、安装、测试或清理脚本。

```bash
cd /home/ai/wangky/physics/D6Adapter
C=/home/ai/.local/lib/python3.13/site-packages/cmake/data/bin
W=$(mktemp -d "$PWD/build/manual-XXXXXX")
"$C/cmake" -S . -B "$W/prep" -DCMAKE_BUILD_TYPE=Release \
  -DD6_BUILD_ADAPTER=OFF -DD6_BUILD_EXAMPLES=OFF
"$C/cmake" --build "$W/prep" -j6
"$C/ctest" --test-dir "$W/prep" --output-on-failure
for m in float double; do
  "$C/cmake" -S . -B "$W/$m" -DCMAKE_BUILD_TYPE=Release \
    -DD6_BUILD_PREP=OFF -DD6_PRECISION="$m" \
    -DD6_TEST_PLUGIN="$W/prep/libD6Prep.so"
  "$C/cmake" --build "$W/$m" -j6
  "$C/ctest" --test-dir "$W/$m" --output-on-failure
  "$W/$m/d6_example" "$W/prep/libD6Prep.so"
done
```

- 默认同时构建构行库、适配器、示例和测试。可用 `D6_ROOT`、`BULLET_P_ROOT`、`BULLET_P_BUILD` 指定等价的外部输入。宿主默认使用 `bullet_p/build/native-complex-20261215/{float,double}`。
- 仅构建动态库时关闭 `D6_BUILD_ADAPTER` 和 `D6_BUILD_EXAMPLES`。仅构建宿主侧时关闭 `D6_BUILD_PREP`。两者均关闭且保留示例时只编译 `host_only`。生产构建可关闭 `D6_BUILD_TESTS` 和 `D6_BUILD_EXAMPLES`。
- `cmake/Inputs.cmake` 核对七个准备单元及关键头文件、宿主部分公开头文件和匹配精度的三份原始静态库。完整输入指纹由顺序 1 的校验脚本管理。更新原仓后应重新评估版本和基线。
- 应用通过 CMake 目标 `D6::Adapter` 链接适配器、宿主三库和 dl。该目标传递 `D6_HOST_BYTES` 与双精度所需的 `BT_USE_DOUBLE_PRECISION`。手工链接时须传递相同宏，库顺序为 D6Adapter、BulletDynamics、BulletCollision、LinearMath、dl、pthread。不要同时链接两套宿主或把 D6Prep 加进宿主链接项。

## 接口边界

| 层次 | 文件 | 职责 |
|---|---|---|
| 对象 | `joint.hpp`、`src/parameters.cpp`、`src/joint.cpp`、`src/state.hpp`、`src/detail.hpp` | 参数副本、帧变换、扩展角、宿主注册与释放、后端切换、诊断和能力查询。 |
| 构建 | `include/d6adapter/prep.h`、`src/prep.cpp` | 只按路径编译七份外部源码。私有包含 PhysX 头文件，调用真实的 prepareD6Drive。外部构行精度固定为 float。 |
| 后端准备 | `module.hpp`、`src/loader.cpp`、`adapter.hpp`、`src/adapter.cpp` | 加载和校验版本，保留原始行及身份，转换到宿主行、质量倍率、锚点和偏移。 |
| 求解 | `world.hpp`、`src/world.cpp`、`src/joint.cpp`、`examples/mixed.cpp` | 通过宿主 solverPrep 回调或派生 D6 的公共行虚函数将行交给已有 SI 或 TGS。世界、速度、积分、反馈、原生 P2P 以及迁入的 Fixed 都由原宿主管理。 |

`libD6Prep.so.1` 的基础入口为 `d6prep_query`，ELF 符号版本是 `D6PREP_1.0`。本轮加入可选的 `d6pure_query`（`D6PURE_1.0`），声明允许按相同输入复用原始行。另有可选的 `d6policy_query`，符号版本 `D6POLICY_1.0`。V1 的 ABI 值为 `0x00010000`。查询表后由调用方提供缓冲区，所有结构体按自然对齐，使用定宽整数及 32 位浮点数。Linux x86-64 下，函数表 96 字节、输入 592 字节、单行 88 字节、输出批次 1836 字节。容量上限 20。输入版本、结构体大小、容量、枚举和开关在边界处核查。零行合法。错误码与行数分开，提供者失败不提交部分结果。

### 关节对象与实际求解

调用方包含 `d6adapter/joint.hpp`，通过 `D6::Adapter` 链接。完整的独立安装示例在 [examples/installed.cpp](examples/installed.cpp)，包含加载、注册、分步、改参换后端、检查反馈和销毁。三个混用场景在 [examples/mixed.cpp](examples/mixed.cpp)。二者均使用同一份对象实现。

```cpp
// session 已成功获取，body 已加入 btPhysXTgsDynamicsWorld 类型的 world。
// check 在返回值不是 D6_OK 时抛出异常，定义见 examples/installed.cpp。
d6::Parameters p;
check(d6::Parameters::defaults(session, p));
for (auto a : {d6::Axis::Y, d6::Axis::Z, d6::Axis::Twist, d6::Axis::Swing1, d6::Axis::Swing2})
    check(p.setMotion(a, d6::Motion::Locked));
check(p.setDrive(d6::Drive::X, {120, 24, 100, 0, 1}));
D6Pose target = d6::identityPose();
target.p.x = .5f;
check(p.setTarget(target, {0,0,0}, {0,0,0}));
d6::Joint joint;
check(joint.create(session, world, 601, nullptr, &body, p, d6::Backend::PGS));
// 在创建后执行宿主仿真。以下修改在两次 stepSimulation 之间调用。
check(joint.parameters(p));
target.p.x = -.25f;
check(p.setTarget(target, {0,0,0}, {0,0,0}));
check(joint.update(p, d6::Backend::TGS));
// 后续 stepSimulation 使用新目标和 TGS。使用完毕后释放。
check(joint.destroy());
```

`PGS` 交给宿主 Bullet SI，`TGS` 交给 bullet_p 的 PhysX TGS 路径。一份世界中可为不同关节指定不同后端。三者混用时，外部 D6 可以选任一后端，同一个关节每个物理步只交给一个后端。关节创建已经完成宿主注册。不要重复 addConstraint，不要直接 delete 宿主对象或绕开句柄更换其端点、连接器、着色函数及受管标志。

| 参数 | 约定 |
|---|---|
| 运动 | `Axis` 顺序为 X、Y、Z、Twist、Swing1、Swing2。每轴调用 `setMotion` 指定 Free、Limited、Locked。外仓默认六轴自由。运动掩码和驱动掩码含义不同。 |
| 限位 | `setLinearLimit`、`setTwistLimit`、`setDistance`、`setCone`、`setPyramid`。D6Limit 依次为刚度、阻尼、恢复系数和反弹速度阈值。角度用弧度，Twist 严格位于 ±2π 之间，锥角在 (0,π)，Pyramid 每轴上下界在 (-π,π)。 |
| 限位开关 | `enableLinearLimits(intervals,distance)`、`enableSwingLimits(cone,pyramid)`。Distance、Cone、Pyramid 设置时打开对应开关，保留另一开关。默认打开线性区间和 Cone。设为 Limited 才参与对应限位。Distance 只投影到受限线轴。单轴 Pyramid 要求另一摆动轴锁定。 |
| 驱动 | `setDrive` 支持 X、Y、Z、Swing、Twist、Slerp、Swing1、Swing2，枚举值对应原始 driving 的位号。D6Drive 依次为刚度、阻尼、限幅、加速度模式、输出力。用 `setTarget` 提交相对目标位姿、线速度、角速度。 |
| 角驱动 | `setAngularMode` 接受 D6_LEGACY、D6_SWING_TWIST、D6_SLERP。Legacy 优先使用未锁角轴时的有效 SLERP，否则用 Twist 和共用 Swing。SwingTwist 分别使用 Twist、Swing1、Swing2。Slerp 仅在三个角轴都未锁定且 SLERP 有效时出驱动行。模式切换保留各槽值。 |
| 单位与响应 | `useForceLimits(true)` 用力或力矩限幅，false 用冲量或角冲量。每步时间换算由宿主执行。`setMassScale({linear0,angular0,linear1,angular1})` 设置两端逆质量和逆惯量倍率，不改刚体本身。 |
| 对象与查询 | 先调用 `capabilities` 查询支持范围。调用 `parameters` 取得可编辑副本。`update(p)`、`update(p,backend)` 或 `setBackend` 在两步间生效。`info` 查询 ID、修订号、实际后端、构行次数、力、力矩和断裂标志。`lastPrepared` 返回本修订的最近一次成功构行，尚未构行时返回 D6_NO_SAMPLE。`preview` 只读。 |

#### 帧与四元数

- 端点用 `Endpoint(body,actorInCom)` 表示，满足 `worldActor = worldCOM * actorInCom`。未提供偏移时使用单位帧。`nullptr` 代表世界，偏移必须为单位帧。静态刚体按真实质心位姿计算，不能用世界端替代有偏移的基座。
- `setFrame(端号,FrameSpace,pose)` 的端号为 0 或 1。Actor 固定在物体局部，Com 固定在质心，World 在提交时转换为物体局部，只有空端点保持固定世界帧。用 `joint.frame` 查询当前任一表示。改参从 `joint.parameters(p)` 重新取值，避免把创建时的世界帧再次应用到移动后的刚体。
- 改质心后由宿主调用 `getConstraintLifecycle().notifyComShift(body,actorInCom)`。整体平移场景后调用 `notifyOriginShift(shift)`，空端锚点随原点减去该偏移。调用方负责更新真实刚体位姿。
- 四元数顺序为 x、y、z、w。`useExtendedLimits(true)` 启用扩展角。首帧可通过刚体 `setCenterOfMassPose` 保留符号，或用 `joint.resetContinuity(&relativeSeed)` 指定关节相对四元数所在的半球。后续按上一次成功构行的相对姿态选符号。相邻采样间旋转应小于 π。瞬移或回放时可调用 `resetContinuity()` 清空历史。此机制无无限圈数计数。预检与预览均不消费历史。使用 `d6::World` 时，适配器在失败子步恢复该子步开始前的连续性历史。原始宿主世界仅在回调构行成功时推进历史。两种用法均不提供整世界状态回滚。

### 方式一 · 外部 D6 与原生 Bullet PGS

使用同一个 `btPhysXTgsDynamicsWorld`，通过 `Joint::create(..., d6::Backend::PGS)` 注册外部 D6。需要暴露坐标供其他约束引用时可改用 `d6::World` 和 `createReferenced`。用下列接口为同世界新建的原生关节选择 SI。调用者持有原生对象，移除对象前须保持其地址有效。

```cpp
#include <d6adapter/world.hpp>
#include <btBulletDynamicsCommon.h>

// 已创建的外部 D6 驱动 driver，driver 和 follower 均已加入 world。
// check 检查 D6Status。两个零枢轴用于初始同心的测试刚体。
btJointFeedback feedback{};
btPoint2PointConstraint native(driver, follower, btVector3(0,0,0), btVector3(0,0,0));
native.setJointFeedback(&feedback);
native.enableFeedback(true);
check(d6::addBulletPGS(world, native, true));
int steps = world.stepSimulation(btScalar(1)/64, 0);
world.removeConstraint(&native);
// 检查 steps 和 world.getTgsStatus()，再读 feedback 与外部 JointInfo。
```

- `addBulletPGS` 内部先注册再设置逐关节后端，不改变世界默认路由。第三参数 true 禁止这对刚体互撞，默认 false。已注册的对象要直接使用宿主 `setConstraintBackend`。不要重复注册 D6 或原生对象。
- 原生接触和摩擦由 Bullet 碰撞检测自动创建。保留实际碰撞形状和碰撞过滤，设置刚体摩擦系数，保持默认 Bullet 接触路由。无需创建接触关节。若 D6 连接的正是希望互撞的两体，需留意连接对象的碰撞过滤。示例使用世界端驱动球，球与独立地面碰撞。
- 本轮验收使用纯 SI 世界。共享同一动态刚体使两类行交换速度增量。仅放进同一世界无法证明两者共同受力。查看 [六种示例](examples/pgs.cpp)、[原生关节设置](examples/pgs_joints.hpp) 和 [逐轮验收与宿主差异](docs/STEP06.md)。

### 方式二 · 外部 D6 与迁入的 PhysX 约束统一使用 TGS

在 `btPhysXTgsDynamicsWorld` 或 `d6::World` 中用 `d6::Backend::TGS` 创建外部 D6。新建的 Distance、Fixed、Revolute、Prismatic、Spherical、宿主 D6、Gear 和 RackAndPinion 由调用方持有。使用 `addPhysXTGS` 为这些对象分别注册和指定后端，保持世界默认值不变。九组可运行示例在 [examples/tgs.cpp](examples/tgs.cpp)。

```cpp
#include <d6adapter/world.hpp>
#include <BulletDynamics/ConstraintSolver/btPhysXFixedConstraint.h>

// session 已加载，a 和 b 初始同心且已在 world 内。check 在失败时抛出异常。
d6::Parameters p;
check(d6::Parameters::defaults(session, p));
p.useForceLimits(true);
check(p.setDrive(d6::Drive::Y, {0,128,16,0,1}));
check(p.setTarget(d6::identityPose(), {0,8,0}, {0,0,0}));
d6::Joint motor;
check(motor.create(session, world, 601, nullptr, &a, p, d6::Backend::TGS));
const auto id = btTransform::getIdentity();
btPhysXFixedConstraint fixed(a, b, id, id);
check(d6::addPhysXTGS(world, fixed, true));
int steps = world.stepSimulation(btScalar(1)/128, 0);
world.removeConstraint(&fixed);
check(motor.destroy());
```

- 上例的第三个参数 true 禁用该关节两端之间的碰撞。保留球与地面碰撞时，单独用 [migrated::patch](examples/tgs_settings.hpp) 配置场景 PCM、形状材质、接触对 TGS 和 PATCH。该函数用于新建示例场景，现有场景请保留自己的场景级参数。
- 齿轮与齿条需要坐标对象，直接引用外部 D6 时使用下节的 `createReferenced`。使用连接器时由迁入的转动或移动关节提供坐标。
- 每步检查 `steps`、`getTgsStatus()`、关节及接触路由、预期行数和反馈。完整示例包含异常时的自动移除。[顺序 7 报告](docs/STEP07.md) 说明如何验证实际受力、排除 Bullet SI 回退以及解读小角度误差。

### 方式三 · 外部 D6、原生 Bullet 和已迁入的 PhysX 约束

三个动态刚体在同一世界内，原生关节和迁入关节各连接一个从动体，共享受外部 D6 驱动的刚体。组合 A 的外部 D6 走 PGS，组合 B 走 TGS。原生 Bullet 始终走 PGS，迁入关节始终走 TGS。

```cpp
// 已将三个刚体加入同一个 d6::World。p 为驱动参数。
// native 连接 driver 和第一个从动体，fixed 连接 driver 和第二个从动体。
d6::Joint motor;
check(motor.create(session, world, 601, nullptr, &driver, p, d6::Backend::PGS));
check(d6::addBulletPGS(world, native, true));
check(d6::addPhysXTGS(world, fixed, true));
const btScalar h = btScalar(1)/128;
int stepsA = world.stepSimulation(4*h, 4, h);
// 检查步数、状态和反馈，再在两次世界步进之间切换。
check(motor.setBackend(d6::Backend::TGS));
int stepsB = world.stepSimulation(4*h, 4, h);
world.removeConstraint(&fixed);
world.removeConstraint(&native);
check(motor.destroy());
```

- 共享世界负责每轮速度交换、每子步积分和最终写回。应用只驱动这一个世界。每次外层步进前施加该次调用的持续力或力矩。多子步调用结束后句柄反馈对应最后一个已完成的子步。
- 切换成功后保留 ID 与对象地址，新修订在求解前没有可读反馈。运行中修改返回 `D6_BUSY`。需要坐标引用时也可通过 `createReferenced` 注册。
- [完整示例](examples/three.cpp) 演示 A → B → A、外载和反馈检查。[顺序 8 报告](docs/STEP08.md) 说明如何复现 A/B、验证状态交换和解读逐轮记录。

### 宿主公共行与耦合引用

- 只需参与 PGS、TGS 或同世界混用时，保持上面的 `Joint::create` 用法。需要把外部 D6 提供给 Gear 或 RackAndPinion 时，包含 `d6adapter/world.hpp`，使用同一组构造参数创建 `d6::World`，再调用 `joint.createReferenced(session, world, id, a, b, p, backend)`。两种注册可共存，具体示例见 [tests/coupling.cpp](tests/coupling.cpp)。
- 使用 `joint.coordinate()` 借用派生 D6 指针，传给 `gear.setHinges` 或 `rack.setJoints`。普通连接器返回空指针。只通过 Joint 改参，切换后端不更换对象。释放前移除耦合并清空引用。未加入世界或已经移出世界的引用由调用方清理。
- `world.stepSimulation(...)` 返回负数时读取 `d6::World::lastStatus()` 和 `JointInfo.lastStatus`。使用基础世界时读取 `getTgsStatus()` 和关节状态。仅在 `feedbackValid` 为真时使用反馈。`forceA/B` 和 `torqueA/B` 按各端质心报告，`force` 和 `torque` 按 A 端的实际施力点报告。原始宿主冲量单列。
- `Joint::lastRows` 返回该修订交给宿主后端准备的 `btPhysXTgsJointRows`。数值是副本，`m_owner` 为借用指针。只用于检查，重复读不会重新调用外仓。完整约定、测试命令和限制见 [顺序 5 交接](docs/STEP05.md)。

### 低层构行接口

```cpp
#include <d6adapter/adapter.hpp>
D6Status oneBatch(const char* absoluteSo, D6BatchV1& result) {
    d6::Module module;
    D6Status rc = module.open(absoluteSo);
    if (rc != D6_OK) return rc;
    {
        d6::Session session;
        if ((rc = module.acquire(session)) != D6_OK) return rc;
        D6InputV1 input;
        if ((rc = session.defaults(input)) != D6_OK) return rc;
        input.desc.angular_locked = 7;
        input.desc.axis[1].motion = input.desc.axis[2].motion = D6_LOCKED;
        input.desc.axis[0].drive.stiffness = 120;
        input.desc.axis[0].target_position = .5f;
        if ((rc = session.prepare(input, result)) != D6_OK) return rc;
    }
    return module.close();
}
```

该例只构行。实际求解参考 `examples/mixed.cpp`。回调中由 `d6::BulletAdapter::prepare` 输出 btPhysX1DConstraint 和 D6BatchV1，保留第二端原始符号，由宿主取负。驱动力限和扩展角的全局标志由 `d6::shaderFlags` 提供，限幅的时间换算由宿主完成。使用单份宿主世界进行注册和释放，不能再重复 addConstraint 或 delete。

### 生命周期与边界

- 模块按绝对路径以 RTLD_NOW 和 RTLD_LOCAL 加载。版本、行大小、输入输出布局、函数、容量、标量宽度、源码版本不匹配时拒绝加载。无隐式替换或回退。成功打开的模块不会被重复 open 覆盖。
- Session 和 BulletAdapter 持有提供者的强引用。有活跃引用时 close 返回 D6_BUSY。销毁模块后旧会话仍然有效，最后一个引用释放时卸载。直接使用 C 接口的调用者自行保证模块寿命，卸载后禁止继续使用旧函数表。
- 允许不同会话并行构行。调用过程中不要修改或释放同一会话、适配器或共享的输入输出缓冲区。生命周期测试使用 RTLD_NOLOAD 查询映射，查询成功后配对 dlclose。
- 所有世界操作在宿主仿真线程串行调用。世界执行期间修改或显式销毁返回 D6_BUSY。常规析构自动释放。若所有者在仿真回调中被销毁，保留连接器供宿主安全访问并停止后续出行。该步结束后调用 `Joint::collectRetired(world)` 清理注册、碰撞过滤与会话。宿主删除刚体、移除约束或销毁世界时会自动通知句柄失效。
- 关节支持当前刚体世界中的刚体和世界端点。ID 须为本世界未使用的非零自定义约束 ID。TGS 要求各端线性和角度因子分量为 0 或 1。输入错误、后端不支持或模拟繁忙会拒绝修改，已提交的参数和路由保留。错误文本用 `statusMessage` 获取。
- 原有 `module.acquire(session)` 保留基础模式，继续拒绝高级开关。新接口 `module.acquireAdvanced(session)` 显式选择外部策略。TwoPhasePGS 的整组速度重启、StoredImpulseDelta 和世界回滚保持为独立参考。

## 性能与等精度验收

[顺序 12 报告](docs/STEP12.md) 记录外部接口优化、有效范围、原仓 96 组矩阵、主机分配热点及测量环境。应用沿用原接口。新适配器加载旧版插件时保留原调用次数。新版插件的 `d6pure_query` 返回当前函数表的同一构行函数时，`Joint` 自动复用完全相同输入的原始行。不会复用后端响应或冲量来替代新一步的求解。`JointInfo::prepareCalls` 继续统计宿主的构行回调次数。高频读回建议反复传入同一个 `btPhysXTgsJointRows` 容器。

```bash
cd /home/ai/wangky/physics/D6Adapter
I=step13-20261215-094250Z-verified
W="$PWD/build/$I"
"$W/double/equal_cost" "$W/install/prep/lib/libD6Prep.so.1.0.0" --bench
"$W/bench/source_cost" --bench
```

完整复跑使用新的独立目录，要求保留已固定的顺序 1 与顺序 11 安装产物。计时期间建议避免并发编译或在 CPU 2 运行其它负载。

```bash
set -eo pipefail
I=step13-$(date -u +%Y%m%d-%H%M%SZ)-$$
D6_RUN="$I" bash tools/accept.sh
bash tools/installed.sh "$I" | tee "results/$I/consumer.log"
bash tools/performance.sh "$I" | tee "results/$I/performance.log"
python3 -B tools/report_performance.py "$I"
```

在浏览器打开 `results/$I/performance/report.html`。原始驱动矩阵、等精度受载链与独立驱动微基准使用不同场景。比值仅在同一组协议内有意义。

## 多刚体和复杂接触

[顺序 11 接手说明](docs/STEP11.md) 给出分层实现、基准、反例和边界。[可独立编译的示例](examples/articulation.cpp) 展示了原生 Bullet Point2Point、外部 D6、树上滑块和 PCM 接触如何在一个世界中传力。

- 普通刚体继续用 `Joint::create` 或 `createReferenced`。D6 的 PGS/TGS 路由与接触对的路由各自设置。硬法向、两种柔顺法向、PATCH、扭转、运动学平台、传送带与 sweep CCD 使用迁入的 PhysX 场景接口。各向异性滑动和滚动使用 Bullet SI 接触。
- `btPhysXArticulationDynamicsWorld` 使用基础会话和 `Joint::createArticulation`。双方均为普通端点时可选 PGS 或 TGS。任一端为树 link 时使用扩展 TGS。树必须先注册，先释放关节再移除树，也可让移除树触发宿主释放回调。
- `capabilities(session, caps)` 返回的 `caps.links` 指上述直接连接入口。高级会话、Gear/Rack 派生类型、逐步历史和独立存档仍在 `d6::World` 上使用。要对直接连接设置有限扭矩断裂阈值，请把 link 放在 A 端。端点顺序会影响驱动目标方向。

```cpp
// session comes from module.acquire(). tree, body and world are registered.
d6::Parameters p;
if (d6::Parameters::defaults(session,p)!=D6_OK ||
    p.setMotion(d6::Axis::X,d6::Motion::Locked)!=D6_OK) return 1;
d6::Joint joint;
if (joint.createArticulation(session,world,20,{tree,1},d6::Endpoint(&body),p)!=D6_OK) return 1;
// Keep joint alive while stepping world. Check world.getArticulationStatus().
```

## 高级策略和可选热启动

参见 [顺序 10 能力表](docs/STEP10.md) 和 [完整应用](examples/advanced.cpp)。应用使用 `d6::World` 和已加载的 `Module`。新会话调用 `module.acquireAdvanced(session)`，通过 `p.desc.preprocessing` 选择 `D6_PRE_LEGACY`、`D6_PRE_SORT`、`D6_PRE_ORTHOGONAL` 或 `D6_PRE_IMPROVED_SLERP`。D6 的创建、修改和后端选择沿用原接口。

- 运行前可选 `world.enablePgsCache()`，须在注册约束和首次步进前调用。开启 Bullet 的 `SOLVER_USE_WARMSTARTING` 后，普通 SI 在全部约束准备完成后才提交经过校验的种子。默认世界延续原求解器。
- `joint.lastPrepared` 保留原始行。`joint.lastPlan` 给出外部活动行、源行身份、变换矩阵及响应分类。`joint.lastRows` 是交给宿主的公共行。`joint.cacheInfo`、`lastImpulseSnapshot`、`lastImpulseCache` 分别提供实际注入统计、逐行观测和允许下次预测的缓存。保存恢复只保留原有诊断历史，首次恢复冷启动。
- 三方交错路径使用宿主内部 SI。此路径下直接引用的 PGS 关节可以观察逐行冲量，无外部热启动。TGS 不开放逐行种子。跨线性、角度的混合投影和数值边界按报告中的规则拒绝。
- 运行 `"$W/double/advanced_example" "$SO" --bench` 比较默认、高级冷启动、高级热启动。计时随场景、收敛要求和负载变化。

## 生命周期和独立状态文件

使用 `d6::World`，在两步之间操作。详见 [顺序 9 接手与验收](docs/STEP09.md) 和 [可单独运行的示例](examples/checkpoint.cpp)。

- `joint.setHistoryCapacity(256)` 开启最近 256 个有效子步的环形记录。默认关闭。用 `joint.history(samples)` 取按时间排序的副本，`joint.info(info)` 读取最新有效反馈。每次修改和切换后端后检查 `feedbackValid`。历史不充当热启动冲量。
- `setBreakForce(force,torque)`、`repair()` 管理断裂。独立使用 `setEnabled(false/true)` 暂停和重启求解。`sleep()` 清空动态端运动及载荷，影响共享刚体。`wake()` 唤醒。`rebind(a,b)` 保留关节对象和 ID，沿用局部帧数值。
- 在应用代码包含 `<d6adapter/checkpoint.hpp>`。用 `d6::Checkpoint::save(path,world,bindings)` 保存。重建同精度宿主和同配置刚体，再调用 `d6::Checkpoint ck;` 和 `ck.restore(path,session,world,bindings)`。用 `ck.find(jointId)` 访问，`ck.clear()` 先释放耦合，再释放 D6。调用方持有刚体、形状和其他宿主约束。
- Gear 与 RackAndPinion 需要两个 `createReferenced` 关节。调用 `setHinges` 或 `setJoints` 时同时提供两个对应的稳定关节 ID。恢复会按 ID 重新建立指针和相位。无 ID、单端或混合外部借用引用会被拒绝写入。
- 独立文件用于外部 D6 图和已绑定刚体，保留宿主原归档格式。恢复不会重放断裂事件或旧求解反馈。对不受支持的状态和精度不匹配会报错。应用需核对每个返回值。

## 原始行逐项对照

`libD6Prep.so` 直接编译同级 `D6/bullet/PhysX D6` 的七个 Prep 单元，调用 `physxbridge::prepareD6Drive`。原始输出通过 `Session::prepare` 获取。注册关节后用 `Joint::lastPrepared` 读取最近成功构行的输入和行批次。`rows[i]` 即原始第 i 行，结合 kind、axis 识别源行。此时第二端符号、冲量限幅和 solveHint 均保持外仓约定。不要按轴重排。

[顺序 4 验收报告](docs/STEP04.md) 给出了独立参考的构建方式、统计口径和结果说明。在服务器上查看某条记录可运行以下命令。

```bash
cd /home/ai/wangky/physics/D6Adapter
I=step13-20261215-094250Z-verified
R="$PWD/results/$I/rows"
python3 -B tools/show_row.py "$R" short_halfturn_equal 0
python3 -B tools/show_row.py "$R" capacity_20_force 19
python3 -B tools/show_row.py "$R" host64_TGS_motion_001_f1 0
cmp "$R/original.tsv" "$R/external.tsv"
```

`cases.tsv` 列出全部名称与行数，序号从 0 开始。导出包中同样的数据位于 `evidence/rows`。查看脚本仅依赖 Python 3 标准库。正式验收构建使用顺序 1 已生成的原项目静态库作独立对照，仅测试目标链接该库。普通源码构建无需这份存档，会独立编译七个外仓单元进行测试。

## 验收

在 4090 中运行 `bash tools/accept.sh`。默认创建独立的 `build/step13-*` 和 `results/step13-*`。通过 `D6_CMAKE_BIN` 覆盖 CMake 工具目录。需要已保存的顺序 1 清单、原库与旧原型日志。该脚本在测试前后运行顺序 1 快速检查，在每个构建目录内运行 CTest，并通过 `tools/audit.py` 检查编译命令、链接映射、符号、负向配置和基线日志。详细证据见 [顺序 13 报告](docs/STEP13.md)、[顺序 12 及性能报告](docs/STEP12.md)、[顺序 11 报告](docs/STEP11.md)、[顺序 10 报告](docs/STEP10.md)、[顺序 9 报告](docs/STEP09.md)、[顺序 8 报告](docs/STEP08.md)、[顺序 7 报告](docs/STEP07.md)、[顺序 6 报告](docs/STEP06.md)、[顺序 5 报告](docs/STEP05.md)、[顺序 4 报告](docs/STEP04.md)、[顺序 3 报告](docs/STEP03.md) 和 [顺序 2 报告](docs/STEP02.md)。

单独验证已安装的适配库可运行 `bash tools/installed.sh step13-20261215-094250Z-verified`。该脚本在该批结果下新建临时目录，保留命令、可执行文件和日志。

许可信息随动态库安装至 `share/D6Adapter/licenses`。代码和库只在本机与 4090 的独立目录中交付。

