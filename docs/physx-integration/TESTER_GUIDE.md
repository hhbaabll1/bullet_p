# `bullet_p` 测试人员完整使用指南：普通刚体、多刚体、接触摩擦与双模式跨引擎评测

> [!IMPORTANT]
> **面向对象与文档定位**：本指南专为项目组**测试工程师**编写，是搭建真实多约束物理场景（例如同一场景包含 **A、B、C、D 多个约束 + 接触摩擦**，支持 **C++ 直接建模**与 **URDF / MJCF 模型转换**）、在**固定总时间 $T$、固定总帧数 $N$（固定步长 $\Delta t = T / N$）**下执行 **7 组跨引擎横向评测**的唯一完整操作手册。生产路径**不依赖任何外部 PhysX SDK 库**（参照基准为 PhysX 5.6.1 CPU TGS，提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`）。

---

## 目录

1. [跨引擎 7 组评测矩阵与核心概念边界](#1-跨引擎-7-组评测矩阵与核心概念边界)
2. [固定总时间/固定总帧数公平评测协议铁律](#2-固定总时间固定总帧数公平评测协议铁律)
3. [URDF / MJCF 参数到 `bullet_p` 的精确转换规约](#3-urdf--mjcf-参数到-bullet_p-的精确转换规约)
4. [模块一：普通刚体约束（全部 8 类）与全 TGS / 混用完整指南](#4-模块一普通刚体约束全部-8-类与全-tgs--混用完整指南)
5. [模块二：多刚体关节树（Articulation + 限位驱动摩擦 + 腱耦合）完整指南](#5-模块二多刚体关节树articulation--限位驱动摩擦--腱耦合完整指南)
6. [模块三：接触、柔顺材料、PATCH 切向/扭转摩擦与源版场景 PCM 完整指南](#6-模块三接触柔顺材料patch-切向扭转摩擦与源版场景-pcm-完整指南)
7. [安全步边界保存与恢复（二进制归档）](#7-安全步边界保存与恢复二进制归档)
8. [4090 服务器编译运行命令与基准示例工程](#8-4090-服务器编译运行命令与基准示例工程)
9. [测试数据入库前的 8 项防伪自检表](#9-测试数据入库前的-8-项防伪自检表)

---

## 1. 跨引擎 7 组评测矩阵与核心概念边界

在统一场景、固定总时间 $T$ 与固定总帧数 $N$ 下，参与评测的 7 个引擎/求解组定义如下：

| 组号 | 评测组名称 | 实际调用的引擎与求解器 | 在 4090 服务器上的实现入口 |
|---|---|---|---|
| **1** | **Bullet 原生 PGS** | 上游 Bullet `btDiscreteDynamicsWorld` / `btMultiBodyDynamicsWorld` + `btSequentialImpulseConstraintSolver`（顺序冲量，属 PGS 类算法）+ 原生 Bullet 约束与接触 | 链接 `bullet_p` 核心库，使用原版 Bullet 类（`bullet_p` 完整保留原版类默认行为） |
| **2** | **PhysX 原生 PGS** | 原版 NVIDIA PhysX 5.6.1 SDK，`PxSceneDesc::solverType = PxSolverType::ePGS` | 独立对照程序链接 `/home/ai/wangky/physics/PhysX` 静态库 |
| **3** | **PhysX 原生 TGS** | 原版 NVIDIA PhysX 5.6.1 SDK，`PxSceneDesc::solverType = PxSolverType::eTGS` | 同上，切换 `solverType = eTGS` 及位置/速度迭代数 |
| **4** | **MuJoCo 原生 PGS** | MuJoCo 引擎，`mjOption::solver = mjSOL_PGS` | 独立 MuJoCo 测试环境 |
| **5** | **MuJoCo 原生 Newton** | MuJoCo 引擎，`mjOption::solver = mjSOL_NEWTON` | 独立 MuJoCo 测试环境 |
| **6** | **`bullet_p` 完整迁移 PhysX TGS** | `bullet_p` 内无外部 SDK 依赖的完整三阶段迁移路径：场景内全部约束 + 内置源版 CPU PCM 接触 + PATCH/扭转摩擦**全部设为 `BT_CONSTRAINT_BACKEND_PHYSX_TGS`** | `btPhysXTgsDynamicsWorld`（普通刚体世界）或 `btPhysXArticulationDynamicsWorld`（多刚体关节树世界） |
| **7** | **`bullet_p` 同世界混用算法** | 同一 `bullet_p` 世界、同一物理步内，按约束实例/接触对自由拆分后端（例如 **A、B 走 `PHYSX_TGS`，C、D 走 `BULLET`**，接触对部分走 TGS、部分走 Bullet），每轮迭代共享对象交替同步速度 | 同上，逐约束调 `setConstraintBackend`、逐接触对调 `setPairBackend` |

> [!WARNING]
> **算法命名与世界选型两条红线**：
> 1. **`bullet_p` 迁入的完整求解器是 PhysX CPU `TGS`（`BT_CONSTRAINT_BACKEND_PHYSX_TGS`），未迁入原版 PhysX `PGS`**：后端枚举仅含 `BT_CONSTRAINT_BACKEND_BULLET (0)` 与 `BT_CONSTRAINT_BACKEND_PHYSX_TGS (1)`。若将迁入的 `btPhysX*Constraint` 设为 `BULLET` 后端，执行的是“PhysX 约束几何行构建 + Bullet SI 求解”，不可误标为“PhysX PGS”。
> 2. **当前版本（顺序 2 基线）的两个运行世界分工**：
>    - 纯刚体场景（含全部 8 类普通关节 + 刚体接触摩擦）→ 使用 **`btPhysXTgsDynamicsWorld`**；
>    - 含约简坐标关节树场景（`btPhysXArticulation` + 树内限位/驱动/摩擦/Mimic/双腱 + 外部 MultiBody 约束 + 刚体/连杆接触摩擦）→ 使用 **`btPhysXArticulationDynamicsWorld`**；
>    - 两个世界拥有**完全相同**的 `world.getContactRouting()` 接触与内置源版 CPU PCM 场景接口。

```mermaid
flowchart TD
    Scene["待测物理场景 (固定总时间 T, 固定总帧数 N)"] --> Kind{"场景是否含多刚体关节树?"}
    Kind -- "纯刚体 + 八类普通约束 + 接触" --> W1["btPhysXTgsDynamicsWorld"]
    Kind -- "含 Articulation 关节树 + 刚体 + 接触" --> W2["btPhysXArticulationDynamicsWorld"]

    W1 --> M1A["组 6 完整 TGS: 全部关节设 PHYSX_TGS + 开启场景 PCM + 默认接触设 PHYSX_TGS"]
    W1 --> M1B["组 7 混用: 关节逐实例选 PHYSX_TGS/BULLET + 接触逐对选 PHYSX_TGS/BULLET"]

    W2 --> M2A["组 6 完整 TGS: 树及内部项/腱走 TGS + 开启场景 PCM + 全部刚体/link 接触设 PHYSX_TGS"]
    W2 --> M2B["组 7 混用: 树走 TGS + getArticulationView 挂外部 Bullet 约束 + 接触逐对选 PHYSX_TGS/BULLET"]
```

---

## 2. 固定总时间/固定总帧数公平评测协议铁律

### 2.1 铁律一：严防 Bullet `stepSimulation` 插值丢步陷阱

Bullet 的 `stepSimulation(timeStep, maxSubSteps, fixedTimeStep)` 默认 `fixedTimeStep = 1/60`。若测试代码只传一个参数 `world.stepSimulation(0.002)`，当 `0.002 < 1/60` 时 **Bullet 根本不会执行任何物理求解**，只会做线性插值！

**固定总时间 $T$、固定总帧数 $N$（单步严格恒定 $\Delta t = T / N$）的唯一标准推进模板**：

```cpp
const btScalar totalTime = btScalar(5.0);              // 固定总时间 T
const int totalFrames = 1000;                          // 固定总帧数 N
const btScalar dt = totalTime / btScalar(totalFrames); // 固定单步步长 dt = 0.005 s

// 第 0 帧：步进前先导出 t = 0 初态，用于核验 7 组初始世界位姿零误差
recordFrameCsv(0, btScalar(0.0));

for (int frame = 1; frame <= totalFrames; ++frame)
{
    // maxSubSteps = 1 且 fixedTimeStep = dt：强制每帧精确推进 1 个物理步 dt，绝不插值或跳步！
    int stepped = world.stepSimulation(dt, 1, dt);
    btAssert(stepped == 1);

    // 必须检查迁入模块状态码，拒绝静默吞错！
    // 若为 btPhysXTgsDynamicsWorld: 检查 world.getTgsStatus().isOk()
    // 若为 btPhysXArticulationDynamicsWorld: 检查 world.getArticulationStatus().isOk()
    // 接触路由通用检查: world.getContactRouting().getStatus().isOk()

    // 采样直接读 body->getCenterOfMassPosition() / getCenterOfMassRotation() 或 tree.getLinkState(i)，
    // 严禁读取 btMotionState 中的渲染插值变换！
    recordFrameCsv(frame, frame * dt);
}
```

### 2.2 铁律二：跨引擎全局求解器设置对齐清单

1. **彻底禁用休眠**：所有动态 `btRigidBody` 必须调用 `body->setActivationState(DISABLE_DEACTIVATION)`（PhysX 设 `setSleepThreshold(0)`，MuJoCo 禁用 `sleep`），避免某引擎中途休眠造成后半段假性静止偏差。
2. **关闭随机行顺序**：`world.getSolverInfo().m_solverMode &= ~SOLVER_RANDMIZE_ORDER;`，保证结果 100% 确定可复现。
3. **显式清零未声明阻尼与隐式摩擦**：
   - 刚体显式设 `body->setDamping(0, 0)`；
   - `btPhysXArticulation` 新建树默认开启了 PhysX 原生的旧式关节摩擦系数 `0.05` 与速度上限 `100`！若做无摩擦或显式每轴摩擦跨引擎对比，请调 `tree.setUseNativeJointDefaults(false)` 或将每个关节的 `m_frictionCoefficient = 0`。
4. **驱动力上限单位统一为“力/力矩”**：`btPhysXRevoluteParameters`、`btPhysXD6Parameters`、`btPhysXArticulationTgsInput` 默认 `m_driveLimitsAreForces = false`（按冲量 N·s 解释上限）；跨引擎按力（N）或力矩（N·m）设上限时**必须显式设 `m_driveLimitsAreForces = true`**（同时注意组 1 原生 Bullet `btHingeConstraint::enableAngularMotor` 的第 3 参数是冲量，需手动传 `maxTorque * dt`）。
5. **迭代次数公平对齐**：
   - **TGS 组**（组 3 PhysX TGS、组 6 `bullet_p` 完整 TGS）：配置位置子步与速度迭代 `(posIters, velIters)`（例如 `8, 2`，其中前 8 轮以 $\Delta t / 8$ 推进位姿并修正几何误差，后 2 轮纯修正速度，不额外增加物理时间）；
   - **PGS 组**（组 1 Bullet PGS、组 2 PhysX PGS、组 4 MuJoCo PGS）：总迭代数对齐为 `posIters + velIters`（例如 `10` 轮）；
   - **组 7 `bullet_p` 混用**：建议设 `world.getSolverInfo().m_numIterations = posIters + velIters`，使每一轮 Bullet 与 TGS 都双向同步一次速度。若两边轮数不同，主循环取较大者，后段只剩轮数多的一方继续更新共享速度。
6. **双精度构建下的源版单精度算术对齐开关**：`bullet_p` 常以 `USE_DOUBLE_PRECISION=ON` 编译；若希望普通刚体关节严格复现单精度 PhysX 5.6.1 SDK 的浮点运算顺序与平方根惯量变换，可在步边界开启 `tgsWorld.setTgsNativeFloatArithmetic(true)`。

---

## 3. URDF / MJCF 参数到 `bullet_p` 的精确转换规约

服务器示例目录已内置可直接复用的 C++ 转换头文件：`/home/ai/wangky/physics/bullet_p/test/TesterBenchmarkTemplate/urdf_mjcf_conversion_helpers.h`。从 URDF 或 MJCF 导入/改写场景时，请严格遵守以下 5 项规约：

### 3.1 四元数分量顺序与 URDF 外旋 RPY

- **MJCF 四元数**：XML 及 `qpos` 中为 `(w, x, y, z)`，转 `bullet_p` / PhysX 必须重排为 `btQuaternion(x, y, z, w)` 并归一化（`quatFromMjcfWxyz`）。比较两引擎姿态差时，统一取符号不变范数 $\min(\|q_1 - q_2\|, \|q_1 + q_2\|)$。
- **URDF `<origin rpy="r p y"/>`**：定义为固定外旋 XYZ，即 $R = R_z(y) R_y(p) R_x(r)$，对应四元数乘法 `qz(y) * qy(p) * qx(r)`（`quatFromUrdfRpy`）。
- **刚体初态设置**：推荐使用 `body->setCenterOfMassPose(pos, quat)`，在更新变换矩阵的同时保留原始输入四元数分量，防止矩阵往返造成 `-q` 半球跳变。

> [!CAUTION]
> **严禁用 `btQuaternion::setEuler(yaw, pitch, roll)` 转换 URDF 的 `rpy`！** Bullet 的 `setEuler` 采用 `YXZ` 顺序，与 URDF 外旋 `XYZ` 不等价，多轴旋转时会导致初始姿态错误。

### 3.2 连杆参考系（Actor 帧）与主惯量质心帧（Principal COM 帧）

URDF `<link>` 与 MJCF `<body>` 的原点通常是关节/几何局部原点（PhysX 称 **Actor 帧**），而 Bullet `btRigidBody` 的世界位姿**必须是主轴对角惯量质心帧（COM 帧）**：

1. **URDF 非对角惯量矩阵主轴化**：
   - 若 URDF `<inertial>` 含非零交叉惯量积 `ixy, ixz, iyz`，不可直接丢弃！调用 `diagonalizeUrdfInertia(ixx, ixy, ixz, iyy, iyz, izz, principalMoments, R_principal)` 求得主惯量对角元 $\mathbf{I}_{\text{diag}} = (I_1, I_2, I_3)$ 及右手正交主轴矩阵 $R_{\text{principal}}$（$\det = +1$）。
   - 合成 **Actor→主惯量质心变换**：$T_{\text{actor}\to\text{com}} = T_{\text{inertial\_origin}} \cdot \text{btTransform}(R_{\text{principal}}, \mathbf{0})$。
2. **MJCF 惯量映射**：MJCF `<inertial pos="..." quat="w x y z" diaginertia="I1 I2 I3"/>` 本身已是主惯量帧，将 `quat` 转为 `(x,y,z,w)` 即得 $T_{\text{actor}\to\text{com}}$ 与 $\mathbf{I}_{\text{diag}}$。
3. **写入 `bullet_p` 对象的两种标准方法**：
   - **普通刚体 `btRigidBody`**：刚体初始世界位姿设为 $T_{\text{world,com}} = T_{\text{world,actor}} \cdot T_{\text{actor}\to\text{com}}$，主惯量填 $\mathbf{I}_{\text{diag}}$；碰撞形状若相对 Actor 有偏移 $T_{\text{actor}\to\text{geom}}$，用 `btCompoundShape` 挂在 $T_{\text{actor}\to\text{com}}^{-1} \cdot T_{\text{actor}\to\text{geom}}$；对连接该刚体的 `btPhysX*Constraint` 调用：
     ```cpp
     joint.setActorToCom(endpointSlot, T_actor_to_com);
     btConstraintLocalFrame fA, fB;
     fA.m_space = BT_CONSTRAINT_ACTOR_FRAME; fA.m_transform = jointPoseInActorA;
     fB.m_space = BT_CONSTRAINT_ACTOR_FRAME; fB.m_transform = jointPoseInActorB;
     joint.setFrames(fA, fB);
     ```
   - **关节树 `btPhysXArticulation`**：直接填入 `linkDesc.m_comLocalPose = T_actor_to_com` 和 `linkDesc.m_inertia = I_diag`；`linkDesc.m_parentPose` 与 `m_childPose` 原生就定义在父/子 Actor 帧下，无需手工扣减质心偏移！
4. **几何解析惯量**：若模型未给惯量而按盒尺寸 $(2h_x, 2h_y, 2h_z)$ 自动生成，请统一按无 margin 解析公式 $I_x = \frac{1}{12}m((2h_y)^2 + (2h_z)^2)$ 计算，避免 Bullet `calculateLocalInertia` 混入碰撞 margin 造成各引擎转动惯量不一致。

### 3.3 任意关节运动轴 `axis` 到 `bullet_p` 局部自由轴的对齐公式

URDF / MJCF 关节运动轴可为任意单位向量 $\hat{\mathbf{a}}$，而不同约束类固定了各自的局部自由轴：

| 约束类 | 固定的局部自由轴 | 局部旋转构造（父到子零位变换记为 $T_{p\to c}$） |
|---|---|---|
| `btPhysXRevoluteConstraint` / `btPhysXPrismaticConstraint` / `btPhysXD6Constraint`(`TWIST` 或 `X`) | **局部 `+X` 轴** | $q_X = \text{rotationAligningLocalXToAxis}(\hat{\mathbf{a}})$<br>父 Actor 帧：$F_A = T_{p\to c} \cdot \text{btTransform}(q_X, \mathbf{0})$<br>子 Actor 帧：$F_B = \text{btTransform}(q_X, \mathbf{0})$ |
| `btPhysXArticulation`（`REVOLUTE` / `REVOLUTE_UNWRAPPED` / `PRISMATIC`） | 推荐统一对齐到 **`+X`（即 `BT_CONSTRAINT_TWIST` 或 `BT_CONSTRAINT_X`）** | `m_parentPose = F_A`，`m_childPose = F_B`；转动开启 `BT_CONSTRAINT_TWIST`，平移开启 `BT_CONSTRAINT_X` |
| 原生 Bullet `btHingeConstraint`（帧构造，供组 1 对照） | **局部 `+Z` 轴** | $q_Z = \text{rotationAligningLocalZToAxis}(\hat{\mathbf{a}})$，代入同一锚点 |
| 原生 Bullet `btSliderConstraint`（供组 1 对照） | **局部 `+X` 轴** | 与 `btPhysXPrismaticConstraint` 相同，使用 $q_X$ |

### 3.4 关节属性与驱动映射速查

- **黏性阻尼 `damping = d`**：关节树设 `axisParam.m_viscousFrictionCoefficient = d`（并将旧式 `jointParams.m_frictionCoefficient = 0`）；普通刚体 Revolute / D6 可用零刚度驱动（`stiffness = 0, damping = d, targetVelocity = 0`）。
- **干摩擦 `friction / frictionloss = f`**：关节树设 `axisParam.m_staticFrictionEffort = f; axisParam.m_dynamicFrictionEffort = f; jointParams.m_frictionCoefficient = 0;`。
- **转子电枢惯量 `armature = a`**：关节树按 `dofIdx = tree.getDofIndex(link, axis)` 填入 `tgsInput.m_armature[dofIdx] = a`。
- **PD 伺服驱动 `kp, kv, forcerange`**：关节树设 `m_driveType = BT_PHYSX_ART_DRIVE_FORCE`（或加速度式 `BT_PHYSX_ART_DRIVE_ACCELERATION`），`m_stiffness = kp, m_damping = kv, m_maxForce = F`，同时 `tgsInput.m_driveLimitsAreForces = true`。

### 3.5 碰撞尺寸、胶囊轴向与三引擎摩擦组合统一法则

1. **Box 全长 vs 半长**：URDF `<box size="Lx Ly Lz"/>` 为**全长**，传给 `btBoxShape(Lx/2, Ly/2, Lz/2)` 与 `PxBoxGeometry` 必须除以 2；MJCF `<geom type="box" size="hx hy hz"/>` 本身已是**半长**。
2. **Capsule 默认轴向**：URDF 与 MJCF 胶囊沿局部 **`Z` 轴**，在 `bullet_p` 中请用 **`btCapsuleShapeZ(radius, height)`**（`btPhysXSceneGeometry` 会自动处理其到 PhysX PCM 的轴旋转）；手写原生 PhysX 对照组（组 2/3）时注意 `PxCapsuleGeometry` 沿局部 **`+X` 轴**，需给 `PxShape` 乘绕 `+Y` 转 $-90^\circ$ 的局部姿态。
3. **有效摩擦系数 $\mu^*$ 跨三引擎 100% 统一法则**：
   - Bullet 原生默认**相乘**（$\mu_A \mu_B$），PhysX 原生与 `bullet_p` 场景 PCM 默认**取平均**（$(\mu_A + \mu_B)/2$），MuJoCo 默认**取最大值**（$\max(\mu_A, \mu_B)$）。
   - **统一配法**：在 PhysX 原生、MuJoCo 及 `bullet_p` 的 `btPhysXContactSceneShapeSettings` 中将两接触物体摩擦均设为 $\mu^*$；同时将 Bullet `btRigidBody::setFriction` 设为 $\sqrt{\mu^*}$（使组 1 原生 Bullet 及组 7 混用中的 Bullet 接触对算出 $\sqrt{\mu^*}\times\sqrt{\mu^*} = \mu^*$，7 组有效接触摩擦严格相等）。

---

## 4. 模块一：普通刚体约束（全部 8 类）与全 TGS / 混用完整指南

### 4.1 普通刚体世界（`btPhysXTgsDynamicsWorld`）全 TGS vs 混用配置框架

`btPhysXTgsDynamicsWorld` 继承自 `btDiscreteDynamicsWorld`（构造仅需 `(&dispatcher, &broadphase, &config)` 三个参数）。世界级核心参数包括：
- `world.setTgsIterations(posIters, velIters)`：设置 TGS 位置子步与速度迭代次数（默认 `4, 1`）；
- `world.setTgsLengthScale(scale)` / `world.setTgsBiasCoefficient(coeff)` / `world.setTgsVelocityLimits(maxLin, maxAng)`（默认角速度上限 `100 rad/s`）；
- `world.setTgsNativeFloatArithmetic(true)`：启用源版单精度算术次序；
- `world.setDefaultConstraintBackend(backend)` 与 `world.setConstraintBackend(&joint, backend)`（**必须先 `addConstraint` 加入世界，再调用 `setConstraintBackend` 并检查 `.isOk()`**；在安全步间可随时动态切换后端）。

````carousel
```cpp
// ============================================================================
// 组 6：普通刚体世界 —— 完整迁移 PhysX TGS 模式
// ============================================================================
btDefaultCollisionConfiguration config;
btCollisionDispatcher dispatcher(&config);
btDbvtBroadphase broadphase;
btPhysXTgsDynamicsWorld world(&dispatcher, &broadphase, &config);

world.setGravity(btVector3(0, btScalar(-9.81), 0));
world.setTgsIterations(8, 2);
world.setTgsNativeFloatArithmetic(true); // 可选：严格对齐源版 float 算术
world.getSolverInfo().m_solverMode &= ~SOLVER_RANDMIZE_ORDER;

// 1. 关节全部路由至 PHYSX_TGS（可设默认后端，也可逐个显式指定）
world.setDefaultConstraintBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS);
world.addConstraint(&jointA, true);
world.addConstraint(&jointB, true);
btAssert(world.setConstraintBackend(&jointA, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
btAssert(world.setConstraintBackend(&jointB, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());

// 2. 接触开启内置源版 CPU PCM，并将所有合格刚体对设为 PHYSX_TGS + PATCH 摩擦
btPhysXContactRouting& contacts = world.getContactRouting();
btAssert(contacts.setSceneContactGeneration(true).isOk());
btAssert(contacts.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, /*patchFriction=*/true).isOk());

// 3. 固定步长推进与纯度强校验
world.stepSimulation(dt, 1, dt);
btAssert(world.getTgsStatus().isOk() && contacts.getStatus().isOk());
btAssert(world.getBulletPreparedJointRowCount() == 0);
btAssert(world.getBulletPreparedContactRowCount() == 0);
btAssert(contacts.getSceneFallbackPairCount() == 0);
```
<!-- slide -->
```cpp
// ============================================================================
// 组 7：普通刚体世界 —— 同世界混用模式（Bullet SI 与 PhysX TGS 逐轮共享速度）
// ============================================================================
btPhysXTgsDynamicsWorld world(&dispatcher, &broadphase, &config);
world.setGravity(btVector3(0, btScalar(-9.81), 0));
world.setTgsIterations(8, 2);
world.getSolverInfo().m_numIterations = 10; // 与 8+2 总轮数对齐
world.getSolverInfo().m_solverMode &= ~SOLVER_RANDMIZE_ORDER;

// 1. 关节逐实例混用：八类迁入关节可任选 PHYSX_TGS 或 BULLET；原生旧 Bullet 关节必须选 BULLET
world.addConstraint(&physxJointA, true);
world.addConstraint(&physxJointB, true);
world.addConstraint(&legacyBulletHingeC, true);

btAssert(world.setConstraintBackend(&physxJointA, BT_CONSTRAINT_BACKEND_PHYSX_TGS).isOk());
btAssert(world.setConstraintBackend(&physxJointB, BT_CONSTRAINT_BACKEND_BULLET).isOk());
btAssert(world.setConstraintBackend(&legacyBulletHingeC, BT_CONSTRAINT_BACKEND_BULLET).isOk());

// 2. 接触逐对象对混用：例如默认走 BULLET，指定 slider-ground 走源版 PCM + PHYSX_TGS + PATCH
btPhysXContactRouting& contacts = world.getContactRouting();
btAssert(contacts.setSceneContactGeneration(true).isOk());
btAssert(contacts.setDefaultBackend(BT_CONSTRAINT_BACKEND_BULLET).isOk());

btPhysXContactPairSettings tgsPair;
tgsPair.m_enablePatchFriction = true;
btAssert(contacts.setPairBackend(sliderBody, groundBody, BT_CONSTRAINT_BACKEND_PHYSX_TGS, tgsPair).isOk());

world.stepSimulation(dt, 1, dt);
btAssert(world.getTgsStatus().isOk() && contacts.getStatus().isOk());
btAssert(world.getTgsPreparedRowCount() > 0 && world.getBulletPreparedJointRowCount() > 0);
```
````

### 4.2 八类普通刚体约束完整构造与参数详解

所有头文件均位于 `BulletDynamics/ConstraintSolver/`。除双刚体构造 `(bodyA, bodyB, ...)` 外，每类均提供单刚体连世界重载 `(bodyA, frameA, worldFrame)`（以及除 Fixed/Distance 外的 `(worldFrame, bodyB, frameB)`）。

#### (1) `btPhysXFixedConstraint`（`btPhysXFixedConstraint.h`）—— 固定连接
锁死 3 个平移轴与 3 个四元数旋转误差轴（共 6 条等式行，线性行使用两端各自锚点力臂，对齐 `ExtFixedJoint`）：
```cpp
btPhysXFixedConstraint fixed(bodyA, bodyB, frameA, frameB);
// 或固定到世界：btPhysXFixedConstraint fixedToWorld(bodyA, frameA, worldFrame);
```

#### (2) `btDistanceConstraint`（`btDistanceConstraint.h`）—— 径向距离与弹簧约束
通过 `m_flags` 按位组合下界（`BT_DISTANCE_MIN_ENABLED`）、上界（`BT_DISTANCE_MAX_ENABLED`）与柔顺弹簧（`BT_DISTANCE_SPRING_ENABLED`）；当 `min == max` 且双界同时启用时为定长连杆：
```cpp
btDistanceConstraint dist(bodyA, bodyB, localPivotA, localPivotB);
btDistanceConstraintParameters dp(/*lengthScale=*/btScalar(1.0)); // 默认 m_tolerance = 0.025 * lengthScale
dp.m_minDistance = btScalar(0.20);
dp.m_maxDistance = btScalar(0.50);
dp.m_stiffness   = btScalar(200.0); // 仅当含 BT_DISTANCE_SPRING_ENABLED 时作为弹簧刚度消费
dp.m_damping     = btScalar(10.0);
dp.m_flags       = BT_DISTANCE_MIN_ENABLED | BT_DISTANCE_MAX_ENABLED | BT_DISTANCE_SPRING_ENABLED;
btAssert(dist.setParameters(dp).isOk());
btScalar currentDist = dist.getDistance();
```

#### (3) `btPhysXRevoluteConstraint`（`btPhysXRevoluteConstraint.h`）—— 转动/铰链约束
**局部 `+X` 轴为自由转动轴**（锁 3 平移 + 2 摆动角）。支持硬限位（刚度/阻尼均为 0，可选回弹 `m_restitution` 与 `m_bounceThreshold`）、软弹簧限位（`m_stiffness > 0` 或 `m_damping > 0`）、等界锁死、速度驱动、`m_freeSpin`（超速自由滑行不制动）以及 `m_extendedLimits`（扩展角度限位至 `(-2π, 2π)`）：
```cpp
btPhysXRevoluteConstraint rev(bodyA, bodyB, frameA, frameB);
btPhysXRevoluteParameters rp;
rp.m_limitEnabled        = true;
rp.m_lower               = btScalar(-0.75 * SIMD_PI);
rp.m_upper               = btScalar( 0.75 * SIMD_PI);
rp.m_restitution         = btScalar(0.0);  // 硬限位回弹系数 [0, 1]
rp.m_bounceThreshold     = btScalar(0.5);  // 回弹触发角速度阈值 (rad/s)
rp.m_stiffness           = btScalar(0.0);  // >0 时切换为软弹簧限位（软限位与 restitution 互斥）
rp.m_damping             = btScalar(0.0);
rp.m_extendedLimits      = false;          // true 允许上下界超出 [-π, π] 到 (-2π, 2π)

rp.m_driveEnabled        = true;
rp.m_driveVelocity       = btScalar(3.0);  // 目标角速度 (rad/s)
rp.m_driveForceLimit     = btScalar(40.0); // 驱动上限
rp.m_driveLimitsAreForces = true;          // 必设 true 以按力矩 (N·m) 解释上限！
rp.m_driveGearRatio      = btScalar(1.0);
rp.m_freeSpin            = false;
btAssert(rev.setParameters(rp).isOk());
// 运行时状态读取：rev.getAngle(), rev.getVelocity()
```

#### (4) `btPhysXPrismaticConstraint`（`btPhysXPrismaticConstraint.h`）—— 移动/滑块约束
**局部 `+X` 轴为自由平移轴**（锁 Y/Z 平移与 3 转动）。支持硬限位回弹、软弹簧阻尼限位；当 `m_limitEnabled = true` 且 `m_lower == m_upper` 时按源版锁死零相对位移：
```cpp
btPhysXPrismaticConstraint prism(bodyA, bodyB, frameA, frameB);
btPhysXPrismaticParameters pp;
pp.m_limitEnabled    = true;
pp.m_lower           = btScalar(-0.4);
pp.m_upper           = btScalar( 0.6);
pp.m_restitution     = btScalar(0.0);
pp.m_bounceThreshold = btScalar(2.0); // 线性硬限位默认速度门限 2 * lengthScale
pp.m_stiffness       = btScalar(0.0); // >0 则为软限位弹簧
pp.m_damping         = btScalar(0.0);
btAssert(prism.setParameters(pp).isOk());
// 运行时状态读取：prism.getPosition(), prism.getVelocity()
```

#### (5) `btPhysXSphericalConstraint`（`btPhysXSphericalConstraint.h`）—— 球铰与椭圆摆锥限位
锁 3 平移，放开 3 转动；开启 `m_limitEnabled` 后从相对旋转分离出 X 轴 twist，对 Y/Z 摆角施加源版椭圆锥硬限位或软锥弹簧限位：
```cpp
btPhysXSphericalConstraint ball(bodyA, bodyB, frameA, frameB);
btPhysXSphericalParameters sp;
sp.m_limitEnabled    = true;
sp.m_yAngle          = btScalar(0.45); // Y 摆锥半角 ∈ (0, π) rad
sp.m_zAngle          = btScalar(0.60); // Z 摆锥半角 ∈ (0, π) rad
sp.m_restitution     = btScalar(0.0);
sp.m_bounceThreshold = btScalar(0.5);
sp.m_stiffness       = btScalar(0.0);  // >0 时切换为软锥弹簧限位
sp.m_damping         = btScalar(0.0);
btAssert(ball.setParameters(sp).isOk());
// 运行时摆角读取：ball.getSwingYAngle(), ball.getSwingZAngle()
```

#### (6) `btPhysXD6Constraint`（`btPhysXD6Constraint.h`）—— 通用六自由度约束（含五种衍生构型）
6 轴顺序为 `BT_CONSTRAINT_X, Y, Z, TWIST, SWING1, SWING2`，每轴可设 `BT_CONSTRAINT_LOCKED`、`BT_CONSTRAINT_LIMITED` 或 `BT_CONSTRAINT_FREE`：
- **限位开关**：
  - 分轴非对称线性界：`p.m_useLinear = true` + `p.m_linear[0..2]`（对应 X/Y/Z 的 `m_lower, m_upper, m_stiffness, m_damping, m_restitution`）；
  - 径向球壳距离界：`p.m_useDistance = true` + `p.m_distance.m_upper = radius`；
  - Twist 角限位：`m_motion[BT_CONSTRAINT_TWIST] = BT_CONSTRAINT_LIMITED` + `p.m_twist`（`m_lower, m_upper`）；
  - Swing 椭圆锥限位（两 Swing 轴均 `LIMITED`，或一轴 `LIMITED` 另一轴 `FREE` 双锥）：`p.m_useCone = true` + `p.m_cone.m_lower = yHalfAngle, p.m_cone.m_upper = zHalfAngle`；
  - Swing 非对称棱锥限位：`p.m_usePyramid = true` + `p.m_pyramid.m_lower/upper`（Y 界）+ `p.m_pyramidZLower/Upper`（Z 界）。
- **三种角驱动配置（切换 `setAngularDriveConfig` 会重置角驱动槽）**：
  - `BT_D6_LEGACY`（默认）：可用通道 `BT_D6_DRIVE_X, Y, Z, TWIST, SWING`；
  - `BT_D6_SWING_TWIST`：可用通道 `BT_D6_DRIVE_X, Y, Z, TWIST, SWING1, SWING2`；
  - `BT_D6_SLERP`：可用通道 `BT_D6_DRIVE_X, Y, Z, SLERP`（建议同时设 `p.m_improvedSlerp = true`）。
- **常用衍生构型配置法**：
  - *圆柱约束*：放开 `X` 与 `TWIST` 为 `FREE/LIMITED`，其余 4 轴 `LOCKED`；
  - *万向节（Universal）*：锁 3 平移 + 锁 1 转动，放开另外 2 个正交转动轴；
  - *Hinge2 悬架转向关节*：放开 `X`（悬架移动轴，配 `BT_D6_DRIVE_X` 弹簧阻尼）+ `TWIST`（车轮滚动 `FREE`）+ `SWING1`（转向 `LIMITED`），其余 3 轴 `LOCKED`。

```cpp
btPhysXD6Constraint d6(bodyA, bodyB, frameA, frameB);
btPhysXD6Parameters p;
p.m_motion[BT_CONSTRAINT_X]      = BT_CONSTRAINT_LIMITED;
p.m_motion[BT_CONSTRAINT_TWIST]  = BT_CONSTRAINT_FREE;
p.m_motion[BT_CONSTRAINT_SWING1] = BT_CONSTRAINT_LIMITED;
p.m_motion[BT_CONSTRAINT_SWING2] = BT_CONSTRAINT_LIMITED;
p.m_useLinear = true;
p.m_linear[0].m_lower = btScalar(-0.15);
p.m_linear[0].m_upper = btScalar( 0.15);
p.m_useCone = true;
p.m_cone.m_lower = btScalar(0.5);
p.m_cone.m_upper = btScalar(0.5);

p.m_driveLimitsAreForces = true;
p.m_improvedSlerp = true;
btAssert(p.setAngularDriveConfig(BT_D6_SLERP).isOk());

btPhysXD6Drive linDrive, slerpDrive;
linDrive.m_stiffness = 300; linDrive.m_damping = 20; linDrive.m_forceLimit = 100;
slerpDrive.m_stiffness = 80; slerpDrive.m_damping = 8; slerpDrive.m_forceLimit = 40;
slerpDrive.m_acceleration = false; // true 则为加速度式弹簧驱动
btAssert(p.setDrive(BT_D6_DRIVE_X, linDrive).isOk());
btAssert(p.setDrive(BT_D6_DRIVE_SLERP, slerpDrive).isOk());

p.m_drivePose = btTransform(targetQuat, btVector3(0.05, 0, 0));
p.m_driveLinearVelocity  = btVector3(0, 0, 0);
p.m_driveAngularVelocity = btVector3(0, 0, 0);
btAssert(d6.setParameters(p).isOk());
```

#### (7) `btPhysXGearConstraint` 与 (8) `btPhysXRackAndPinionConstraint`（`btPhysXCouplingConstraint.h`）
两类传动耦合约束通过借用指针实时读取被引用关节的连续跨周角相位/直线位移（**销毁时必须先从世界移除 Gear/Rack，再移除被引用关节**）：
- **Gear（齿轮）**：引用两个 `btPhysXRevoluteConstraint` 或 `btPhysXD6Constraint`（读取 twist 角），满足带符号跨周位置相位耦合：
  ```cpp
  btPhysXGearConstraint gear(shaftA, shaftB, gearFrameA, gearFrameB);
  btAssert(gear.setHinges(&hingeA, &hingeB).isOk());
  btAssert(gear.setGearRatio(btScalar(-2.0)).isOk()); // 支持正、负、零传动比
  ```
- **RackAndPinion（齿轮齿条）**：引用一个铰链（`Revolute` 或 `D6`）与一个滑块（`Prismatic` 或 `D6` 相对 X 位移）：
  ```cpp
  btPhysXRackAndPinionConstraint rack(pinionBody, rackBody, pinionFrame, rackFrame);
  btAssert(rack.setJoints(&hinge, &slider).isOk());
  // 方式一：直接设传动比 rack.setRatio(ratio);
  // 方式二：按齿数与齿条长度自动换算 ratio = 2π * rackTeeth / (rackLength * pinionTeeth)
  btAssert(rack.setData(/*rackTeeth=*/40, /*pinionTeeth=*/12, /*rackLength=*/btScalar(1.0)).isOk());
  ```

### 4.3 公共属性（断裂/质量缩放）与双后端反力读取

```cpp
// 1. 设置断裂阈值、力反馈开关与两端局部逆质量/逆惯量乘数
btConstraintCommonParameters common = joint.getCommonParameters();
common.m_outputForce            = true;
common.m_breakForce             = btScalar(800.0);
common.m_breakTorque            = btScalar(300.0);
common.m_inverseMassScale[0]    = btScalar(1.0);
common.m_inverseInertiaScale[0] = btScalar(1.0);
btAssert(joint.setCommonParameters(common).isOk());

// 2. 步后检查断裂与读取反力（严格区分该关节当前所选后端！）
if (joint.isBroken()) { /* 关节已断裂失效；如需恢复可调 joint.repair(); */ }

if (world.getConstraintBackend(&joint) == BT_CONSTRAINT_BACKEND_PHYSX_TGS)
{
    const btPhysXTgsFeedback& fb = joint.getPhysXTgsFeedback();
    // 原生关节锚点处反力/反力矩（与 PhysX SDK PxConstraint::getForce 完全同口径；注意 drive 行不计入原生断裂反力）：
    btVector3 nativeJointForce  = fb.m_linearImpulse / dt;
    btVector3 nativeJointTorque = fb.m_angularImpulse / dt;
    // 折算到两端刚体 COM 处的兼容反力/反力矩：fb.m_forceA, fb.m_torqueA, fb.m_forceB, fb.m_torqueB
}
else
{
    // BULLET 后端读取各类 get*Feedback()（例如 rev.getRevoluteFeedback()，位于两端刚体 COM 处）
}
```

---

## 5. 模块二：多刚体关节树（Articulation + 限位驱动摩擦 + 腱耦合）完整指南

头文件位于 `BulletDynamics/Featherstone/`：`btPhysXArticulation.h`、`btPhysXArticulationCouplings.h`、`btPhysXArticulationTgs.h`、`btPhysXArticulationDynamicsWorld.h`。

> [!IMPORTANT]
> **索引偏移铁律（必背）**：
> - 在 `btPhysXArticulation` 自身函数（`initialize`、`setJointParameters`、`getLinkState`、`getDofIndex`）以及 `world.setLinkCollisionShape(tree, link, ...)`、`world.getLinkCollider(tree, link)` 中：**基座（Root）索引为 `0`，子连杆依次为 `1 .. N-1`**。
> - 在 `world.getArticulationView(tree)` 返回的 `btMultiBody*`（用于挂载外部 Bullet `btMultiBodyConstraint`）及 `btConstraintObjectRef` 中：**基座索引为 `-1`，树连杆 `i` 必须传 `i - 1`**！

### 5.1 五类入树关节拓扑、状态读写与内部限位/驱动/包络/摩擦构建

- **五种入树关节类型（`m_jointType`）**：
  1. `BT_CONSTRAINT_ART_FIXED`：6 轴全锁；
  2. `BT_CONSTRAINT_ART_PRISMATIC`：`BT_CONSTRAINT_X / Y / Z` 中至多 1 个平移轴设为 `FREE` 或 `LIMITED`；
  3. `BT_CONSTRAINT_ART_REVOLUTE`：`BT_CONSTRAINT_TWIST / SWING1 / SWING2` 中至多 1 个角轴活动（回写角按 `±2π` 回绕）；
  4. `BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED`：至多 1 个角轴活动（`(-∞, +∞)` 连续累加角，适合车轮/多圈电机）；
  5. `BT_CONSTRAINT_ART_SPHERICAL`：`TWIST / SWING1 / SWING2` 中任意 **1～3 个活动角轴**（关节坐标为关节帧旋转向量）。

```cpp
#include "BulletDynamics/Featherstone/btPhysXArticulation.h"

btAlignedObjectArray<btPhysXArticulationLinkDesc> links;
links.resize(3);

// Link 0: 根基座 (m_parentIndex = -1)
links[0].m_mass = btScalar(5.0);
links[0].m_inertia = btVector3(0.08, 0.08, 0.08);

// Link 1: 单轴连续转动关节 (TWIST 活动)
links[1].m_parentIndex = 0;
links[1].m_jointType = BT_CONSTRAINT_ART_REVOLUTE_UNWRAPPED;
links[1].m_motion[BT_CONSTRAINT_TWIST] = BT_CONSTRAINT_LIMITED;
links[1].m_parentPose   = btTransform(btQuaternion::getIdentity(), btVector3(0, 0.25, 0));
links[1].m_childPose    = btTransform(btQuaternion::getIdentity(), btVector3(0, -0.20, 0));
links[1].m_comLocalPose = btTransform::getIdentity(); // Actor -> 主惯量 COM 变换
links[1].m_mass = btScalar(1.5);
links[1].m_inertia = btVector3(0.01, 0.02, 0.02);

// Link 2: 三自由度球形关节 (TWIST, SWING1, SWING2 均活动)
links[2].m_parentIndex = 1;
links[2].m_jointType = BT_CONSTRAINT_ART_SPHERICAL;
links[2].m_motion[BT_CONSTRAINT_TWIST]  = BT_CONSTRAINT_LIMITED;
links[2].m_motion[BT_CONSTRAINT_SWING1] = BT_CONSTRAINT_FREE;
links[2].m_motion[BT_CONSTRAINT_SWING2] = BT_CONSTRAINT_LIMITED;
links[2].m_parentPose = btTransform(btQuaternion::getIdentity(), btVector3(0, 0.20, 0));
links[2].m_childPose  = btTransform(btQuaternion::getIdentity(), btVector3(0, -0.15, 0));
links[2].m_mass = btScalar(1.0);
links[2].m_inertia = btVector3(0.008, 0.01, 0.01);

btPhysXArticulation tree;
btAssert(tree.initialize(/*treeId=*/1001, /*fixedBase=*/true, links).isOk());

// 读写广义坐标 q / qd（按 tree.getDofIndex(linkIndex, axis) 唯一定位！）
btPhysXArticulationState state = tree.getState();
int dof1 = tree.getDofIndex(1, BT_CONSTRAINT_TWIST);
state.m_jointPosition[dof1] = btScalar(0.1);
state.m_jointVelocity[dof1] = btScalar(0.0);
btAssert(tree.setState(state).isOk()); // 返回前已自动同步所有 link 世界位姿与 COM 速度

// 配置 Link 1 的限位、隐式驱动、执行器性能包络、每轴静/动/黏性摩擦与限速
btPhysXArticulationJointParameters jp1;
jp1.m_frictionCoefficient = btScalar(0.0); // 显式测每轴摩擦时将旧式传递载荷摩擦(默认 0.05)清零
btPhysXArticulationJointAxisParameters& ax = jp1.m_axes[BT_CONSTRAINT_TWIST];
ax.m_lower          = btScalar(-1.5);
ax.m_upper          = btScalar( 1.5);
ax.m_driveType      = BT_PHYSX_ART_DRIVE_FORCE; // 或 BT_PHYSX_ART_DRIVE_ACCELERATION
ax.m_stiffness      = btScalar(150.0);
ax.m_damping        = btScalar(15.0);
ax.m_targetPosition = btScalar(0.6);
ax.m_targetVelocity = btScalar(0.0);
ax.m_maxForce       = btScalar(50.0); // 配合 input.m_driveLimitsAreForces = true 按 N·m 解释

// 【可选】执行器性能包络（m_maxEffort > 0 时启用，替代普通 m_maxForce 限幅）
ax.m_envelope.m_maxEffort                   = btScalar(0.0); // >0 启用包络
ax.m_envelope.m_maxActuatorVelocity         = btScalar(12.0);
ax.m_envelope.m_speedEffortGradient         = btScalar(2.0);
ax.m_envelope.m_velocityDependentResistance = btScalar(0.5);

// 每轴静摩擦、动摩擦（须满足 static >= dynamic）与黏性摩擦、轴速度上限
ax.m_staticFrictionEffort       = btScalar(0.5);
ax.m_dynamicFrictionEffort      = btScalar(0.3);
ax.m_viscousFrictionCoefficient = btScalar(0.04);
ax.m_maxVelocity                = btScalar(25.0);
btAssert(tree.setJointParameters(1, jp1).isOk());
```

### 5.2 树内三类耦合与腱（Mimic / Fixed Tendon / Spatial Tendon）完整配置

通过 `tree.setCouplings(couplings)` 一次性校验并安装同一棵树内的三类耦合（每轮子步内部按 **Spatial Tendon → Fixed Tendon → Mimic → 关节摩擦/驱动/限位/限速** 顺序求解）：

```cpp
btPhysXArticulationCouplings couplings;

// 1. Mimic 耦合：约束关系为 qA + ratio * qB + offset = 0（可跨分支、可线轴混角轴）
btPhysXArticulationMimicJoint mimic;
mimic.m_a = btPhysXArticulationAxisRef(/*link=*/1, BT_CONSTRAINT_TWIST);
mimic.m_b = btPhysXArticulationAxisRef(/*link=*/2, BT_CONSTRAINT_TWIST);
mimic.m_ratio  = btScalar(-0.5); // 须非零
mimic.m_offset = btScalar(0.0);
// 硬耦合保留 frequency=0, dampingRatio=0；两个参数均 >0 时自动启用柔顺频率/阻尼比模式：
mimic.m_naturalFrequency = btScalar(20.0);
mimic.m_dampingRatio     = btScalar(0.7);
couplings.m_mimicJoints.push_back(mimic);

// 2. Fixed Tendon（固定腱）：节点 0 定位公共反力根 link，后续节点须沿树直接父子链连接（允许分叉）
btPhysXArticulationFixedTendon ft;
ft.m_spring.m_stiffness      = btScalar(40.0);
ft.m_spring.m_damping        = btScalar(4.0);
ft.m_spring.m_offset         = btScalar(0.0);
ft.m_spring.m_limitStiffness = btScalar(100.0); // >0 时须提供有效 m_lower <= m_upper
ft.m_length.m_restLength     = btScalar(0.0);
ft.m_length.m_lower          = btScalar(-0.6);
ft.m_length.m_upper          = btScalar( 0.6);

btPhysXArticulationTendonJoint n0, n1, n2;
n0.m_parent = -1; n0.m_joint = btPhysXArticulationAxisRef(0, BT_CONSTRAINT_X); // 根反力节点
n1.m_parent = 0;  n1.m_joint = btPhysXArticulationAxisRef(1, BT_CONSTRAINT_TWIST);
n1.m_coefficient = btScalar(1.0); n1.m_recipCoefficient = btScalar(1.0); // 测量系数与施力系数相互独立！
n2.m_parent = 1;  n2.m_joint = btPhysXArticulationAxisRef(2, BT_CONSTRAINT_TWIST);
n2.m_coefficient = btScalar(0.8); n2.m_recipCoefficient = btScalar(0.8);
ft.m_joints.push_back(n0); ft.m_joints.push_back(n1); ft.m_joints.push_back(n2);
couplings.m_fixedTendons.push_back(ft);

// 3. Spatial Tendon（空间腱）：三维附着点路径（可跨任意树分支，每个叶节点定义一条子腱及各自静止长和上下界）
btPhysXArticulationSpatialTendon st;
st.m_spring.m_stiffness      = btScalar(50.0);
st.m_spring.m_damping        = btScalar(5.0);
st.m_spring.m_limitStiffness = btScalar(120.0);

btPhysXArticulationAttachment a0, a1, a2;
a0.m_parent = -1; a0.m_link = 0; a0.m_offset = btVector3(0.05, 0.10, 0); a0.m_offsetFrame = BT_CONSTRAINT_ACTOR_FRAME;
a1.m_parent = 0;  a1.m_link = 1; a1.m_offset = btVector3(0.05, 0.00, 0); // 中间导向点贡献路径几何长度
a2.m_parent = 1;  a2.m_link = 2; a2.m_offset = btVector3(0.05, 0.00, 0); // 叶节点承受端点拉力并配置长度界
a2.m_length.m_restLength = btScalar(0.35);
a2.m_length.m_lower      = btScalar(0.20);
a2.m_length.m_upper      = btScalar(0.50);
st.m_attachments.push_back(a0); st.m_attachments.push_back(a1); st.m_attachments.push_back(a2);
couplings.m_spatialTendons.push_back(st);

btAssert(tree.setCouplings(couplings).isOk());
```

### 5.3 Articulation 完整迁移 TGS 模式 vs 同世界混用模式代码模板

````carousel
```cpp
// ============================================================================
// 组 6：多刚体世界 —— 完整迁移 PhysX TGS 模式（树 + 腱 + 源版场景 PCM 接触 + PATCH 全走 TGS）
// ============================================================================
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"

btDefaultCollisionConfiguration config;
btCollisionDispatcher dispatcher(&config);
btDbvtBroadphase broadphase;
btPhysXArticulationConstraintSolver solver;
btPhysXArticulationDynamicsWorld world(&dispatcher, &broadphase, solver, &config);
world.setGravity(btVector3(0, btScalar(-9.81), 0));

btPhysXArticulationTgsInput input;
input.m_positionIterations = 8;
input.m_velocityIterations = 2;
input.m_driveLimitsAreForces = true;
input.m_externalForcesEveryPositionIteration = false; // true 则按子步施加外力
input.m_armature.resize(tree.getDofCount(), btScalar(0.01)); // 可选每 DOF 电枢惯量
// input.m_linkForces / m_jointForces 可传入持续质心外力旋量或广义关节力矩

btAssert(world.addArticulation(tree, input).isOk());
btAssert(world.setLinkCollisionShape(tree, /*treeLink=*/1, &link1Shape).isOk());
btAssert(world.setLinkCollisionShape(tree, /*treeLink=*/2, &link2Shape).isOk());
btAssert(world.setArticulationSelfCollision(tree, true).isOk()); // 可选：开启非相邻同树 link 自碰撞
world.addRigidBody(&floorBody);
world.addRigidBody(&boxBody);

// 接触全走内置源版 CPU PCM + 扩展 TGS 法向/PATCH（覆盖刚体-刚体、刚体-link、同树/跨树 link-link）
btAssert(world.setContactTgsIterations(8, 2).isOk());
btPhysXContactRouting& contacts = world.getContactRouting();
btAssert(contacts.setSceneContactGeneration(true).isOk());
btAssert(contacts.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, /*patchFriction=*/true).isOk());

world.stepSimulation(dt, 1, dt);
btAssert(world.getArticulationStatus().isOk() && contacts.getStatus().isOk());
btAssert(contacts.getSceneFallbackPairCount() == 0);

// 【附：若场景无任何碰撞世界，也可直接调用无世界独立算子推进单棵树】
// btPhysXArticulationTgs standaloneSolver;
// btAssert(standaloneSolver.step(tree, dt, input).isOk());
```
<!-- slide -->
```cpp
// ============================================================================
// 组 7：多刚体世界 —— 同世界混用模式（树内走 TGS + 外部关节走 Bullet SI + 接触逐对混用）
// ============================================================================
#include "BulletDynamics/Featherstone/btPhysXArticulationDynamicsWorld.h"
#include "BulletDynamics/Featherstone/btMultiBodyDistanceConstraint.h"
#include "BulletDynamics/Featherstone/btPhysXMultiBodyFixedConstraint.h"
#include "BulletDynamics/Featherstone/btPhysXMultiBodyRevoluteConstraint.h"

world.getSolverInfo().m_numIterations = 10; // Bullet SI 轮数与树 8+2 对齐

// 1. 取出迁入树的 Bullet MultiBody 端点视图（注意索引：根 = -1，树 link 2 = 2 - 1 = 1！）
btMultiBody* view = world.getArticulationView(tree);

// 2. 挂载外部 MultiBody 约束（例如将树末端 link 2 与外部刚体 payloadBody 用弹簧距离绳或铰链相连）
//    同一子步每轮迭代中，Bullet SI 冲量自动通过整树 TGS 因子与树内腱/驱动双向交换广义速度！
btDistanceConstraintEndpoint endLink(view, /*bulletLink=*/2 - 1);
btDistanceConstraintEndpoint endPayload(&payloadBody);
btMultiBodyDistanceConstraint tether(endLink, endPayload, btVector3(0, 0, 0), btVector3(0, 0.1, 0));
btDistanceConstraintParameters tp;
tp.m_minDistance = btScalar(0.1);
tp.m_maxDistance = btScalar(0.4);
tp.m_flags = BT_DISTANCE_MIN_ENABLED | BT_DISTANCE_MAX_ENABLED;
btAssert(tether.setParameters(tp).isOk());
world.addMultiBodyConstraint(&tether);
// 也可同样使用 btPhysXMultiBodyFixedConstraint / btPhysXMultiBodyRevoluteConstraint 连接同树闭环或跨树连杆！

// 3. 接触逐对混用：例如末端 link 2 与 payloadBody 走 PhysX TGS + PATCH，payloadBody 与地面保持 Bullet
btPhysXContactRouting& contacts = world.getContactRouting();
btAssert(contacts.setSceneContactGeneration(true).isOk());
btAssert(contacts.setDefaultBackend(BT_CONSTRAINT_BACKEND_BULLET).isOk());

btMultiBodyLinkCollider* link2Col = world.getLinkCollider(tree, /*treeLink=*/2);
btPhysXContactPairSettings linkBoxPair;
linkBoxPair.m_enablePatchFriction = true;
btAssert(contacts.setPairBackend(*link2Col, payloadBody, BT_CONSTRAINT_BACKEND_PHYSX_TGS, linkBoxPair).isOk());

world.stepSimulation(dt, 1, dt);
btAssert(world.getArticulationStatus().isOk() && contacts.getStatus().isOk());

// 移除顺序：先 removeMultiBodyConstraint(&tether)，再 removeArticulation(tree)
```
````

---

## 6. 模块三：接触、柔顺材料、PATCH 切向/扭转摩擦与源版场景 PCM 完整指南

两个运行世界均通过 `btPhysXContactRouting& contacts = world.getContactRouting();` 管理接触。头文件见 `BulletDynamics/Dynamics/btPhysXContactRouting.h`、`btPhysXContactScene.h` 与 `ConstraintSolver/btPhysXContactInput.h`。

### 6.1 两种接触几何（狭相）来源与支持形状范围

| 模式 | 开启方式 | 支持几何与特性 |
|---|---|---|
| **Bullet 流形适配模式** | 默认（`setSceneContactGeneration(false)`） | 由 Bullet 碰撞检测生成最多 4 点流形，选为 `PHYSX_TGS` 的流形交由迁入 TGS 求解法向/PATCH/扭转 |
| **原生 PhysX CPU PCM 场景模式**（跨引擎评测强烈推荐） | 编译开启 `BUILD_PHYSX_SCENE_GEOMETRY=ON`，运行时调 `contacts.setSceneContactGeneration(true, sceneParams)` | 选为 `PHYSX_TGS` 的合格对跳过 Bullet 狭相，直接运行内置源版 CPU 几何与持久接触流形（PCM，最多 256 点 / 32 摩擦 patch）：<br>• **支持形状**：球、盒、胶囊、无限平面、凸包（`btConvexHullShape`）、三角网格（`btBvhTriangleMeshShape` 含缩放）、复合形状（`btCompoundShape` 按叶子独立身份）、高度场（保留原三角拓扑走网格 PCM）<br>• **支持原生特性**：未相交时的**正间隙接触（`contactOffset` / `restOffset`）**、**线+角投机 CCD（`m_speculativeCcd`）**、**Trigger 触发器 overlap**、**网格逐面材料回调**、**逐点接触修改回调**与**接触事件流** |

> [!NOTE]
> **回退监控**：在场景 PCM 模式下，若某对对象开启了 Bullet 显式 Sweep CCD（`setCcdMotionThreshold`）、使用了不支持的特殊形状或原生 Bullet `btMultiBody`（非迁入 `btPhysXArticulation`），路由器会自动将该对保留给 Bullet 处理，并将 `contacts.getSceneFallbackPairCount()` 加 1。在**组 6（完整迁移 TGS）**测试中，务必断言 `getSceneFallbackPairCount() == 0`。

### 6.2 硬法向、两种柔顺法向、材料组合、PATCH 与扭转摩擦完整配置

PhysX 5.6.1 接触材料规则：
- **`m_restitution >= 0`**：**硬法向接触**（`m_restitution ∈ [0, 1]` 为弹性恢复系数，闭合速度超过 `m_bounceThresholdVelocity` 时触发回弹）；
- **`m_restitution < 0`**：**柔顺法向接触**（负号后的绝对值 `-m_restitution` 即法向弹簧刚度 $k > 0$，`m_damping` 为阻尼 $c \ge 0$）：
  - 不加标志（`m_flags = 0`）→ **力式柔顺法向（Force-spring）**；
  - 加上 `m_flags |= BT_PHYSX_CONTACT_ACCELERATION_SPRING` → **加速度式柔顺法向（Acceleration-spring，惯量无关响应）**；
- **材料组合优先级（`BT_PHYSX_CONTACT_AVERAGE < MIN < MULTIPLY < MAX`）**：两形状接触时取二者 `CombineMode` 枚举值较大者作为组合规则（可通过 `btCombinePhysXContactMaterials(matA, matB, outMat)` 预检验组合结果）；
- **PATCH 切向摩擦**：设置 `m_enablePatchFriction = true`（或 `setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS, true)`），自动按法线与材料分组、跨步维护持久双锚点并施加静/动库仑摩擦圆限幅（若设 `BT_PHYSX_CONTACT_DISABLE_STRONG_FRICTION` 则关闭跨步锚点偏置；若设 `BT_PHYSX_CONTACT_DISABLE_FRICTION` 则完全跳过摩擦行）；
- **单锚点绕法向扭转摩擦（Torsional Friction）**：在启用 PATCH 的基础上，当对象的 `m_torsionalPatchRadius > 0`（或 `m_minTorsionalPatchRadius > 0`）且某 patch 为单锚点时，自动按接触深度计算有效扭转半径并生成绕法线静/动角摩擦行。

```cpp
btPhysXContactSceneParameters sceneParams(/*lengthScale=*/btScalar(1.0), /*speedScale=*/btScalar(10.0));
// 默认 solver 参数: bounceThreshold = 2.0, frictionOffsetThreshold = 0.04, frictionCorrelationDistance = 0.025
btAssert(contacts.setSceneContactGeneration(true, sceneParams).isOk());

// 1. 配置单个对象（btRigidBody 或 world.getLinkCollider(tree, link)）的形状端点与材料
btPhysXContactSceneShapeSettings shapeCfg;
shapeCfg.m_endpoint.m_contactOffset            = btScalar(0.02);  // 狭相生成接触点的正距离阈值
shapeCfg.m_endpoint.m_restOffset               = btScalar(0.0);   // 求解静止分离偏移
shapeCfg.m_endpoint.m_torsionalPatchRadius     = btScalar(0.04);  // >0 启用单锚点绕法线扭转摩擦
shapeCfg.m_endpoint.m_minTorsionalPatchRadius  = btScalar(0.005); // 扭转半径下界
shapeCfg.m_endpoint.m_maxContactImpulse        = FLT_MAX;         // 接触冲量上限
shapeCfg.m_endpoint.m_maxDepenetrationVelocity = btScalar(10.0);  // 最大去穿透分离速度上限
shapeCfg.m_endpoint.m_inverseMassScale         = btScalar(1.0);
shapeCfg.m_endpoint.m_inverseInertiaScale      = btScalar(1.0);
shapeCfg.m_speculativeCcd                      = true;            // 启用源版线速度+角速度投机 CCD 扩张
shapeCfg.m_trigger                             = false;           // true 则作为纯检测 Trigger

// 示例：配置加速度式柔顺接触材料（若测硬接触，把 m_restitution 改为 0.0~1.0 并去掉 ACCELERATION_SPRING 即可）
shapeCfg.m_material.m_values.m_staticFriction  = btScalar(0.6);
shapeCfg.m_material.m_values.m_dynamicFriction = btScalar(0.45);
shapeCfg.m_material.m_values.m_restitution     = btScalar(-10000.0); // 负值代表刚度 k = 10000
shapeCfg.m_material.m_values.m_damping         = btScalar(150.0);
shapeCfg.m_material.m_values.m_flags           = BT_PHYSX_CONTACT_ACCELERATION_SPRING;
shapeCfg.m_material.m_frictionCombine          = BT_PHYSX_CONTACT_AVERAGE;
shapeCfg.m_material.m_restitutionCombine       = BT_PHYSX_CONTACT_AVERAGE;
shapeCfg.m_material.m_dampingCombine           = BT_PHYSX_CONTACT_AVERAGE;

btAssert(contacts.setSceneShapeSettings(bodyA, shapeCfg).isOk());

// 2. 也可在逐对象对路由时单独覆盖对级有效材料、传送带相对目标速度与 PATCH 开关：
btPhysXContactPairSettings pairCfg;
pairCfg.m_enablePatchFriction = true;
pairCfg.m_hasTargetVelocity   = true;
pairCfg.m_targetVelocity      = btVector3(0.5, 0, 0); // 端点 0 相对端点 1 的期望表面切向速度（如传送带）
// 若未开启场景 PCM 而走普通 Bullet 流形适配，想用柔顺材料须设 pairCfg.m_overrideMaterial = true 并填 pairCfg.m_material
btAssert(contacts.setPairBackend(bodyA, conveyorBody, BT_CONSTRAINT_BACKEND_PHYSX_TGS, pairCfg).isOk());
```

### 6.3 场景过滤、逐面材料、逐点修改回调与三维冲量反馈读取

```cpp
class BenchSceneCallbacks : public btPhysXContactSceneCallbacks
{
public:
    // (1) 逐叶形状对过滤与事件订阅
    unsigned int filterPair(const btPhysXContactSceneShape&,
                            const btPhysXContactSceneShape&, bool trigger) override
    {
        if (trigger)
            return BT_PHYSX_SCENE_DETECT | BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_LOST;
        return BT_PHYSX_SCENE_DETECT | BT_PHYSX_SCENE_SOLVE | BT_PHYSX_SCENE_MODIFY |
               BT_PHYSX_SCENE_NOTIFY_FOUND | BT_PHYSX_SCENE_NOTIFY_PERSISTS | BT_PHYSX_SCENE_NOTIFY_LOST;
    }

    // (2) 三角网格/高度场逐面材料采样（part 与 face 为原始 Bullet 网格子块与三角形索引）
    void sampleMaterial(const btPhysXContactSceneShape&, int part, int face,
                        btPhysXContactShapeMaterial& mat) override
    {
        if (face >= 0 && (face % 2 == 1))
            mat.m_values.m_staticFriction = mat.m_values.m_dynamicFriction = btScalar(0.9);
    }

    // (3) 狭相后、求解前的逐点接触修改（可改点位/法线/分离量/材料/目标速度/质量缩放/上限，或忽略点）
    void modifyContacts(const btPhysXContactSceneShape&, const btPhysXContactSceneShape&,
                        btPhysXContactSceneEdit& edit) override
    {
        for (int i = 0; i < edit.m_count; ++i)
        {
            if (edit.m_points[i].m_separation > btScalar(0.03))
                edit.ignore(i);
        }
    }
};

// 注册回调（benchCb 对象须比注册期活得久）：
BenchSceneCallbacks benchCb;
contacts.setSceneCallbacks(&benchCb);

// 步进后轮询接触/Trigger 事件并读取法向、切向 PATCH、扭转角冲量反馈：
const auto& events = contacts.getSceneEvents();
for (int i = 0; i < events.size(); ++i)
{
    const btPhysXContactSceneEvent& ev = events[i]; // FOUND / PERSISTS / LOST
    if (ev.m_manifold && !ev.m_trigger)
    {
        const auto* normList = contacts.getNormalImpulses(*ev.m_manifold);
        const auto* fricList = contacts.getFrictionImpulses(*ev.m_manifold);
        const auto* torsList = contacts.getTorsionalImpulses(*ev.m_manifold);
        // normList: 含 m_sourceIndex（对应原始点流序号）与标量法向冲量 m_impulse
        // fricList: 逐锚点切向反馈，item.getWorldImpulse() 返回作用在端点 0 上的世界切向冲量向量
        // torsList: 单锚扭转反馈，item.getWorldAngularImpulse() 返回作用在端点 0 上的世界角冲量向量
    }
}
// 注：若在步间原地修改了网格顶点或复合形状拓扑，需调 contacts.invalidateSceneGeometry(obj);
```

*(附：若需脱离 World 对手工构造的固定接触点流做单步离线算子测试，可直接用 `btBuildPhysXContactFrame` + `btStepPhysXHardContact` / `btStepPhysXNormalContact` / `btStepPhysXPatchContact`，详见 `btPhysXHardContactTgs.h`。)*

---

## 7. 安全步边界保存与恢复（二进制归档）

当测试需要在某一帧冻结状态并分叉给不同后端（例如前 500 帧跑全 TGS，从第 500 帧保存点分别用全 TGS 和混用续跑后 500 帧）时，必须在步间使用专用归档（旧 `.bullet` 序列化不支持新增状态）：

1. **普通刚体关节归档（`btPhysXOrdinaryJointFactory` + `btPhysXOrdinaryJointArchive`）**：
   - 应用实现 `btPhysXOrdinaryJointResolver::resolve(ref)`，将非零 64 位稳定整数 ID 映射到对应 `btRigidBody*`（`0` 代表世界，禁止把裸指针当 ID）；
   - 通过 `factory.create(record)` 统一创建八类关节（自动处理 Gear/Rack 引用拓扑顺序与碰撞屏蔽）；
   - 保存：`factory.capture(records)` → `btPhysXOrdinaryJointArchive::writeBinary(records, bytes)`；
   - 恢复：先恢复所有刚体 `setCenterOfMassPose` / 线角速度与世界配置 → `readBinary` → 可在 `decoded[i].m_backend` 上切换后端 → `targetFactory.restore(decoded)`。
2. **Articulation 关节树归档（`BTPXART5`）**：
   - 保存：`tree.writeBinary(bytes)`（完整保存树拓扑、显式关节参数、原生默认模式标志、Mimic/固定腱/空间腱、部分锁轴球形残余旋转向量及根/关节 `q, qd`）；
   - 恢复：`restoredTree.readBinary(&bytes[0], bytes.size())`。

---

## 8. 4090 服务器编译运行命令与基准示例工程

### 8.1 直接使用服务器上已部署好的四约束基准示例工程

4090 服务器 `/home/ai/wangky/physics/bullet_p/test/TesterBenchmarkTemplate` 下已放好完整可编译参考工程（含 `bench_abcd_bullet_p.cpp`、`bench_abcd_physx_native.cpp`、`urdf_mjcf_conversion_helpers.h`、`build.sh`、`run_example.sh`，场景包含 **A=`Revolute`、B=`Distance`、C=`D6`、D=`Spherical` 四约束 + 滑块碰撞推动自由物块的多对地面摩擦**）：

```bash
cd /home/ai/wangky/physics/bullet_p/test/TesterBenchmarkTemplate
./build.sh
./run_example.sh

# 免重编测试任意总时间、总帧数与 16 种 A,B,C,D 混用后端组合（T = PHYSX_TGS, B = BULLET）：
./bench_abcd_bullet_p --mode full_tgs --total-time 5.0 --frames 1000 --pos-iters 8 --vel-iters 2 --native-float > full_tgs.csv
./bench_abcd_bullet_p --mode hybrid --backends T,T,B,B --total-time 5.0 --frames 1000 --pos-iters 8 --vel-iters 2 > hybrid_TTBB.csv
./bench_abcd_bullet_p --mode bullet_pgs --total-time 5.0 --frames 1000 --pos-iters 8 --vel-iters 2 > bullet_pgs.csv
```

### 8.2 编译你自己的新测试程序（`bullet_p` 与原生 PhysX SDK）

```bash
REPO=/home/ai/wangky/physics/bullet_p
LIB_DIR="$REPO/test/TesterBenchmarkTemplate/build_bullet/src"

# 1. 编译你自己的 bullet_p 场景 (跑组 1 Bullet PGS / 组 6 完整 TGS / 组 7 混用，零外部 SDK 依赖)
# 注意：核心库为双精度，编译你的 cpp 时必须带 -DBT_USE_DOUBLE_PRECISION！
g++ -std=c++11 -O3 -DNDEBUG -DBT_USE_DOUBLE_PRECISION \
  -I"$REPO/test/TesterBenchmarkTemplate" -I"$REPO/src" \
  your_scene.cpp \
  "$LIB_DIR/BulletDynamics/libBulletDynamics.a" \
  "$LIB_DIR/BulletCollision/libBulletCollision.a" \
  "$LIB_DIR/LinearMath/libLinearMath.a" \
  -o your_scene_bullet_p

# 2. 编译同一场景的原生 PhysX 5.6.1 对照程序 (跑组 2 ePGS / 组 3 eTGS)
PHYSX_ROOT=/home/ai/wangky/physics/PhysX/physx
PHYSX_LIB="$PHYSX_ROOT/bin/linux.x86_64/release"

g++ -std=c++17 -O3 -DNDEBUG \
  -I"$PHYSX_ROOT/include" \
  your_scene_physx_native.cpp \
  "$PHYSX_LIB/libPhysXExtensions_static_64.a" \
  "$PHYSX_LIB/libPhysXCooking_static_64.a" \
  "$PHYSX_LIB/libPhysX_static_64.a" \
  "$PHYSX_LIB/libPhysXCommon_static_64.a" \
  "$PHYSX_LIB/libPhysXPvdSDK_static_64.a" \
  "$PHYSX_LIB/libPhysXFoundation_static_64.a" \
  -lpthread -ldl \
  -o your_scene_physx_native
```

> [!TIP]
> **仓库内更多多刚体/接触源码参考**：
> - 八类普通关节同链全 TGS 与混用：`/home/ai/wangky/physics/bullet_p/test/PhysXPrismaticConstraint/test_ordinary_joint_tgs.cpp`
> - Articulation 树内限位/驱动/包络/摩擦 + Mimic/固定腱/空间腱 + 混用：`/home/ai/wangky/physics/bullet_p/test/PhysXArticulationState/test_physx_articulation_acceptance.cpp`、`test_physx_articulation_hybrid.cpp`
> - 刚柔法向接触、PATCH/扭转摩擦、Articulation 扩展接触与双路径场景：`/home/ai/wangky/physics/bullet_p/test/PhysXContact/test_physx_contact_acceptance.cpp`

---

## 9. 测试数据入库前的 8 项防伪自检表

每完成一个新场景的跨引擎对比，请逐项核对以下 8 条判据：

1. **帧数与固定步长**：7 组输出 CSV 是否均精确包含 `frame = 0 .. N`（共 $N+1$ 行），且 `stepSimulation(dt, 1, dt)` 返回值每帧恒为 `1`？
2. **第 0 帧初态零偏差**：在 `t = 0` 时，7 组所有刚体/连杆的世界质心位置、四元数（消去 `±q` 双覆盖后）和约束世界锚点/轴向偏差是否 $< 10^{-6}$？
3. **组 6（完整迁移 TGS）零回退验证**：普通刚体世界每帧 `getBulletPreparedJointRowCount() == 0` 且 `getBulletPreparedContactRowCount() == 0`；开启场景 PCM 时两个世界每帧 `getSceneFallbackPairCount() == 0` 是否全部成立？
4. **组 7（同世界混用）双边活跃验证**：每帧 TGS 行数与 Bullet 行数是否按所配拆分比例同时 `> 0`（确认无某侧空转）？
5. **休眠关闭核验**：确认没有任何一组因未设 `DISABLE_DEACTIVATION` / `sleepThreshold=0` 而在运动衰减段被提前冻结。
6. **摩擦组合与默认关节摩擦核验**：确认已按 3.5 节统一有效摩擦系数 $\mu^*$（消除乘积/平均/最大值差异），且无摩擦对照已关掉 `btPhysXArticulation` 默认的 `0.05` 旧式关节摩擦。
7. **反力矩参考点对齐**：`getPhysXTgsFeedback().m_angularImpulse / dt` 与原生 PhysX `PxConstraint::getForce` 均为**关节锚点处力矩**，而 Bullet `btJointFeedback` 为**刚体质心（COM）处力矩**，比对力矩前必须统一力臂参考点！
8. **纯物理求解计时**：`step_us` 计时区间只包裹单帧物理求解调用，不含模型初始化、网格 Cooking 和 CSV 打印耗时。
