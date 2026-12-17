# 顺序 11 复杂接触、Articulation 与长期运行

宿主适配器 1.8.0，D6Prep 1.0.0，构行 C ABI V1。工程位于 `/home/ai/wangky/physics/D6Adapter`。只读依赖为同级的 D6（c5565bd）和 bullet_p（1840a19 加顺序 1 固定的工作区）。保留原始实验及顺序 1 至 10 的目录。升级时按精度重新编译使用 C++ 接口的应用。

## 能力和入口

| 实际连接 | 外部 D6 入口 | 后端与验收证据 |
|---|---|---|
| 普通刚体或刚体与世界 | `Joint::create`，需要坐标类型时用 `createReferenced` | PGS、TGS、三方交错。复杂接触和闭环长测使用此路径 |
| 与树同世界，D6 两端均为普通端点 | `createArticulation(session,w,id,{},d6::Endpoint(&a),p,route)` | PGS、TGS 和步间切换。分别检查独立树与经 Bullet P2P、迁入 Fixed 间接传力的树 |
| D6 直接连接 link | `createArticulation(session,w,id,{tree,1},d6::Endpoint(&a),p)` | 只接入扩展 TGS。验证世界、动态刚体双向、同树兄弟、跨树、质量倍率、转动和 link 碰撞 |
| link 直接连接 PGS | 同上并指定 `Backend::PGS` | 创建、切换均返回 `D6_UNSUPPORTED`，原约束不受影响，无隐式替代行 |

`{}` 表示世界。两种 Articulation 路径都使用 `btPhysXArticulationDynamicsWorld` 与 `module.acquire(session)`。在注册树和普通刚体后，使用非零唯一 ID 创建关节。检查返回码、`stepSimulation` 的子步数、`getArticulationStatus()` 和 `Joint::info` 的有效标记。示例 [articulation.cpp](../examples/articulation.cpp) 给出世界构造、连接、施力、接触路由、读回和释放顺序。直接连接的另一端可以写成 `{otherTree,1}`。

## 构建、准备和求解

1. **约束构建**。入口位于 [joint.hpp](../include/d6adapter/joint.hpp) 和 [joint.cpp](../src/joint.cpp)。`ArticulationEndpoint` 区分树引用和普通 `Endpoint`。检查世界归属、索引、重复端点和 ID。通过 `getArticulationJointEndpoint` 获取宿主借用的几何视图，按 `COM世界帧 × m_comLocalPose.inverse()` 还原 actor 帧。视图没有碰撞代理，不作为普通刚体加入世界。用户直接传入裸视图会被拒绝。原有构行回调、连续四元数、参数合同、原始行和质量倍率继续共用。接触由宿主的碰撞场景独立构建，复用其几何、材质和配对设置。
2. **后端准备**。[state.hpp](../src/state.hpp) 与 [joint.cpp](../src/joint.cpp) 统一选择对应世界的生命周期。普通端点在多刚体世界中使用已注册的 Bullet 或 TGS 路由。link 约束的几何视图由宿主每子步同步，宿主按树与 link 解析实际端点，交给 `btPhysXExtendedJointTgs` 计算树响应。没有按视图占位质量构造刚体响应，没有第二套 D6 算法。注册后质心移动通过 `onComShift` 更新 actor 帧。接触后端与 D6 后端分别选择。
3. **求解和写回**。沿用 bullet_p 的 SI、普通与扩展 TGS、接触行及交错迭代。由宿主一次性积分和写回刚体与广义状态。示例检查了原生 P2P 的 3 行、直接 D6 的 1 条扩展行、link 与挡块之间的 1 条 PCM 法向和 2 条 PATCH 行以及零回退。五轮 TGS 后法向冲量约 4.860820，D6 向 link 传递的冲量约 4.843145。单位质量的 link 速度约 −0.017676，两块单位质量刚体的速度和约 −3.843145。分别校验两边的动量平衡。

[生命周期](../src/lifecycle.cpp) 使用真实树的睡眠、唤醒接口。启用树运行时设置后方可主动休眠整棵树。调用方须同意这会影响该树其它 link。不同世界的繁忙检查在 [advanced.cpp](../src/advanced.cpp) 等处共用。树须在注册期间存活。先释放关节或由宿主在移除树时自动解除绑定。回调内放弃句柄后可在步间按 ID 调用 `Joint::collectRetired(w,id)`。普通应用建议主动调用 `joint.destroy()`，让其先于会话和世界释放。

## 测试内容及控制组

- [complex_contacts.cpp](../tests/complex_contacts.cpp) 对两种注册、两种算术设置和两个 D6 后端做 8 个组合。每个宿主精度运行 832 子步，其中 416 步交错。实际统计 832 条法向、1,664 条 PATCH 和 48 条扭转行，场景回退为 0。负恢复系数 −2048、阻尼 32 分别配合力弹簧与加速度弹簧。2 kg 球体在受压两轮求解中核对解析法向冲量，力弹簧小于加速度弹簧，后者小于硬接触。对正反向饱和滑动核对 `μ Jn` 与 `μ Jn r` 及零摩擦、零扭转对照。平台使用运动学目标，传送带使用静止地面的接触对目标速度。逐步比较相同运动方向的物体速度及 D6 反力，同时单独验证地面实际速度和接触点目标。
- [platform_ccd.cpp](../tests/platform_ccd.cpp) 同时设置场景 CCD、配对检测标志和刚体 CCD。两种 D6 路由均验证关闭 CCD 时球心穿过挡块到达 x=3，开启时首次命中时间占步长 0.1875，裁剪到 x=−0.25，法向冲量 256。检查命中配对、响应、裁剪和动量。各向异性滑动显式选 Bullet SI，对照局部 X、旋转到 Z 及各向同性。
- [rolling.cpp](../tests/rolling.cpp) 对各向异性滚动做 80 个工况，包含两种后端、两种注册、正反方向、两档载荷及关闭、零轴、局部 X、旋转、各向同性。对照角冲量、D6 反馈和行归属。滑动及滚动各自的受限冲量样例均为 0.125、0.375 和 0.5。各向异性使用 Bullet 的材料轴缩放，TGS 约束与其交错时存在预期的 SI 接触行。
- [articulation.cpp](../tests/articulation.cpp) 用无连接控制组确认树保持静止。接通 P2P 和迁入 Fixed 后，外部驱动 16、步长 1/128，三个 2 kg 物体的总动量每步增加 0.125，树广义速度非零。另一组直接连接给 2 kg 滑块初速 3，锁定 X。接世界后速度 0，冲量 6。接等质量刚体、同树兄弟或跨树滑块后共同速度 1.5，冲量 3。B 侧逆质量倍率 2 时共同速度 2，冲量 2。解析用例显式置零 link CFM，联动接触示例保留宿主默认值。另测无效注册、零行、质心和质量更新、整树休眠唤醒、角驱动、多子步、断裂修复与移除树后句柄失效。
- [endurance.cpp](../tests/endurance.cpp) 使用世界到 A 的外部 X 与 Twist 驱动，A–B 与 A–C 为偏心固定连接，B–C 用预拉伸 Distance 闭合。纯 TGS 使用两个迁入 Fixed。两组混合仅将 A–B 换为原生 Bullet Fixed，并分别使用基础连接器及高级会话的派生类型。三个物体各施加独立变向的外力和力矩，每 512 步改变目标，混合组每 1,024 步切换 D6 后端。每条轨迹 10,240 步，步长 1/256 秒，模拟 40 秒。每组重复一次，每种精度共 61,440 子步。保留 17 条历史并校验滚动顺序。每步检查运动状态、能量、闭合误差与逐体线冲量平衡。重复运行的采样轨迹逐项相等。

| 每种精度的长测结果，取两精度中较大值并向上取整 | 纯 TGS | 混合基础连接器 | 混合高级派生类型 |
|---|---:|---:|---:|
| 每次 PGS / TGS 子步 | 0 / 10240 | 5120 / 5120 | 5120 / 5120 |
| 每次后端切换 | 0 | 9 | 9 |
| 最大固定点间隙 | 0.00003257 | 0.00020141 | 0.00020141 |
| 最大固定角误差，rad | 0.00003208 | 0.00019212 | 0.00019215 |
| 相对全 TGS 的 X 位移 RMS | 0 | 0.00025043 | 0.00025043 |
| 相对全 TGS 的 Twist RMS，rad | 0 | 0.00030326 | 0.00030326 |

最大逐体线冲量误差为单精度约 3.90×10⁻⁷、双精度约 9.96×10⁻¹⁶。程序内置上限分别约束固定点间隙 0.008、固定角误差 0.02、逐体线冲量误差 0.0002、位移和旋转 RMS 0.02 及 0.03。该组数据只对指定模型、加载模式和时长负责。

## 源版差异和未覆盖项

- 真实约束行仍由 D6 原有的七个构行单元生成。普通和扩展 1D、树响应、接触准备及迭代来自 bullet_p。碰撞世界、原生约束、SI 各向异性接触及混合调度仍依赖 Bullet。单纯选择 D6 的 TGS 不会把各向异性变为原生 PhysX PATCH，也不会自动打开 CCD。
- D6 原仓的 TwoPhasePGS 继续独立执行。五个原仓程序分别检查各向异性接触、滚动、运动学、扭转与接触运动。它们使用顺序 1 的固定二进制及自身判据，宿主不加载这套求解器。原仓特有的非单位切向修正、准入、重启等不推断为宿主等价。未对所有几何、CCD 多次撞击或所有材料组合做逐位一致性声明。
- 直接 link 走宿主自定义约束入口及同树默认响应策略。没有额外开放 `coupledSameTree` 选择、直接 link PGS 或以任意 Bullet `btMultiBody` 代替注册的 `btPhysXArticulation`。不支持直接 link 的普通 `rebind`，更换端点须在步间销毁并重建。树世界使用基础会话。高级预处理、缓存热启动、Gear/Rack 派生坐标、逐子步历史与顺序 9 的独立存档仍要求专用刚体世界，不对树几何视图使用占位惯量计算。
- 原始 Twist 行按 `J0·ω0 − J1·ω1` 约定。在测试中世界 A、link B、速度目标 +8，4 个子步后 B 角速度 −0.25，反力矩 −32。宿主扩展关节按 A 侧求解空间角冲量判断断裂，世界 A 的该项为 0。故世界或静态 A 与 link B 组合拒绝有限的主动扭矩断裂阈值（小于 `BT_LARGE_FLOAT`）。需要按 link 力矩断裂时将 link 作为 A 并同步调整帧及目标方向。测试测得 A 侧角冲量 0.25，扭矩 32，阈值 5 触发断裂，下一步无扩展行，修复后恢复。断裂当步需要保留事件数据时使用宿主的反馈或断裂报告。
- 长测验证了所列刚体闭环的两种混合及纯 TGS 轨迹。树的直接连接、接触与断裂另做定量专项验证。未把刚体长测步数计作树长测。

## 复现与证据

```bash
cd /home/ai/wangky/physics/D6Adapter
I=step11-20261215-083736Z-final
W="$PWD/build/$I"
SO="$W/install/prep/lib/libD6Prep.so.1.0.0"
for m in float double; do
  for test in complex_contacts platform_ccd rolling articulation articulation_example endurance; do
    "$W/$m/$test" "$SO" || exit 1
  done
done
```

在同一台服务器上复跑整套验收时使用新的目录。保留顺序 1 的固定依赖、原版二进制和基线数据。

```bash
set -eo pipefail
cd /home/ai/wangky/physics/D6Adapter
I=step11-$(date -u +%Y%m%d-%H%M%SZ)-$$
D6_RUN="$I" bash tools/accept.sh
bash tools/installed.sh "$I" | tee "results/$I/consumer.log"
```

- 正式结果位于 `results/step11-20261215-083736Z-final/`。CTest 共 226/226，构行库 4、单精度和双精度各 54、关闭适配器各 1、组合构建和双精度 ASan/UBSan 各 56。分别查看 `*/test.log`、`*/results.xml`、`audit/summary.json`、`guard.log`、`after.log` 和 `consumer.log`。
- [check_complex.sh](../tools/check_complex.sh) 固定 5 个原仓程序的 SHA256，并用同一个已安装的动态库独立重放两种精度共 12 个宿主程序。每条输出与对应 CTest 日志比较。结果位于 `complex/summary.json`、`complex/{float,double}-*.log`、`complex/original-*.log`、`complex/commands.txt`。
- 原始构行对照覆盖 7,696 组输入、51,319 行、1,129,018 个字段，差异为 0。原始行记录与顺序 10 逐字节比较。独立原始策略对照 336 组。顺序 6 至 10 的普通 PGS、全 TGS、三方混合、存档恢复与高级缓存回归保留在 `rows/`、`pgs/`、`tgs/`、`three/`、`state/` 和 `advanced/`。
- `D6Adapter-step11.zip` 内有工程、Linux x86-64 程序与库、测试日志、链接映射、可重放数据和 SHA256 清单。解包后由 `linux-x86_64/bin/double/articulation_example` 加载绝对路径 `linux-x86_64/lib/libD6Prep.so.1.0.0` 即可演示直接连接。

## 文件清单

- 对象、端点和生命周期涉及 `include/d6adapter/joint.hpp`，`src/state.hpp`，`src/joint.cpp`，`src/lifecycle.cpp`，`src/advanced.cpp`。
- 可运行代码新增 `examples/articulation.cpp`，`tests/complex_contacts.cpp`，`tests/platform_ccd.cpp`，`tests/rolling.cpp`，`tests/articulation.cpp`，`tests/endurance.cpp`。更新 `tests/frames.cpp` 的 link 能力断言。
- 构建和测试注册涉及 `CMakeLists.txt`、`cmake/Inputs.cmake`、`tests/Tests.cmake`。新版固定 Articulation、TGS 和多刚体世界头文件哈希。
- 验收工具涉及 `tools/accept.sh`、`tools/audit.py`、`tools/installed.sh`、`tools/check_complex.sh`。历史脚本 `tools/check_{rows,pgs,tgs,three,state}.py` 与 `tools/check_advanced.sh` 更新本轮输出目录限制。历史判据保留。
- 接手入口为 `README.md` 与本文。两个原工程及其文档均保持只读。
