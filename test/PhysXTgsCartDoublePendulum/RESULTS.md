# 迁移 TGS：移动车＋双摆

## 场景和输入

程序 `tgs_cart_double_pendulum.cpp` 复用 `test/NativeCartDoublePendulum` 的几何、质量、惯量、初始角度与角速度、重力、粘性铰链阻尼、轨道上下限和参考时间戳。第一摆、第二摆分别由迁移后的 `btPhysXRevoluteConstraint` 连接，滑车由迁移后的 `btPhysXPrismaticConstraint` 连接到静态轨道。三条关节都选择 `BT_CONSTRAINT_BACKEND_PHYSX_TGS`，每帧准备 7＋5＋5＝17 条 TGS 行。每帧检查 Bullet 关节行和接触行为 0。

公开的 `DoubleDataWithControl_1_Dt_0_0001.mat` 只包含 Time、Theta1、Theta2、dTheta1、dTheta2 和 dt，不包含滑车位置、速度、力或控制指令。和原生 Bullet 场景一样，这里人为指定滑车质量 1 kg、位置命令 `0.05 sin(2π·0.5t)` 米，并使用相同 ±0.08 米轨道限位。普通 PhysX Prismatic 没有驱动器，所以 TGS 场景以 `targetV = commandV + 10(commandX - cartX)`、`force = clamp(1000(targetV - cartV), -100, 100)` N 对滑车施加外力。原生 Bullet 场景使用 Slider 的速度电机；两者控制实现不同，不能把结果差异单独解释为求解器差异。

## 是否混用 Bullet

约束的构建、行转换、TGS 后端准备与迭代均走迁移路径；没有调用 Bullet 的 `btSliderConstraint`、`btHingeConstraint` 来约束此场景。运行中每帧验证 Bullet 求解器收到的关节行数和接触行数均为 0。场景仍由 Bullet 提供刚体、碰撞世界容器、外力累积、姿态积分与对象管理；TGS 后端也是移植在 Bullet 环境中的实现。这是“所有关节使用迁移 TGS”，不等同于独立的 PhysX 场景或逐位相同的原版 PhysX TGS。

## 运行

```sh
cmake -S /home/ai/wangky/physics/bullet_p -B /home/ai/wangky/physics/bullet_p_cart_build -DBUILD_UNIT_TESTS=ON
cmake --build /home/ai/wangky/physics/bullet_p_cart_build --target Test_PhysXTgsCartDoublePendulum -j 8
/home/ai/wangky/physics/bullet_p_cart_build/test/PhysXTgsCartDoublePendulum/Test_PhysXTgsCartDoublePendulum \
  /home/ai/wangky/physics/double_pendulum.csv \
  /home/ai/wangky/physics/tgs_cart_double_pendulum.csv
```

可在末尾加 `1` 只运行到 1 秒。参考 CSV 来自 `/home/ai/wangky/physics/read_double_pendulum.py` 对 MAT 的导出。

## 结果

完整逐帧结果：`/home/ai/wangky/physics/tgs_cart_double_pendulum.csv`。列包含原实验四项角度／角速度、迁移 TGS 的对应结果、滑车位置／速度、设定位置／速度、外加驱动力和两个铰链锚点误差。汇总数据：`/home/ai/wangky/physics/tgs_cart_double_pendulum_summary.json`。

- 770001 条样本；终点 76.9999 秒；保留 71.8468 秒的一个重复记录。
- 全部数值有限；滑车位置范围约 -0.050342～0.050268 米；相对于假设命令的最大位置误差 0.000404 米。
- 两处铰链锚点误差最大 1.106×10⁻⁷ 米。
- 最后一帧参考／TGS：Theta1 为 3.459784／0.252335 rad，Theta2 为 3.996386／26.001577 rad，dTheta1 为 3.454831／-0.340770 rad/s，dTheta2 为 4.113353／-0.729704 rad/s。

摆角长期结果与实验数据差异明显。缺少真实滑车输入、以及已有参数来自固定滑车试验，是本场景能否复现实验的主要限制；双摆长期演化还对微小输入与建模差异敏感。本 CSV 用于检查接线、时间对齐和 TGS 运行结果，不作为 Bullet 与 TGS 求解精度排名。
