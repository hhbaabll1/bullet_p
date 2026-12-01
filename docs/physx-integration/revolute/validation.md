# Revolute 验证记录

2026-10-22，在 4090（Ubuntu 24.04、x86-64）的 `/home/ai/wangky/physics/bullet_p` 验证。参照同机 PhysX 提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb`。该 Bullet 路径是没有 `.git` 的工作快照；本步骤的代码和测试已写入该目录，本记录不声明已提交或推送 GitHub。

| 核验 | 结果 |
|---|---|
| float Revolute 专项 | 20/20 通过 |
| double Revolute + Fixed + Distance + 公共接口 | 61/61 通过，`USE_DOUBLE_PRECISION=ON` |
| Debug AddressSanitizer + UndefinedBehaviorSanitizer，Revolute + Fixed + Distance + 公共接口 | 61/61 通过，启用泄漏检测 |
| float 新增类别、公共接口及可构建的原 Bullet 回归 | 64/64 通过；另 4 个已注册的旧测试在当前构建配置下未生成可执行文件 |

20 项 Revolute 专项覆盖：5/6/7/8 条行的分类及生成条件、锚点和角度 Jacobian、硬/软限位、回弹系数、等上下界锁轴、驱动齿轮比、正/负 freespin、力与冲量单位、±π 展开、刚体自由铰链与双端驱动、断裂/反馈/修复、MultiBody 基座/世界的驱动与限位、MultiBody/刚体、跨树与同树、描述图创建/恢复/更新/清理、非法输入。它们核实本次列出的代表性行为，不能证明所有几何、步长、迭代条件的轨迹与 PhysX 数值一致。

float CTest 注册共 68 项。4 个旧测试缺少可执行文件：`Test_BulletInverseDynamicsJacobian_PASS`、`Test_BulletInverseForwardDynamics_PASS`、`Test_BulletInverseDynamics_PASS`、`Test_PhysicsClientServer_PASS`。前一步尝试构建首项时，仓库现有配置在链接阶段缺少 `-lBulletInverseDynamicsUtils`；因此只将可运行的 64 项计为通过。

复现关键命令（在项目根目录执行；其余两套构建目录分别沿用 `-DUSE_DOUBLE_PRECISION=ON` 和 Debug sanitizer 配置）：

```sh
/tmp/bullet-review-tools/cmake/data/bin/cmake -S . -B /tmp/bullet-p-distance-build-float -DBUILD_UNIT_TESTS=ON -DBUILD_EXTRAS=OFF
/tmp/bullet-review-tools/cmake/data/bin/cmake --build /tmp/bullet-p-distance-build-float --target Test_PhysXRevoluteConstraint Test_PhysXFixedConstraint Test_DistanceConstraint Test_ConstraintInterface -j 12
/tmp/bullet-review-tools/cmake/data/bin/ctest --test-dir /tmp/bullet-p-distance-build-float -R '^(PhysXRevoluteConstraint_|PhysXFixedConstraint_|DistanceConstraint_|ConstraintInterface_)' --output-on-failure
```
