# Fixed 验证记录

2026-10-22，在 4090（Ubuntu 24.04、x86-64）的 `/home/ai/wangky/physics/bullet_p`，依据同机 PhysX 提交 `7845321d31fa3619917ebe127ab5e08e73de0bdb` 验证。该 Bullet 目录是用户下载的工作快照，目前没有 `.git`；因此本记录不声明已提交或推送 GitHub。

| 核验 | 结果 |
|---|---|
| float Fixed 专项 | 15/15 通过 |
| double Fixed + Distance + 公共接口 | 41/41 通过，`USE_DOUBLE_PRECISION=ON` |
| Debug ASan + UBSan，Fixed + Distance + 公共接口 | 41/41 通过，启用泄漏检测 |
| float Fixed + Distance + 公共接口及可构建的原 Bullet 回归 | 44/44 通过。另 4 个已注册的旧测试在此配置下未生成可执行文件，见下文。 |

15 项 Fixed 测试覆盖 PhysX 六行几何及四元数代表、刚体/世界与刚体/刚体、偏心锚点、残差收敛、线力与力矩断裂、MultiBody 基座/连杆/世界、MultiBody/刚体、跨树与同树响应、局部质量缩放、工厂保存恢复/更新/碰撞/按连杆移除、缺失 collider 的显式拒绝、非法输入。测试只证明这些覆盖的配置；不代表所有几何与迭代条件的数值结果都与 PhysX 一致。

全部 48 个注册的 float CTest 中，4 个原有测试未生成可执行文件：3 个 `BulletInverseDynamics`/`BulletInverseForwardDynamics` 目标及 `Test_PhysicsClientServer`。尝试构建第一个时，仓库现有配置在链接阶段缺少 `-lBulletInverseDynamicsUtils`；因此没有把 44/44 称为全部 48 项通过。Fixed、Distance、公共接口以及已可构建的原 Bullet 回归均在 44 项内。

复现命令（另外两套构建目录分别使用 `-DUSE_DOUBLE_PRECISION=ON` 和 Debug sanitizer flags）：

```sh
/tmp/bullet-review-tools/cmake/data/bin/cmake -S /home/ai/wangky/physics/bullet_p -B /tmp/bullet-p-distance-build-float -DBUILD_UNIT_TESTS=ON -DBUILD_EXTRAS=OFF
/tmp/bullet-review-tools/cmake/data/bin/cmake --build /tmp/bullet-p-distance-build-float --target Test_PhysXFixedConstraint Test_DistanceConstraint Test_ConstraintInterface -j 12
/tmp/bullet-review-tools/cmake/data/bin/ctest --test-dir /tmp/bullet-p-distance-build-float -R '^(PhysXFixedConstraint_|DistanceConstraint_|ConstraintInterface_)' --output-on-failure
```
