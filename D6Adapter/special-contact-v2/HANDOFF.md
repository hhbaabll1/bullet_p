# 顺序 16 交接记录

项目位于 /home/ai/wangky/physics/D6Adapter。新增 special-contact-v2，构建在 build/d6-contact-step16-20261221-01，正式证据在 results/d6-contact-step16-20261221-01。本次无提交或推送。顺序 13 的 tree SDK 是构建输入。顺序 14、15 的原版独立接口继续按各自说明使用。

## 验收对象与实现

- 重点对应旧矩阵 F06、F07、F08 在方式二和三 B 的六格，另含 F04 的滚动、自旋和 F01、F09 的相关边界。原版行为对照来自 D6/bullet/PhysX D6 下的 ANISOTROPIC_CONTACTS.md、ANISOTROPIC_ROLLING_CONTACTS.md、TORSIONAL_CONTACTS.md、GYROSCOPIC_CONTACTS.md，以及宿主的 btSequentialImpulseConstraintSolver.cpp。
- 构建层保留 D6 原始行、D6X 关节、场景几何和 PATCH 生成。host.h、special.hpp、special.cpp 新增版本化的 d6s_step 调用，按线程和物理子步限制作用域，依真实接触块关联两个端点。旧入口默认关闭。overlay.py 检查每个插入点仅出现一次，在独立构建目录从固定输入生成五个宿主编译单元的私有副本。宿主源码及公共类布局不变。编译后核对归档成员唯一性、对象字节和构行动态库、D6BuildHost 静态库。
- 准备层由 btPhysXContactRouting 选择现有 TGS 对并验证权限，btPhysXHardContactTgs 按流形顺序各施加一次 R diag(k) Rᵀ。切向相对法向泄漏上限 1e-3，归一化 Gram 行列式下限 1e-3。响应包含变换后轴的平方长度及实际力臂。prepare.inc 使用原生合成材料，按法向点生成自旋和两条候选滚动轴，长度严格大于双精度字面量 0.001 才保留滚动轴。用现有雅可比准备计算两端质量响应、惯量倍率和运动学目标。原生半径扭转行独立保留。
- 求解层的 solve.inc 在真实 TGS 迭代内部、速度发布前执行，用每个法向点的本轮累计冲量 N，角向行限幅为 c × min(N,1)。切向仍由 PATCH 在行空间联合投影。陀螺增量复用 Bullet 的三个公开函数。btPhysXTgsDynamicsWorld、btPhysXCpuScene、btPhysXSceneRuntime 依宿主原有所有权分工，在阻尼和限速前各自处理负责的动态刚体。隐式结果直接是增量。三 B 的原生 PGS 继续与 TGS 交错交换共享刚体速度。
- 方式一和三 A 沿用已有 PGS，方式二和三 B 的特殊选项属于外部适配扩展。未引入第二套 PGS，也未宣称原始 TwoPhasePGS 和 PhysX SDK 或 TGS 逐位相等。冷锚点选项与 PGS 分岛、重启、关节热启动合同分开。未将任意 CCD、link 新材料、整步失败回滚纳入本轮通过结论。

## 如何复验

在 D6Adapter 根目录运行。完整重建需要顺序 13 构建树和固定依赖，会自动选择新目录。现有记录可以用 gate 单独核验。

```bash
python3 -B special-contact-v2/gate.py results/d6-contact-step16-20261221-01
bash special-contact-v2/run.sh
```

独立包在结果目录的 D6S-Linux-x86_64.tar.gz。按 USAGE.md 解压后执行 bash replay.sh，测试程序从随包源码重建。构建好的库和公共头在 sdk/tree/install。测试所需依赖在 sdk/deps。对照结果位于 contrasts.csv、matrix.csv、summary.json、normal、checked、relocated 及 four_release。checked 使用 ASan 和 UBSan 覆盖新增单元与测试，复用的旧二进制没有整体重编插桩。before.log 和 after.log 为原依赖及清理后保留清单的核验记录。SOURCE.sha256 与结果 SHA256SUMS 独立封存。

## 通过判据

1. 原 loaded.cpp 的 96 条记录必须与旧证据逐字节相等。原先不响应的 64 组与 8 组普通摩擦阳性对照分别复测。行反馈、真实法向和切向负载、D6 受力、三 B 传力和零接触回退由测试内断言检查。
2. axes 验证旋转局部轴、双方顺序、非正交方向、退化与动量。response 在一次未饱和迭代中独立计算非单位轴有效质量。angular 核对门控、方向省略、正反转、上下限和同 PATCH 半径扭转共存。pairs 用四点、双动态、运动学和两种柔顺场景检查逐点限幅。
3. gyro 在普通、托管、CPU 分批、CPU 加托管以及 CPU 两种逐轮加载配置中，以公开函数手工回放单次增量，对比三帧的刚体与从体速度。guards 检查错误码、关闭路径、冷热切换及一次三子步。
4. 四条原路由与顺序 13 的帧和事件逐字节比较。专项只在当前普通刚体 TGS 路径上收口。后续顺序 17 继续处理 Warm Start、ImpulseReuse 与缓存边界。
