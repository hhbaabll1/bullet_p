# 顺序 18 · 原版历史求解与应用专项

工程位置为 4090 的 `/home/ai/wangky/physics/D6Adapter/history-v2`。以 D6 c5565bd、顺序 1 的四个单精度静态库和顺序 4 的 original-v2 为输入。使用 Linux x86-64。此项目是一个独立可安装包，不需要对 bullet_p、D6 或前序接口库打补丁。

## 选择入口

| 目的 | 入口 | 适用范围 |
|---|---|---|
| 自定义双阶段场景 | lib/libD6History.so.2 的 d6h_query | 每世界一个单精度工作进程，可选原 TwoPhasePGS、TwoPhaseMLCP 配矩阵 PGS 或半光滑 Newton |
| 原始单阶段驱动 | libexec/d6-history-newton/SnippetMinimalForceDriveBullet | --baseline-csv 配 --solver=pgs、mlcp-pgs 或 mlcp-newton |
| 独立 Newton 实验 | libexec/d6-history-newton/ 下的 Newton 系列程序 | 原仓多关节、接触、热启动、分离冲量、压力与基准场景 |
| MicroDuck 与渲染程序 | bin/d6-apps | 见[应用专项说明](apps/README.md)。控制器、预接触修正、Dantzig、reference、recovery 属于应用代码 |
| bullet_p 同世界四路 | 顺序 17 配套的 d6x::World | 方式一、二、三 A 和三 B 保留原路线。历史 MLCP 及其约简只在独立世界使用 |

## 从外部接口创建和运行

[公共值类型](include/d6h/history.h) 扩展顺序 4 的 D6XOriginalV2。适配器宿主和原仓 Bullet 使用不同的二进制接口。历史模块只导出 d6h_query，不将原版 Bullet 类传入应用。不要跨库传递会话或世界句柄。原版全局矩阵装配开关在创建工作进程时固定，同一应用可以交错运行不同后端的世界。

```cpp
#include <d6h/history.h>
#include <cstring>
// provider 是安装包内 lib/libD6Prep.so.1.0.0 的绝对路径。
// OK 为调用方的状态检查宏，要求 D6_OK。
D6XApiV2 api{};
D6XOriginalV2 scene{};
D6HApiV2 history{};
D6XHandle module=0, session=0, w=0;
OK(d6h_query(D6H_ABI_V2, sizeof api, &api));
OK(api.open(provider, std::strlen(provider), &module));
OK(api.acquire(module, 0, &session));
OK(api.extension(session, D6X_EXT_ORIGINAL, D6H_ABI_V2, sizeof scene, &scene));
OK(api.extension(session, D6H_EXT_HISTORY, D6H_ABI_V2, sizeof history, &history));
D6OWorld world{};
D6OBody body{};
D6OJoint joint{};
OK(scene.defaults(&world, sizeof world, &body, sizeof body, &joint, sizeof joint));
world.position_iterations=world.velocity_iterations=64;
D6HOptions opt{};
opt.version=D6H_ABI_V2;
opt.size=sizeof opt;
opt.backend=D6H_NEWTON;
opt.assembly=D6H_FAST;
opt.reduce=1;
opt.capture=1;
OK(history.create(session, &world, sizeof world, &opt, sizeof opt, &w));
body.id=1;
body.mass=2;
body.linear.x=.75f;
OK(scene.add_body(w, &body, sizeof body));
joint.id=11;
joint.bodies[0]=1;
joint.desc.axis[0].motion=D6_LIMITED;
joint.desc.axis[0].lower=joint.desc.axis[0].upper=0;
OK(scene.add_joint(w, &joint, sizeof joint));
D6OStep step{D6H_ABI_V2, sizeof step, 1.f/128, 1.f/128, 0, 0};
D6OStats stats{};
D6Status status=scene.step(w, &step, sizeof step, &stats, sizeof stats);
D6HTrace trace{};
OK(history.trace(w, &trace, sizeof trace));
// 先处理 status 和回退记录，再使用结果。
if(status==D6_OK && trace.phase[0].valid && trace.phase[1].valid){
    D6HCell cell{};
    OK(history.cell(w,D6H_POSITION,D6H_BACKEND,0,0,&cell,sizeof cell));
    D6OState state{};
    OK(scene.state(w,1,&state,sizeof state));
}
OK(scene.destroy(w));
OK(api.release(session));
OK(api.close(module));
OK(api.can_unload());
```

完整的修改、恢复原参数、重新步进及读回见 [history.cpp](examples/history.cpp)。通过 scene.update 更新关节，scene.change 修改刚体，scene.configure 调节时间和求解配置。后端及装配方式随世界固定。scene.create 仍创建传统 TwoPhasePGS。api.capabilities 报告原入口的默认能力，历史配置和实际执行以 history.create 及 history.trace 为准。

### 后端与诊断约定

- D6H_PGS 沿用顺序 4 的位置与速度双阶段 PGS。装配字段保持 0。D6H_MATRIX_PGS 使用原版 btSolveProjectedGaussSeidel，D6H_NEWTON 使用 btSemismoothNewtonSolver。矩阵模式可选 D6H_FAST 或 D6H_MULTIPLY，分别调用 createMLCPFast 和 createMLCP。矩阵模式下 world.flags 必须为 0，不能打开刚体 PGS 的速度重启、暖启动等选项。
- pgs_threshold 用于矩阵 PGS 的最小二乘残差。Newton 默认采用原版设置。custom_newton=1 时需完整指定绝对、相对、回溯、Armijo、主元及线性残差参数，参见 [20 行复现](tests/reproduce.cpp)。
- 约简需要 opt.reduce=1，保留两个原始单边行及原有身份。只有同一阶段符合原版严格条件的对向硬限位才能压缩。HardOrthogonalize 与 ImprovedSlerp 还需 joint.desc.allow_pair_reduction=1 和变换证明。任何一项不满足就保留完整矩阵，压缩后的净冲量由原仓展开。PGS 始终保留两条源行。零宽硬限位带正恢复系数属于原版非法组合。
- trace 的阶段计数和后端调用次数按最近一次公开步统计。每个阶段的维度和矩阵对应该阶段最近一组。solver_status 为 0、1、2 时分别代表未调用、后端返回成功、后端返回失败。还要看 valid、failed_reductions、rejected_candidates 和 fallbacks。零步、零行和 PGS 路径不得当成矩阵调用。
- capture 默认关闭。打开后可分别读 D6H_ORIGINAL 与 D6H_BACKEND 两个空间的完整矩阵、RHS、边界、依赖、初值及解。额外存储随维度平方增加。每个矩阵最多捕获 2048 行，超限或未采集时 cell 返回 D6H_NO_CALL。该限制仅约束诊断副本。读取数值前校验返回码。
- 后端失败或出现回退时，scene.step 返回 D6H_FALLBACK，客户端仍可查询 trace、cell 和原仓最终刚体状态。原仓可能已经执行 PGS 回退并推进了时间。此状态不表示撤销，不能再次直接执行同一步或将其计为矩阵后端成功。失败步的常规关节样本不发布。
- 创建线程持有世界，销毁顺序为世界、会话、库。进程启动与 IPC 会带来额外开销。新增诊断仅用于历史验收，未测通用 D6 加速比。

## 编译和核验

```bash
set -eu
export PATH="$HOME/.local/bin:$PATH"
A=/home/ai/wangky/physics/D6Adapter
cd "$A/history-v2"
sha256sum --quiet -c SOURCE.sha256
id="history-$(date +%Y%m%d-%H%M%S)-$$"
bash tools/test.sh "$A/results/$id-san" "$A/build/$id-san" sanitized
bash tools/test.sh "$A/results/$id" "$A/build/$id" normal
```

normal 保留 CTest 的退出码。当前固定 Linux 环境中 PhysXDomains-phases 有两条回退次数断言失败，因此返回 8。参阅同批次 REPORT.md 和 evidence/domain/ 下的原始记录。不要用忽略退出码、改原版断言或只跑对照程序替代全套回归。81 项历史 SDK 试验采用 Linux PhysX 5.6.1.51c1f783 Release，顺序 19 的 Windows Checked 等验收另列。sanitized 跑 5 个专项，插桩限新编译的代码。宿主四路复测使用前一轮正式程序并将结果另存到本轮目录。

在解压的 Linux 包根目录可以执行以下命令，示例只引用安装公开的头和库。

```bash
D="$PWD"
W=$(mktemp -d)
cmake -S "$D/share/d6history/example" -B "$W" -DCMAKE_PREFIX_PATH="$D"
cmake --build "$W"
ctest --test-dir "$W" -V
"$D/bin/d6-apps" walking --output "$W/walking"
"$D/libexec/d6-history-newton/SnippetMinimalForceDriveBullet" --baseline-csv --solver=mlcp-newton > "$W/motor.csv"
```

## 接手索引

| 文件 | 工作内容 |
|---|---|
| [CMakeLists.txt](CMakeLists.txt)、[extend.py](src/extend.py) | 校验冻结库，在构建区复用 original-v2 的通信和关节映射，生成 history.patch |
| [history.hpp](src/history.hpp) | 后端、装配、矩阵前后值、实际调用和回退统计 |
| [certificate.cpp](tests/certificate.cpp) | 预处理证明、非对称矩阵、单个浮点间隔扰动、候选冲量污染和 PGS 双行检查 |
| [guards.cpp](tests/guards.cpp) | 多世界、生命周期、跨线程和空步保护 |
| [domain.py](tests/domain.py)、[compare_domain.py](tests/compare_domain.py) | 在隔离副本增加输出，保留全部原断言，逐项对比 IPC 用户场景 |
| [原版名册](suites/cases.cmake)、[执行校验](suites/verify.py) | 原始目标及参数，检查真实运行、非零检查次数和三种驱动轨迹 |
| [应用入口](apps/run.py)、[专项求解](apps/walking.cpp) | 冻结双后端、修正开关、条件应用入口和缺料拒绝 |
