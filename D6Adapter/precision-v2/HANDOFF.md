# D6Adapter 双精度专项 4 交接

4090 上的工程根目录为 `/home/ai/wangky/physics/D6Adapter`。本轮只在适配器外层增加 `precision-v2`。保持原 D6、bullet_p、之前的适配器工程和顺序 1–3 基线不变。无 Git 提交或推送。

## 从哪里开始

* 正式代码在 `precision-v2`，入口为 `test.sh` 与 `CMakeLists.txt`。继承 `performance-v2` 的已冻结构建过程，运行 `overlay.py` 只改新建构建目录内的副本。要求新建构建目录，禁止把历史构建目录用作输出。
* 正式结果在 `results/d6-fp64-step04-20261219-2054/verified`，正式编译目录在 `build/d6-fp64-step04-20261219-2054/verified`。仅使用这两处的 final、checked、public2 和 SDK。上一级其他试跑记录仅用于排障。
* 先读 REPORT.md、原顺序 1–3 的 REPORT.md 以及 `verified/final/precision.patch`。原版数据来自 `results/d6-external-v2-step21-20261219-0428/review/numerics.sha256` 和 `results/d6-fp64-audit-01-03-20261219-1319/large`。原始比较的失败返回码必须保留。
* 对外声明见 `final/host.h`，也可直接使用安装目录 `include/d6n/host.h`。类型转换清单为 `final/Joint.fields` 和 `final/Batch.fields`，数组路径代表全部索引。生成的成员赋值在构建目录 `final/precision/members.inc`。禁止用强制类型重解释替代逐字段转换。
* `numeric.hpp` 管理边界舍入。公开非零转零报错，原版派生计算允许渐进下溢，原版断裂上限单独饱和。检查调用线程的就近偶数舍入和渐进下溢条件，不代替调用方修改浮点环境。
* `binding.inc` 和 `host.h.in` 提供可选 V2 扩展，连接现有世界、句柄、反馈及生命周期。只读检查也受原线程和句柄限制。独立原版工作进程不提供 D6N。内置 D6 以及没有安装此扩展的旧库不受本接口控制。
* `routes.cpp` 为四路由实际使用示例，`boundary.cpp` 与 `c11.c` 检查边界。普通刚体用 inspect，TreeWorld 只共用步长校验和既有构行转换，继续走树专用接口。物理帧四元数由 Bullet 变换矩阵还原，带符号原版帧应读取原版配对或描述符，不能从旋转矩阵反推其历史符号。

## 4090 复跑

```bash
set -euo pipefail
A=/home/ai/wangky/physics/D6Adapter
N=$A/precision-v2
tag=d6n-replay-$(date +%Y%m%d-%H%M%S)
R=$A/results/$tag
W=$A/build/$tag
mkdir "$R" "$W"
(cd "$N" && sha256sum --quiet -c SOURCE.sha256)
bash "$N/test.sh" "$R/final" "$W/final" normal
bash "$N/test.sh" "$R/checked" "$W/checked" sanitized
bash "$N/validate.sh" "$R" "$W"
```

validate.sh 复用已冻结的绝对输入路径，要求上轮原版、SDK、矩阵和顺序 21 构建可读。它会单独运行 `acceptance-v2/numeric/run.sh`，核对原始返回码 1 和所有 16 份基线摘要。任何文件改变或失败类型改变都必须复核，不能重新生成摘要来掩盖差异。修复数值之后应另建验收协议，保留本次无回归对照。

## 下一步

按上一轮归因，从质量、主惯量、质量倍率、逐行响应和系数计算精度入手，先建立独立高精度参考，再处理行更新、热启动与重启、积分和缓存捕获。双精度宿主下的原版 FP32 兼容仿真与高精度计算需要分别验证。不得将历史 X 轴诊断舍入用作共享刚体正式写回，不改变阈值或基线。
