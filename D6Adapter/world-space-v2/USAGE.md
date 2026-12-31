# 四路空间平移接口

Linux x86_64，C++17。与顺序 22.3 的宿主及构行库配套。本次新增 `<d6space/origin.hpp>`。接口默认由应用显式使用，不改变已有世界的坐标解释。

## 安装包自测

在解压目录执行以下命令。

```sh
sha256sum --quiet -c SHA256SUMS
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 3
ctest --test-dir build --output-on-failure
python3 check.py build
```

`four.cpp` 是标准三刚体场景。查看 `World` 构造、`Driver::run` 和 `run` 中的坐标读取。`far.cpp` 是大坐标、高精度世界锚点、后端切换示例。`contract.cpp` 提供单、双精度宿主的输入和错误处理测试。四路完整矩阵使用双精度宿主，保留原生浮点 TGS 的独立开关。CMake 目标为 D6B::Host_double 或 D6B::Host_float。构行动态库使用同包 D6B::Provider。

## 接入步骤

1. 建立场景时，选取靠近活动物体的参考点，整个世界使用同一个固定原点。可以从尚未加入世界的参考刚体调用 `d6space::Origin::at(a)`。外部坐标若来自双精度数据，优先直接传入 Point。
2. 将全部动态、静态、运动学刚体及世界空间的锚点编码到该坐标系。COM 帧、Actor 帧、速度、角度、局部枢轴、质量、冲量和向量力保持原值。
3. 沿用实际后端的创建、准备和步进方式。物理世界持续保存局部状态。仅在应用边界还原绝对坐标。

以下片段中的 b 是未入世界且无 motion state 的刚体，appJoint 是用应用坐标描述的新关节，端点 0 是世界锚。

```cpp
#include <d6space/origin.hpp>
const d6space::Origin origin({1048576., -655360., 393216.});
origin.place(b, {1048576.125, -655360.375, 393216.625});
sim.addRigidBody(&b, 1, 0);  // 示例关闭碰撞
// 绑定真实端点句柄后，使用双精度绝对锚点。
d6space::Anchors anchors{};
anchors[0] = d6space::Point{1048576.125 + 1./65536, -655360.375, 393216.625};
auto local = origin.joint(appJoint, anchors);
// 传 local 给 rows.create 或 host.update。正常推进后读取位置。
auto worldCOM = origin.position(b);
```

| 方式 | 外部 D6 | 同伴约束及步进 |
| --- | --- | --- |
| 一 | D6X_PGS | Bullet 原生，D6V.step 或适用的 D6Z.step |
| 二 | D6X_TGS | 迁入的 PhysX，D6X.step |
| 三 A | D6X_PGS | 两类同伴，D6T_NATIVE 加 D6T_INTERLEAVED |
| 三 B | D6X_TGS | 两类同伴，D6X.step 由宿主交错 |

## 坐标合同

- `place` 用双精度绝对 COM 点初始化当前位置及插值位置，适用于新物体。已有变换且插值不同的物体可改用一次 `importBody`。两者均要求物体尚未加入世界且无 motion state。使用自定义 motion state 时，其读写也应在同一局部坐标系中，转换点用 local、absolute，转换变换用 localTransform、worldTransform。
- 固定世界端点即使仍用默认帧标签也按世界帧处理。绑定了刚体的端点仅在标签为 D6X_FRAME_WORLD 时做平移。若输入已经先压成大坐标 float，缺失的低位无法恢复，请在转换前保留 double 并传入 Anchors。
- 保留原始应用描述供后续修改。host.get 返回的内部数据、局部坐标的归档和相同原点下的已编码描述不可再次平移。保存时在外部记下原点，恢复时配对使用。后端切换不移动原点，不重新提交关节。不要在一个世界内对不同物体分别选原点。
- 原生 Bullet API 读出的坐标仍为求解空间坐标。用 position 或 absolute 获取双精度应用位置，worldTransform 的输出受 btScalar 宽度限制。世界空间的接触点、查询、运动学目标等由调用方一致转换。不要给速度、法线或力矩加平移。
- 这个接口处理整个场景的共同平移。它不自动在运行中更换原点，也无法消除场景内部跨度过大造成的精度损失。
