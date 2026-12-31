# Physx&D6 分支使用指南

当前分支提供独立的 **D6Adapter 22.5 Linux x86_64 SDK**，同时保留了 bullet_p 的内置求解流程和原有 1.9 接口。项目目录中的代码用于开发和复核。直接使用外部 D6 时，从下方的 SDK 入口开始。

[六条流程与实测示例（Word）](docs/physx-integration/03-约束求解流程与使用指南.docx)　[外部接口及构建说明](D6Adapter/sdk-22.5/README.md)　[22.5 验收记录](D6Adapter/constraint-order-v2/HANDOFF.md)

| 场景 | PGS 处理 | 迁入的 PhysX CPU TGS 处理 |
|---|---|---|
| 内置混用 | Bullet 原生行 | 迁入约束行 |
| 内置全 TGS | 无 | 全部受测关节与接触 |
| 外部方式一 | 外部 D6 和 Bullet 原生行 | 无 |
| 外部方式二 | 无 | 外部 D6 和迁入约束 |
| 外部方式三 A | 外部 D6 和 Bullet 原生行 | 迁入约束 |
| 外部方式三 B | Bullet 原生行 | 外部 D6 和迁入约束 |

### 从分支运行四条外部 D6 路由

```bash
git clone --branch 'Physx&D6' --single-branch https://github.com/hhbaabll1/bullet_p.git
cd bullet_p
bash D6Adapter/sdk-22.5/verify.sh
```

脚本在新的临时目录校验 SDK、编译示例并运行 6 项 CTest 和四路数据检查。无需下载服务器上的历史构建目录。运行环境、接入点和复核范围见 [SDK 说明](D6Adapter/sdk-22.5/README.md)。

### 独立构建宿主并验证内置混合与全 TGS

在仓库根目录使用 Linux、CMake 和 C++ 编译器。下列路径不需要外部 D6 插件，也没有启用独立 PhysX SDK 对照。

```bash
set -euo pipefail
out="$(mktemp -d)"
cmake -S . -B "$out" -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_BULLET3=OFF -DBUILD_BULLET2_DEMOS=OFF -DBUILD_CPU_DEMOS=OFF \
  -DBUILD_EXTRAS=OFF -DBUILD_UNIT_TESTS=ON -DUSE_DOUBLE_PRECISION=ON \
  -DBUILD_PHYSX_SCENE_GEOMETRY=ON
cmake --build "$out" --target Test_PhysXThreePath --parallel 6
ctest --test-dir "$out" --no-tests=error -R '^PhysX(ThreePath|Complex)_' --output-on-failure
```

以上选集检查 47 项宿主用例。关节和接触的后端需要分别配置。纯 Bullet 求解仍然可用，兼容的迁入刚体关节也允许选择 Bullet 后端。更多用法见 [宿主接手记录](docs/physx-integration/HANDOFF.md)。

---

## 历史版本 1.9 的入口与构建记录

以下说明保留早期接口、示例及回归基线。旧版 CMake 工程用于复核 1.9，22.5 的当前入口见上文。

本分支以原有 `main` 快照 `fc5e1ad` 为基础。仓库根目录保留 `bullet_p` 宿主工程。独立的 [D6Adapter 1.9.0](D6Adapter/README.md) 使用单独的 CMake 工程和外部构行库。只使用宿主内置约束时无需加载外部 D6。

### 阅读入口

- [PhysX 迁入与接手记录](docs/physx-integration/HANDOFF.md) · [测试指南](docs/physx-integration/TESTER_GUIDE.md) · [多约束场景示例](test/TesterBenchmarkTemplate/README.md)
- [约束合并实现与验收](docs/physx-integration/01-约束合并实现与验收.docx) · [五种求解用法](docs/physx-integration/02-五种求解用法.docx)
- [外部 D6 验收报告](D6Adapter/docs/STEP13.md) · [高级功能与限制](D6Adapter/docs/STEP10.md) · [验收数据摘录](D6Adapter/results/step13-20261215-094250Z-verified/)

| 示例 | 外部 D6 | Bullet 原生约束 | 迁入 PhysX 约束 |
|---|---|---|---|
| [两方 PGS](D6Adapter/examples/pgs.cpp) | PGS | PGS | — |
| [两方 TGS](D6Adapter/examples/tgs.cpp) | TGS | — | TGS |
| [三方 A](D6Adapter/examples/three.cpp) | PGS | PGS | TGS |
| [三方 B](D6Adapter/examples/three.cpp) | TGS | PGS | TGS |

迭代由宿主的 Bullet SI 和迁入的 PhysX CPU TGS 按路由执行。外部原仓 TwoPhasePGS 用于独立对照。提交包含源码、测试、文档与选定验收数据。预编译库、构建树、完整验收包和原始实验工作目录保留在原环境中。

### 从本分支独立构建 D6 构行库

适配器会检查源码、构建和安装目录是否位于只读依赖中。在 Linux 上从本仓库根目录执行以下命令，把适配器源码导出到单独的临时目录。需要 CMake 3.21 以上及兼容的 C++11 编译器。

```bash
set -euo pipefail
HOST="$(git rev-parse --show-toplevel)"
cd "$HOST"
W="$(mktemp -d)"
echo "$W"
git archive --format=tar HEAD D6Adapter | tar -xf - -C "$W"
git clone https://github.com/joesalanjoset-jpg/physx-bullet.git "$W/D6"
git -C "$W/D6" checkout --detach c5565bdba89be4ca04ba24e51b066f710b6dd704
cmake -S "$W/D6Adapter" -B "$W/prep" -DCMAKE_BUILD_TYPE=Release \
  -DD6_ROOT="$W/D6" -DBULLET_P_ROOT="$HOST" \
  -DD6_BUILD_ADAPTER=OFF -DD6_BUILD_EXAMPLES=OFF
cmake --build "$W/prep" -j4
ctest --test-dir "$W/prep" --output-on-failure
```

上述命令只构建外部构行库及相应测试。完整适配器还需准备与 `D6_PRECISION` 相符的宿主构建，并在新的构建目录配置 `BULLET_P_BUILD`。请核对 [依赖文件摘要](D6Adapter/cmake/Inputs.cmake) 与 [CMake 校验](D6Adapter/CMakeLists.txt)。编译环境不同可能导致静态库摘要变化。各阶段文档中的绝对路径是原始实验环境记录。
