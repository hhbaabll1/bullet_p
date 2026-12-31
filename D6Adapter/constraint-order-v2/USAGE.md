# D6Adapter 22.5 · 约束注册顺序

本包适用 Linux x86_64 和 C++17。继续使用同包内的 D6 构行插件。通过 D6B::Host_double 或 D6B::Host_float 链接配套的静态宿主。新接口在 `<d6order/scope.hpp>`，已有程序需重新链接。默认不启用。

## 独立验证

在解压目录执行以下命令。D6_ORDER_OFF 是示例重放历史结果的开关，只影响客户端示例。

```sh
unset D6_ORDER_OFF
sha256sum --quiet -c SHA256SUMS
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 3
ctest --test-dir build --output-on-failure
python3 check.py build
```

四个场景程序均使用双精度宿主。four 是 22.4 的正式平移场景，far 包含远距离、细微世界锚点以及切换，order4 与 order16 是独立的 4+2 和 16+8 对照。contract_double 与 contract_float 测试同类关节的各种排列及错误处理。运行示例前请保留约 200 MiB 可用空间。

## 典型调用

先完成世界、刚体、D6 和其他约束的正常注册。取外部 D6 的实际 btTypedConstraint 指针。示例 four.cpp 在 rows.create 成功后立即读取 sim.getConstraint(sim.getNumConstraints()-1)，因此可捕获该次刚注册的外部 D6。该指针不等于关节句柄。

```cpp
#include <d6order/scope.hpp>
// sim 是已绑定的 d6x::World。以下示例中只有这三条关节。
std::vector<d6order::Key> keys{
    {d6Constraint, 101}, {&point, 102}, {&fixed, 103}
};
{
    d6order::Scope stable(sim, keys);
    // 使用原有步进入口，仍须核对返回值。
    const auto rc = host.step(worldHandle, &tick, sizeof tick);
    // 正常时 stable.counts.stale == 0。
}
```

编号来自场景关节的持久标识。同一关节跨注册顺序、保存恢复以及进程重建时应使用同一编号。编号必须唯一且非零。请勿将指针、注册次序、向量下标或临时分配句柄直接当作跨场景编号。键列表的传入顺序不影响结果。希望复现历史正序时，按该正序的逻辑关系依次分配编号。

| 使用方式 | 需覆盖的关节 | 原步进 |
| --- | --- | --- |
| 一 | 外部 D6、Bullet 原生 | D6V.step 或允许的 D6Z.step |
| 二 | 外部 D6、迁入的 PhysX | D6X.step |
| 三 A | PGS 的外部 D6、Bullet 原生、迁入的 PhysX | 原双阶段入口并启用 D6T_INTERLEAVED |
| 三 B | TGS 的外部 D6、Bullet 原生、迁入的 PhysX | D6X.step |

示例代码用三 B 入口。其他路线替换为自身原有步进调用，详见 four.cpp 中的 Driver::run。坐标接口 d6space::Origin 与耦合预处理 d6block::Scope 可继续按既有合同搭配使用。

## 约束与生命周期

- 作用域构造时必须覆盖该世界当前全部注册关节，包括未启用的关节。接触流形不在列表内。缺项、多项、空指针、其他世界的指针、重复指针、零编号或重复编号会在步进前抛出 std::invalid_argument。构造失败不会覆盖上层作用域。
- 使用同线程同步步进。作用域允许嵌套，最内层生效。世界、关节及映射必须在作用域期间有效。拓扑固定时可以复用作用域。增加、移除、销毁重建或切换后端导致注册表变动时先退出作用域，更新映射，再建立新的作用域。不要在求解回调中改拓扑。
- 每次使用时检查列表。若发现注册表与快照不同，该阶段退回原注册顺序并增加 stale，调用方应将这一步视为未获得顺序保证。计数器 islands、discrete、mixed 分别反映分岛、独立 Bullet 求解批次、混合世界输入的读取。计数只作诊断。
- 编号决定交给宿主的约束输入顺序。分岛、岛内排序、TGS 动态对优先和约束内部行序仍由原求解器管理，编号不保证成为最终行号。
- 该合同针对物理对象、步长、求解设置、初态和负载一致，仅关节注册排列不同的测试。不承诺刚体创建顺序、接触生成顺序、随机种子、运行时拓扑变化或不同平台下的任意系统逐位相同。
