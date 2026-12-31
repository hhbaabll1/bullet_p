# Linux 独立客户端

示例只依赖 SDK、Linux 编译工具及系统库。SDK 目录下保留 tree/install、public2/install、batch/install 和 deps。用 Linux tar 解压以保留共享库链接和工作进程执行位。每个构建目录只选择一种安装配置。一个程序只链接一套宿主动力学库和一种 btScalar 精度。

## 编译、选择配置与运行

在 SDK 根目录运行，此处应能看到 client、tree、public2、batch 和 deps。建议使用 x86-64 Linux、与 SDK 匹配的 GNU C++ ABI、CMake 3.21 或更高版本，以及支持 posix_spawn_file_actions_addclosefrom_np 的 glibc。使用不同工作目录可以重复验证，不修改 SDK。

```bash
sdk=$(pwd -P)
work=$(mktemp -d)
for p in tree public2; do
  cmake -S "$sdk/client" -B "$work/$p" -DCMAKE_BUILD_TYPE=Release \
    -DPACKAGE_ROOT="$sdk" -DD6_PROFILE="$p"
  cmake --build "$work/$p" --parallel 4
  ctest --test-dir "$work/$p" --output-on-failure -V
done

provider="$sdk/tree/install/lib/libD6Build.so.2"
for route in 1 2 3A 3B; do
  "$work/tree/mixed_float" "$provider" "$route"
done
"$work/tree/routes_double" "$provider" 3 3 1
"$work/tree/closed_double" - 3 0 1
"$work/tree/drive" "$sdk/batch/install/lib/libD6Prep.so.1.0.0"
"$work/tree/loads" "$sdk/batch/install/lib/libD6Prep.so.1.0.0"
```

tree 是整世界的性能验收配置。public2 是公共构行与转换专项配置，使用该配置时将上方的 tree 路径换为 public2。两者都从配置文件取得 D6B::Host_float 或 D6B::Host_double，按相同接口创建关节。运行时给 api.open 传入配套构行库的绝对路径。D6O::Original、独立工作进程和构行库需配套使用，独立进程固定为 FP32，不能将其句柄传给宿主。

## 四种路由

[mixed.cpp](mixed.cpp) 以动态刚体 A 为共享体，外部 D6 电机连接世界与 A。程序通过 d6x_host_query 获得函数表，打开提供者并申请会话，通过 capabilities 获取路由对应的 backend。在 d6x::World 上注册其他约束，再用 host.create 创建 D6。逐步施加不同外力，通过 host.step 推进，读取反馈和速度，最后按依赖顺序释放对象。

| mixed 参数 | routes 参数 | 外部 D6 | A 与 B | A 与 C |
|---|---:|---|---|---|
| 1 | 1 | Bullet PGS | Bullet Point2Point | 无 |
| 2 | 2 | 迁入的 PhysX TGS | 无 | 迁入的 Fixed |
| 3A | 3 | Bullet PGS | Bullet Point2Point | 迁入的 Fixed |
| 3B | 4 | 迁入的 PhysX TGS | Bullet Point2Point | 迁入的 Fixed |

[routes.cpp](routes.cpp) 沿用性能专项的受载场景。routes_float 和 routes_double 参数依次为构行库、数字路由、策略、重复次数。策略 1 用高级准备和 host.step。路由 1、3 还支持双阶段策略 2 与速度重启策略 3。程序逐帧断言三类约束的实际冲量、行数、交错轮数和准备次数，仅对当前路由中实际存在的对象作判断。输出 CSV 中第 6 至 8 列是 Point2Point、Fixed、D6 的峰值冲量，第 11 列是交错轮数。closed_float 和 closed_double 使用策略 0，替换为内置 D6，未链接外部 D6 适配器，构行库参数位置填短横线。

## 公开 ABI 和独立求解器

- [drive.c](drive.c) 使用 C11，通过 D6X_EXT_ORIGINAL 取得原版独立求解接口。四步中途反转目标，检查状态、反馈、实际阶段冲量和种子掩码。
- [loads.cpp](loads.cpp) 核对过程间批量施力的包边界、合法前缀和连续运行。client_c 使用已安装的旧式 C 行接口，另有 [raw.c](raw.c) 仅调用 V2 的原始构行。
- [boundary.c](boundary.c) 用原版进程和四条宿主路线检查版本、长度、短缓冲区的输出保护、零行、浮点边界、缺库、错误提供者、未知选项、旧会话与重复销毁。[legacy.c](legacy.c) 与 [invalid.c](invalid.c) 只生成测试插件，不更改配套构行库。独立程序 reload 只链接系统装载器，连续两轮重载客户端及提供者，以 RTLD_NOLOAD 验证解除映射，并确认子进程退出后已回收。
- [host_guard.cpp](host_guard.cpp) 在每条路由和两种宿主精度下验证能力拒绝、回调期重入拒绝、活关节固定会话、异常步长、单步行数、反馈和传递的冲量。宿主为静态链接，宿主测试只卸载动态提供者。数值转换可接受可表示的极小非零值，步长必须是正规正数。这里对精度边界的断言不能替代完整的物理轨迹和逐行误差报告。

全部测试无需下载源码或调用服务器上的原始项目。每种安装配置有 45 个注册测试，其中原版独立进程测试复用同一套 batch 库，不应将两次运行计为不同后端。
