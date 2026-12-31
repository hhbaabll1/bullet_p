# Windows x86-64 原生编译与后续验收

## 输入和依赖

目录为 work/step60/win，原源码在上一级 D6。只读输入包括 bullet/bullet3-master/src、bullet/bullet3-master/examples、bullet/PhysX D6 和 physx/include。上一级 frozen/model 中提供 model.urdf 与 reference.tsv。Python 需为 Windows x64，建议 3.12。

在本目录的 PowerShell 下执行以下命令。下载脚本在当前目录下核对 PyPI 官方 Windows wheel 的 SHA-256，解压到 tools，所有构建缓存均留在本项目内。

```powershell
python -B fetch.py "cmake==3.31.6" "ninja==1.11.1.4" "ziglang==0.13.0"
python -B build.py
python -B verify.py
```

默认只查看 CTest 注册清单和构建产物，每次写入独立的 accept-日期-进程号目录。原生执行另外要求该 Windows 环境允许这些测试程序运行。若需要组织签名，应在完成正式签名后核对签名与新哈希，并在获准运行的环境使用下列命令。

```powershell
python -B verify.py --run
```

每次执行单独保存 inventory.json、preflight.json 和 binaries.csv。正式运行才会写入 ctest.log、results.xml 和 report.json，程序会核对注册名、执行名、失败、错误、跳过和遗漏。正式应用为 build-simd/bin/*.exe。已安装工具链的开发者可直接打开 build-simd 中的原版 CTest 名单。不能依据文件计数或注册成功判定运行通过。

## 编译差异及可比范围

- 使用原版源码注册的 42 个无 SDK 测试，包含两项 MicroDuckLeftHip 和 6 项 1,536 步 --headless --check。另加冻结模型输入启用的 4 项 Stage2/Runtime。names.txt 保留加入模型前的初始 42 项名称。
- Zig 0.13.0 提供 Clang 18.1.6，目标为 Windows x64 GNU ABI。采用静态链接、FP32、-O2、-ffp-contract=off，CMake 直接引入四个 Bullet 库及 PhysX D6 原始 CMake。使用 -msse4.1、-mfma、-mxsave 以及原版 SSE 行内核开关，CPU 和操作系统需支持对应指令集。控制并发为 5。七个应用共用相同的 URDF 与 tinyxml2 解析器对象。
- px.py 仅在 private/abi 签出三份头文件的编译兼容改动。PxVecMathSSE.h 使用定长数组和 memcpy 访问 SIMD 槽位，保留原始无符号转换和比较。PxPreprocessor.h 让 Windows Clang 的 LLP64 布局检查采用原版 Windows long long 分支，保留偏移量等于 8 的断言。对齐声明复用原版 GNU 属性。PxWindowsTrigConstants.h 使用 alignas(16) 保留三角函数 SIMD 常量的 16 字节布局，添加编译期断言。abi.cpp 独立检查 64 位指针、4 字节 PxReal 以及三个类型的 16 字节对齐。完整改动见 logs/port.patch。
- 本轮 开发阶段的 build 标量配置缺少两种 SSE 选择器，另有两个缓存测试缺少 initializer_list 预包含，未作为正式结果。正式配置统一启用对应开关及头文件，不混用不同布局的对象。Windows Code Integrity 事件 3077 明确阻止运行未签名的 toolcheck.exe，系统返回 WinError 4551。保持 Windows 策略不变。Windows 原生 CTest 执行、图形交互、微软 vc143 配 PhysX Checked SDK 的 95+5+3 项仍需在具备相应条件的原生环境独立验收。Linux 和 Wine 结果应单列。
