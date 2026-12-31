# 步进中的 C++ 分配次数

独立构建，避免计数影响正式性能曲线。需要相邻的 `routes/fixture.cpp` 和两个安装树。推荐在 routes 正式运行后执行，以便额外核对未插桩进程的物理散列。

```bash
bash allocation/build.sh "$W/allocation" "$W/tree" "$BASE_TREE"
taskset -c 2 bash allocation/run.sh "$R/allocation" "$W/allocation"
```

构建脚本从原场景复制生成 `instrumented.cpp`，核对三种步进调用并插入计数开关。施力之后、调用世界步进之前打开，返回立即关闭。创建、加载、外部读取、断言和销毁均在计数区间外。只计当前线程上解析到探针全局 C++ `operator new` 的成功分配，含数组、对齐及不抛异常版本。不能覆盖 C 分配、未经过这些符号的自定义分配器、其他线程或模块内部独立绑定的分配。此数据反映世界步进合计，不能直接归因给某个函数。

每个配置各自重建 5 个世界，每个世界 40 帧。`frames.csv` 保留每帧计数，`comparisons.csv` 取第 9 至 40 帧的每帧均值及范围，`saved_calls` 和 `saved_bytes` 是旧版减新版，正值表示减少。字节数为请求量，与峰值驻留内存意义不同。`summary.json` 分列无外部关节、外部关节两组和物理一致性检查。若同级存在 `routes/points.csv`，另核对各配置的位置速度散列。
