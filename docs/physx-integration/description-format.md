# 公共描述格式与引用图 v1

此格式保存公共描述及类别模块的opaque payload；它不保存指针、PhysX对象、GPU资源或Bullet内部ABI布局。

## 稳定编号与扩展

类别分组：0x1001–0x1008普通八类关节，0x2001–0x2005 articulation/轴限位/驱动/摩擦/速度限位，0x3001–0x3004 mimic/tendons/loop，0x4001–0x4004接触/摩擦/torsion/mobility，0x5001–0x5004 custom/pulley/vehicle，0x6001–0x6006 particle/cloth/volume/cluster/node，0x7001–0x7003 FEM，0x8001–0x8002附件和跨域接触。确切名称见公共头；已有ID不可重排或复用。

对象域0–5依次world、rigid body、MultiBody link、particle、surface、volume。对象ID由应用分配，world是0；对象ID与constraint ID属于独立名字空间。同一MultiBody对象允许不同link引用，不能让相同对象ID对应不同domain。constraint references按ID解析，全图读取后再验证，允许用于闭环描述的引用图；创建顺序和类别特有的禁止自引用/拓扑检查由运行factory处理。

## 字节布局

所有整数槽为小端uint64；bool只能0/1；标量为IEEE-754 binary64，以`memcpy`转位模式，不reinterpret未对齐指针。link=-1编码UINT64_MAX，其余为非负32位索引。float读取不能表示的数值时拒绝，不截断或饱和。实际结构的padding和btScalar编译宽度不进入文件。

顺序：

1. 8字节ASCII魔数 `BTCXGR01`，u64 schemaVersion=1，u64 objectCount，u64 constraintCount。
2. objectCount个 ObjectRef：u64 id，u64 domain，u64 link。
3. 每个ConstraintDescription：u64 id，u64 category；u64 objectRefCount及ObjectRef数组；u64 constraintRefCount及u64引用ID数组。
4. frameA、frameB：各含u64 frameSpace、3个origin标量、按行排列的3×3 basis标量。
5. common：4个bool(enabled/collisionEnabled/outputForce/autoWake)，breakForce、breakTorque两个标量；对A、B依次写inverseMassScale、inverseInertiaScale。
6. 六轴（X/Y/Z/TWIST/SWING1/SWING2），每轴28个8字节槽：motion；limit lower/upper/restitution/bounceThreshold/stiffness/damping；drive position/velocity/stiffness/damping/maxEffort、springMode、effortUnit、enabled/freeSpin/outputForce；friction static/dynamic/viscous/legacy、useLegacy；envelope四参数；armature/maxVelocity。
7. u64 payloadVersion、u64 payloadByteCount及原始payload字节。非空payload必须有非零版本；具体类别模块负责解释和拒绝未知版本。

末尾不得有未消费字节。最多4096个顶层对象和4096个约束；单约束引用数最多4096，单payload最多1MiB，全图上限16MiB。越界计数、非法枚举/数值、非刚性frame矩阵、重复ID、缺失引用或截断均返回明确状态；destination保持原值。

改变字段顺序、单位或意义必须增加schemaVersion。`readBinary`当前只接受v1，不猜测旧版本；payloadVersion由类别独立维护。新增类别ID需要同步公共枚举、validator、factory与清单。不能把“成功解析通用payload字节”描述为“已经支持其物理功能”。

## 运行状态边界

row ownerId/rowId/accumulatedImpulse/lastStep是运行行合同；图codec保存构造描述，尚不保存每次求解的行缓存。后续类别模块要定义持续角、摩擦状态、腱拓扑及warmstart版本并放入明确的payload/状态记录，且由factory验证。当前适配器拒绝非零导入累计冲量，新的帧准备会清理MB缓存。对象销毁顺序：移除引用它的约束/operator，移出world，最后释放对象。

## 2026-11-18：普通刚体关节归档封装

公共 `BTCXGR01` v1 图布局保持不变。新增 `btPhysXOrdinaryJointArchive` 的封装：u64 魔数/版本 `0x325647534a544242`，u64 graphByteCount，原图字节；随后按图约束顺序，每条写 208 字节：u64 flags（bit0 enabled、bit1 disablePreprocessing、bit2 backend，其他位拒绝），binary64 minResponseThreshold，以及两端 actor→COM（每端3个origin+按行9个basis binary64）。计数/图仍受原合同限制，封装读取上限20MiB，末尾不允许附加字节。用显式 little-endian 与 memcpy，不保存内存布局。

Prismatic payload v1 为50字节：broken与limitEnabled各1字节，lower、upper、restitution、bounceThreshold、stiffness、damping各binary64。Revolute继续读取原v1的75字节；有已初始化角状态时写v2的92字节，在原payload后追加累计angle、lastWrapped两个binary64和initialized一字节。完整frame/common仍在公共图字段中；不得仅凭payload重建帧或端点。

此封装保存四类的关节持续状态、启用/断裂、actor偏置、TGS选项与backend；不保存整个world、刚体、外力和接触缓存。应用先恢复刚体q/v及配置，再用共享factory恢复，禁止在求解迭代中间capture。`readBinary`失败不改变目标，`restore`回滚本次新增关节，依赖引用按拓扑创建并级联移除。未知普通类别payload可传输，创建必须由已注册codec验证；“可存档”不代表已迁入其物理实现。续步测试见 `OrdinaryJointTgs_archive`。

Spherical 使用公共归档和类别 payload v1。其 50 字节依次为 broken 与 limitEnabled 各 1 字节，以及 yAngle、zAngle、restitution、bounceThreshold、stiffness、damping 各一项小端 binary64。类别 ID 沿用 `BT_CONSTRAINT_CATEGORY_SPHERICAL`。

D6 payload v2 包含标志、角驱动配置、improved SLERP、六轴模式、七项限位、棱锥 Z 界和长度尺度、六个驱动槽、目标姿态/速度以及扩展 twist 半球。标量为小端 binary64。Gear/Rack payload v2 共 41 字节。第一字节记录断裂、相位初始化和两个引用槽，再写 ratio 及两组 previousAngle/cumulativeTravel 共五个 binary64。非空引用按槽顺序放在 m_constraintReferences。共同归档布局保持兼容。v2 保留为三类内置格式，其他版本可由已注册旧 codec 解释。

RackAndPinion 当前写类别 payload v3，共 57 字节。原 v2 的 41 字节保持原布局，尾部追加有符号齿条位移和有符号累计角相位两个小端 binary64。两项对应源版 px 与 vangle。v2 仍可读，缺少的缓存从零开始，两个坐标引用有效后按原始角状态和当前几何重建。Gear 仍写 v2。普通归档的外部 graph 版本保持不变。

## Articulation 步间状态归档

`btPhysXArticulation` 归档使用八字节版本标识 `BTPXART1` 至 `BTPXART5`。各版本共用下列基础布局。整数为小端 u64，标量为小端 IEEE binary64。变换按三项位置、九项行序旋转矩阵写入，向量仅写三个分量。

| 段 | 布局 |
|---|---|
| 头部 184 字节 | 魔数、树 ID、固定基座标志、link 数、关节 DOF 数、根 actor 世界位姿、根 COM 线速度、根角速度 |
| 每 link 384 字节 | 父索引加 1（根为 0）、内部关节类型、六轴 motion、父 actor 关节帧、子 actor 关节帧、COM 局部位姿、质量、三个主惯量 |
| 每 DOF 16 字节 | 按树内活动 DOF 顺序的关节位置、关节速度 |

| 版本 | DOF 段之后的数据 |
|---|---|
| `BTPXART1` | 基础布局 |
| `BTPXART2` | 每 link 一个球形姿态残余向量 |
| `BTPXART3` | 残余标志及可选残余向量，显式入树关节参数条数及记录 |
| `BTPXART4` | 版本 3 的布局，再写 Mimic、固定腱、空间腱三个有序记录段，至少含一个耦合 |
| `BTPXART5` | 版本 4 的布局。允许三个耦合段均为空，版本标识同时启用原生关节默认值 |

版本 3 至 5 的参数记录按 link 索引顺序保存。每个记录包括 link 索引、关节级摩擦系数，以及公共轴顺序下的六个轴参数。每个耦合段以记录条数开头。隐式默认参数由模式语义提供，显式记录保留逐关节覆盖。版本 1 至 4 恢复为兼容模式，新建树默认写版本 5。

根的关节字段为默认 `FIX`、全锁定和两个单位帧。树内拓扑、类型、帧和状态全部验证后才更新目标。恢复时重建 COM 关节帧、DOF 映射及 link 派生状态。它与普通关节的图协议复用二进制原语，使用各自的版本标识。 [原生默认参数](articulation-native-acceptance.md)
