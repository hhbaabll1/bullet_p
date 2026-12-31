"""Evidence policy, separate from measurements. IDs are proof keys in evidence.csv."""
def yes(keys,why):return '受测通过',keys,why
def partial(keys,why):return '部分',keys,why
def no(why):return '不适用','',why
def later(why):return '另阶段','',why
def pending(why):return '未验','',why

# These are common raw-row checks, NOT a claim of per-joint trajectories on every route.
C = {
 'C01':('cases:free cases:axes parameters','自由默认值、六轴掩码、729 组在线更新及非法重叠'),
 'C02':('cases:neg parameters signed objects','17 份非法输入与 setter 拒绝，检查更新时旧对象保留'),
 'C03':('frames objects public_rows','静态、世界、质心移位、旋转和锚点投影'),
 'C04':('frames backend_kinematic objects','双端换序、动静、世界端点和运动学端点'),
 'C05':('cases:half cases:ext signed frames life_recovery','双符号质心、扩展角、半圈歧义拒绝和同构恢复'),
 'C06':('cases:axes joint_rows','逐轴锁定、组合和换序'),
 'C07':('cases:axes cases:singular joint_rows','角锁掩码和单摆轴边界'),
 'C08':('cases:interval cases:neg cases:radii','区间、零宽、分轴和径向并用'),
 'C09':('cases:radii h:PhysXDistance-rows','距离与区间组合'),
 'C10':('cases:radii h:PhysXDistance-rows','方向退化、尺度与临界边界'),
 'C11':('cases:ext h:PhysXExtended-rows','扩展与短路径扭转'),
 'C12':('cases:swing cases:singular h:PhysXAngularLimit-rows','圆锥与单摆轴分支'),
 'C13':('cases:pyr cases:neg h:PhysXPyramid-rows','摆动棱锥和非法组合'),
 'C14':('cases:interval backend_oracle oracle* h:PhysXLimit-boundary','硬限位，原仓 PGS 的阈值及反弹另核'),
 'C15':('cases:interval cases:radii cases:soft h:PhysXAngularLimit-rows','柔顺区间、距离和角限位'),
 'C16':('cases:soft cases:singular','临界上下和单轴退化'),
 'C17':('cases:axes joint_rows parameters','线性驱动及锁限组合'),
 'C18':('cases:drive cases:neg parameters','三种角驱动模式、失效槽和非法数'),
 'C19':('cases:drive h:PhysXAngularDrive-rows parameters','独立与共享槽，驱动锁掩码'),
 'C20':('cases:drive joint_rows h:PhysXAngularDrive-rows','扭转与摆动并用及锁定'),
 'C21':('cases:drive cases:half h:PhysXSlerpPreprocess-rows','SLERP、锁轴与大角'),
 'C22':('cases:drive cases:half h:PhysXAngularDrive-rows','反号等价目标和速度目标'),
 'C23':('joint_rows backend_oracle oracle*','加速度与力弹簧，原仓 PGS 系数另核'),
 'C24':('cases:caps joint_rows backend_time','力限和冲量限、时步变化'),
 'C25':('joint_rows life_feedback','输出行掩码与驱动保留'),
 'C26':('row_mixed h:PhysXMassScale-rows cache_lifecycle','双端倍率和混合质量响应'),
 'C27':('cases:singular h:PhysXD6SingularAudit-shader','单轴临界和着色器对照，完整轨迹另见 H03')
}
P={
 'P01':('t:families t:c_contract cases:caps raw','七入口最大容量、短缓冲、满 20 行'),
 'P02':('public_rows frames raw','源行雅可比与锚点'),
 'P03':('multi objects cache_lifecycle','同一物理子步次数及状态更新、切换失效'),
 'P04':('cases:free cases:neg multi h:PhysXZeroRows-adapter','合法空批次和拒绝分离'),
 'P05':('t:projection t:policy_oracle h:PhysXZeroRows-selection','可省略等式、保留和反馈回映'),
 'P06':('cases:interval h:HistoryCertificate h:PhysXOpposedLimits-semantics','PGS 保留两行，约简仅在独立 MLCP 准入'),
 'P07':('t:policy_oracle policy_host','Legacy'),
 'P08':('t:policy_oracle policy_host','SortOnly'),
 'P09':('t:projection backend_geometry','HardOrthogonalize'),
 'P10':('t:projection h:PhysXSlerpPreprocess-rows','ImprovedSlerp'),
 'P11':('t:projection cache_matrix','活动行与转置回映，8 份计划不授予跨步逆映射'),
 'P12':('backend_guards backend_oracle oracle*','响应、无效系数及反例'),
 'P13':('backend_guards backend_oracle oracle* r:PhysXPGSSmallScaledResponse','极小正响应开关'),
 'P14':('backend_guards backend_oracle oracle* h:PhysXSmallSpring-coefficients','小刚度、阻尼和响应分别验证'),
 'P15':('backend_time backend_oracle oracle*','初速、限幅、CFM、偏置和弹簧系数'),
}
K={
 'K01':('phase_audit life_feedback cache_lifecycle','阶段快照及失败后的可见性'),
 'K02':('t:projection corpus cache_matrix','基底回映和矩形变换'),
 'K03':('cache_routes cache_matrix','无注入观察和首步'),
 'K04':('cache_routes cache_lifecycle','后端、步长、布局和端点准入'),
 'K05':('cache_routes cache_lifecycle','非单位倍率额外许可'),
 'K06':('cache_basis cache_matrix','混合预处理及来源失配'),
 'K07':('cache_basis cache_matrix','准备行布局和维度变化'),
 'K08':('cache_basis cache_matrix','秩、条件数 256 和残差门限'),
 'K09':('cache_worker cache_lifecycle','移动基底许可和姿态失配'),
 'K10':('cache_basis cache_worker cache_matrix','移动混合基底与投影失配'),
 'K11':('cache_lifecycle life_rollback life_recovery','只发布提交历史，恢复冷启')
}
CONTACT=['ContactBridge','ContactNumerics','KinematicContact','TorsionalContact','ContactMotion',
         'AnisotropicContact','AnisotropicRolling','GyroscopicContact','TopologyGuard']

# Reference evidence applies to the independent column only. A stage-specific
# failure does not imply failure of the host variants using other solvers.
SDK={
    'C02':'ParameterNormalization', 'C10':'RadialActivation', 'P03':'LatePreparation',
    'P13':'SmallScaledResponseOracle', 'S02':'P2PPhase P2PResult',
    'S04':'ImmediateState-states ImmediateState-trajectory', 'S05':'VelocityOrigin-early VelocityOrigin-trajectory',
    'S06':'RestartCoupling-phases RestartCoupling-trajectory RestartCoupling-budgets',
    'S08':'StoredImpulseOracle StoredImpulseOracle-native',
    'S09':'IslandCoexistence IslandPreflight', 'S10':'KinematicAnchor',
    'K01':'ImpulseSnapshot','K02':'ImpulseReuse','K03':'AutoCache','K04':'WarmStart','K05':'ScaledWarmStart',
    'K06':'MixedWarmStart','K07':'PreparedWarmStart','K08':'PreparedBasisChange','K09':'MovingWarmStart',
    'K10':'MovingMixedCache','K11':'AutoCache', 'L03':'ForceFeedback','L04':'FeedbackSnapshot',
    'L05':'Breakage','L06':'Breakage','H02':'ImmediateState-trajectory VelocityOrigin-trajectory',
    'H03':'NearSingular'
}
def classify(k,r):
    state,keys,detail=decide(k,r)
    if r=='O' and k in SDK:
        keys+=' '+' '.join('s:PhysXPGS'+x for x in SDK[k].split())
        detail+='。SDK 原仓直跑另核，未以直跑替代外部进程逐项验证'
    return state,keys,detail

def decide(k,r):
    orig=r=='O'
    si=r in ('1','3A')
    tg=r in ('2','3B')
    route='hooks_'+r+' objects' if not orig else 'o:lifecycle'
    live='prepare'+r+'*' if not orig else 'o:fp32'
    phase={'O':'o:fp32','1':'one_p2p one_p2p*','3A':'cross_restart cross_exchange'}.get(r,'tgs_exchange')
    if k.startswith('I'):
        if k=='I01':return partial('raw t:families '+route,'七族原库逐行对照。按路由逐翻译单元禁用与链接追踪未全做')
        if k=='I02':return partial('o:isolation' if orig else 'loader '+route,'工作进程与宿主分离。该记录未覆盖模块关闭时所有旧应用')
        if k=='I03':return partial('raw rows:float rows:double parameters '+route,'构行 FP32，宿主含双精度。原版工作进程无 FP64 世界，未逐路穷举溢出')
        if k=='I04':return partial('o:isolation o:lifecycle t:families t:c_contract '+route,'错误 ABI、短容量和重载。未逐路破坏动态库文件')
        return partial('o:isolation h:HistoryGuards '+route,'能力与真实路由已检查。未在每路同时替换两个提供者')
    if k in C:
        keys,scope=C[k]
        part=orig or k in ('C23','C27') or (tg and k=='C14')
        if k=='C25' and not orig:keys+=' events'+r+'*'
        return (partial if part else yes)('raw '+keys+' '+route,
            scope+('。构行使用同源独立库，独立世界只抽查代表场景' if orig else '。共享构行与路由实跑分别验证，不等同于逐组合轨迹'))
    if k in P:
        keys,scope=P[k]
        if k=='P06' and orig:return yes(keys+' h:HistoryUserScene','合格矩阵对向行约简与 PGS 双行。Newton 失败另见 H05')
        if orig:
            return partial(keys+' o:fp32','同源准备对照与独立世界样例。'+scope+'。未对全部独立进程输入逐项采集')
        if tg and k in ('P12','P13','P14','P15'):
            return partial(keys+' backend_geometry tgs_projection '+live,'宿主 TGS 另算行响应。原版 PGS 参数对照不能证明 TGS 系数逐项等价')
        return yes(keys+' '+live,scope+'。按高级对象通道验收，仅当步映射与跨步复用分开')
    if k=='P16':
        if tg:return no('该路外部 D6 走 TGS')
        return yes('o:fp32' if orig else 'row_mixed backend_guards '+route,'各自 SI 行装配和写回，测试未把宿主准备顺序当成原版调用顺序')
    if k=='P17':return yes('tgs_projection tgs_exchange backend_geometry '+live,'由迁入 TGS 更新目标和响应') if tg else no('外部 D6 不走 TGS')
    if k.startswith('S'):
        j=int(k[1:])
        if tg and j not in (7,9,10,11):return no('原版两阶段 PGS 专属语义。TGS 执行自身的位置和速度迭代')
        if j==1:return partial(phase+' r:PhysXPGSSolverPairing','源版错配守卫。宿主显式双阶段沿用自身的调度')
        if j==2:
            if orig:return yes('o:lifecycle o:fp32','专用 P2P 接受，同组裸 P2P 拒绝后重试')
            return yes(phase+' '+route,'宿主直接使用原生对象，包装对象只用作独立原版参照')
        if j==3:return yes(phase+' '+('o:time' if orig else 'backend_time phase_transition'),'位置和速度分开计数，共用物理步长')
        if j in (4,5,6):return yes(phase+' phase_oracle phase_oracle* phase_transition','阶段运动快照、总冲量与重启。三 A 只撤销 D6 自身贡献')
        if j==7:return partial(phase+' row_mixed h:PhysXMassScale-phases','质量响应已核，算时对照另属顺序 20')
        if j==8:return yes(phase+' row_vector row_stored stored* r:PhysXPGSStoredImpulse','差分只作用于 D6 的 PGS 行。严格连续差异另见 H02')
        if tg:return partial('contact_routing backend_kinematic contact'+r+'*','TGS 平台与接触已测。未按原仓 PGS 的分岛、陀螺和许可合同逐项复刻')
        if orig:return partial('o:extras o:fp32 r:PhysXPGSGyroscopic','独立运动与接触许可。未按全部拓扑逐一切换')
        return yes('contact_islands contact_friction backend_kinematic '+('cross_endpoints ' if r=='3A' else 'one_policy ')+'contact'+r+'*','合岛、平台与旋转场景。三 A 共用交错预算')
    if k in K:
        keys,scope=K[k]
        if orig:return partial('o:fp32 cache_worker '+keys,'原版单精度工作进程用于对照。'+scope+'。部分边界在独立代数测试中覆盖')
        key2={'1':'one_seeds','3A':'cross_seeds','2':'tgs_projection','3B':'tgs_projection'}[r]
        return yes(keys+' '+key2+' seed'+r+'*',scope+'。宿主动态刚体范围。TGS 仅注入物理步起点，不推及 link 或接触自身热启')
    if k[0]=='F':
        j=int(k[1:])
        if orig:return (partial if j==9 else yes)('o:extras r:PhysXPGS'+CONTACT[j-1],'独立冷接触。原仓直跑验证限制，进程复核 13 个接受和 9 个拒绝场景')
        if si:
            return (partial if j==9 else yes)('contact_boundary contact_friction contact_islands contact'+r+'*','扩展 SI 接触要求冷重启。滑动各向异性不可叠加非零传送带。三 A 未同时开启 TGS 接触与 CPU 场景')
        if j in (6,7,8):return pending('本批 TGS 专项未提供与原版对应的独立各向异性或陀螺接触对照')
        return (partial if j in (1,4,9) else yes)('contact_routing contact'+r+'*','TGS 独立验证硬法向、两种柔顺、PATCH、扭转、平台、传送带和 CCD。不能推出原版滚动或冷启合同等价')
    if k.startswith('L'):
        j=int(k[1:])
        if orig:
            if j in (11,12):return no('原版工作进程不采用宿主耦合或归档接口')
            source={1:'o:isolation',2:'o:fp32',3:'o:fp32',4:'o:rollback',5:'o:rollback',6:'o:rollback',
                    7:'r:PhysXPGSTopologyGuard',8:'o:time',9:'r:PhysXPGSFailedGroup',10:'o:rollback r:PhysXPGSStepRollback'}
            return (yes if j in (1,6,10) else partial)('o:lifecycle '+source[j],'独立世界使用原版守卫和受限公开步回滚。不能外推至任意接触或回调')
        event='life_feedback events'+r+'*'
        rollback='life_rollback rollback'+r+'*'
        if j==1:return yes('lifecycle '+route,'同一世界注册、销毁、句柄有效期')
        if j==2:return partial('backend_paths cache_matrix '+live,'逐行记录已核，关闭诊断时性能由顺序 20 另验')
        if j==3:return yes(event+' phase_feedback backend_time','两端反馈和力矩、掩码及有效步长，显式保护按子步')
        if j==4:return partial(event+' '+rollback,'已测后续子步中止和重试，未将 CCD 成功当作 CCD 中途失败测试')
        if j in (5,6):return yes(event+' lifecycle life_recovery','力和力矩触发，等号保留，修复与启用分开')
        if j==7:return partial('life_recovery cache_lifecycle contact_islands '+route,'重绑与分岛已测，用户回调任意修改世界拓扑不属于回滚保证')
        if j==8:return yes('multi cases:neg cases:free '+route,'失败与合法空行分离，拒绝后重试')
        if j==9:return partial(rollback+' cache_lifecycle','故障注入、冷重试和缓存复核。未覆盖所有岛的任意失败位置')
        if j==10:return partial(rollback+' life_recovery','显式 life.protect 仅撤销失败子步。已提交的第一步有效，不撤销外部回调或 I/O')
        if j==11:
            if r=='1':return no('主动 Gear 与 Rack 使用迁入求解器。加入同岛后按三 A 记')
            return yes('life_coupling coupling restore_Gear restore_Rack','直接坐标引用、环绕、重放与解除绑定。区别于仅同世界共存')
        return partial('checkpoint life_recovery life_coupling restore_Gear restore_Rack','外置状态要求同精度、匹配拓扑和已创建对象。冷恢复，未承诺任意场景完整建模')
    if k.startswith('M'):
        j=int(k[1:])
        if orig:return no('原版工作进程不拥有宿主共享刚体')
        if j<=4 and r!=('1','2','3A','3B')[j-1]:return no('此能力编号专指另一宿主路由')
        if j==1:return yes('one_transmission si* one_motors one_p2p','五类原生约束及接触摩擦，包含反向、加载和移除')
        if j==2:return yes('tgs_joints joints2* contact2* events2* tgs_exchange','八类迁入关节，原生 Bullet 关节行数为零')
        if j==3:return yes('cross_native cross_exchange cross_restart cross_limits*','共享体交错速度交换，反向添加和移除对照')
        if j==4:return yes('tgs_joints joints3B* tgs_exchange tgs_native','外部和迁入侧走 TGS，宿主 SI 真实承载')
        if j==5:return yes('cache_lifecycle cross_guards tgs_lifecycle life_recovery '+route,'切换失效及再次步进')
        return partial('tree_endurance endurance'+r+'* tree_direct tree_stability tree_restore','树共存和长时以当前路由记录。直接 link 只走扩展 TGS，树快照限同世界。原宿主 33+12 场另见 boundaries.csv')
    if k.startswith('B'):
        if k!='B01':return later('顺序 20 核验性能，正确性试验不计作性能结果')
        if not orig:return no('独立原仓示例')
        return partial('o:fp32 '+' '.join('r:PhysXBridgePgsExample-'+m for m in ('cold','warm','restart','scaled'))+
                       ' r:BulletD6OriginalExample-lock r:BulletD6OriginalExample-drive r:PhysXBridgeD6Example-drive r:PhysXBridgeD6Example-lock',
                       '原仓示例参数不代表发生热启。以各自日志实际 seeded_frames 为准。独立 fp32 的非零初值另计')
    if k.startswith('H'):
        if not orig:return no('原仓历史基准只计入独立栏，不外推到宿主混用')
        if k=='H01':return partial('registry options','固定名册按 Linux 执行。Windows Checked 及交互图形未验')
        if k=='H02':return yes('continuous','原仓两种内核的连续速度和重建，原容差单列')
        if k=='H03':return yes('near h:PhysXD6SingularAudit-world','运动、速度、位姿及行准备，以 SDK 严格记录为准')
        if k=='H04':return partial('h:app_frozen h:app_hinge h:app_walking h:app_requirements','受控 15 体 14 关节。缺料拒绝不代表 HD1910 整机行走或恢复')
        if k=='H05':return yes('h:HistoryUserScene h:HistoryCertificate h:HistoryDomainComparison h:PhysXDomains-phases match newton','矩阵对照与原版断言分开。实际回退不能计作 Newton 通过')
    raise ValueError(k)

EXTRA={
 'X01':partial('objects hooks_1 hooks_2 hooks_3A hooks_3B raw','宿主四路有构行及失败重试。未分别关闭内置和外部两个实现作完整配对反证'),
 'X02':partial('o:isolation o:lifecycle legacy t:c_contract','独立重载、活动句柄、旧接入及短容量，正式交付复验另计'),
 'X03':yes('o:fp32 o:lifecycle o:time h:HistoryUserScene','直接调用、改参数、预算和多后端。fp32 同输入直跑比较，历史 MLCP 另计'),
 'X04':yes('one_transmission cross_exchange cross_native tgs_native tgs_exchange tgs_joints','同世界反向加载与移除、换序、交错和实际传力测例'),
 'X05':yes('tgs_projection backend_geometry prepare2* prepare3B*','跨线角投影、逐行几何、速度增量和回映，限高级刚体入口'),
 'X06':yes('limits one_policy* cross_limits* one_policy cross_limits backend_guards','两种世界 ERP，三种硬限位。分离方向轨迹和原生行检查，不代表任意耦合世界都与 SDK 逐帧等价'),
 'X07':yes('one_seeds cross_seeds seed1* seed3A*','检查首扫、非零种子和共享体速度，观察模式分开'),
 'X08':yes('tgs_exchange tgs_lifecycle tgs_projection seed2* seed3B*','预算改变，初值在物理子步起点注入一次'),
 'X09':yes('cache_lifecycle tgs_lifecycle cross_guards life_recovery','路由、质量、瞬移和重绑，恢复时采用冷启动'),
 'X10':yes('o:fp32 phase_oracle* phase_oracle one_p2p* one_p2p phase_feedback','八种 restart × warm × stored，原版工作进程与宿主阶段量分别核对'),
 'X11':yes('cross_restart cross_exchange','只重建外部 D6 贡献，保留原生、TGS 与基础载荷'),
 'X12':yes('cross_exchange tgs_exchange','两侧预算、剩余轮次、外载和子步交换'),
 'X13':partial('o:extras contact_friction contact_islands life_platform life_rollback','原版拒绝、接触合岛与宿主冷重试分测。保护仅按子步，不涵盖所有 CCD 中止和业务副作用'),
 'X14':yes('life_coupling tree_direct tree_stability tree_restore','直接引用、树共存、扩展 TGS link 分开验。未授予 link 刚体高级选项'),
 'X15':yes('h:HistoryCertificate h:HistoryUserScene h:app_walking h:PhysXDomains-phases match newton','能检查两种矩阵与受控修正器。独立 20 行回退按失败记录'),
 'X16':later('独立性能验收在顺序 20 和 21 执行'),
 'A01':yes('t:c_contract t:families cases:free','独立单轴默认产生一行，统一 D6 默认零行'),
 'A02':partial('t:families h:PhysXLimit-boundary h:HistoryCertificate cases:interval','不同入口独立测零宽和拒绝，缺同一输入三种结果的单表对照'),
 'A03':yes('t:c_contract t:families raw','各族最大容量、短容量及边界守卫'),
 'A04':yes('signed cases:half life_recovery','半圈歧义拒绝、匹配符号显式重试和恢复'),
 'A05':yes('A05 o:lifecycle one_p2p s:PhysXPGSP2PPhase','源对象移除后复制、设置变更和销毁。非法 CFM 及原生约束资格按原版验证'),
 'A06':yes('one_p2p* one_p2p o:lifecycle s:PhysXPGSP2PResult','原版专项覆盖不同步长、偏心、阶段冲量和失效。宿主与原版工作进程另做固定 1/128 秒对照'),
 'A07':partial('cache_routes one_seeds cross_seeds cache_worker s:PhysXPGSWarmStart s:PhysXPGSAutoCache','候选、初值和实际种子分列，未对每一路重建所有零掩码'),
 'A08':yes('A08','冻结原库末两种计数器边界。仅独立测试翻译单元可写测试前置状态，检查无回绕、失效和拒绝重启'),
 'A09':yes('phase_feedback life_feedback lifecycle o:lifecycle s:PhysXPGSBreakage','原仓关闭反馈后仍判断裂。拒绝直接启用，复位后须显式启用'),
 'A10':partial('backend_guards backend_oracle backend_paths oracle*','异常响应分类与行来源。未提供每类异常完整身份的独立证据'),
 'A11':partial('backend_guards cross_restart row_mixed','原生参数隔离和外载重放。未逐行比对两种内部调用顺序的所有载荷组合'),
 'A12':partial('o:rollback r:PhysXPGSStepRollback life_rollback','原仓受限公开步与宿主子步分测。业务动作、用户回调不承诺撤销'),
 'A13':yes('r:PhysXPGSSolverPairing o:isolation','原版 PGSSolverPairingTest.cpp 显式静态断言不可复制移动，运行时另测错配、重绑与销毁'),
 'A14':yes('options registry','原版 CMake 入口默认值、显式缓存和注册集。平台仅限本次构建环境'),
 'A15':yes('s:PhysXPGSFeedbackSnapshot s:PhysXPGSImpulseSnapshot s:PhysXPGSBreakage o:lifecycle','原版快照及断裂事件输出哨兵，覆盖未就绪、步进中、移除与断裂。宿主另测失败样本不发布'),
 'A16':yes('A16 backend_guards one_policy cross_limits','冻结原版 D6 逐项 getParam/setParam 均拒绝。宿主另查同组原生行 ERP、CFM 未受污染')
}
