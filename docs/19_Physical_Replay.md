## 2026-12-10 原速回放更新（编译器3）

回放动作段严格使用原录制时间戳，夹爪事件按同一时间轴执行，不再统一拉长整段。
仅首帧衔接和结束开爪另计时间。通过线性规划拟合连续 Hermite 轨迹，在原速度15°/s、加速度30°/s²内保留2%速度及5%加速度余量；各保存节点最多允许3°目标偏差，并在预检显示实际最大偏差。无法满足时拒绝预检，不自动减速或提高硬限。原始录制不改写，无需重新录制；重新预检并上传即可。每次闭合上限仍为30秒。
依赖增加 SciPy；现有4.1.1固件可直接验证和执行新包，无需再次刷机。下文旧重定时及耗时属于历史实现记录。

> 2026-12-10 更新：当前实体回放闭合上限统一为30秒，固件4.1.1、回放编译器v2。旧录制无需重录，需重新预检和上传；下文历史5秒现场记录只描述旧版。

# 实体单次回放

本实现依据已接受的实体回放计划。当前机械 profile、底座±45°、双臂20–60°、15°/s、30°/s²和实体 v4 方向不变。代码、上传和 ACK 都不授权接通动力或使能 PWM。实物没有位置反馈，measured 始终 null。

## 已有成果与新增范围

基线提交为4f379f3847008916e2c8aa0823e29fe020a27658。2026-11-26现场反馈确认当前方向、批准范围内跟随手感及夹爪操作符合预期；R6/R7/R8为完整schema5实体录制。已具备ESP-NOW真实输入、本地控制/PWM、5秒夹爪保护、Web状态和历史目标保存。该成果未包含实体回放实测，也不包含位置反馈、完整工作区、载荷或热安全验收。

| 记录 | ID | 保存节点 | 原时长 | 夹爪情况 |
| --- | --- | ---: | ---: | --- |
| R6 | 6634cb5db2554182af550b824a8fb776 | 300 | 59819ms | 全程软件打开 |
| R7 | df67dfe81ea94917950859e0a4be0d18 | 239 | 47620ms | 三次闭合，末帧仍闭合 |
| R8 | 2a2b9c04a0ca4843afab989a63c95e71 | 301 | 60025ms | 四次闭合，末帧仍闭合 |

新回放只读取保存的三轴软件输出目标与夹爪事件，独立生成执行版本。R7/R8归档后的现场STOP/开爪不在原记录里，执行版本明确补充末尾OPEN，不伪造原始终帧。5Hz记录时间是报告时间；旧last_write_ms是PWM计数改变后的写入时间，二者都不能充当完整控制积分时间。不能用报告间隔的有限差分宣称实物超速或位置精度。

原实时slew的终点速度状态问题仍属于已知限制，新回放和首帧衔接采用独立可校验曲线。R4主机交接停顿的根因仍未确认，保留真实中断记录；新增耗时观测用于定位，保护期限不放宽。主循环邮箱时间竞态应修复并单独回归，不据此替代对历史R4/R5原因的证实。

## 共享契约

有动力 robot USB 升为 v4，仍230400波特、5Hz完整快照、每行含LF≤512字节。无动力USB v2、腕端att:3及ESP-NOW v2不变。API实时状态/新记录schema6；历史schema2–5按保存目标查看/虚拟回放，实体来源允许已知schema5/6完整有动力记录。旧有动力USB v3不取得新回放能力，客户端明确拒绝不兼容管理。

### 执行包 MAR1

固定小端显式编解码，禁止裸传结构体。仅powered构建接纳，容量16384字节、至多512节点和128事件，分块原始数据96字节。运动profile的JSON与哈希不变；回放能力/算法独立版本化。

| 偏移 | 内容 |
| --- | --- |
| 0 | ASCII MAR1，4字节 |
| 4 | uint16 格式版本1 |
| 6 | uint16 header_bytes=96 |
| 8 | uint16 knot_count，2–512 |
| 10 | uint16 event_count，1–128 |
| 12 | uint32 motion_duration_ms，等于最后节点时间，<2^31 |
| 16 | uint32 source_knot_count，knot_count−1 |
| 20 | uint32 entry_duration_ms，等于节点1时间 |
| 24 | 原始32字节运动profile SHA256 |
| 56 | 原始32字节源记录规范化JSON SHA256 |
| 88 | uint16 compiler_version=1 |
| 90 | 6字节置零保留 |
| 96 | knot_count个28字节节点 |
| 后续 | event_count个12字节事件 |

节点：uint32 t_ms，float32 q[3]（底座、大臂、小臂，度），float32 v[3]（度/秒）。时间严格递增，节点0时间0、位置为编译时的最后成功软件目标；节点1为原记录首目标。后续依次保留全部原记录三轴输出目标。首/末节点速度为0；节点间按三次Hermite曲线插值。整个序列化后的曲线必须验证范围、速度和加速度，不能只检查节点或速度字段。运行/首帧衔接不再经过旧slew。目标和速度/时间来自同一曲线；正常调度抖动不得跳过节点追赶，超时保护停止。

事件：uint32 t_ms、uint32 cycle、uint8 kind（1=CLOSE，2=OPEN）、3字节零保留。时间非递减，均位于运动期限内；闭合周期从1单调递增，打开使用对应周期。最后事件必须为motion_duration_ms的OPEN/cycle0，表示补充的结束释放。历史IMU和A/B点击不重放为现场输入。夹爪事件随重定时映射；闭合最多30000ms真实时间，不因重复事件/帧续期。保护打开后姿态继续，旧周期不能重新闭合；仅软件打开完成且有新鲜B释放时允许下一新周期。

编译器采用形状保持节点切线和时间重定时，原节点不删改、不再次应用方向符号。分段时间上取20ms网格，仅延长；编译预留15%速度、25%加速度余量，独立硬校验仍为原profile的15°/s及30°/s²。包自身的端点和导数必须经过float32序列化后复核。数据不足、非有限值、配置不匹配、未知语义、丢失保护事件和越界记录均拒绝。源记录不修改。1×表示派生轨迹按本地时钟执行，不加速追回原录制时间。

正常回放常规40ms计算/提交一次，临近保存节点省去多余的常规采样，间隔可延至约80ms，并单独成功提交该节点，不能跳保存节点或集中追赶。每个姿态候选都执行同样的PCA批量写，普通跟随仍沿用原量化写优化。计算时钟与实际成功提交时钟分别记录；按真实提交间隔另查软件目标速度/加速度，>100ms控制更新间隙停止。无线、管理及夹爪期限每轮独立检查，不随40ms姿态调度暂停。

### USB管理

所有消息保留v/type/seq/session_id。普通管理动作还绑定boot_id/profile_hash/request_id，沿用幂等响应；start另外绑定run_id和trajectory_id。开始前必须检查PWM保持、停止态、腕端有效且A/B释放、PCA正常、起点仍匹配。不能偷偷调用跟随初始化、开启PWM或迁移参考。

- replay_begin：普通绑定动作，字段trajectory_id（32个hex）、bytes、sha256（完整包64个hex）。分配有界staging，上传不运动。
- replay_chunk：独立上传通道，字段session_id、trajectory_id、index、data（原始≤96字节的hex）、crc16（CCITT-FALSE）。不带request_id，不占32槽普通动作缓存。只接纳顺序块；相同重复块仅确认，冲突/缺块不提交。回复chunk_ack，含seq/boot_id/trajectory_id/index/next_index/ok/error。
- replay_commit：普通绑定动作，字段trajectory_id；验证完整长度、SHA256、包格式与全段约束后进入ready。ACK不表示运动完成。
- replay_start：普通绑定动作，字段trajectory_id、run_id（32个hex）。不重复执行相同run；要求起点与最近成功软件目标一致（新遥测三轴增加到6位小数），否则START_TARGET_CHANGED并重新预检。
- stop：原有独立优先停止，同时撤销上传/开始资格并终止本地回放，开爪、保持承重轴。HELLO/重启/控制失效不恢复回放。

有动力hello_ack增加replay_version=1、max_replay_bytes=16384、max_replay_knots=512、max_replay_events=128、chunk_bytes=96及可选uint32诊断free_heap_bytes。v4握手只保留profile_hash，移除v3重复的calibration_id，确保有界行长（含heap的最坏握手467B含LF）；无动力v2原字段不变。powered快照增加replay组，与原6组使用共同snapshot_id。该组字段：phase（idle/uploading/ready/aligning/running/releasing/completed/aborted/fault）、trajectory_id/run_id（null或32hex）、elapsed_ms、duration_ms、node、next_chunk、bytes、total、reason、hb_ms、stop_ms、calc_ms、commit_ms。hb_ms为本次执行最近接受的管理租约更新时间（设备毫秒，非年龄）；calc_ms/commit_ms为最近姿态候选计算/成功提交时间，尚无值为null。终态保留其心跳、停止、计算和提交时刻，普通HELLO/STOP和重新准备不抹掉已终止run的原始原因。旧output.last_write_ms仍表示实际PCA写入时间，不冒充控制积分时刻。

回放活动阶段control.owner=REPLAY，enabled/armed=false，reference=null，姿态跟随不得推进。controller仍提供独立夹爪保护与有效输入检查。A/B任一新点击（含累计点击）和无线/管理失效均终止回放。正常末尾请求开爪，确认成功提交软件打开目标后completed；I2C失败为unknown/fault，禁止伪造开爪或保持。浏览器750ms、robot管理300ms、无线250ms期限保持。

### HTTP与Web

原/api/replays/*继续仅虚拟回放。新增/api/physical-replays：

- POST /preflight {record_id}：返回ok/violations及preflight_id、record_id、trajectory_id、profile_hash、source_sha256、payload_sha256、knot_count、source_knots、event_count、source_duration_ms、motion_duration_ms、entry_duration_ms、estimated_duration_ms、changes。明确停止其他控制、无录制/回放冲突；锁定时仅以startup作为计划起点，不冒充已提交目标。
- POST /upload {preflight_id, boot_id, profile_hash, manager_token, request_id}：使用当前准备会话上传；不开始、不使能。
- POST /start {preflight_id, boot_id, profile_hash, manager_token, request_id}：产生独立run_id，显式开始已验证驻留包；不自动初始化或使能。
- POST /stop {}：独立安全停止。
- GET /runs 与 /runs/{run_id}：执行日志，含来源、版本、状态、事件及最终已知目标。

实时schema6增加physical_replay，原replay字段保持仅虚拟。physical_replay字段：phase、active、record_id、trajectory_id、run_id、progress、elapsed_ms、duration_ms、source_duration_ms、reason、known、can_preflight/can_upload/can_start、blockers。未连接/失效不能把缓存终态称为本次最新事实。完成需robot软件全开终态、匹配该run终态时刻的专用REPLAY_COMPLETED事件及独立SQLite工作线程落盘；只有快照或ACK时继续收尾，2秒仍缺专用事件明确unknown/COMPLETION_EVENT_MISSING。普通OPEN_TARGET不能单独授予完成；本run晚到释放事件可补存，后续新跟随或夹爪不能污染冻结终态。日志队列有界并在暂时饱和后补存最终状态；通信中断明确interrupted/unknown。

动作库选择/预览只读，不释放管理、发送STOP、切换执行端或开始动作。实体预检、上传、开始分别明确操作，虚拟/实体入口分开。实体回放时真实输出与夹爪保护持续显示；历史预览不能标成实体已接纳目标。STOP不被busy锁住。

## 验证与现场边界

先完成共享字节夹具、C++/Python曲线和保护回归、API/前端测试及生产构建；编译两种robot固件，默认无动力仍永久锁定。源记录摘要前后相同；容量须覆盖R8的60025ms/301帧及派生时间、衔接和释放。

现场先明确动力关闭、按MAC核对身份、单人串口烧录并查FULL_OFF。新一轮现场托住/对齐/通电与使能确认后，先R6再R7/R8空载。管理断链保留robot逻辑供电，异常停止发送且不先发送STOP；robot复位放在动力关闭阶段。结束先STOP/软件开爪，确认托住后才释放PWM和人工断电。不做带载抓放或完整工作区验收。

软件实施与离线结果、动力关闭检查、现场动作反馈分别记录；通过范围和未测项目见后续带日期的实测记录。

## 2026-12-09 离线结果

后端129项、前端39项、前端类型检查与生产构建通过；10个C++测试程序/构建模式通过，包含实际sketch的powered/no_power管理交接，标定生成器8项及共享姿态夹具回归通过。独立审查发现的来源完整性、旧会话缓存回执、终态队列补存、后续动作污染、晚到事件和stop_ms=0回绕均已有回归。

输入年龄的独立竞态已修复：取出无线邮箱后重新读本地时间，不把任意半区间旧时间强行解释为0年龄；250ms超时锁存失效，重复/倒序及完整时钟回绕不能复活旧输入，新序号输入恢复有效也不恢复控制权。原实时slew的终点问题没有因此被声明修复。

下表以startup软件目标作为离线编译起点；实际预检会绑定当时最后成功软件目标，时长和摘要可能随起点变化。原目标逐点经float32表示后比对一致，源完整JSON摘要及原samples/events内容前后相同。

| 记录 | 包字节 | 节点/事件 | 首点衔接 | 姿态执行 | 曲线最大速度/加速度 |
| --- | ---: | ---: | ---: | ---: | ---: |
| R6 | 8536 | 301 / 1 | 2960ms | 183260ms | 5.311°/s / 21.660°/s² |
| R7 | 6900 | 240 / 7 | 2400ms | 117480ms | 6.733°/s / 22.173°/s² |
| R8 | 8660 | 302 / 9 | 3720ms | 232800ms | 5.265°/s / 21.166°/s² |

R6执行包SHA256为e06dfd0fb19da52512e80de3a87f5837c14da22234916526fa708e9084db9af4，R7为ae76566418b8f5e63d7001bf3bd0b8705660bda371bfbf737c3aaa123f68dd7d，R8为430b3015becd003dfe2f53a342886a2ee50f8b2dfc0270fece61029159554c8e。源摘要分别为dcadd7e2906413492dc1908f818c4c637d1dfdb138e32e4b67df8e6d44a12e58、ea8f45db18d4ff7e35fef563669fd28793f9339ccbb0660cac5f9e38b2bd8595、460acee6afb33d4fc469e937ac8e43d321716d162d4196a91b42cfcbd701e65a。

Python包通过独立C++解码器校验；实际C++控制/输出核心配假I²C整段执行，覆盖固定0/1/2ms写入、交替1/2ms、循环1/2ms抖动、每200ms插入5ms工作及uint32回绕。最后一组跨回绕/交替写入/周期5ms组合中，R6/R7/R8分别逐个提交300/239/301个源节点并软件开爪完成，设备模拟经过时间183341/117502/232862ms；没有跳节点追赶。这些是软件/假传输证据，不是舵机实测。

最坏有动力完整快照2984B，最大行492B（含LF），5Hz为14920B/s；有效UART容量23040B/s。上传≤25块/秒，最坏chunk_ack170B，占4250B/s；二者合计19170B/s，余3870B/s给事件与其它管理。主机发送最坏chunk352B及100ms心跳70B，约9500B/s；全双工两方向分别核算。无动力仍五组1996B。原始包缓冲16384B，ESP32回放实例18976B，无解码节点数组；实板heap及上传耗时见下节。

最终两镜像在英文TEMP离线构建并校验清单通过；有动力镜像已在确认动力关闭后烧录，无动力镜像未上传：

| 模式 | Flash / 静态RAM | TEMP构建目录尾段 | 二进制SHA256 |
| --- | --- | --- | --- |
| powered | 982464B / 92752B | 07cd6e766c8c47cdbf48569ce9942ecf | E291BF855091D97C7E5D19B5327D8D4371E071AF92C38B10DE92B9F08DBBF4F0 |
| no_power | 931996B / 54568B | b80b6a73bd894bfaa8cc8a794e090856 | 054094B59F2D1CF66205743BB581DB5A560DE26305E1EA606F90DE7727AD2CF6 |

构建基目录为C:/Users/21211/AppData/Local/Temp/MotionArm-build。旧中间产物不用于本轮烧录；复用仍由工具核对源码、模式及二进制清单。默认no_power没有回放实例和有效PWM使能路径。运动profile、正式空ArmProfile、腕端/ESP-NOW源码及用户prompt.md保持原样。

浏览器以TEMP隔离数据库验证真实R6查看/时间轴、独立实体预检、原时长/派生时长显示、实体状态与历史模型隔离；未连robot时上传/开始均禁用，未打开串口。页面控制台无错误。未将临时服务或假传输描述为现场联调。

## 2026-12-09 动力关闭实板检查

用户明确确认“舵机动力已断开，逻辑侧供电，可以烧录”后才占用串口。COM3读取到腕端att:3、WHO_AM_I=0x68、cal250、valid1、A/B释放、boot3835837771；COM4实际握手及烧录器均确认robot MAC C0:CD:D6:D0:9B:54、ESP32-D0WD-V3 rev3.1。不是按历史COM号推断身份。板上原有v3镜像profile为sha256:e8b7ebf440c771a8c24b115efe5f968656300b706e0e6c5b439dac3fb6083a3a且输出锁定，未沿用其配置或状态作为本轮验收依据。

仅更新robot，复用对应清单镜像，全部烧录区段hash验证通过。最终镜像boot r-05aaff07、USB v4/230400、fw4.0.0-replay、批准profile395bc…821e53、容量16384/512/128/96均匹配。实际握手free_heap_bytes=179604B（当次读取值，非最低heap承诺）；输出stage=locked、pwm_enabled=false、committed=false、PWM/最后写入时间为空，PCA FULL_OFF逻辑可读、ESP-NOW输入有效且boot与腕端USB相同，reference=null/owner=NONE、measured=null。

同源控制代码的上一构建boot r-43ed02a6完成R6 8536B/89块全量实板上传，耗时8676ms；坏CRC明确REPLAY_CHUNK_CRC、相同首块重发幂等、完整commit后ready但无PWM写入，开始请求明确REPLAY_START_NOT_SAFE。撤去管理心跳后本地MANAGER_TIMEOUT撤销ready；同boot重新握手仍idle/锁定，无参考/控制权，不恢复。该阶段全程未使能PWM，54份实板快照均保持输出锁；握手后本机心跳最大间隔134.5ms。末次只增加heap诊断并重烧最终镜像，重新确认FULL_OFF启动与资源/身份，控制逻辑未变。

最终镜像另经生产Web→后端→robot完整上传R6并ready，trajectory_id=5e35db71be384a3bb882d53dfbca8245，数据8536B/89块；源/包摘要匹配上表，开始按钮因PWM尚未使能而禁用。Web如实显示真实MAC、ESP-NOW年龄、PCA、输出锁和缺失反馈。随后只读状态确认manager_active=true、prepared=true、owner=NONE、reference=null、PWM仍locked，串口/事件丢弃为0；主机heartbeat最大间隔约133.1ms，未把ready或ACK称为动作完成。

动力关闭检查完成后，取得现场托住、对齐、通电及使能保持确认，才开始下述空载动作。软件结果与现场观察分别记录。

## 2026-12-09 空载实体回放记录

同一robot boot r-05aaff07、同一批准profile，全程承重轴PWM保持，measured=null。执行日志保存于现有数据库的独立实体回放日志中，原录制未修改。起点不同会改变衔接和重定时时长。

| 来源 | run_id | 派生姿态时长 | 已提交源节点 | robot/日志结果 | 现场反馈 |
| --- | --- | ---: | ---: | --- | --- |
| R6 | 7332b41722554f3eb97b90eafed1b34f | 183260ms | 300 | completed；专用完成事件及最终软件开爪已落盘 | 用户确认实体正常 |
| R7 | 6ea64407ec8c486eb10bf6a4313fd36b | 146600ms | 239 | completed；3次闭合均在5000ms请求自动打开 | 用户确认动作及夹爪均正常 |
| R8 | e2bb97b43001449d8a8e1db3fcea8275 | 232800ms | 301 | completed；4次闭合均在5000ms请求自动打开 | 用户确认动作及夹爪均正常 |

各次结束均有REPLAY_COMPLETED、软件打开目标和持久化完成，PCA写入错误为0；这些事实不代替实体位置反馈。R7/R8原记录末尾闭合未被改写，执行端按5秒保护及补充OPEN处理。

R6/R7结束收尾曾暴露Web校验竞态：robot已完成并释放REPLAY控制权、后端仍在等待完成事件/日志时，前端错误拒绝该帧，随后停止管理。问题只出现在动作完成后。现允许严格满足停止、无参考、全开软件目标及PWM保持条件的收尾帧使用NONE控制权；活动轨迹仍要求REPLAY。新增前端回归并重新生产构建，在停止保持状态更新页面；R8完成后管理会话持续有效，未复现该误判。

A短按停机run 07b2f090a7a34a11bf575123483e9795：轨迹经过2800ms收到REPLAY_BUTTON_STOP，软件目标冻结、夹爪打开、PWM保持，未继续完整段。用户明确确认“A停机正常”。

B短按停机run 98248b849080425aad8e55294cde9e2a：B计数4→5，轨迹经过5560ms收到REPLAY_BUTTON_STOP，软件目标冻结、夹爪OPEN_READY、PWM保持，写入错误0；用户确认“B停机正常，R7/R8动作及夹爪均正常”。两次按钮停机后出现的管理超时未改写该run首个终止原因。

B测试前一次腕端输入超时发生在已停止状态，开始被保护拦住；重新接牢腕端USB后输入恢复，robot没有自动开始或重新取得控制权。该现象不能代替“运动中无线断开”的验收。

Web安全STOP接口测试run b01d387b628f4788b6b114cda68ecdc7：首次闭合后254ms的已接收遥测触发HTTP STOP，执行端在该闭合周期约505ms时请求打开，原因SOFTWARE_STOP；随后软件OPEN_READY、承重轴保持、写入错误0。回放停止在32302ms，不执行余段；GRIPPER_OPEN_TARGET晚到事件写入本run日志。此项验证软件目标及保护，不虚构实体位置到位。

后续一次上传在尚未开始时因腕端INPUT_INVALID撤销；管理动作达到32槽上限时明确REQUEST_CACHE_FULL_RECONNECT。停止保持下通过Web断开/重新连接管理串口，boot仍r-05aaff07、PWM计数及最后写入时刻不变，没有复位或自动开始；重新准备后才允许新上传。

活动中无效输入实板证据run 39d701f72f9e431fbf2a3f92afd1604c：运行到7940ms发生INPUT_INVALID，本地中止，承重轴保持最后成功提交目标−7.025966°/45°/45°，夹爪软件全开；输入恢复后仍停止、未重新获得管理权。原计划的管理暂停尚未触发，不能将该run标成管理超时测试通过。后续腕端I²C错误计数20→25、拒绝样本44→49，另一次已完成上传被输入/管理失效撤销，未开始新run。需先检查腕端接线，再做剩余短测；不通过放宽有效性或延长保护绕开此问题。

用户接牢腕端并平放后，本地管理超时run 8ba1dca9d5e3402cbdbae3c5c38736c9：回放开始约1秒后将本机后端进程暂停450ms再恢复，串口句柄与robot逻辑供电保持，测试工具不先发送STOP。robot在hb_ms=2608919后的stop_ms=2609219停止，恰好300ms，原因MANAGER_TIMEOUT；最后成功姿态提交2609206ms，目标−3.301890°/45°/45°，夹爪软件全开，承重轴PWM保持、无写入错误。后端恢复后不续跑、不恢复管理资格。该次夹爪原本打开，闭合途中提前释放由上述Web STOP实测及离线本地保护回归覆盖。

页面刷新测试run dca906a6e300426a92548f30706b3793：明确开始后立即刷新生产Web，回放在363ms中止，原因SOFTWARE_STOP；日志已落盘，管理会话失效、owner=NONE、reference=null、软件夹爪OPEN_READY，PWM保持。刷新重连后约12秒的只读检查仍停止，boot未变，没有自动恢复。

本轮已通过当前配置完整记录R6/R7/R8的三轴及夹爪实体空载回放（现场确认）、A/B按钮停机（现场确认），以及Web安全STOP、5000ms自动开爪、本地300ms管理超时、刷新不恢复和活动中无效输入停止的软件目标/日志检查。速度范围、原标定与实时ESP-NOW链路未改变；正式空ArmProfile、历史记录及prompt.md未修改。

**仍未现场单独验收：** 活动中人工拔腕端USB后精确250ms无线超时、夹爪闭合过程中管理中断的本地提前释放、robot有动力复位（本轮禁止）、完整行程/带载/热安全。已发生的活动INPUT_INVALID和离线超时回归不替代上述独立现场项目。

结束时用户明确确认“已托住，允许释放PWM”后，才通过Web释放输出。robot记录OUTPUT_DISABLED（设备2711605ms）；后续完整快照stage=disabled、pwm_enabled=false、output_locked=true、owner=NONE、prepared=false、power_confirmed=false，PCA写入错误0，当前output_target=null；旧PWM计数保留为历史提交。随后用户确认“舵机动力已断开，机械臂已放稳，USB也已断开”。首轮全部9条实体执行日志已持久化（3条完成、6条保护/主动中止），log_pending=0、log_errors=0。当时前后端保留运行供查看及后续用户自主测试，连接恢复不授予动作权限。

用户自主测试后要求结束全部服务并推送。关闭前robot已离线，缓存输出按unknown展示，不能以历史PWM目标宣称当前保持或禁能；无管理权、无录制，已调用安全STOP撤销残留资格。随后前后端进程及8000/5173监听均退出。用户确认“已经全部断开连接，直接推送即可”。本轮提交仅含实体回放实现、测试和文档；prompt.md、运动配置、正式空Profile、腕端固件及原始录制数据不纳入改动。

推送前发现远端twt新增1461024（B按住闭合及30000ms期限，profile e8b7…83a3a），与本轮明确要求和实测的点击切换/5000ms、profile395bc…821e53不同。为保留双方历史，本轮从实测基线4f379f3创建独立分支codex/physical-replay交付，没有覆盖或混合远端twt。合并两套行为需要单独确定控制契约与配置，再做相应验证；本轮报告不授予远端新配置实体回放验收。

> 最新交付说明：[V3 模型与实体回放最终集成](21_Final_V3_Integration.md)。历史测试记录保留原版本含义。
