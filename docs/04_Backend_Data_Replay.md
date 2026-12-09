# 当前后端与录制回放

接口与操作见 [无动力执行端](17_No_Power_Executor.md)、[有动力空载](18_Powered_Empty_Trial.md) 和 [实体单次回放](19_Physical_Replay.md)。默认wearable保留虚拟执行端；serial旧入口只接入robot_no_power适配，不恢复旧PC_MANUAL或旧实体回放。

Web/新录制schema6区分真实输入、执行端、控制权、参考、requested/output_target/measured、PWM及夹爪保护；measured始终null。实体回放使用独立physical_replay状态，原replay仅用于虚拟回放。录制保存保护事件与终止原因，再归档；失去遥测不伪造打开完成。记录双机boot和配置标识，变更时中断。最长10分钟。

历史schema2–5原样保留；明确几何约定的已保存目标可在虚拟执行端查看和回放，不重新解释旧IMU。无动力记录回放不向robot发送目标。来源和角度语义不明确的记录仅查看元数据与导出。

新增/api/physical-replays接口执行独立预检、整包上传、明确开始、停止及日志查询。仅已完成且与当前机械profile匹配的schema5/6实体记录可生成执行包；三轴全部目标点保留，按限速和加速度延长时间，夹爪按事件和真实5000ms保护执行。源记录不改写。上传、ACK与设备软件完成均不等于实物到位；实体执行仍需独立现场通电和PWM使能流程。具体字节布局、绑定与拒绝条件见实体回放文档。

[旧后端设计](archive/Backend_Data_Replay_Pre_V2.md)保留历史证据，其旧实体控制与“悬空超时不打开”等条款不适用于当前软件。当前闭爪到期必须请求打开；后续有动力夹持仍需工位与承接条件单独验证。
