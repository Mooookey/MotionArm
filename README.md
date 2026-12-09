> 2026-12-07 当前方案：[稳定视觉夹爪与网页摄像头](docs/19_Stable_Vision_Gripper.md) · [今日交接和队员待办](docs/20_CV_Handoff_2026-12-07.md)。默认 CV 张手／握拳稳定控制，B 为互斥备用；A 短按开始／暂停。robot 3.2.0/2.2.0，闭合上限 30 秒。下列较早日期的描述作为历史记录保留。

> 2026-12-01 操作更新：B 改为按住夹紧、松开打开；A 仍点击开始/暂停。闭合周期最多 30000ms（含推进），超时或 STOP/失效/断链请求打开；持续按住不续期、不自动重夹，打开到位且松开后重新按下才开始新周期。仅请求开爪，不关闭承重轴 PWM。实体需重新烧录 robot 3.1.0-powered-trial（无动力为 2.1.0）；wearable 无需为此更新。下方既有现场记录及历史录制保留原按键语义，不表示新版已经实物验收。

# MotionArm：真实IMU与实体执行端

当前工作在 [空载实体联调成果](docs/18_Powered_Empty_Trial.md) 上接入 [实体单次回放](docs/19_Physical_Replay.md)。首版只支持当前配置匹配的完整实体录制，三轴和夹爪一起回放，1倍速单次、显式开始和停止；限速优先，允许延长执行时间。保留无动力构建的永久输出锁；有动力构建启动仍为FULL_OFF。烧录、上传或软件检查不授权通电；首次使能前必须托住、对齐启动姿态并取得现场确认。不进行带载抓放。

实时跟随主链路：MPU6050 → wearable ESP32 → ESP-NOW v2 → robot本地控制与保护 → 软件输出目标 → PCA9685。实体回放整包通过USB管理链路上传、验证后由robot本地执行；不通过电脑实时逐点转发。回放期间腕端保持在线，仅负责停机，A/B任一新点击或无线失效都停止回放并请求开爪。

- [本机启动](docs/Local_Quickstart.md) · [有动力空载流程与待测项](docs/18_Powered_Empty_Trial.md)
- [实体回放协议、步骤与验收边界](docs/19_Physical_Replay.md)
- [完整控制语义和阶段边界](docs/17_No_Power_Executor.md)
- [无线及USB协议](docs/03_Communication_Protocol.md)
- [虚拟控制台及既有实测记录](docs/16_Virtual_Console.md)
- [机械零姿态、尺寸与标定依据](docs/Robot_Baseline.md) · [结构化基线](config/robot_baseline.json)
- [未验收实机配置](config/robot_calibration.local.json) · [配置生成器说明](firmware/robot/README.md)
- [历史串口演示](docs/archive/Wide_Slow_Demo_V2.md)与`firmware/archive/joint_demo_v2`仅为历史证据，已退出当前运行入口。

当前 A 短按开始/暂停；夹爪默认由稳定 CV 控制，可停用并切换到 B 按住闭合、松开打开。完整四元数固定参考角度跟随，Roll 控制底座，Pitch 以 1:1 协同双臂。虚拟与 robot 夹爪统一不可续期 30000ms 保护，停止/失效/断链更早请求打开。Web区分虚拟、无动力软件目标与实体最近成功提交的软件目标；未安装位置传感器，measured始终null。

2026-11-26当前实体观察配置为底座±45°、双臂20～60°、5°死区、三轴15°/s、加速度参数30°/s²。用户明确接受速度/加速度手感，要求扩大范围并反转实体底座方向，故实体采用独立`coordinated-angle-v4`、关节符号[-1,-1]；传感器坐标及旧虚拟/无动力v3方向保留。观察授权与逐轴验收分别记录，未测项目不记为通过，不代表完整工作区或遥操作响应性能通过。

用户提供独立5V/6A动力及人工断电手段。正常通电保持PWM无需持续托扶；首次使能、计划断电或释放承重PWM前须提醒并等待托住确认。按单轴低速小范围、整臂空载、夹爪顺序验证，软件检查不代替现场动作验收。

## 随仓库下载的手势模型

当前模型与真实权重位于 [`models/MotionArmGestureModel_random_v1`](models/MotionArmGestureModel_random_v1/README.md)，拉取本分支即可获得。队员配置和网页摄像头启动见 [`vision/README.md`](vision/README.md)。

> 最新交付说明：[V3 模型与实体回放最终集成](docs/21_Final_V3_Integration.md)。历史测试记录保留原版本含义。
