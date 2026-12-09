> 2026-12-07：默认夹爪来源改为稳定 CV，B 可手动切换；新固件为 3.2.0/2.2.0。当前启动、模型替换与超时规则见 [稳定视觉夹爪](19_Stable_Vision_Gripper.md)，团队接手先读 [2026-12-07 交接](20_CV_Handoff_2026-12-07.md)。摄像头已移至模型下方，在网页点击打开即可，无需独立窗口。下文旧现场记录保留其历史语义。

> 2026-12-01 操作更新：B 改为按住夹紧、松开打开；A 仍点击开始/暂停。闭合周期最多 30000ms（含推进），超时或 STOP/失效/断链请求打开；持续按住不续期、不自动重夹，打开到位且松开后重新按下才开始新周期。仅请求开爪，不关闭承重轴 PWM。实体需重新烧录 robot 3.1.0-powered-trial（无动力为 2.1.0）；wearable 无需为此更新。下方既有现场记录及历史录制保留原按键语义，不表示新版已经实物验收。

# 当前本机启动与执行端入口

保留 [无动力执行端](17_No_Power_Executor.md) 和 [空载实体联调](18_Powered_Empty_Trial.md)，新增 [实体单次回放](19_Physical_Replay.md)。准备、烧录与检查时舵机动力关闭；首次使能须现场确认托住和对齐。禁止运行归档串口抓放演示。

## 启动

```powershell
cd E:\Code\MotionArm
$env:MOTIONARM_SOURCE = 'wearable'
.\.venv\Scripts\python.exe -m uvicorn app.main:app --app-dir backend --host 127.0.0.1 --port 8000
```

另一个终端：

```powershell
cd E:\Code\MotionArm\frontend
npm run dev -- --host 127.0.0.1
```

打开 http://127.0.0.1:5173 。默认虚拟执行端，选择腕端实际端口连接；初始化后保持暂停。实体模式需明确选择，先停止控制/录制/回放，再选择robot实际端口。连接、刷新和重启不自动初始化；有动力模式按准备、现场确认、PWM保持、单轴检查、初始化的顺序进行。旧`MOTIONARM_SOURCE=serial`仅进入无动力适配，不启用旧实体PC_MANUAL或回放接口。

腕端USB att:3可独立诊断；实体目标只由robot接收ESP-NOW并本地计算，不能用腕端USB计算结果冒充robot接纳。每个串口由一个进程独占，Arduino串口监视器、后端和独立检查脚本不能同时占用。

2026-11-26当前实体观察配置为底座±45°、双臂20～60°、三轴15°/s、加速度参数30°/s²、死区5°。底座仍由沿前臂方向的侧倾控制，水平左右转向不直接控制底座；本轮按用户现场要求将实体底座方向取反，physical mapping版本v4、符号[-1,-1]，虚拟/无动力v3保留[+1,-1]。配置变更需同步新版robot、后端与Web并核对新哈希；旧人工观察不迁移。使用“直接初始化并观察”入口，robot采集稳定参考，初始化后暂停，A点击开始；未测轴不记通过。当前默认稳定 CV 控制夹爪，B 为可切换的按住闭合备用来源，闭合周期最多 30000ms；已完成的空载现场观察与记录见联调文档，实体回放使用下述独立流程。

实体回放使用动作库中的独立预检、上传、开始入口，不调用跟随初始化。先停止跟随，保持腕端在线且松开A/B；选择当前配置的完整实体录制并核对原时长、派生时长和首帧衔接。上传不开始、不使能PWM；现场通电/对齐及独立使能保持后，明确开始才运行。回放期间A/B任一点击均停机开爪。结束先等robot软件开爪终态；释放PWM或断动力前先托住并确认。查看历史或拖时间轴不发送控制命令。

## 构建与检查

```powershell
.\tools\build-local.ps1 -Action Build -Sketch wearable -ArduinoData C:\Users\21211\AppData\Local\Arduino15
.\tools\build-local.ps1 -Action Build -Sketch robot -ArduinoData C:\Users\21211\AppData\Local\Arduino15
# 显式选择有动力试验镜像；构建不会解锁输出。
.\tools\build-local.ps1 -Action Build -Sketch robot -RobotMode powered -ArduinoData C:\Users\21211\AppData\Local\Arduino15
```

使用英文TEMP构建目录和离线库。默认robot构建仍为永久锁定的无动力镜像；有动力镜像必须显式选择。烧录前核对MAC，复用对应编译产物；COM编号可能变化。无动力robot使用USB v2/115200，有动力robot使用USB v4/230400；版本或模式不匹配须拒绝，不能回退接管。输出仍为FULL_OFF时不表示现场动力电压已测得为零。

新版兼容入口 `tools/esp32.ps1` 同样仅允许当前wearable/robot，归档演示不进入常规构建；构建和日志留在英文TEMP，不写源码目录。上传复用已有产物时使用 `-ReuseBuildDirectory` 指向本次构建返回的目录，仍须匹配模式、源码和板卡身份。

本机Python使用仓库.venv，不使用旧Anaconda。验证命令：

```powershell
$env:PYTHONPATH = 'backend'
.\.venv\Scripts\python.exe -B -m unittest discover -s backend/tests
.\.venv\Scripts\python.exe -B firmware/tests/test_profile.py
.\.venv\Scripts\python.exe -B firmware/tests/test_controller_vectors.py
cd frontend
npm test
npm run build
```

C++测试用本机g++编译到英文TEMP路径，包含实际协议、控制核心和遥测序列化；测试夹具不是产品模拟输入。无动力检查结束须STOP并确认owner=NONE、参考清空、软件夹爪打开、输出锁定；有动力结束先STOP，按现场支撑确认流程释放PWM及断动力。未完成按钮、佩戴或物理拔插时如实标为待测。
