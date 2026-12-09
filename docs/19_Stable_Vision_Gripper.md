# 稳定视觉夹爪：当前方案与运行说明

更新：2026-12-07；分支：`Replaced-Model-Version`。

先读 [今日交接与待办](20_CV_Handoff_2026-12-07.md)。本文是当前操作说明，替代此前独立窗口优先的流程。

## 当前功能与数据流

相机 → `vision/linked_gesture.py` → MobileNetV3 Small 二分类概率 → `/ws/vision` → 后端稳定判断 → RobotLink USB 的 CV 通道 → robot 本地保护 → PCA9685 夹爪 CH12。

IMU 主链路保持：MPU6050 → wearable ESP32 → ESP-NOW → robot 本地四元数相对姿态映射、限速 → 底座与双臂。手势程序不占串口，不直接发舵机目标，不改变 ESP-NOW 腕端协议。

张手打开、握拳闭合，默认夹爪来源 CV；B 为互斥备用来源。A 短按切换姿态跟随开始／暂停，松开 A 不暂停。B 模式按住闭合、松开打开，切回 B 后须先释放再按下。

网页摄像头位于中间机械臂模型下方；右栏保留来源、概率、确认进度与执行端状态。3D 夹爪跟随执行端回传的软件目标，不跟随原始模型分数。软件目标不是编码器实测位置。

## 默认稳定策略

| 参数 | 默认值 | 行为 |
| --- | --- | --- |
| tau_ms | 150 ms | 按采集时间差做指数平滑 |
| threshold | 0.85 | 平滑概率达标才开始确认 |
| confirm_ms | 800 ms | 连续达标的最短时间 |
| min_samples | 8 | 不同的新有效样本至少 8 个 |
| max_gap_ms | 250 ms | 相邻有效样本超间隔则重新确认 |
| fresh_ms | 1000 ms | 失联请求开爪、撤销 CV |
| 闭合上限 | 30000 ms | 从首次闭合开始计时，持续握拳不续期 |

短暂反向高分、低置信度和阈值附近波动不改变已确认输出。连续握拳只产生一次闭合状态转换。启用、断开重连、超时之后必须先“稳定张手且软件打开目标到位”，才允许稳定握拳重新闭合。恢复数据不自动恢复授权。

后端统一判断，固件独立校验会话、generation、序号、新鲜度、闭合上限与重新准备门槛。CV/B 同时只接纳一个来源；停止优先，旧会话和迟到确认不能重新恢复控制。

当前二分类模型没有有手／无手判断。右手应留在绿框内，不能把背景低分解释为无手。保护能减少输出抖动，不能保证持续高置信度误判不会被接纳。

## 新电脑配置

后端和推理使用两个 Python 环境；从仓库根目录执行。已有环境可复用，安装命令只用于新电脑。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r backend/requirements.txt
python -m venv data/vision/.venv
.\data\vision\.venv\Scripts\python.exe -m pip install -r vision/requirements.txt
Copy-Item vision/config.example.json data/vision/client.json
Copy-Item vision/launcher.example.json data/vision/launcher.json
cd frontend
npm ci
```

当前运行模型已随仓库发布在 `models/MotionArmGestureModel_random_v1/`，拉取分支即可获得。配置样例使用 `../../models/MotionArmGestureModel_random_v1`（相对 `data/vision/client.json`）。它应包含 `model_config.json`、`model.py`、`predict.py`、`weights.pth` 等原模型包文件，不能只复制权重。`client.json` 指定模型目录、相机编号、`class_to_index`；相对路径以此配置文件所在目录为基准。`launcher.json` 的 `python` 指向推理环境，相对路径以仓库根目录为基准；`MOTIONARM_VISION_PYTHON` 环境变量优先。

本机已配置为复用 `exp3/vision_gripper/.venv_infer`，队员不要照抄本机绝对路径。当前模型运行包与权重在 `models/` 随 Git 发布；本机配置、依赖环境、相机预览、运行日志、数据库与固件二进制继续被 Git 忽略。

## 启动与实物操作

后端终端（仓库根目录）：

```powershell
$env:MOTIONARM_SOURCE = 'wearable'
.\.venv\Scripts\python.exe -B -m uvicorn app.main:app --app-dir backend --host 127.0.0.1 --port 8000
```

前端终端：

```powershell
cd frontend
npm run dev
```

浏览器打开本机 5173 端口。操作顺序：

1. 点击中间模型下方的「打开摄像头识别」，等待画面、新鲜数据。加载模型可能需要数秒至十几秒，不重复开独立窗口。
2. 先选虚拟执行端验证识别。实物明确选有动力模式，连接 robot；本次 robot COM7、IMU USB COM10，换电脑以枚举结果为准。串口由后端独占，关闭 Arduino 串口监视器。
3. 若需换来源，在停止、软件夹爪打开且无录制／回放时先切 CV。来源切换会清理原控制授权。
4. 实物先「准备当前执行端」。PWM 未启用时，按原流程托稳、对齐底座原位与大小臂各下倾约 45°、夹爪空载打开，确认动力后「使能 PWM 并暂停保持」。已经保持时不重复使能。
5. 放稳 IMU、松开 A/B，等待稳定；常规初始化需已有逐轴观察记录，本次现场使用「直接初始化并观察」入口，不把省略的验收写成通过。初始化后保持暂停。
6. 点「启用 CV」，稳定张手约 1 秒，看到准备完成后握拳测试。开启相机不会初始化或使能实物。
7. 需要姿态跟随时短按一次 A，从小范围空载移动开始；再短按 A 暂停。夹爪持续闭合时仍受 30 秒限制。

刷新网页会丢失当前页面的管理权，不自动恢复；重新准备、初始化、启用 CV。按钮下会显示缺少的条件。`PCA_OUTPUT_UNKNOWN` 表示输出状态无法确认，先托稳、按输出释放和重新确认流程处理，不能用重连或反复初始化绕过。

## 停止与结束的区别

| 按钮／动作 | 效果 |
| --- | --- |
| 停用并开爪 | 撤销 CV、请求开爪，相机继续运行 |
| 结束识别并开爪 | 撤销 CV、请求开爪，停止网页管理的识别进程并释放相机 |
| 顶部停止 | 停止整体跟随、请求开爪，承重关节遵循原保持逻辑 |
| 结束并保存 | 结束示教录制，保存动作记录 |
| 确认托住后释放 PWM | 现场托稳后才能操作，会释放承重关节力矩 |

结束识别与停用按钮不再依赖初始化、CV 已启用、管理权或遥测新鲜度。顶部停止不再被遥测状态禁用，录制结束也不受普通操作忙碌锁阻挡。后端无法访问时网页请求仍可能失败，不能保证实体已执行开爪。

关闭服务前先停止控制、结束识别，再分别在前后端终端 Ctrl+C。关闭网页服务不等于关闭 5V，也不等于释放 PWM；计划断电先托稳。

## 画面、延迟与预处理

最终采集请求恢复为 1280×720，完整画面等比例缩小成 960×540 预览；浏览器按图像实际比例显示，`object-fit: contain`，不裁掉边缘。绿色正方形仅标记模型 ROI，框外仍显示。中途的 640×480 试验已撤回。

模型使用图像短边 85% 的中心正方形、不镜像、BGR→RGB；按模型包整幅双线性缩放至 224×224、ImageNet 均值方差归一化。模型识别区域和全画面预览不同，不要为了填满容器改变模型裁剪。

采集、推理与发送只保留最新数据；概率最多 15 Hz，USB CV 最多 10 Hz。预览生产目标约 30 Hz，浏览器前一个请求完成后再等待 50 ms 获取最新 JPEG，不积压历史帧；实际帧率依性能而变。保留原 800 ms 确认，没有用降低阈值伪装性能优化。

网页显示推理耗时、样本年龄、预览请求耗时。它们不等于镜头到屏幕或手势到实机的端到端延迟。中间 640×480 版本短测约 13.2 fps、推理 9–19 ms、预览 HTTP 中位 18.5 ms；最终恢复 16:9 后已核对 960×540 预览，单次推理约 16.8 ms，未重新完整测量帧率与端到端延迟。

## 模型更新

先「结束识别并开爪」，替换本地模型包并修改 `client.json`，再启动识别、启用 CV、稳定张手准备。类别必须按名称映射 open/closed，并与模型包一致。后端与固件不依赖某个固定权重文件名；适配器契约变化时修改 `vision/model_adapter.py`。

当前模型：`torchvision.mobilenet_v3_small`；实验 `gesture_random_images_v1`；权重 SHA256 `61aa05913f81eeffd9b0efb7c93353a818bc88d4b862c75132539a61787a869c`。模型配置说明只做了按图像随机分层划分，`independent_session_test=false`，不代表跨环境、跨批次泛化通过。

## 接口、固件与检查

| 入口 | 用途 |
| --- | --- |
| `/ws/vision` | 独占识别会话、模型握手与概率输入 |
| `GET /api/vision/client` | 网页启动的识别子进程状态及性能指标 |
| `POST /api/vision/client/start` | 幂等启动本地配置的识别子进程，不授权机械臂 |
| `POST /api/vision/client/stop` | 撤销 CV、结束进程，不要求管理租约 |
| `GET /api/vision/client/preview` | 最新 JPEG，无帧时 204，禁止缓存 |
| `POST /api/gripper/source` | 停止且软件开爪到位后选择 CV/B |
| `POST /api/vision/enable` | 初始化和管理会话有效时启用；有动力绑定 boot/profile |
| `POST /api/vision/disable` | 停用并请求开爪 |
| `PATCH /api/vision/config` | 停用时修改稳定参数 |

`/ws/vision` 拒绝重复、倒序、旧会话、年龄 >250 ms、非法概率样本；拒绝样本不刷新存活时间。`cv_state` 含 generation、sample_seq、state_id、gesture、age_ms；停止优先，重复状态不重启夹持周期。录制补充模型标识、来源、稳定参数、CV 状态事件；历史录制保持兼容。

robot 需要 `3.2.0-powered-trial` 或 `2.2.0-no-power`、能力 `cv_gripper_v1`；旧固件明确显示不支持，B 备用由人工选择。wearable 不需为 CV 协议更新。今天已为 COM7 烧录有动力版本，并由现场确认能正常开合；完整移动、长时鲁棒性仍待验证。

```powershell
.\tools\build-local.ps1 -Action Build -Sketch robot -RobotMode powered
# 无动力版另行构建；不要混用两种固件
.\tools\build-local.ps1 -Action Build -Sketch robot -RobotMode no_power
```

本机已有忽略目录 `artifacts/cv-gripper-20261207/{powered,no_power}`，包含二进制和构建模式／哈希；不随 Git 上传。队员应从源码按本机工具链构建，烧录按既有断动力流程执行。主机 MSYS2 g++ 的 DLL 问题尚未解决，不反复运行以免弹错；Arduino ESP32 工具链是另一套，两个模式此前均已成功编译。

```powershell
$env:PYTHONPATH = 'backend;backend/tests'
.\.venv\Scripts\python.exe -B -m unittest discover -s backend/tests
.\.venv\Scripts\python.exe -B -m unittest discover -s vision -p 'test_*.py'
# 全量测试需先安装：.\.venv\Scripts\python.exe -m pip install -r backend/requirements-dev.txt
cd frontend
npm test
npm run build
```

截至交接，构建已通过；具体本轮回归与实物边界见 [交接记录](20_CV_Handoff_2026-12-07.md)。测试不会代替现场验收。

> 最新交付说明：[V3 模型与实体回放最终集成](21_Final_V3_Integration.md)。历史测试记录保留原版本含义。
