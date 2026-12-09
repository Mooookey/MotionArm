# MotionArm 三维控制台

Vue 3 / TypeScript / Three.js / ECharts 控制台，连接本机 FastAPI。执行端可明确选择 virtual、robot_no_power 或 robot_powered。实时实体控制始终由腕端经 ESP-NOW 到 robot，本机双USB不转发实时姿态目标。

先按 [本机启动](../docs/Local_Quickstart.md) 运行后端，再在本目录执行：

```powershell
npm ci
npm run dev -- --host 127.0.0.1
```

打开 http://127.0.0.1:5173 。串口由后端独占，不能同时用Arduino串口监视器。腕端使用USB att:3/115200；robot无动力USB v2/115200、有动力USB v4/230400。当前实时状态schema6，历史记录保留自身版本和目标语义。

实时跟随采用完整四元数固定参考，Roll控制底座、Pitch以1:1协同双臂；A点击开始/暂停，B点击夹爪。夹爪首次闭合起5000ms内强制请求打开，包含闭合推进，暂停不续期。安装保持芯片正面向下、X向右、Y向手肘、Z向下。实体配置v4符号[-1,-1]，虚拟/无动力保持原v3符号[+1,-1]。详见 [控制台语义](../docs/16_Virtual_Console.md) 和 [空载实测](../docs/18_Powered_Empty_Trial.md)。

三维模型的尺寸、层级和零姿态保持不变。界面区分请求、软件输出目标和缺失的实体反馈；measured始终null。PWM写入成功和ACK不等于实物到位，历史预览也不是实体已接纳目标。

动作库支持只读选择、导出和时间轴预览。虚拟回放与实体单次回放使用独立入口；查看、拖动或切换页面不会发送控制命令。首版实体回放只支持当前profile匹配的完整实体schema5/6记录，三轴和夹爪一起执行，1倍速单次，仅开始和停止，限速优先允许延时。执行包完整上传后仍需明确开始；腕端保持在线，仅负责停机，任一A/B点击或断链都停止并请求开爪。完整说明见 [实体回放](../docs/19_Physical_Replay.md)。

有动力输出需独立准备、现场托住/对齐/通电确认和使能保持。回放不自动使能或初始化；刷新、重连和重启不恢复动作。结束先停止/请求开爪；释放PWM或断电前先托住并确认。不进行带载抓放。

```powershell
npm test
npm run build
npm run preview
```

生产预览 http://127.0.0.1:4173 ，通过Vite代理本机FastAPI。构建产物与临时日志应留在英文TEMP目录，源码不保存现场临时文件。
