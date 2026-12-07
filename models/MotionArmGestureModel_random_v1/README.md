# MotionArm 手势模型（运行包）

此目录随 Git 仓库发布，普通 git pull / clone 即可获得真实权重，无需 Git LFS 或另行下载。

- MobileNetV3 Small，open=0、closed=1。
- weights.pth、model_config.json、model.py、predict.py 为完整运行所需文件，加载时验证 SHA256。
- 输入为不镜像中心 ROI 的 RGB 图像，224×224，ImageNet 归一化；摄像头 ROI 由 vision/model_adapter.py 处理。
- 当前只针对单人右手张手／握拳，无手检测尚未实现；按图像随机划分评测，未通过独立采集批次测试。
- 推理环境安装 vision/requirements.txt；配置与启动参见 ../../vision/README.md。

## 队员配置

将 vision/config.example.json 复制到 data/vision/client.json；默认 model_dir 为 ../../models/MotionArmGestureModel_random_v1，相对于 client.json 所在目录解析。保留自己的摄像头编号和推理 Python 路径。

更换模型时同步更新本目录的四个运行文件、配置内权重哈希及 vision/model_reference.json。训练数据、原始照片、训练过程文件和本机配置不随此运行包发布。
