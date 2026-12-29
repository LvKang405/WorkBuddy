# ROS camera_calibration 相机标定操作指南

> 环境：WSL2 / Ubuntu 20.04.6 / ROS Noetic（camera_calibration 已随 desktop-full 安装，WSLg 可用）
> 用途：标定相机内参，结果填入 FAST-Calib2 的 `config/qr_params.yaml`

## 前置准备

### 1. 打印棋盘格标定板
- 下载：https://github.com/ros-perception/image_pipeline/blob/noetic/camera_calibration/files/calib_bw_8x6.pdf
- 或搜索 "8x6 chessboard" 打印。
- **必须用尺子精确测量单个格子的实际边长**（如 0.021 m），填进 `--square` 参数。
- 贴在平整硬板上，避免弯曲。

### 2. 确认相机发布图像话题
```bash
source /opt/ros/noetic/setup.bash
rostopic list | grep -i image
rostopic hz /camera/image_raw     # 确认正常出图
```

## 标定步骤

### 终端 1：启动相机驱动（以 usb_cam 为例）
```bash
source /opt/ros/noetic/setup.bash
rosrun usb_cam usb_cam_node _video_device:=/dev/video0
```

### 终端 2：运行标定器
```bash
source /opt/ros/noetic/setup.bash
rosrun camera_calibration cameracalibrator.py \
  --size 8x6 \
  --square 0.021 \
  image:=/camera/image_raw \
  camera:=/camera
```
- `--size 8x6`：棋盘格内部角点数（列×行），不是格子数
- `--square 0.021`：单格实际边长（米）
- `image:=` / `camera:=`：实际图像话题和相机名

### 终端 3 / WSLg 弹窗：采集
- 移动棋盘格，让 X / Y / Size / Skew 四个进度条尽量变满
- 每个姿态按空格采集，累计 40+ 组
- 点 CALIBRATE（变绿）→ 等待计算 → 点 SAVE → 点 COMMIT
- 结果保存在 `~/.ros/camera_info/`

## 结果映射到 FAST-Calib2

SAVE 生成的 YAML 中：
```yaml
K: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
D: [k1, k2, p1, p2, k3]
```

填入 `config/qr_params.yaml`：
| FAST-Calib2 参数 | 来源 |
|---|---|
| fx | K[0] |
| fy | K[4] |
| cx | K[2] |
| cy | K[5] |
| k1 | D[0] |
| k2 | D[1] |
| p1 | D[2] |
| p2 | D[3] |
| camera_width/height | 标定图像分辨率 |

**关键**：`camera_width`/`height` 必须与标定图像分辨率一致，否则 FAST-Calib2 报错退出。

## 采集质量要点
- 覆盖画面四角与中心
- 多个倾斜角度和旋转姿态
- 远近距离都要有
- 棋盘格完整可见、清晰无遮挡
- 视角覆盖越充分，内参越准，外参标定越可靠

## 常见问题
| 问题 | 原因 | 解决 |
|---|---|---|
| 窗口打不开 | WSLg/DISPLAY 问题 | 确认 `echo $DISPLAY` 为 :0，或检查 WSLg |
| 检测不到棋盘格 | 尺寸填错/图片模糊 | 核对 --size 是内部角点数，确保清晰 |
| 进度条不满 | 视角覆盖不足 | 多角度多距离移动棋盘格 |
| CALIBRATE 不亮 | 样本不够 | 采够 40+ 组有效样本 |
| FAST-Calib2 报分辨率错误 | 内参分辨率不匹配 | camera_width/height 改为标定时的分辨率 |
