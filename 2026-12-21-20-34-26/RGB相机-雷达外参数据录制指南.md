# FAST-Calib2：RGB 相机 + 雷达外参数据录制指南

> 适用目标：只标定 **RGB 相机 ↔ 雷达外参**（不需要 IMU，不需要多相机）
> 环境：WSL2 `Ubuntu-20.04` + ROS Noetic + FAST-Calib2（已部署完成）
> 版本：2026-12-26

---

## 0. 先明确三件事（最容易踩的坑）

1. **不能用你之前拍的 218 张棋盘格照片做外参。**
   `F:\Data\Lite3\merged_png` 是 16×11 方格棋盘格，只用于标定**相机内参**。
   FAST-Calib2 外参算法依赖 **4 个高反光圆环（雷达用）+ 4 个 ArUco 标记（相机用）** 的专用 3D 标定板，算法里硬编码了 `TARGET_NUM_CIRCLES = 4`，并且 ArUco 字典固定为 `DICT_6X6_250`、ID 为 `1, 2, 3, 4`（源码 `src/qr_detect.hpp`）。

2. **静态采集，不需要硬件同步。**
   源码 `src/data_preprocess.hpp` 会把 bag 里**所有帧的点云累积成一个点云**，而图像是单独 `cv::imread` 读的一张静态图。两者之间**没有时间戳匹配**——只要录制 bag 和抓图时**标定板与传感器都保持不动**，就是合法的一对数据。
   → 所以 **bag 只录 3~5 秒即可**，不要边走边录、不要晃板子。

3. **图像分辨率必须和配置一致。**
   源码 `include/common_lib.h::validateCameraCalibrationForImage` 会硬性校验 `camera_width/height` 等于输入图像尺寸，否则直接退出。你标定的相机是 **640×480**，所以采集的图像必须保持 640×480，不能缩放/裁剪。

---

## 1. 制作 FAST-Calib2 标定板

官方图纸已复制到工作区：

| 文件 | 用途 |
|---|---|
| `calib_results/FAST-Calib2_board.pdf` | **打印用** 1:1 图纸（含 ArUco 6×6 标记与圆环位置） |
| `calib_results/FAST-Calib2-board.png` | 尺寸标注示意图 |

制作要点（README 原文要求）：
- 板材：PVC，**厚度 ≥ 1 cm**，防止弯曲变形
- 圆环：贴 **3M 工程级反光膜**（engineering-grade reflective film），不是普通白纸/胶带，反光强度直接决定圆心提取成败
- 打印 PDF 时选择 **100% / 实际大小**，不要用「适应页面」缩放
- 做好后用尺子实测以下尺寸，填进 `qr_params.yaml`：

| 参数 | 含义 | 官方默认 |
|---|---|---|
| `marker_size` | ArUco 标记边长（m） | 0.20 |
| `delta_width_qr_center` | 左右两个 ArUco 中心距的一半（m） | 0.55 |
| `delta_height_qr_center` | 上下两个 ArUco 中心距的一半（m） | 0.35 |
| `delta_width_circles` | 左右两个反光环中心距（m） | 0.50 |
| `delta_height_circles` | 上下两个反光环中心距（m） | 0.40 |
| `circle_radius` | 反光环中心线半径（m） | 0.12 |
| `annulus_half_width` | 环带半宽 = (外半径−内半径)/2（m） | 0.025 |
| `board_width` / `board_height` | 板子宽 / 高（m） | 1.4 / 1.0 |

> 若你直接按官方 PDF 1:1 制作，可先用默认值；实测有偏差就改成实测值。

---

## 2. 录制前的环境检查（WSL 内）

打开 WSL `Ubuntu-20.04` 终端：

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash

# 1) 看有哪些雷达 / 相机话题
rostopic list

# 2) 确认雷达消息类型（关键）
rostopic info /livox/lidar
rostopic hz /livox/lidar

# 3) 确认图像话题与分辨率
rostopic info /camera/image_raw
rostopic hz /camera/image_raw
```

FAST-Calib2 支持的雷达消息类型（`src/data_preprocess.hpp`）：

| 雷达类型 | 消息类型 | 判定条件 | 处理方式 |
|---|---|---|---|
| 固态（Livox Mid360 / AVIA 等） | `livox_ros_driver/CustomMsg` | 含 `line` 字段 | `solid` |
| 机械 / 通用 PointCloud2 | `sensor_msgs/PointCloud2` | **含 `ring` 字段** | `mech` |
| 固态 / 通用 PointCloud2 | `sensor_msgs/PointCloud2` | **无 `ring` 字段** | `solid` |

**必须有点云强度信息**：`intensity` 或 `reflectivity` 字段至少一个，否则提不出反光环（代码里强度字段缺失时全置 0）。

---

## 3. 录制一组数据（bag + 单张图像）

以雷达话题 `/livox/lidar`、图像话题 `/camera/image_raw` 为例，按姿态命名每组文件（`mid` / `left` / `right`）。

### 终端 1：ROS Master

```bash
source /opt/ros/noetic/setup.bash
roscore
```

### 终端 2：启动雷达驱动 + 相机驱动

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
# 换成你实际的雷达、相机驱动启动命令，例如：
# roslaunch livox_ros_driver2 msg_MID360.launch
# rosrun usb_cam usb_cam_node _video_device:=/dev/video0
```

### 终端 3：把标定板摆好，**保持静止**，录 bag + 抓图

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash

mkdir -p ~/catkin_ws/src/FAST-Calib2/calib_data/my_cam_lidar

# 3.1 录 3~5 秒雷达点云（只录雷达话题即可，不用录图像话题）
rosbag record -O ~/catkin_ws/src/FAST-Calib2/calib_data/my_cam_lidar/mid.bag /livox/lidar
# 等 3~5 秒后按 Ctrl+C 结束

# 3.2 同一静止姿态下抓一张图（确保 640×480）
python3 ~/save_frame.py /camera/image_raw ~/catkin_ws/src/FAST-Calib2/calib_data/my_cam_lidar/mid.bmp
```

`save_frame.py` 已放在工作区并同步到 WSL `/root/`，它会订阅一帧、校验分辨率、直接保存为 bmp/png。若你用其他方式抓图（如 `rosrun image_view image_saver` 或相机 SDK 截图），只要保证 **640×480、无裁剪缩放、与 bag 同一静止姿态** 即可。

### 如果同时录制图像 + 雷达：仍须单独导出一张图片

```bash
# 同时录两个话题
rosbag record -O ~/catkin_ws/src/FAST-Calib2/calib_data/my_cam_lidar/mid.bag \
  /livox/lidar /camera/image_raw

# 事后从 bag 里挑一帧导出成独立图片（仍是算法必需的输入）
python3 ~/extract_image_from_bag.py \
  ~/catkin_ws/src/FAST-Calib2/calib_data/my_cam_lidar/mid.bag \
  /camera/image_raw \
  ~/catkin_ws/src/FAST-Calib2/calib_data/my_cam_lidar/mid.bmp \
  --index 0 --width 640 --height 480
```

**为什么不能省**：源码 `src/data_preprocess.hpp` 中，图像只通过 `cv::imread(image_path)` 从磁盘读取单张图；bag 读取时 `rosbag::View` 只查询 `lidar_topic` 一个话题，bag 内的图像消息会被完全忽略。所以同时录图像话题的好处是**可事后挑帧**（挑 ArUco 最清晰、无运动模糊的一帧，用 `--index N` 指定），而不是省掉图片文件。

> 静态采集下任意一帧都能与累积点云配对；若采集过程中有轻微移动，建议选时间与大多数点云帧接近的那一帧。

### 文件命名（无强制要求，但建议这样配对）

- **算法不检查文件名**：图像完全按 `image_path` 参数指定的路径由 `cv::imread` 读取，任意文件名、常见扩展名（`.bmp` / `.png` / `.jpg`）均可；多场景标定 `multi_fast_calib` 也不读图片文件，而是读 `output/circle_center_record.txt`。
- **推荐配对命名**：`mid.bag` ↔ `mid.bmp`、`left.bag` ↔ `left.bmp`、`right.bag` ↔ `right.bmp`，便于多场景管理与核对。
- **建议用 `.bmp` 无损格式**（官方示例即 `mid.bmp`），路径避免中文和空格。

> ⚠️ 多场景联合标定时，单场景每次运行都会把圆心对以 `std::ios::app` **追加**写入 `output/circle_center_record.txt`。所以依次跑完 mid / left / right 之前**不要清空 `output/`**，否则累计场景记录会被删掉；全部跑完后再执行 `roslaunch fast_calib multi_calib.launch`。

### 建议采集 3 个姿态（单场景也能出结果，3 场景更稳）

| 姿态 | 文件名 | 摆法 |
|---|---|---|
| 正对 | `mid.bag` + `mid.bmp` | 标定板正对雷达与相机光轴之间 |
| 偏左 | `left.bag` + `left.bmp` | 板子/传感器相对转约 25°~35° |
| 偏右 | `right.bag` + `right.bmp` | 反向转约 25°~35° |

每个姿态单独录一个 bag + 一张图。**只做外参的话先跑 `mid` 一组即可**，效果不满意再补 `left`/`right` 跑多场景联合标定（`multi_calib.launch`）。

**摆板要求**：
- 距离 1~3 m，标定板在画面中占 1/3 ~ 2/3
- **4 个 ArUco 标记全部清晰可见**，避免遮挡、过曝、运动模糊
- **4 个反光环全部落在雷达 FOV 内**，尽量正对雷达（入射角小，回波强）
- 雷达与相机都固定好，采集期间不要移动
- 避开阳光直射板面、强反光地面干扰

---

## 4. 配置 `qr_params.yaml`

工作区已备好模板 `calib_results/qr_params_my_cam.yaml`（WSL `/root/qr_params_my_cam.yaml`），它预填了你的 RGB 相机内参与 640×480 分辨率：

```yaml
camera_width: 640
camera_height: 480
fx: 532.906453655440373      # 全量 218 张版（RMS 3.4493 px）
fy: 531.435434277439185
cx: 340.956311342715878
cy: 257.545884806841741
k1: 0.063919446399502
k2: -0.203274550729174
p1: 0.004270065157172
p2: 0.009357769412898
```

> 如果想用精度更高的剔除版（115 张好图，RMS 0.666 px），把这段替换为 `calib_results/intrinsics_merged_png.yaml` 里的值：
> `fx=618.6196, fy=617.2510, cx=344.8010, cy=253.2771, k1=0.160904, k2=-0.368805, p1=0.004150, p2=0.007752`

还需按实际修改以下几项：

```yaml
# Input
  lidar_forward_axis: "+x"     # 雷达自身哪个轴指向「前」，取值 ±x/±y/±z
  lidar_up_axis: "+z"          # 雷达自身哪个轴指向「上」，left 自动由 up × forward 推导
  lidar_topic: "/livox/lidar"  # 改成你实际的雷达话题
  bag_path: "$(find fast_calib)/calib_data/my_cam_lidar/mid.bag"
  image_path: "$(find fast_calib)/calib_data/my_cam_lidar/mid.bmp"
```

同时把第 1 节量出的**标定板几何参数**填进 `# Calibration target parameters` 段。

---

## 5. 跑标定与验证

### 步骤 A：先单独验证雷达反光环圆心提取（强烈建议）

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash

cd ~/catkin_ws/src/FAST-Calib2
roscore >/tmp/roscore.log 2>&1 &
sleep 2
rosparam load /root/qr_params_my_cam.yaml /
rosparam set /output_path "$(rospack find fast_calib)/output"

# 固态雷达用 solid；机械雷达（PointCloud2 带 ring）用 mech
rosrun fast_calib lidar_center_test \
  calib_data/my_cam_lidar/mid.bag /livox/lidar solid
```

看输出里的 **4 个圆心**、几何一致性误差和半径误差；同时可用 `output/*_debug_cloud.pcd` 在 RViz 里核对绿色环点是否贴合反光环。若检测不到 4 个圆心，先排查反光膜、标定板几何参数、雷达强度字段，不要直接跑外参。

### 步骤 B：单场景 RGB 相机-雷达外参标定

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash

cd ~/catkin_ws/src/FAST-Calib2
roslaunch fast_calib calib.launch \
  config_file:=/root/qr_params_my_cam.yaml \
  rviz:=false
```

或不用配置文件路径，直接命令行覆盖：

```bash
roslaunch fast_calib calib.launch \
  config_file:=/root/qr_params_my_cam.yaml \
  bag_path:=/root/catkin_ws/src/FAST-Calib2/calib_data/my_cam_lidar/mid.bag \
  image_path:=/root/catkin_ws/src/FAST-Calib2/calib_data/my_cam_lidar/mid.bmp \
  lidar_topic:=/livox/lidar \
  rviz:=false
```

WSLg 支持图形界面，想看实时可视化把 `rviz:=false` 去掉即可。

### 步骤 C：读取结果

输出在 `~/catkin_ws/src/FAST-Calib2/output/`：

| 文件 | 内容 |
|---|---|
| `single_calib_result.txt` | 最终外参 `Rcl` / `Pcl`（FAST-LIVO2 格式，雷达→相机） |
| `circle_center_record.txt` | 雷达/相机圆心对应记录 |
| `qr_detect.png` | ArUco 与圆心检测可视化（先肉眼确认 4+4 全中） |
| `colored_cloud.pcd` | 用外参投影着色的点云（直观检验配准质量） |

---

## 6. 常见问题排查

| 现象 | 原因 / 处理 |
|---|---|
| `Image is empty` 或内参校验报错 | 图片路径不对，或分辨率不是 640×480 |
| `Expected 4 camera target centers, got N` | ArUco 未全检出：确认用官方 `DICT_6X6_250` ID 1/2/3/4 图纸、4 个标记无遮挡不过曝、内参准确 |
| `Expected 4 LiDAR target centers, got N` | 反光环提取失败：确认贴的是 3M 工程级反光膜、点云有 `intensity`/`reflectivity`、板子几何参数与实物一致、环全部在 FOV 内 |
| `Unknown LiDAR message type` | 话题不对，或消息既不是 `livox_ros_driver/CustomMsg` 也不是 `sensor_msgs/PointCloud2` |
| 圆心提取慢 | bag 录太久导致累积点数过多，控制在 3~5 秒静态即可 |
| 外参平移结果明显不对 | 优先检查内参精度（建议用 RMS 0.666 px 版）、标定板几何尺寸、板子是否弯曲 |

---

## 7. 文件清单

| 文件 | 位置 | 说明 |
|---|---|---|
| 本指南 | 工作区 / WSL `/root/` | 录制全流程 |
| `save_frame.py` | 工作区 / WSL `/root/` | ROS 单帧抓图脚本（含分辨率校验） |
| `extract_image_from_bag.py` | 工作区 / WSL `/root/` | 从已录 bag 中抽帧导出独立图片（含分辨率校验） |
| `qr_params_my_cam.yaml` | `calib_results/` / WSL `/root/` | 预填你相机内参的配置模板 |
| `FAST-Calib2_board.pdf` | `calib_results/` | 标定板 1:1 打印图纸 |
| `FAST-Calib2-board.png` | `calib_results/` | 标定板尺寸标注图 |
| `intrinsics_merged_png.yaml` | `calib_results/` | 115 张高质量视角内参（RMS 0.666 px，推荐） |
| `intrinsics_all218.yaml` | `calib_results/` | 全量 218 张内参（RMS 3.4493 px） |
