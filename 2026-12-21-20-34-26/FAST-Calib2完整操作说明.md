# FAST-Calib2 完整操作说明（数据录制 → 标定计算）

> 适用环境：WSL2 / Ubuntu 20.04.6 LTS / ROS Noetic / PCL 1.10 / OpenCV 4.2
> 源码位置（WSL 内）：`~/catkin_ws/src/FAST-Calib2`
> 工作空间：`~/catkin_ws`

---

## 〇、环境确认（每次新开终端先执行）

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
rospack find fast_calib    # 应输出 /root/catkin_ws/src/FAST-Calib2
```

这两行已写入 `~/.bashrc`，正常新开终端会自动加载。DISPLAY=:0（WSLg）已配置，可直接运行 RViz 图形界面。

---

## 一、标定板制作（算法前提）

FAST-Calib2 使用**反射环形标定板**（区别于一代 FAST-Calib 的圆孔板），包含：
- **4 个反射圆环**：供激光雷达提取圆心
- **4 个视觉标记（ArUco）**：供相机提取

制作要求：
- 底板：PVC，厚度 ≥ 1cm（防弯曲）
- 反射环：3M 工程级反光贴膜
- 尺寸参数必须与 `config/qr_params.yaml` 一致（见第三节）：
  - `marker_size: 0.20` — ArUco 标记边长 0.20m
  - `delta_width_qr_center: 0.55` — 水平方向两标记中心距的一半
  - `delta_height_qr_center: 0.35` — 垂直方向两标记中心距的一半
  - `delta_width_circles: 0.5` — 水平方向两圆环中心距
  - `delta_height_circles: 0.4` — 垂直方向两圆环中心距
  - `circle_radius: 0.12` — 反射环中心线半径

标定板图纸见源码 `pics/FAST-Calib2-board.png`。

---

## 二、数据录制（采集自己的数据）

### 2.1 录制要求

- 录制 **rosbag**：包含点云话题（`sensor_msgs/PointCloud2` 或 `livox_ros_driver/CustomMsg`）
- 录制**对应图像**（PNG/BMP/JPG），与点云时刻同步
- 采集时**标定板和传感器保持静止**
- 每个场景录 5–10 秒即可
- 单场景标定：1 个场景；多场景联合标定：至少 3 个场景

### 2.2 录制命令

```bash
# 启动雷达驱动（以 Livox Mid360 为例，依实际雷达调整）
roslaunch livox_ros_driver livox_lidar.launch

# 录制 rosbag（点云话题按实际改，如 /livox/lidar 或 /lidar_points）
rosbag record -O scene1.bag /livox/lidar

# 同步拍摄标定板图像，保存为 scene1.bmp
# （可用相机驱动 topic 转图片，或独立相机拍摄）
```

### 2.3 相机内参准备

用 `kalibr` 或 OpenCV 标定相机，得到内参矩阵，填入 `config/qr_params.yaml`：

```yaml
camera_width: 2448
camera_height: 2048
fx: 2364.049767406230
fy: 2368.875165893467
cx: 1211.209298385360
cy: 1040.561211270159
k1: -0.051619025360610
k2: 0.125944589327291
p1: -0.0002140931408129925
p2: 0.0006409200928440982
```

### 2.4 雷达安装方向

在 `config/qr_params.yaml` 中描述雷达坐标系朝向（取值必须是有符号且互相垂直的轴）：

```yaml
lidar_forward_axis: "+x"   # 雷达哪个原生轴指向物理前方
lidar_up_axis: "+z"        # 雷达哪个原生轴指向物理上方
# 左方向由 up × forward 自动推导
```

---

## 三、数据放置（官方示例数据 / 自己的数据）

### 3.1 目录结构

```
~/catkin_ws/src/FAST-Calib2/calib_data/
├── avia/                    # 固态雷达示例（AVIA）
│   ├── left.bag
│   ├── left.bmp
│   ├── mid.bag
│   ├── mid.bmp
│   ├── right.bag
│   └── right.bmp
└── hesai-jt128/             # 机械雷达示例（Hesai JT128）
    ├── left.bag
    ├── mid.bag
    └── right.bag
```

### 3.2 从 Windows 复制到 WSL

```bash
# 假设下载到 Windows 下载目录
mkdir -p ~/catkin_ws/src/FAST-Calib2/calib_data/avia
cp /mnt/c/Users/Administrator/Downloads/mid.bag \
   ~/catkin_ws/src/FAST-Calib2/calib_data/avia/
cp /mnt/c/Users/Administrator/Downloads/mid.bmp \
   ~/catkin_ws/src/FAST-Calib2/calib_data/avia/
```

官方示例数据下载链接见 `示例数据下载链接.md`（需挂梯子，用浏览器下载）。

---

## 四、参数配置

编辑 `~/catkin_ws/src/FAST-Calib2/config/qr_params.yaml`，重点确认：

```yaml
# 输入数据路径
bag_path: "$(find fast_calib)/calib_data/avia/mid.bag"
image_path: "$(find fast_calib)/calib_data/avia/mid.bmp"
lidar_topic: "/livox/lidar"       # 固态雷达用 /livox/lidar；机械雷达按实际改

# 雷达类型对应
use_auto_lidar_roi: true          # 自动提取标定板 ROI，一般保持 true

# 输出路径
output_path: "$(find fast_calib)/output"
```

运行前清空输出目录：
```bash
rm -f ~/catkin_ws/src/FAST-Calib2/output/*
```

---

## 五、运行标定

### 5.1 单场景标定（首次运行，推荐）

```bash
# 终端 1：启动 ROS master
roscore

# 终端 2：运行标定
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
roslaunch fast_calib calib.launch
```

也可通过 launch 参数临时覆盖 YAML 配置（无需改文件）：

```bash
roslaunch fast_calib calib.launch \
  bag_path:=/root/catkin_ws/src/FAST-Calib2/calib_data/avia/mid.bag \
  image_path:=/root/catkin_ws/src/FAST-Calib2/calib_data/avia/mid.bmp \
  lidar_topic:=/livox/lidar \
  lidar_forward_axis:=+x \
  lidar_up_axis:=+z \
  rviz:=true
```

- 若不需要图形界面：`rviz:=false`（WSL 无显示时）
- 程序会在 RViz 中显示点云配准结果，并在终端打印外参 `T_cam_lidar`

### 5.2 圆心提取单独测试（验证雷达数据）

正式标定前，可先单独测试反射环圆心提取：

```bash
rosparam load ~/catkin_ws/src/FAST-Calib2/config/qr_params.yaml /
rosparam set /output_path "$(rospack find fast_calib)/output"

# 固态雷达（AVIA）
rosrun fast_calib lidar_center_test \
  calib_data/avia/left.bag /livox/lidar solid

# 机械雷达（Hesai JT128）
rosrun fast_calib lidar_center_test \
  calib_data/hesai-jt128/left.bag /lidar_points mech
```

输出（在 `output/` 目录）：
- `*_centers.txt` — 提取的圆环中心坐标
- `*_debug_cloud.pcd` — 调试点云（橙色=高反射环点，绿色=边界点，白色=拟合圆心）
- 可用 `pcl_viewer` 查看：`pcl_viewer output/*_debug_cloud.pcd`

### 5.3 多场景联合标定（≥3 场景）

1. 分别对 left / mid / right 三个场景运行单场景标定，各自生成圆心记录。
2. 圆心记录会写入 `output/circle_center_record.txt`。
3. 运行联合优化：

```bash
roslaunch fast_calib multi_calib.launch
```

结果保存到 `output/` 下的多场景标定文件，终端打印联合优化后的外参。

---

## 六、结果解读

- 终端输出 `[Result] Multi-scene calibration: extrinsic parameters T_cam_lidar = ...`
- `T_cam_lidar` 是雷达到相机的外参（旋转矩阵 + 平移向量）
- 外参结果保存为 YAML/TXT，可用于 FAST-LIVO2 等下游算法

---

## 七、常见问题

| 问题 | 原因 | 解决 |
|------|------|------|
| `roslaunch` 找不到包 | 环境变量未加载 | `source ~/catkin_ws/devel/setup.bash` |
| RViz 打不开 | WSLg/显示问题 | 加 `rviz:=false`，或检查 DISPLAY=:0 |
| PCL 版本错误 | 需 ≥1.10 | `dpkg -l \| grep libpcl-dev` 确认 1.10.0 |
| 圆心提取失败 | 雷达类型选错 | 固态用 `solid`，机械用 `mech` |
| 数据路径错误 | YAML 路径不匹配 | 检查 `bag_path`/`image_path` 实际存在 |
| Google 下载限流 | 匿名 API 配额 | 浏览器登录后手动下载 |

---

## 八、一键运行脚本（示例数据到位后）

数据按第三节放好后，执行：

```bash
cat > ~/run_fastcalib2.sh << 'EOF'
#!/bin/bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
roscore &
 sleep 3
rm -f ~/catkin_ws/src/FAST-Calib2/output/*
roslaunch fast_calib calib.launch \
  bag_path:=/root/catkin_ws/src/FAST-Calib2/calib_data/avia/mid.bag \
  image_path:=/root/catkin_ws/src/FAST-Calib2/calib_data/avia/mid.bmp \
  lidar_topic:=/livox/lidar rviz:=false
EOF
chmod +x ~/run_fastcalib2.sh
bash ~/run_fastcalib2.sh
```
