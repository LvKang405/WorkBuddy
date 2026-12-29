#!/bin/bash
# FAST-Calib2 环境配置 - 续接脚本（从 ROS 安装开始）
set -e

echo "========== [3/9] 安装 ROS Noetic =========="
sudo apt update -qq
sudo apt install -y ros-noetic-desktop-full

echo "========== [4/9] 初始化 rosdep =========="
sudo rosdep init 2>/dev/null || true
rosdep update || true

echo "========== [5/9] 配置 ROS 环境变量 =========="
if ! grep -q "source /opt/ros/noetic/setup.bash" ~/.bashrc; then
  echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
fi
source /opt/ros/noetic/setup.bash

echo "========== [6/9] 安装 PCL / OpenCV / Eigen =========="
sudo apt install -y libpcl-dev libopencv-dev libeigen3-dev
sudo apt install -y \
  ros-noetic-pcl-ros \
  ros-noetic-pcl-conversions \
  ros-noetic-cv-bridge \
  ros-noetic-image-transport \
  ros-noetic-tf \
  ros-noetic-sensor-msgs \
  ros-noetic-geometry-msgs \
  ros-noetic-nav-msgs

echo "========== [7/9] 安装 catkin 构建工具 =========="
sudo apt install -y python3-catkin-tools python3-rosinstall python3-rosinstall-generator python3-wstool

echo "========== [8/9] 创建工作空间并克隆源码 =========="
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
if [ ! -d livox_ros_driver ]; then
  git clone https://github.com/Livox-SDK/livox_ros_driver.git || echo "WARNING: livox_ros_driver clone failed"
fi
if [ ! -d FAST-Calib2 ]; then
  git clone https://github.com/xuankuzcr/FAST-Calib2.git
fi
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make -j2

if ! grep -q "source ~/catkin_ws/devel/setup.bash" ~/.bashrc; then
  echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
fi
source ~/catkin_ws/devel/setup.bash

echo "========== [9/9] 环境校验 =========="
echo "--- 版本信息 ---"
python3 --version
gcc --version | head -1
cmake --version | head -1
echo -n "PCL:    "; pkg-config --modversion pcl_common
echo -n "OpenCV: "; pkg-config --modversion opencv4
echo "--- 可执行文件 ---"
ls -l ~/catkin_ws/devel/lib/fast_calib/ 2>/dev/null || true

echo ""
echo "========== 安装完成 =========="
