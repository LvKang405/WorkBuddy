#!/bin/bash
# FAST-Calib2 原生开发环境一键配置脚本
# 目标环境: Ubuntu 20.04 LTS + ROS Noetic + PCL 1.10 + OpenCV 4.2 + Eigen 3.3
# 用法: 在 Ubuntu 20.04 WSL 中执行  bash setup_fastcalib2.sh

set -e

echo "========== [1/9] 更新系统 =========="
sudo apt update
sudo apt upgrade -y

echo "========== [2/9] 安装基础工具 =========="
sudo apt install -y software-properties-common curl wget git build-essential cmake python3-pip pkg-config

echo "========== [3/9] 添加 ROS 源并安装 ROS Noetic =========="
sudo sh -c '. /etc/lsb-release && echo "deb http://packages.ros.org/ros/ubuntu focal main" > /etc/apt/sources.list.d/ros-latest.list'
curl -sSL 'https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc' | sudo apt-key add -
sudo apt update
sudo apt install -y ros-noetic-desktop-full

echo "========== [4/9] 初始化 rosdep =========="
sudo rosdep init 2>/dev/null || true
rosdep update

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
# Livox 驱动 (FAST-Calib2 依赖 livox_ros_driver::CustomMsg)
git clone https://github.com/Livox-SDK/livox_ros_driver.git
# FAST-Calib2 主仓库
git clone https://github.com/xuankuzcr/FAST-Calib2.git
cd ~/catkin_ws
catkin_make
if ! grep -q "source ~/catkin_ws/devel/setup.bash" ~/.bashrc; then
  echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
fi
source ~/catkin_ws/devel/setup.bash

echo "========== [9/9] 环境校验 =========="
echo "--- 版本信息 ---"
lsb_release -a 2>/dev/null | grep -E 'Description|Release'
python3 --version
gcc --version | head -1
cmake --version | head -1
echo -n "PCL:    "; pkg-config --modversion pcl_common
echo -n "OpenCV: "; pkg-config --modversion opencv4
echo -n "Eigen:  "; grep -E 'EIGEN_WORLD_VERSION|EIGEN_MAJOR_VERSION|EIGEN_MINOR_VERSION' /usr/include/eigen3/Eigen/src/Core/util/Macros.h | head -3 | awk -F' ' '{print $3}' | paste -sd. -
echo "--- 可执行文件 ---"
ls -l ~/catkin_ws/devel/lib/fast_calib/ 2>/dev/null || true

echo ""
echo "========== 安装完成 =========="
echo "后续步骤:"
echo "  1. 将数据放入 ~/catkin_ws/src/FAST-Calib2/calib_data/"
echo "  2. 配置 config/qr_params.yaml 中的雷达安装方向"
echo "  3. roslaunch fast_calib calib.launch"
