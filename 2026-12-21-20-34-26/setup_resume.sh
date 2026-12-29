#!/bin/bash
# FAST-Calib2 环境配置 - 断点续跑版
# 每个阶段有完成标记 /root/.stage_*，中断后重跑自动跳过已完成阶段
set -e

MARK=/root/.calib_stages
mkdir -p "$MARK"

done_stage() { touch "$MARK/$1"; echo "[OK] 阶段完成: $1"; }
need_stage() { [ ! -f "$MARK/$1" ]; }

echo "========== 阶段检查 =========="
for s in ros_core rosdep ros_env libs catkin_tools clone catkin_make verify; do
  if [ -f "$MARK/$s" ]; then echo "  已完成: $s"; else echo "  待执行: $s"; fi
done

if need_stage ros_core; then
  echo "========== [1] 安装 ROS Noetic =========="
  sudo apt update -qq
  sudo DEBIAN_FRONTEND=noninteractive apt install -y ros-noetic-desktop-full
  done_stage ros_core
fi

if need_stage rosdep; then
  echo "========== [2] 初始化 rosdep =========="
  sudo rosdep init 2>/dev/null || true
  rosdep update || true
  done_stage rosdep
fi

if need_stage ros_env; then
  echo "========== [3] 配置 ROS 环境变量 =========="
  grep -q "source /opt/ros/noetic/setup.bash" ~/.bashrc || echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
  done_stage ros_env
fi

if need_stage libs; then
  echo "========== [4] 安装 PCL / OpenCV / Eigen =========="
  sudo DEBIAN_FRONTEND=noninteractive apt install -y libpcl-dev libopencv-dev libeigen3-dev
  sudo DEBIAN_FRONTEND=noninteractive apt install -y \
    ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-cv-bridge \
    ros-noetic-image-transport ros-noetic-tf ros-noetic-sensor-msgs \
    ros-noetic-geometry-msgs ros-noetic-nav-msgs
  done_stage libs
fi

if need_stage catkin_tools; then
  echo "========== [5] 安装 catkin 构建工具 =========="
  sudo DEBIAN_FRONTEND=noninteractive apt install -y python3-catkin-tools python3-rosinstall python3-rosinstall-generator python3-wstool
  done_stage catkin_tools
fi

if need_stage clone; then
  echo "========== [6] 克隆源码 =========="
  mkdir -p ~/catkin_ws/src
  cd ~/catkin_ws/src
  [ -d livox_ros_driver ] || git clone https://github.com/Livox-SDK/livox_ros_driver.git || echo "WARN: livox clone failed"
  [ -d FAST-Calib2 ] || git clone https://github.com/xuankuzcr/FAST-Calib2.git
  done_stage clone
fi

if need_stage catkin_make; then
  echo "========== [7] 编译 catkin 工作空间 =========="
  cd ~/catkin_ws
  source /opt/ros/noetic/setup.bash
  catkin_make -j2
  grep -q "source ~/catkin_ws/devel/setup.bash" ~/.bashrc || echo "source ~/catkin_ws/devel/setup.bash" >> ~/.bashrc
  done_stage catkin_make
fi

echo "========== [8] 环境校验 =========="
source /opt/ros/noetic/setup.bash 2>/dev/null || true
source ~/catkin_ws/devel/setup.bash 2>/dev/null || true
python3 --version
gcc --version | head -1
cmake --version | head -1
echo -n "PCL:    "; pkg-config --modversion pcl_common 2>/dev/null || echo "N/A"
echo -n "OpenCV: "; pkg-config --modversion opencv4 2>/dev/null || echo "N/A"
echo "--- 可执行文件 ---"
ls -l ~/catkin_ws/devel/lib/fast_calib/ 2>/dev/null || echo "尚未编译"
done_stage verify
echo "========== 全部完成 =========="
