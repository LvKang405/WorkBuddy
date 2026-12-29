# FAST-Calib2 WSL 环境部署进度记录

> 目的：任何中断（重启/断电/会话结束）后，读本文件即可从断点继续。
> 最后更新：2026-12-22 09:32 (GMT+8)

## 目标环境

| 组件 | 目标版本 | 状态 |
|------|---------|------|
| WSL | WSL2 | ✅ 已就绪 |
| Ubuntu | 20.04.6 LTS (Focal) | ✅ 已安装为独立发行版 `Ubuntu-20.04` |
| ROS | Noetic | ✅ 已安装（ros-noetic-desktop-full） |
| Python | 3.8 | ✅ 3.8.10 |
| GCC | 9.x | ✅ 9.4.0 |
| CMake | 3.16.x | ✅ 3.16.3 |
| PCL | 1.10.x | ✅ 1.10.0 |
| OpenCV | 4.2.x | ✅ 4.2.0 |
| Eigen | 3.3.x | ✅ 已装 |
| FAST-Calib2 编译 | 官方 CMakeLists | ✅ 三节点编译成功 |
| 示例数据 | 官方 AVIA/Hesai | ✅ AVIA mid.bag+mid.bmp 已下载并跑通 |
| 示例标定 | 单场景外参 | ✅ 成功，结果见 calib_results/ |

## 已完成的工作

1. **系统检查**：Windows 11 Pro (26300)，WSL 功能与 VirtualMachinePlatform 已启用。
2. **WSL 工具恢复**：`wsl.exe` 曾被安全策略黑名单拦截，用户已解除，命令可用。
3. **Ubuntu 20.04 安装**：
   - 微软在线列表已下架 Ubuntu-20.04，改用官方 rootfs 镜像导入方式。
   - 镜像：`https://cloud-images.ubuntu.com/releases/focal/release/ubuntu-20.04-server-cloudimg-amd64-root.tar.xz`（384MB，分段并发下载，已校验大小 402636132 字节一致）。
   - 导入命令：`wsl --import Ubuntu-20.04 "C:\WSL\Ubuntu-20.04" "<镜像路径>" --version 2`
   - 现有 `Ubuntu-22.04` 未做任何改动（用户要求：不动系统内容）。
4. **apt 源验证**：archive.ubuntu.com focal 源可用。
5. **ROS 密钥**：从 keyserver.ubuntu.com 导入 F42ED6FBAB17C654（raw.githubusercontent.com 连接被重置，故改用 keyserver）。
6. **基础工具**：Python 3.8.10 / GCC 9.4.0 / CMake 3.16.3 已装。

## 当前状态（2026-12-21 21:15）

- ✅ 环境全部部署完成，8 个阶段标记齐全（`/root/.calib_stages/`）。
- ✅ 三个可执行文件：`fast_calib`、`multi_fast_calib`、`lidar_center_test`。
- ✅ WSLg 可用（DISPLAY=:0），可跑 RViz。
- ⏳ 示例数据：`calib_data/` 目前为空。Google Drive 对匿名 gdown 下载触发限流（24h），已提取全部文件直链，需用户用浏览器登录后手动下载。
- 用户已挂梯子（本地代理端口 7890，Windows 侧可用；WSL 侧因梯子未开"允许局域网连接"无法直连）。

## 已完成：示例数据标定（2026-12-22 09:28）

- 用户下载数据到 `F:\Data\Lite3\FastCalib2\AVIA\`（mid.bag + 名为 download 的 bmp）。
- 已复制到 `~/catkin_ws/src/FAST-Calib2/calib_data/avia/`（bmp 重命名为 mid.bmp）。
- ✅ `lidar_center_test`：4 圆心提取成功，几何误差 6.31mm，半径误差 1.64mm。
- ✅ `roslaunch fast_calib calib.launch rviz:=false`：单场景标定成功，输出外参。
- 结果文件已复制到 Windows `calib_results/`，详见 `calib_results/标定结果说明.md`。

## 待做（可选）

- 多场景联合标定：需下载 left.bag、right.bag，运行 `multi_calib.launch`。
- 机械雷达示例：需下载 hesai-jt128 数据。

## 关键文件清单

| 文件 | 用途 |
|------|------|
| `setup_fastcalib2.sh` | 完整配置脚本（初版，ROS key 步骤因网络失败） |
| `setup_continue.sh` | 续接脚本（从 ROS 安装开始，推荐使用） |
| `download_rootfs.sh` | 分段并发下载 Ubuntu 20.04 rootfs |
| `ubuntu-20.04-rootfs.tar.xz` | 已下载的 rootfs 镜像（384MB，可保留或删除） |
| `parts/` | 分段下载的分片（合并后已无用，可删除） |
| `PROGRESS.md` | 本进度记录 |
| `setup_resume.sh` | 断点续跑配置脚本（推荐，带阶段标记） |
| `示例数据下载链接.md` | 全部示例数据的浏览器直链对照表 |
| `FAST-Calib2完整操作说明.md` | 从数据录制到标定计算的全流程文档 |

## 注意事项

- 所有 wsl 命令在 Git Bash 下需加 `MSYS_NO_PATHCONV=1`，否则 Linux 路径会被转换成 Windows 路径。
- WSL 输出中文乱码是编码显示问题，不影响功能。
- 用户明确要求：不改动现有 Ubuntu-22.04 和系统设置；新环境全部在 Ubuntu-20.04 内。
- FAST-Calib2 官方 CMakeLists 硬性要求 PCL 1.10；catkin 组件：roscpp sensor_msgs pcl_ros pcl_conversions geometry_msgs；依赖 livox_ros_driver。
