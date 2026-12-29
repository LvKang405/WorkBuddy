# 从 LOAM 到 DALIO：激光雷达（惯性）里程计与 SLAM 方法详细综述

> 覆盖范围：LOAM → LeGO-LOAM → LIO-SAM → FAST-LIO → FAST-LIO2 → Point-LIO → DLIO → KISS-ICP → DALIO（面向几何退化环境）
> 内容维度：原理、算法流程、关键公式、论文出处、开源代码、优缺点与选型建议
> 资料核对时间：2026-12-20（论文/代码信息以检索到的官方页面与论文原文为准）

---

## 目录

1. [发展脉络与分类框架](#1-发展脉络与分类框架)
2. [数学基础与共性技术](#2-数学基础与共性技术)
3. [各方法详细解析](#3-各方法详细解析)
   - [3.1 LOAM](#31-loam)
   - [3.2 LeGO-LOAM](#32-lego-loam)
   - [3.3 LIO-SAM](#33-lio-sam)
   - [3.4 FAST-LIO](#34-fast-lio)
   - [3.5 FAST-LIO2](#35-fast-lio2)
   - [3.6 Point-LIO](#36-point-lio)
   - [3.7 DLIO](#37-dlio)
   - [3.8 KISS-ICP](#38-kiss-icp)
   - [3.9 DALIO](#39-dalio)
4. [横向对比总表](#4-横向对比总表)
5. [选型建议](#5-选型建议)
6. [论文与代码速查表](#6-论文与代码速查表)
7. [相关延伸工作](#7-相关延伸工作)
8. [参考来源说明](#8-参考来源说明)

---

## 1. 发展脉络与分类框架

### 1.1 时间线

| 年份 | 方法 | 关键突破 |
|------|------|----------|
| 2014 | LOAM | 特征点（角点/面点）+ 点到线/面 ICP，里程计与建图双线程分离 |
| 2018 | LeGO-LOAM | 地面分割 + 两步 LM 优化，嵌入式平台轻量化 |
| 2020 | LIO-SAM | IMU 预积分 + 因子图（GTSAM），紧耦合 + 回环/GPS |
| 2021 | FAST-LIO | 流形迭代 EKF（IEKF），状态维 Kalman 增益公式 |
| 2022 | FAST-LIO2 | 直接配准原始点 + ikd-Tree，去掉特征抽取，100 Hz |
| 2023 | Point-LIO | 逐点更新，4–8 kHz 输出，随机过程增广模型抗 IMU 饱和 |
| 2023 | DLIO | 非线性几何观测器 + 连续时间运动补偿，LO/LIO 混合架构 |
| 2023 | KISS-ICP | 极简点到点 ICP + 自适应阈值，无需 IMU、免调参 |
| 2026 | DALIO | 退化感知按需计算 + 退化抑制 + MultiMap 多分辨率建图 |

### 1.2 三条技术路线

**(A) 后端优化路线（Batch Optimization / Factor Graph）**
- 代表：LOAM、LeGO-LOAM（LM 非线性最小二乘）、LIO-SAM（GTSAM 因子图 + ISAM2 增量平滑）、DLIO（因子图 + IMU 预积分）、KISS-ICP（ICP 迭代优化）。
- 特点：易于融入回环、GPS 等绝对约束；全局一致性较好；计算量通常高于滤波法。

**(B) 递推滤波路线（EKF / IEKF on Manifold）**
- 代表：FAST-LIO、FAST-LIO2、Point-LIO、DALIO。
- 特点：只维护当前状态与协方差，计算量小、频率高；缺点是天然无回环，需外挂位姿图或 GNSS 才能抑制长期漂移。

**(C) 前端表征路线**
- **特征法**：LOAM、LeGO-LOAM、LIO-SAM、FAST-LIO（一代）——抽取角点/面点，点到线/面残差。
- **直接法**：FAST-LIO2、Point-LIO、DLIO、KISS-ICP、DALIO——直接用原始点做点到面/点到点配准，免去特征抽取、对不同扫描模式 LiDAR 更通用。

**(D) 时间处理方式**
- **帧式（frame-wise）**：绝大多数方法，先累积一帧再配准，需去畸变（deskew）。
- **逐点式（point-wise）**：Point-LIO，每个点按其真实采样时刻更新状态，从架构上消除帧内运动畸变。

---

## 2. 数学基础与共性技术

### 2.1 状态表示（流形上的误差状态）

LIO 的状态通常定义在流形上：

```
X = (R, p, v, b_a, b_g [, g])
R ∈ SO(3), p,v ∈ R³, b_a,b_g ∈ R³
```

- 名义状态（nominal state）在流形上积分；误差状态（error state）在切空间用加法：
  `δx = [δθ, δp, δv, δb_a, δb_g] ∈ R¹⁵`（FAST-LIO 系列加上重力等共 18 维）。
- 状态更新使用流形 "⊞" / "⊟" 算子：`X ← X ⊞ δx`，即 `R ← R·Exp(δθ)`，其余向量直接相加。

### 2.2 IMU 传播与预积分

- **前向传播（forward propagation）**：对每个 IMU 采样，用去除偏置后的 `a_m − b_a`、`ω_m − b_g` 递推名义状态：
  ```
  p_{k+1} = p_k + v_k Δt + ½(R_k(a_m − b_a) + g)Δt²
  v_{k+1} = v_k + (R_k(a_m − b_a) + g)Δt
  R_{k+1} = R_k · Exp((ω_m − b_g)Δt)
  ```
  协方差按 `P ← F P Fᵀ + Q` 传播（F 为误差状态转移矩阵，Q 为 IMU 噪声协方差）。
- **反向传播（backward propagation）**：从扫描结束时刻倒推每个点采样时刻的相对位姿，把点统一变换到扫描结束坐标系，实现 **去畸变（deskewing）**。FAST-LIO 用 IMU 严格反向传播；LOAM/LIO-SAM 用匀速/线性插值近似。
- **预积分（pre-integration）**：因子图路线中，把两关键帧之间的 IMU 积分成相对位姿因子，避免重复积分；LIO-SAM、DLIO 使用。

### 2.3 点云配准残差

设 `L_k p_i` 为当前帧中第 i 个点变换到地图坐标系下的坐标，`q_i` 为地图中最近邻点。

- **点到点（point-to-point, ICP）**：`r_i = p_i − q_i`，KISS-ICP 使用。
- **点到线（point-to-line）**：用地图中两个最近邻 `q_a, q_b` 定义直线：
  ```
  d = ‖(p_i − q_a) × (p_i − q_b)‖ / ‖q_a − q_b‖
  ```
  LOAM / LeGO-LOAM / LIO-SAM 的角点残差。
- **点到面（point-to-plane）**：用 3 个（或 5 个 PCA 拟合）最近邻定义平面法向 n：
  ```
  r_i = nᵀ (p_i − q_a),   n = (q_b − q_a) × (q_c − q_a) / ‖·‖
  ```
  FAST-LIO/FAST-LIO2/Point-LIO/DALIO 使用。

优化目标：最小化加权残差平方和 `min_X Σ ρ(‖r_i‖²_{R_i})`，ρ 为鲁棒核（Cauchy / Geman–McClure / Huber）。

### 2.4 迭代卡尔曼滤波（IEKF）与高效增益

标准卡尔曼增益 `K = P Hᵀ (H P Hᵀ + R)⁻¹` 需要求逆 **测量维** 矩阵（激光点数可达数千），代价高昂。FAST-LIO 利用矩阵求逆引理给出等价形式：

```
K = (Hᵀ R⁻¹ H + P⁻¹)⁻¹ Hᵀ R⁻¹
```

由于 R 为（块）对角阵，求逆降为 **状态维**（18×18）。IEKF 在每次更新中重新线性化、迭代直到 `‖X_{κ+1} ⊟ X_κ‖ < ε`。

### 2.5 因子图与增量平滑

LIO-SAM/DLIO 用因子图表示：
```
min_X Σ ‖r_IMU(X_i, X_{i+1})‖²_{Σ_I} + Σ ‖r_LiDAR(X_i)‖²_{Σ_L} + Σ ‖r_GPS/loop(X_i)‖²
```
用 GTSAM 的 ISAM2 做增量平滑与地图构建，配合滑窗边缘化老帧控制复杂度。

### 2.6 几何退化（Geometric Degeneracy）

当环境缺乏结构（长直走廊、隧道、空旷场地、单面墙），配准的雅可比 H 列相关、信息矩阵 `Λ = Hᵀ R⁻¹ H` 接近奇异：

- 对 `Λ` 做特征值分解 `Λ = V diag(λ_i) Vᵀ`，`λ_i` 很小的方向即位姿 **弱约束方向（退化模态）**。
- 后果：这些方向上微小噪声被放大成巨大位姿误差，表现为轨迹沿某方向"漂移"或"抖动"。
- 传统对策：ICL（智能_cartographer-like）检查、限幅、切换 GNSS；DALIO 则提出 **退化感知选点 + 退化抑制 + 多分辨率建图** 的组合方案。

---

## 3. 各方法详细解析

### 3.1 LOAM

**论文**：Ji Zhang, Sanjiv Singh. *LOAM: Lidar Odometry and Mapping in Real-time*. Robotics: Science and Systems (RSS) X, 2014.
- PDF：https://www.roboticsproceedings.org/rss10/p07.pdf

**开源代码**：原始 CMU 版本未正式开源；广泛使用的社区实现：
- https://github.com/laboshinl/loam_velodyne （最经典复现，支持 Velodyne）
- https://github.com/HKUST-Aerial-Robotics/A-LOAM （Ceres 重写版，更易读）
- https://github.com/hku-mars/loam_livox （面向 Livox 固态 LiDAR 的移植）

#### 核心原理

LOAM 把 3D SLAM 拆分为两个并行线程：
1. **Lidar Odometry（约 10 Hz）**：低频保真度、高频输出，用相邻两帧特征做 scan-to-scan 配准，估计传感器运动。
2. **Lidar Mapping（约 1 Hz）**：高频保真度、低频运行，用当前帧与全局地图做 scan-to-map 精配准，输出全局位姿并更新地图。

这种双线程结构使得"实时输出"与"高精度建图"解耦，是后续几乎所有方法的架构原型。

#### 算法流程

1. **特征提取**：对每一线（ring）上的点，计算局部曲率：
   ```
   c_i = 1/(|S| · ‖p_i‖) · ‖ Σ_{j∈S, j≠i} (p_i − p_j) ‖
   ```
   按曲率排序，选取曲率最大的若干点为 **edge points（角点/sharp）**，曲率最小的为 **planar points（面点/flat）**；用邻域抑制避免特征聚集。
2. **关联（找对应）**：在当前帧特征点中，为 each 角点找地图中最近的两个角点构成直线；为面点找最近的三个面点构成平面。
3. **残差构造**：点到线距离 `d_e`、点到面距离 `d_p`（见 2.3 节）。
4. **优化**：用 Levenberg–Marquardt / Gauss–Newton 迭代求解 6DoF 变换（四元数 + 平移）。
5. **运动畸变补偿**：假设扫描周期内角速度、线速度恒定，按每个点的相对时间戳做线性插值，把点投影到统一时刻。
6. **地图更新**：以 10 m 立方体组织地图点，用 KD-tree 加速最近邻搜索。

#### 优点
- 开创性工作，精度高，计算量相对可控，是后续方法的基线。
- 特征点数量远少于原始点，配准效率高。

#### 局限
- 依赖手工特征抽取与阈值调参，对扫描模式、环境结构敏感。
- 无回环、无 IMU 融合，长期运行漂移明显。
- 匀速假设在剧烈运动（无人机）下失效。

---

### 3.2 LeGO-LOAM

**论文**：Tixiao Shan, Brendan Englot. *LeGO-LOAM: Lightweight and Ground-Optimized Lidar Odometry and Mapping on Variable Terrain*. IEEE/RSJ IROS, 2018, pp. 4758–4765.
- DOI：10.1109/IROS.2018.8594299

**开源代码**：https://github.com/robustfieldautonomylab/LeGO-LOAM
- 社区改进版：https://github.com/mlab-beijing/LeGO-LOAM-BOR

#### 核心原理

面向 **地面移动机器人** 的轻量化版本。两个关键设计：
1. **Lightweight**：先在距离图像（range image）上做点云分割，滤除噪声点（如树叶），再抽特征，显著减少特征数量。
2. **Ground-optimized**：利用地面平面这一强约束，把 6DoF 估计拆成两步求解。

#### 算法流程

1. **点云分割**：把 3D 点云投影为距离图像（行数 = 线数，列数 = 每线点数），基于地面高度阈值提取地面点；对非地面点做 BFS 连通域聚类，剔除点数过小的簇（噪声）。
2. **特征提取**：只对分割后的点抽取角点与面点；地面点贡献面特征。
3. **两步 LM 优化**：
   - 第一步：仅用 **地面点面特征** 估计 `[t_z, roll, pitch]`（垂直方向 + 横滚 + 俯仰）。
   - 第二步：固定第一步结果作为约束，用 **非地面点角特征** 估计 `[t_x, t_y, yaw]`（水平位移 + 航向）。
4. **建图与回环**：可选的图优化后端，用 ICP 与位姿图消除漂移（论文在 KITTI 上验证）。

#### 优点
- 计算量比 LOAM 更低，可在低功耗嵌入式平台实时运行。
- 地面约束提高了地面车辆在起伏地形上的精度与稳定性。

#### 局限
- 强依赖"存在地面平面"的假设，不适合无人机、手持设备等无稳定地面场景。
- 仍为特征法，参数需按传感器调整；无 IMU 融合。

---

### 3.3 LIO-SAM

**论文**：Tixiao Shan, Brendan Englot, Drew Meyers, Wei Wang, Carlo Ratti, Daniela Rus. *LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping*. IEEE/RSJ IROS, 2020, pp. 5135–5142.
- arXiv：2007.00258 ；DOI：10.1109/IROS45743.2020.9341176

**开源代码**：https://github.com/TixiaoShan/LIO-SAM （C++ / ROS / GTSAM）

#### 核心原理

把 LIO 建模为 **因子图**，统一容纳四类因子：
1. **IMU 预积分因子**（连续两帧之间的相对运动约束）
2. **LiDAR 里程计因子**（scan-to-map 配准结果）
3. **GPS 绝对位置因子**（可选， outdoors）
4. **回环因子**（Scan Context + ICP 检测）

关键工程取舍：不做全局地图匹配，而是 **新关键帧与固定数量的历史子关键帧（sub-keyframes）配准**，并边缘化老扫描，保证实时性。

#### 算法流程

1. **IMU 预积分**：预积分得到相对位姿，用于点云去畸变并提供 LiDAR 优化的初值。
2. **特征提取**：沿用 LOAM 的角点/面点抽取（曲率法）。
3. **局部匹配**：新关键帧与滑窗内的子关键帧集合做 scan-to-submap 配准，得到 LiDAR 位姿因子。
4. **联合优化**：因子图（GTSAM/ISAM2）同时优化位姿、速度、IMU 偏置；LiDAR 结果反过来估计并校正 IMU 偏置。
5. **回环与 GPS**：Scan Context 做回环检测，ICP 求相对位姿，加入因子图；GPS 提供绝对位置因子。
6. **地图管理**：关键帧选择 + 滑窗边缘化，位姿图维护全局一致性。

#### 优点
- 紧耦合 + 因子图，室外大场景精度高、支持回环与 GPS。
- 局部滑窗匹配保证实时性，是自动驾驶/巡检常用选型。

#### 局限
- 依赖 GTSAM 与较多参数配置；特征提取仍依赖调参。
- 相比滤波法计算量更大，低频 IMU/剧烈运动场景表现不如 FAST-LIO 系列。

---

### 3.4 FAST-LIO

**论文**：Wei Xu, Fu Zhang. *FAST-LIO: A Fast, Robust LiDAR-inertial Odometry Package by Tightly-Coupled Iterated Kalman Filter*. IEEE Robotics and Automation Letters, 2021, 6(2): 3317–3324.
- arXiv：2010.08196 ；DOI：10.1109/LRA.2021.3060222

**开源代码**：https://github.com/hku-mars/FAST_LIO （与 FAST-LIO2 共用一个仓库）

#### 核心原理

首次把 **流形上的迭代误差状态卡尔曼滤波（IEKF）** 用于 LIO，实现紧耦合。核心创新是 **状态维 Kalman 增益公式**（见 2.4 节），使计算复杂度从"测量点数"降到"状态维数（18）"，因而可以使用全部特征点。

#### 算法流程

1. **状态定义**：18 维，包含位置、姿态、速度、加速度计偏置、陀螺偏置、重力向量。
2. **前向传播**：IMU 高频（如 400 Hz）积分得到先验状态与协方差。
3. **反向传播去畸变**：从扫描结束时刻倒推，把每个点变换到扫描结束坐标系。
4. **特征提取**：沿用 LOAM 方法抽取角点与面点。
5. **IEKF 迭代更新**：
   - 计算残差 `z_j`（点到线/面）与雅可比 `H_j`；
   - 用 `K = (HᵀR⁻¹H + P⁻¹)⁻¹ HᵀR⁻¹` 计算增益；
   - 更新状态与协方差，迭代至收敛。
6. **地图更新**：把去畸变后的特征点变换到全局坐标系加入地图。

#### 优点
- 计算量小、精度高，滤波路线的高频代表。
- 数学上严格（流形 IEKF），为 FAST-LIO2 奠定基础。

#### 局限
- 仍需特征抽取，对新型扫描模式 LiDAR 适配性有限。
- 无回环。

---

### 3.5 FAST-LIO2

**论文**：Wei Xu, Yixi Cai, Dongjiao He, Jiarong Lin, Fu Zhang. *FAST-LIO2: Fast Direct LiDAR-inertial Odometry*. IEEE Transactions on Robotics, 2022, 38(4): 2053–2073.
- arXiv：2107.06829 ；DOI：10.1109/TRO.2022.3141879

**开源代码**：
- 系统：https://github.com/hku-mars/FAST_LIO
- 数据结构：https://github.com/hku-mars/ikd-Tree

#### 核心原理

两大创新：
1. **直接配准（direct registration）**：彻底去掉特征抽取，把原始点直接配准到地图。利用环境中细微结构，精度反而更高；同时天然适配各种扫描模式的 LiDAR（机械式、固态、非重复扫描）。
2. **ikd-Tree（增量式 k-d 树）**：支持在线插入、删除、树上降采样与动态再平衡，使地图维护时间不随地图规模增长。

#### 算法流程

1. **累积点**：按 10 ms（100 Hz）或 100 ms（10 Hz）累积原始点。
2. **IMU 前向传播 + 反向传播**：得到先验状态并完成每个点的去畸变。
3. **IEKF 直接更新**：对当前帧每个原始点，在 ikd-Tree 地图中找最近邻，用 PCA 拟合平面（约 5 个最近邻），计算点到面残差；迭代更新状态。
4. **地图更新**：用估计位姿把点变换到全局坐标系，插入 ikd-Tree；采用滑动窗口，只保留当前位置附近边长 L 的立方体内的点。

**ikd-Tree 关键机制**：
- **增量插入**：新点沿树下降插入，不重建整棵树。
- **懒删除（lazy deletion）**：标记删除而非立即释放内存。
- **动态再平衡**：用 `α-balanced`（子树点数比例）与 `α-deleted`（删除点比例）两个判据检测失衡，在后台线程重构子树，用操作日志同步并发修改，不阻塞主线程。

#### 性能表现（论文自述）
- 大型室外场景可达 **100 Hz** 里程计 + 建图。
- 杂乱室内场景下角速度高达 **1000 deg/s** 仍稳定。
- 19 个公开序列中 18 个取得最优或接近最优；单帧处理时间比 LIO-SAM、LINS 低约一个数量级。

#### 优点
- 免特征抽取、通用性强、精度高、速度快，是当今最流行的 LIO 基线之一。
- ikd-Tree 使计算量与环境规模解耦。

#### 局限
- **无回环**，长期漂移需外挂后端。
- **几何退化场景（长走廊、隧道、空旷区域）易退化甚至发散**——这正是 DALIO 要解决的核心问题。
- 地图超过约 2000 m 后，漂移可能导致与旧地图点错误关联，精度不再提升。

---

### 3.6 Point-LIO

**论文**：Dongjiao He, Wei Xu, Nan Chen, Fanze Kong, Chongjian Yuan, Fu Zhang. *Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry*. Advanced Intelligent Systems, 2023, 5(7): 2200459.
- DOI：10.1002/aisy.202200459（该文主要通过期刊与 GitHub 预印本传播，未找到官方 arXiv 编号；预印本见仓库内 Point-LIO_preprint.pdf）

**开源代码**：https://github.com/hku-mars/Point-LIO

#### 核心原理

两个关键创新：

1. **逐点更新（point-by-point）**：不累积成帧，而是每个 LiDAR 点在其 **真实采样时刻** 更新一次状态。里程计输出频率达到点采样率 **4–8 kHz**，从根本上消除了帧内运动畸变（不需要 deskew）。
2. **随机过程增广运动学模型**：把角速度、线加速度也建模为状态，并假设其为一阶（有色）随机过程；把 **IMU 测量当作系统输出（观测量）而非输入**。这样即使 IMU 在剧烈运动中饱和，也可直接跳过饱和通道，仅靠 LiDAR 点更新状态。

滤波器采用 **非迭代的流形 EKF**（每个点只更新一次），保证高频效率；地图仍用 ikd-Tree，每点用 5 个最近邻拟合平面做点到面残差。

#### 算法流程
1. 每个 IMU 采样到达：按增广模型传播状态与协方差。
2. 每个 LiDAR 点到达：按时间戳传播到该点时刻；在 ikd-Tree 找最近邻拟合平面，计算点到面残差；做一次 EKF 更新。
3. 输出当前点时刻的状态（位姿、速度、偏置、角速度、线加速度）。
4. 将点加入地图。

#### 实验亮点
- 角速度高达 **75 rad/s**（远超普通 IMU 量程）的自旋转无人机仍稳定。
- 竞速无人机、剧烈振动场景验证。
- 在多种 LiDAR 与公开数据集上，精度与耗时与 SOTA 相当，带宽显著更高。

#### 优点
- 超高带宽（4–8 kHz），从根本上消除帧内畸变，适合高速无人机与高频控制。
- 对 IMU 饱和、剧烈运动极为鲁棒。

#### 局限
- 逐点 EKF 更新带来高频计算压力；无回环。
- 随机过程增广引入额外状态与调参（过程噪声）。

---

### 3.7 DLIO

**论文**：Kenny Chen, Ryan Nemiroff, Brett T. Lopez. *Direct LiDAR-Inertial Odometry: Lightweight LIO with Continuous-Time Motion Correction*. IEEE ICRA 2023, London, pp. 3983–3989.
- arXiv：2203.03749 ；DOI：10.1109/ICRA48891.2023.10160508

**开源代码**：https://github.com/vectr-ucla/direct_lidar_inertial_odometry （C++ / ROS1，含 ROS2 分支）

#### 核心原理

**混合 LO/LIO 架构**：把"建图"与"状态估计"拆到两条线程，兼取松耦合的鲁棒性与紧耦合的精度：
1. **前端 LiDAR Odometry（DLO⁺）**：把去畸变后的稠密点云直接配准到局部子地图（GICP 优化器 + 预构造先验），负责几何建图。
2. **后端因子图**：以 LiDAR 里程计因子 + IMU 预积分因子优化，在 LiDAR 速率（10–20 Hz）输出状态。
3. **高频 IMU 传播**：在因子图输出之上用 IMU 积分到 100–500 Hz，产生最终位姿、速度与偏置，并反馈给下一轮去畸变与配准初始化。

**非线性几何观测器（NGO）**：具有强收敛性，为 IMU 积分提供可证明正确的初值（速度、偏置），降低对精确初始化的敏感性。

**连续时间运动补偿**：用一组 **仅以时间为参数的解析方程** 做粗到精的轨迹构建，实现逐点并行去畸变，无需匀速假设。

#### 算法流程
1. NGO 初始化状态与偏置。
2. 粗到精构建连续时间轨迹，解析式逐点去畸变。
3. DLO⁺ 把当前扫描直接配准到局部子地图（GICP）。
4. 因子图融合 LiDAR 里程计因子与 IMU 预积分因子，输出 LiDAR 速率状态。
5. IMU 高频传播，输出最终状态并反馈（速度与偏置）给下一轮。

#### 性能（论文自述）
- 相比当时的 SOTA，计算效率提升近 **20%**，精度提升 **12%**。
- 在多个公开与自采数据集上验证定位精度、地图质量与低计算开销。

#### 优点
- 连续时间运动补偿精度高，适合剧烈运动；对 IMU 噪声/标定误差鲁棒性较好。
- 架构清晰，模块化程度高。

#### 局限
- 系统相对复杂（NGO + 因子图 + GICP + 高频传播），参数与标定要求不低。
- 原始 DLIO 无回环（后续 DLIOM 扩展加入子图与位姿图）。

---

### 3.8 KISS-ICP

**论文**：Ignacio Vizzo, Tiziano Guadagnino, Benedikt Mersch, Louis Wiesmann, Jens Behley, Cyrill Stachniss. *KISS-ICP: In Defense of Point-to-Point ICP – Simple, Accurate, and Robust Registration If Done the Right Way*. IEEE Robotics and Automation Letters, 2023, 8(2): 1029–1036.
- arXiv：2209.15397 ；DOI：10.1109/LRA.2023.3236571

**开源代码**：https://github.com/PRBonn/kiss-icp （C++ + Python 包，ROS2，MIT 许可）

#### 核心原理

"Keep It Small and Simple"：回归 30 年前 Besl & McKay 的 **点到点 ICP**，去掉特征提取、IMU、回环、学习模块，仅靠几个关键设计实现通用且免调参的里程计：

1. **恒定速度运动预测**：用上一帧位姿与速度预测当前帧初值。
2. **体素下采样**：用 voxel hash 对当前扫描下采样，得到紧凑表示。
3. **自适应对应阈值（核心贡献）**：ICP 的最大对应距离阈值随机器人运动量动态调整：
   ```
   δ = δ₁ + δ₂ · ‖t_pred‖
   ```
   运动越大阈值越大，使第一轮迭代也能找到足够对应；静止时阈值小，避免错误关联。
4. **鲁棒核**：用 Cauchy / Geman–McClure 核抑制动态物体与错误对应。
5. **局部体素哈希地图**：点到点 ICP 配准到局部地图，随后更新地图。

论文强调：**不显式控制迭代次数**也能收敛，靠自适应阈值 + 鲁棒核保证泛化。

#### 算法流程
1. 恒定速度模型预测当前位姿。
2. 对当前扫描做体素下采样。
3. 用自适应阈值 + 鲁棒核，在局部体素地图中执行点到点 ICP。
4. 更新位姿与局部地图。

#### 优点
- 极佳的通用性：同一套参数适用于高速路、无人机、手持、独轮车等多种场景与传感器。
- 无需 IMU、无需特征抽取、无需调参，部署极简；有 C++/Python/ROS2 完整支持。

#### 局限
- 纯 LiDAR 里程计，剧烈运动下依赖恒定速度假设（可选去畸变模块）。
- 无回环、无 IMU，长期漂移需外部后端。
- 点到点 ICP 对稀疏/低分辨率点云的适配不如点到面方法。

---

### 3.9 DALIO

**论文**：Haoda Zhu, Fangcheng Zhu, Yuhao Fang, Jiale Han, Yunfan Ren, Siqi Liang, Longji Yin, Jie Mei, Fu Zhang. *DALIO: Degeneracy-Aware, Efficient LiDAR-Inertial Odometry with Adaptive Multi-Resolution Mapping*. IEEE/ASME Transactions on Mechatronics, 2026, 1–12.
- arXiv：2611.40511 （2026-11-30 投稿，v2 2026-12-02）；DOI：10.1109/TMECH.2026.3743676

**开源代码**：
- 系统：https://github.com/hku-mars/DALIO
- 多分辨率地图模块：https://github.com/hku-mars/MultiMap
- Gitee 镜像：https://gitee.com/zjyfzu/DALIO

#### 核心问题定位

FAST-LIO2 等虽快，但存在三大未解决问题：
1. 计算资源仍偏高，挤压感知/规划/控制模块的算力（尤其嵌入式平台）；
2. LiDAR 视场角与安装方式易导致配准 **几何退化**（走廊、隧道、狭窄通道），精度骤降；
3. 室内外环境差异大，参数需精细调节，泛化性差。

DALIO 以 **"按需计算（Computation on Demand）"** 为理念，给出三件套方案。

#### 三大核心贡献

**(1) 退化感知批次选择器（Degeneracy-Aware Batch Selector）**
- 把点云划分为多个 batch；实时评估当前环境约束强度（基于退化度量，如信息矩阵特征值分析）；
- 只选 **维持稳定定位所需的最少 batch** 参与配准，而非全部点；
- 结构丰富时少用点，退化时多用点，自动适配。论文中 DALIO\*（禁用该选择器、使用全部点）耗时显著更高，证明其有效性。

**(2) ESKF 框架内的退化抑制（Degeneracy Suppression）**
- 在误差状态卡尔曼滤波的 **测量更新** 阶段，将 LiDAR 灵敏度从弱约束位姿方向投影掉（沿信息矩阵小特征值对应特征向量的更新被抑制）；
- 避免退化模态中的噪声污染状态更新，提高短期稳定性；
- 论文中 DALIO†（禁用退化抑制）在狭窄旋转 LiDAR 场景中出现点云分层、轨迹不闭合，启用后恢复正常。

**(3) MultiMap 自适应多分辨率建图**
- 采用 0.5 m / 0.25 m / 0.125 m 三级分辨率；
- 用 PCA 检验（归一化最小协方差特征值，平面阈值 τ_pln = 0.1）判断体元是否"足够平面"，仅对需要处 **一次细分**（区别于 VoxelMap 反复平面拟合细化）；
- 保留关键原始点，避免冗余更新，显著降低内存，同时兼顾大尺度与小尺度场景。

#### 算法流程（概念）
1. IMU 传播 + 去畸变（沿用 FAST-LIO 框架）。
2. 点云分批，退化度量评估 → 选择必要 batch。
3. 在 MultiMap 中做 kNN + 平面拟合，构造点到面残差。
4. ESKF 测量更新时，对弱约束方向做退化抑制投影。
5. 用 MultiMap 更新地图（按需细化分辨率）。

#### 实验结论（论文自述）
- 在 HKU、HKUST、NCD、NCLT、M3DGR 等公开数据集，以及 RK3588 手持设备、UAV、旋转 LiDAR 等平台验证；
- 相比 FAST-LIO2，**运行时间最多降低 68%**，精度保持竞争力；
- 默认退化阈值 ε_d = 20，跨序列无需逐场景调参；
- 支持最高 8 m/s 的 UAV 飞行。

#### 优点
- 首次把"退化感知"同时用于 **计算量分配** 与 **状态更新抑制**，兼顾鲁棒性与效率。
- 面向嵌入式/无人机平台，工程价值高；代码已开源（HKU-Mars Lab）。

#### 局限
- 非常新的工作（2026 年底），独立复现与第三方评测尚少；
- 退化度量阈值虽默认通用，但极端场景仍可能需要调整；
- 本质仍是里程计（无回环），极大范围长期一致性需外接后端。

---

## 4. 横向对比总表

| 方法 | 年份 | 后端 | 前端 | IMU | 去畸变 | 回环 | 退化处理 | 典型频率 | 代码 |
|------|------|------|------|-----|--------|------|----------|----------|------|
| LOAM | 2014 | LM 最小二乘 | 角点/面点 | 无 | 匀速插值 | 无 | 无 | 10 Hz / 1 Hz | laboshinl/loam_velodyne, A-LOAM |
| LeGO-LOAM | 2018 | 两步 LM | 分割+角/面点 | 无 | 匀速插值 | 可选 | 无 | 10 Hz | robustfieldautonomylab/LeGO-LOAM |
| LIO-SAM | 2020 | GTSAM 因子图 | 角点/面点 | 紧耦合 | 预积分去畸变 | 有 | 无 | 10 Hz | TixiaoShan/LIO-SAM |
| FAST-LIO | 2021 | 流形 IEKF | 角点/面点 | 紧耦合 | IMU 反向传播 | 无 | 无 | 10–20 Hz | hku-mars/FAST_LIO |
| FAST-LIO2 | 2022 | 流形 IEKF | 直接原始点 + ikd-Tree | 紧耦合 | IMU 反向传播 | 无 | 无 | 最高 100 Hz | hku-mars/FAST_LIO |
| Point-LIO | 2023 | 流形 EKF（逐点） | 逐点 + ikd-Tree | 紧耦合（作为输出） | 架构上消除 | 无 | 抗 IMU 饱和 | 4–8 kHz | hku-mars/Point-LIO |
| DLIO | 2023 | 因子图 + NGO | 直接 GICP + 连续时间 | 紧耦合 | 解析连续时间 | 无 | 无（DLIOM 扩展） | 10–20 Hz + 100–500 Hz | vectr-ucla/direct_lidar_inertial_odometry |
| KISS-ICP | 2023 | 点到点 ICP | 体素下采样 + 自适应阈值 | 无 | 运动预测 | 无 | 鲁棒核（隐式） | 10 Hz | PRBonn/kiss-icp |
| DALIO | 2026 | 流形 ESKF | 直接原始点 + MultiMap | 紧耦合 | IMU 反向传播 | 无 | 退化感知选点 + 抑制 | 高效（比 FAST-LIO2 快 68%） | hku-mars/DALIO |

---

## 5. 选型建议

| 场景 | 推荐方法 | 理由 |
|------|----------|------|
| 学术基线 / 理解经典 pipeline | LOAM → A-LOAM | 结构简单、资料丰富，适合入门 |
| 地面车辆、低功耗嵌入式 | LeGO-LOAM | 地面约束 + 轻量化 |
| 室外自动驾驶、需要回环/GPS | LIO-SAM | 因子图 + 回环 + GPS，生态成熟 |
| 通用高精度、实时 LIO | FAST-LIO2 | 精度/速度/通用性均衡，事实标准 |
| 高速无人机、剧烈运动、IMU 饱和 | Point-LIO | 4–8 kHz 输出，逐点更新，抗饱和 |
| 需要连续时间运动补偿 | DLIO | 解析连续时间轨迹，精度高 |
| 无 IMU、免调参、快速部署 | KISS-ICP | 极简、跨场景通用、pip 可装 |
| 走廊/隧道/退化环境 + 嵌入式 | DALIO | 退化感知 + 抑制 + 多分辨率，省算力 |

**补充建议**：
- 若需要长期全局一致性，滤波类方法（FAST-LIO2/Point-LIO/DALIO）应外挂回环/GNSS 后端（如 FAST-LIO2 + Bayesian ICP PoseSLAM、LIO-SAM 式因子图）。
- 多传感器融合可扩展到 FAST-LIVO / FAST-LIVO2（LiDAR-惯性-视觉）、LVI-SAM 等。
- 退化场景还可关注 COIN-LIO、DALI-SLAM 等专门工作。

---

## 6. 论文与代码速查表

### 6.1 论文 BibTeX 关键信息

```bibtex
% LOAM
@inproceedings{zhang2014loam,
  title={LOAM: Lidar Odometry and Mapping in Real-time},
  author={Zhang, Ji and Singh, Sanjiv},
  booktitle={Robotics: Science and Systems (RSS)}, year={2014}
}

% LeGO-LOAM
@inproceedings{shan2018lego,
  title={LeGO-LOAM: Lightweight and Ground-Optimized Lidar Odometry and Mapping on Variable Terrain},
  author={Shan, Tixiao and Englot, Brendan},
  booktitle={IEEE/RSJ IROS}, pages={4758--4765}, year={2018},
  doi={10.1109/IROS.2018.8594299}
}

% LIO-SAM
@inproceedings{shan2020liosam,
  title={LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping},
  author={Shan, Tixiao and Englot, Brendan and Meyers, Drew and Wang, Wei and Ratti, Carlo and Rus, Daniela},
  booktitle={IEEE/RSJ IROS}, pages={5135--5142}, year={2020},
  doi={10.1109/IROS45743.2020.9341176}, eprint={2007.00258}
}

% FAST-LIO
@article{xu2021fastlio,
  title={FAST-LIO: A Fast, Robust LiDAR-inertial Odometry Package by Tightly-Coupled Iterated Kalman Filter},
  author={Xu, Wei and Zhang, Fu},
  journal={IEEE Robotics and Automation Letters}, volume={6}, number={2},
  pages={3317--3324}, year={2021}, doi={10.1109/LRA.2021.3060222}, eprint={2010.08196}
}

% FAST-LIO2
@article{xu2022fastlio2,
  title={FAST-LIO2: Fast Direct LiDAR-inertial Odometry},
  author={Xu, Wei and Cai, Yixi and He, Dongjiao and Lin, Jiarong and Zhang, Fu},
  journal={IEEE Transactions on Robotics}, volume={38}, number={4},
  pages={2053--2073}, year={2022}, doi={10.1109/TRO.2022.3141879}, eprint={2107.06829}
}

% Point-LIO
@article{he2023pointlio,
  title={Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry},
  author={He, Dongjiao and Xu, Wei and Chen, Nan and Kong, Fanze and Yuan, Chongjian and Zhang, Fu},
  journal={Advanced Intelligent Systems}, volume={5}, number={7},
  pages={2200459}, year={2023}, doi={10.1002/aisy.202200459}
}

% DLIO
@inproceedings{chen2023dlio,
  title={Direct LiDAR-Inertial Odometry: Lightweight LIO with Continuous-Time Motion Correction},
  author={Chen, Kenny and Nemiroff, Ryan and Lopez, Brett T.},
  booktitle={IEEE ICRA}, pages={3983--3989}, year={2023},
  doi={10.1109/ICRA48891.2023.10160508}, eprint={2203.03749}
}

% KISS-ICP
@article{vizzo2023kissicp,
  title={KISS-ICP: In Defense of Point-to-Point ICP -- Simple, Accurate, and Robust Registration If Done the Right Way},
  author={Vizzo, Ignacio and Guadagnino, Tiziano and Mersch, Benedikt and Wiesmann, Louis and Behley, Jens and Stachniss, Cyrill},
  journal={IEEE Robotics and Automation Letters}, volume={8}, number={2},
  pages={1029--1036}, year={2023}, doi={10.1109/LRA.2023.3236571}, eprint={2209.15397}
}

% DALIO
@article{zhu2026dalio,
  title={DALIO: Degeneracy-Aware, Efficient LiDAR-Inertial Odometry With Adaptive Multiresolution Mapping},
  author={Zhu, Haoda and Zhu, Fangcheng and Fang, Yuhao and Han, Jiale and Ren, Yunfan and Liang, Siqi and Yin, Longji and Mei, Jie and Zhang, Fu},
  journal={IEEE/ASME Transactions on Mechatronics}, pages={1--12}, year={2026},
  doi={10.1109/TMECH.2026.3743676}, eprint={2611.40511}
}
```

### 6.2 官方代码仓库

| 方法 | 仓库地址 | 语言/许可 |
|------|----------|-----------|
| LOAM | github.com/laboshinl/loam_velodyne；github.com/HKUST-Aerial-Robotics/A-LOAM | C++ |
| LeGO-LOAM | github.com/robustfieldautonomylab/LeGO-LOAM | C++ |
| LIO-SAM | github.com/TixiaoShan/LIO-SAM | C++ / GTSAM |
| FAST-LIO / FAST-LIO2 | github.com/hku-mars/FAST_LIO | C++ / GPL-2.0 |
| ikd-Tree | github.com/hku-mars/ikd-Tree | C++ |
| Point-LIO | github.com/hku-mars/Point-LIO | C++ |
| DLIO | github.com/vectr-ucla/direct_lidar_inertial_odometry | C++ / MIT |
| KISS-ICP | github.com/PRBonn/kiss-icp | C++ / Python / MIT |
| DALIO | github.com/hku-mars/DALIO；github.com/hku-mars/MultiMap | C++ |

---

## 7. 相关延伸工作

- **FASTER-LIO / VoxelMap**：用哈希体素（iVox / adaptive voxel）替代 ikd-Tree，进一步加速最近邻搜索；DALIO 论文中与 VoxelMap 做了对比。
- **FAST-LIVO / FAST-LIVO2**：在同一框架中用单一误差状态迭代卡尔曼滤波融合 LiDAR、IMU 与相机。
- **LVI-SAM**：LIO-SAM 的 LiDAR-视觉-惯性扩展。
- **COIN-LIO**：面向退化环境（隧道等）的 LiDAR-惯性-视觉方案。
- **DALI-SLAM**：退化感知的 SLAM 工作，DALIO 论文中作为对比基线（仅前端里程计模块）。
- **DLIOM**（DLIO 的扩展，arXiv:2305.01843）：引入子图因子图、自适应扫描匹配、抗滑移关键帧，定位为完整 SLAM。
- **CT-ICP / DLO / KISS-ICP 的连续时间版本**：面向运动畸变的不同处理思路。
- **Swarm-LIO2 / R3LIVE / LIO-Livox**：面向无人机集群、RGB 彩色建图、Livox 固态雷达的专用系统。

---

## 8. 参考来源说明

本报告的论文信息、作者、年份、DOI/arXiv 编号与代码仓库地址，均通过检索以下官方或权威页面核对：

- arXiv 论文页（LOAM RSS 2014 PDF、LIO-SAM 2007.00258、FAST-LIO 2010.08196、FAST-LIO2 2107.06829、DLIO 2203.03749、KISS-ICP 2209.15397、DALIO 2611.40511；Point-LIO 以期刊与 GitHub 预印本为准）
- IEEE Xplore / IEEE Transactions  DOI 记录（LeGO-LOAM、LIO-SAM、FAST-LIO、FAST-LIO2、DLIO、KISS-ICP、DALIO）
- Wiley Advanced Intelligent Systems（Point-LIO 正式出版信息）
- GitHub 官方仓库（hku-mars/FAST_LIO、hku-mars/Point-LIO、hku-mars/DALIO、hku-mars/MultiMap、TixiaoShan/LIO-SAM、PRBonn/kiss-icp、vectr-ucla/direct_lidar_inertial_odometry 等）
- DALIO 论文全文（arXiv HTML 版本）中的算法描述与实验数据

算法原理部分基于各论文原文的方法章节整理；性能数字为论文作者自述结果（author-reported），非独立复现测量。不同方法的对比受数据集、传感器、平台与参数影响，选型时建议以自身场景实测为准。
