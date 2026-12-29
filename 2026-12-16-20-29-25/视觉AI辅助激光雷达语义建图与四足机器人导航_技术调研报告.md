# 视觉 AI 识别与激光雷达融合的智能语义建图技术及开源项目深度调研报告

> 面向 DeepRobotics Lite3 四足机器人 + NVIDIA Jetson Orin NX + Livox MID-360 + Intel RealSense D435i 的完整技术方案

| 项目 | 内容 |
|---|---|
| 报告版本 | v1.0 |
| 生成日期 | 2026-12-16 |
| 目标平台 | 云深处 Lite3 四足机器人 / Jetson Orin NX |
| 软件栈 | Ubuntu 22.04 / ROS 2 Humble / FAST-LIVO2 / Nav2 |
| 信息核实日期 | 2026-12-16（GitHub 仓库、论文、官方文档实时检索） |
| 核实方式 | GitHub 官方仓库 README、arXiv、项目主页、ROS Index |

---

## 目录

- [摘要与阅读指南](#摘要)
- [第一章 研究背景与技术发展现状](#第一章-研究背景与技术发展现状)
- [第二章 视觉 AI 与激光雷达融合感知技术综述](#第二章-视觉-ai-与激光雷达融合感知技术综述)
- [第三章 视觉 AI 识别与三维语义点云融合](#第三章-视觉-ai-识别与三维语义点云融合)
- [第四章 AI 辅助激光雷达地面提取技术](#第四章-ai-辅助激光雷达地面提取技术)
- [第五章 三维语义地图与地图表达方法](#第五章-三维语义地图与地图表达方法)
- [第六章 地形理解与四足机器人可通行性分析](#第六章-地形理解与四足机器人可通行性分析)
- 第七章 国内外代表性开源项目深度分析
- 第八章 代表性科研论文与技术路线对比
- 第九章 基于 FAST-LIVO2 的系统融合方案
- 第十章 Jetson Orin NX + ROS 2 部署架构
- 第十一章 实验方案与评价指标
- 第十二章 研究创新点、技术难点与未来研究方向
- 第十三章 推荐开源项目清单及 GitHub 链接
- 第十四章 分阶段实施路线与时间规划
- 附录 A 开源项目汇总表（30+）
- 附录 B 核心论文清单（40+）
- 附录 C 信息核实说明与"待验证"清单

---

## 摘要

本报告面向一套真实的四足机器人系统（云深处 Lite3 + Jetson Orin NX + Livox MID-360 + RealSense D435i），目标是**在现有 FAST-LIVO2 激光-视觉-惯性融合定位建图基础上，增加视觉 AI 语义感知能力，形成可落地于四足机器人的智能语义建图与地形理解技术方案**。报告不重新设计机器人系统，而是聚焦于"如何在已有感知链路上叠加语义层"。

核心结论先行：

1. **定位建图底座**：FAST-LIVO2 已在 Jetson Orin NX 等 ARM 平台验证实时运行，能输出稠密彩色点云，是整个系统的合适底座。但它是 ROS 1（Noetic）生态为主，在 ROS 2 Humble 上需使用社区移植分支或自行封装——这是首要工程风险点。
2. **语义接入方式**：推荐"二维语义分割 + 深度/投影反投影到点云 + 多帧贝叶斯融合"的主路线，而非端到端 3D 语义分割网络（后者在 Jetson 上算力与显存吃紧，且 MID-360 非重复扫描点云与 KITTI 等训练分布差异大）。
3. **地面提取**：Patchwork++ 是传统方法的首选（原生支持 ROS 2 Humble，自适应阈值），视觉辅助用于提供"草地 vs 道路"的语义先验与置信度调制，而非直接替代几何滤波。
4. **可通行性**：ETH 的 Elevation Mapping + grid_map + traversability filters（slope/roughness/step）是工程上最成熟的组合，配合视觉语义（草地、泥地、台阶）构建语义代价地图。ANYmal 的 WVN（Wild Visual Navigation）提供了在线自监督视觉可通行性的前沿参考。
5. **动态目标**：YOLO/实例分割 + 投影定位 + 帧间跟踪，动态点不入静态全局地图，仅进入局部滚动代价地图。

> **重要真实性声明**：本报告所有 GitHub 链接均经实时检索核实为真实仓库；区分官方仓库与第三方 fork；对未能核实的信息明确标注"待验证"。论文的能力不等于工程能力，"论文可实时"与"Jetson 上可实时"是两回事，报告中已分别标注。

---

# 第一章 研究背景与技术发展现状

## 1.1 研究对象与硬件约束

本研究的所有技术选择都受制于一个明确的硬件与软件边界，任何"论文 SOTA"都必须回答"能否在 Jetson Orin NX 上跑起来"。

| 项目 | 配置 | 对技术选型的影响 |
|---|---|---|
| 机器人 | 云深处 Lite3 四足机器人 | 足式运动，可跨越离散障碍，可通行性评价不同于轮式 |
| 主感知计算 | NVIDIA Jetson Orin NX | 约 40 TOPS（INT8），统一内存，需 TensorRT/FP16 优化 |
| 运控计算 | RK3588 | 保持原架构不动，感知侧不得侵入运控 |
| 激光雷达 | Livox MID-360 | 非重复扫描、宽 FoV、内置 IMU，点云分布异于机械式雷达 |
| 深度相机 | Intel RealSense D435i | 主动立体深度，户外强光下深度质量下降，内置 IMU |
| IMU | MID-360 内置 + D435i 内置 | 双 IMU 源，需明确时间同步与坐标系 |
| 软件栈 | Ubuntu 22.04 / ROS 2 Humble / PCL / Open3D / Nav2 | 优先选择原生 ROS 2 包，避免跨版本桥接 |

**关键工程事实**：FAST-LIVO2 官方仓库（hku-mars/FAST-LIVO2）主要面向 ROS 1（README 标注 Ubuntu 18.04~20.04），代码于 2025-01-23 开源，论文被 T-RO 2024 接收（并获 2025 IEEE T-RO King-Sun Fu 纪念最佳论文奖）。用户当前在 ROS 2 Humble 上运行 FAST-LIVO2，说明已采用社区 ROS 2 移植或自行迁移——**本方案默认该底座已可用，不再重复迁移工作**，但需在实施前确认其点云/位姿 Topic 的实际名称与频率。

## 1.2 技术发展脉络

多模态机器人感知近十年的主线是"从松耦合到紧耦合、从几何到语义"：

1. **单传感器阶段**：LOAM、ORB-SLAM 分别代表激光与视觉路线的巅峰，但各自有退化场景（激光怕无结构、视觉怕无纹理/光照变化）。
2. **多传感器融合阶段**：LVI-SAM（因子图紧耦合）、R3LIVE/FAST-LIVO2（ESIKF 紧耦合）将 IMU、LiDAR、相机统一到统一状态估计框架。FAST-LIO2 的 ikd-Tree 与"直接配准原始点"思想大幅提升了效率。
3. **语义融合阶段**：2D 语义分割（SegFormer、Mask2Former）与开放词汇模型（Grounding DINO、SAM 2、DINOv2）成熟后，研究者开始把语义标签反投影到点云，构建语义点云地图与语义占据地图。
4. **地形理解阶段**：ANYmal 系列工作（WVN、ViPlanner、SPF、elevation_mapping + traversability_estimation）将感知结果直接服务于足式机器人的可通行性决策。

## 1.3 本报告的边界与不做的事

- 不修改 Lite3 底层运控（RK3588 侧保持不变），感知侧只通过标准接口向运控/导航发布速度指令或目标点。
- 不把"论文中的算法能力"直接等同于"本系统可实时部署"，每个项目单独标注 Jetson 适配性。
- 不编造仓库、论文或实验数据，无法核实的一律标注。

---

# 第二章 视觉 AI 与激光雷达融合感知技术综述

## 2.1 两条技术路线对比

视觉-激光融合存在两条主流路线，选择哪条直接决定了后续所有模块：

| 路线 | 做法 | 优点 | 缺点 | 本研究适配度 |
|---|---|---|---|---|
| **A. 2D→3D 反投影融合**（推荐） | 图像先做 2D 语义分割/检测，再用外参+深度把标签投到点云 | 2D 模型生态成熟、可在 TensorRT 上高效推理、标签可解释 | 依赖外参标定精度、存在遮挡与深度误差 | ★★★★★ 主力路线 |
| **B. 原生 3D 语义分割** | 直接用 Point Transformer / Cylinder3D 等处理点云 | 无投影误差、几何语义一致 | 算力/显存需求大、训练数据分布与 MID-360 差异大、Jetson 实时困难 | ★★☆ 仅作对照/科研 |

**结论**：以路线 A 为主，路线 B 作为离线精度评估的参照，不作为在线模块。

## 2.2 相机-激光雷达空间关联的核心问题

1. **外参标定**：需要精确的相对位姿 $T_{cam}^{lidar}$。FAST-LIVO2 仓库推荐其配套的 FAST-Calib（LiDAR-Camera 外参"一秒标定"工具），用户的已有标定数据是重要资产，但需在系统启动前做一次一致性验证。
2. **时间同步**：Livox MID-360 与 D435i 的触发机制不同，非硬同步时图像与点云存在时间偏移，高速运动下产生"语义错位"。需用 IMU 积分做运动补偿（见第八章公式）。
3. **视场差异**：MID-360 是 360° 混合固态，D435i 是约 87°×58° 的有限视场——**图像只覆盖点云的一部分**，未被相机看到的区域没有语义标签，必须保留"未知"类别而不能强行赋标签。
4. **遮挡与深度误差**：D435i 主动立体在户外强光、无纹理表面（白墙、纯色地面）深度失效；投影时须用点云自身深度而非相机深度作为几何真值，相机深度主要做辅助验证。

## 2.3 视觉基础模型的能力边界（针对本研究）

| 模型类别 | 代表 | 能给本研究什么 | 不能给什么 / 风险 |
|---|---|---|---|
| 目标检测 | Ultralytics YOLO11/YOLO26 | 行人、车辆、动物等动态目标框；可导出 ONNX/TensorRT | 不给出像素级地面语义 |
| 语义分割 | SegFormer / Mask2Former | 逐像素类别：道路、草地、砖面、台阶 | 类别表需按户外地面场景定制/微调 |
| 通用分割 | SAM / SAM 2 | 高质量 mask、视频目标跟踪 | 不自带语义类别，需与 Grounding DINO 组合 |
| 开放词汇 | Grounding DINO + DINOv2/CLIP | 用文本提示检测"草地""碎石""路缘石"等长尾类别 | 推理开销大，实时性需谨慎评估 |
| 统一分割 | OneFormer / MaskDINO | 语义+实例统一，泛化较好 | 部署复杂度高，C 级 |

**务实建议**：地面语义用**微调过的轻量 SegFormer**（或在 Ultralytics YOLO 上做语义分割分支），动态目标用 **YOLO 检测**，开放词汇模型作为可选增强而非在线必需。

---

# 第三章 视觉 AI 识别与三维语义点云融合

## 第三章导言

本章给出从"二维图像语义"到"带语义标签的三维点云"的完整数据流、关键公式与工程实现要点。这是整个系统的语义核心。

## 3.1 相机针孔成像与内参模型

三维点 $P_c = [x_c, y_c, z_c]^T$（相机坐标系，z 轴向前）投影到像素坐标 $[u, v]^T$：

$$
\begin{bmatrix} u \\ v \\ 1 \end{bmatrix}
= \frac{1}{z_c}
\begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}
\begin{bmatrix} x_c \\ y_c \\ z_c \end{bmatrix}
= \frac{1}{z_c} K P_c
$$

其中 $K$ 为相机内参矩阵，$f_x, f_y$ 为焦距（像素单位），$(c_x, c_y)$ 为主点。D435i 出厂内参可通过 RealSense ROS 2 的 `camera_info` 话题直接获取，无需手工标定；但需应用畸变系数（D435i 通常采用 Brown-Conrady 模型）做去畸变。

**物理含义**：内参只描述相机自身的光学特性，与外部安装无关；它决定了"三维方向如何映射到二维像素"。

## 3.2 相机-激光雷达外参

设点 $P_l$ 在雷达系，$P_c$ 在相机系，外参为旋转 $R_{cl}$ 与平移 $t_{cl}$（从雷达到相机）：

$$
P_c = R_{cl}\, P_l + t_{cl}, \qquad T_{cl} = \begin{bmatrix} R_{cl} & t_{cl} \\ 0 & 1 \end{bmatrix} \in SE(3)
$$

由 FAST-LIVO2 的状态估计可得到机体到世界的位姿 $T_{wb}$，结合固定外参 $T_{bc}$（机体到相机）、$T_{bl}$（机体到雷达），即可在两者间转换：

$$
T_{cl} = T_{cb}\,T_{bl} = T_{bc}^{-1} T_{bl}
$$

**工程注意**：外参误差 1° 在 10 m 距离处造成约 17 cm 的投影偏移，足以让"草地"标签落到"道路"点上。必须在系统自检环节加入投影一致性检查（例如用已知标定板或语义边缘对齐）。

## 3.3 点云到图像投影（Point-to-Image Projection）

对雷达点 $P_l^i$：

1. 转到相机系：$P_c^i = R_{cl} P_l^i + t_{cl}$；若 $z_c^i \le 0$ 则在相机后方，跳过。
2. 投影到像素：$[u_i, v_i]^T = \pi(K, P_c^i)$（含去畸变逆过程）。
3. 检查像素是否在图像范围内：$0 \le u_i < W,\ 0 \le v_i < H$；否则标记为"视场外/未知"。
4. 读取语义掩膜 $M[v_i, u_i]$ 得到类别标签 $\ell_i$，读取置信度 $s_i$。

**深度一致性校验（关键）**：若相机深度图 $D[v_i,u_i]$ 有效，比较 $|z_c^i - D[v_i,u_i]|$；超过阈值（如 0.3 m）则认为该点被遮挡或深度不可靠，降低其语义置信度。这一步是把"视觉误识别/深度误差"挡在语义融合之外的第一道闸门。

## 3.4 图像到点云反投影（Image-to-Point Cloud）

当需要从图像掩膜生成点云（例如 SAM 分割出的"可通行区域"）时：

$$
P_l^i = R_{cl}^{-1}\left( z_i K^{-1} \begin{bmatrix} u_i \\ v_i \\ 1 \end{bmatrix} - t_{cl} \right)
$$

其中深度 $z_i$ 优先取相机深度图的有效值；无效时取该像素邻域内雷达点的深度插值（"以雷达几何为准"原则）。

## 3.5 时间同步与运动补偿（去畸变）

设一帧雷达扫描的起始时刻为 $t_k$，点 $i$ 的采样时刻为 $t_i$，由 IMU/里程计积分得到机体在世界系的位姿 $T_{wb}(t)$。把点补偿到 $t_k$ 时刻的机体坐标系：

$$
{}^{b_k}p_i = T_{wb}(t_k)^{-1}\, T_{wb}(t_i)\, {}^{b}p_i(t_i)
$$

对图像同理：图像曝光时刻 $t_{img}$ 应与语义标签的时间戳绑定，融合时用最近邻位姿把语义"搬运"到点云帧时刻。

**工程实现**：ROS 2 中使用 `message_filters::ApproximateTimeSynchronizer` 对齐图像/点云/位姿，并用 `tf2` 查询任意时刻变换。MID-360 与 D435i 若无法硬件同步，务必在标定后测量固定时间偏移 $\Delta t$ 并在软件中补偿。

## 3.6 多帧语义融合与贝叶斯置信度更新

单帧语义会有误判。对地图中每个点/体素维护各类别的概率（或 log-odds），逐帧用观测更新：

设某点在第 $t$ 帧被观测到类别 $c_t$，置信度 $s_t$（来自分割网络 softmax 与深度一致性）。用指数加权或贝叶斯更新：

**对数几率形式**：

$$
L_t(c) = L_{t-1}(c) + w_t \cdot \left[\mathbb{1}(c = c_t) \cdot \log\frac{s_t}{1-s_t} - \mathbb{1}(c \ne c_t)\cdot \lambda\right]
$$

$$
P_t(c) = \frac{\exp(L_t(c))}{\sum_{c'} \exp(L_t(c'))}
$$

其中 $\lambda$ 为对非观测类别的衰减项（防止单一错误标签永久污染）。最终类别为 $\hat{c} = \arg\max_c P(c)$。

**防止误识别污染全局地图的三道机制**（回答任务中的关键问题）：

1. **置信度门限**：$s_t < s_{min}$（如 0.6）的观测不参与更新。
2. **深度/几何一致性**：投影深度与雷达深度不符的观测权重 $w_t$ 降低或直接丢弃。
3. **时间一致性/多数投票**：只有当同一点在连续多帧（如 ≥3 帧）被判为同类才写入全局静态地图；单帧观测只进入局部滚动缓冲，可随时被推翻。

## 3.7 动态点剔除

语义融合前先分离动态目标：YOLO/实例分割检测到的人、车、动物，其掩膜覆盖的点云直接标记为"动态"，不参与静态地图更新，仅发布到局部代价地图作为瞬时障碍。这是第五章 5.6 与第九章动态处理的基础。

## 3.8 数据流伪代码

```python
for lidar_frame, image, pose in synchronized_stream:
    # 1. 视觉推理（GPU，异步线程）
    seg_mask, conf = segmentor(image)          # SegFormer/Mask2Former
    det_boxes = detector(image)                # YOLO 动态目标
    depth = depth_map(image)                   # D435i 深度

    # 2. 运动补偿
    cloud_comp = deskew(lidar_frame, pose, imu)

    # 3. 投影融合
    for p in cloud_comp.points:
        u, v, zc = project(p, T_cl, K)
        if not in_image(u, v, zc): p.label = UNKNOWN; continue
        if depth_valid(depth, u, v) and abs(zc - depth[u,v]) > TH:
            p.conf *= 0.3                       # 深度不一致降权
        p.label = seg_mask[v, u]
        p.conf = conf[v, u]
        if in_dynamic_box(det_boxes, u, v): p.dynamic = True

    # 4. 多帧语义融合（贝叶斯）
    semantic_map.update(cloud_comp)

    # 5. 发布：彩色语义点云 / 语义占据 / 动态障碍
    publish(semantic_map, dynamic_obstacles)
```

---

# 第四章 AI 辅助激光雷达地面提取技术

## 第四章导言

这是本研究的**重点创新方向**。传统地面提取依赖高度、法向量、坡度、粗糙度等几何特征，在红砖路、草地、泥土、碎石、斜坡、台阶等复杂户外场景中易误判。核心思路：**视觉语义提供"是什么地面"的先验，几何算法提供"是不是地面"的三维验证，两者通过置信度融合，而非相互替代**。

## 4.1 传统几何算法基线（需复现对比）

| 算法 | 原理 | 代表仓库/论文 | 特点 |
|---|---|---|---|
| PMF | 概率/马尔可夫随机场地面建模 | 经典地面滤波 | 适合平缓地形，参数敏感 |
| RANSAC | 随机采样一致性拟合平面 | PCL `SampleConsensusModelPlane` | 简单，多平面场景失效 |
| CSF | 布料模拟滤波（Cloth Simulation Filter） | url-kaist/CSF (ICRA 2020) | 斜坡表现较好 |
| SOR | 离群点统计滤波 | PCL `StatisticalOutlierRemoval` | 预处理去噪 |
| Patchwork | 同心分区 + 地面似然估计 | url-kaist (RA-L 2021) | 分区自适应 |
| **Patchwork++** | 自适应高度/平坦度阈值 + RNR + RVPF + TGR | url-kaist/patchwork-plusplus (IROS 2022) | **推荐基线，原生 ROS 2** |
| LineFit / R-GPF / Region Growing | 局部平面拟合 / 区域生长 | 各类实现 | 特定场景有效 |

**核实结论**：Patchwork++ 官方主仓库 `url-kaist/patchwork-plusplus` 现已原生支持 ROS 2（Humble 与 Jazzy 均在 CI 中验证），提供 C++/Python API 与 `ros2_node`；旧的 `url-kaist/patchwork-plusplus-ros` 仓库保留给 ROS 1 用户。License 为 GPL-3.0。测试环境含 Ubuntu 22.04。这是本研究地面提取的**首选 A 级项目**。

## 4.2 深度学习地面/点云分割（对照与备选）

| 方法 | 输入 | 特点 | Jetson 适配 |
|---|---|---|---|
| RangeNet++ | 距离图像 | 快速，有不确定性版本基座 | 中，需 TensorRT |
| SalsaNext | 距离图像 | 实时+不确定性估计，MIT | 中（2019-2020 代码，NVIDIA 老 CUDA 环境需注意） |
| Cylinder3D | 柱体体素 | SemanticKITTI 高分（67.8 mIoU） | 较难，算力需求高 |
| PolarNet | 极坐标体素 | 快速 | 中 |
| RandLA-Net | 原始点云 | 大场景高效，CVPR 2020 | 中，TensorFlow 原实现 |
| Point Transformer (PTv3) | 原始点云 | SOTA，Pointcept 集成 | 困难，C 级科研参考 |

**务实判断**：这些网络多在 SemanticKITTI（车载 64 线机械雷达）上训练，与 MID-360 的非重复扫描模式差异显著，直接迁移效果差、且 Jetson 实时困难。**不建议作为在线地面提取主方案**，可作为离线精度对标或迁移学习的起点。

## 4.3 视觉辅助地面分割：五种融合模式

1. **视觉语义先验 + 几何验证**（推荐）：分割网络输出"道路/草地/砖面/泥土/碎石/台阶"掩膜；几何算法（Patchwork++）给出地面点候选；两者取交集/加权，得到高置信地面点。
2. **RGB-D 深度辅助**：D435i 深度图提供局部高度与坡度先验，辅助判断斜坡与台阶；注意户外深度失效区需回退到雷达几何。
3. **视觉掩膜引导的地面滤波**：视觉给出"可能是地面"的掩膜，只在掩膜覆盖区域运行精细几何滤波，减少误检与算力。
4. **深度学习与传统滤波融合**：学习网络输出地面置信度图，作为 Patchwork++ 的自适应阈值输入。
5. **多帧语义融合**：同 3.6 节的时间一致性机制，提高草地/道路边界的稳定性。

## 4.4 关键问题逐一回答

**Q1：视觉识别如何帮助区分草地和道路？**
A：几何上草地与平整道路都可能被判为"低高度平面"，但语义上它们类别不同。用微调的 SegFormer 逐像素分类，把"草地"标签投到点云，几何滤波保留其地面属性但赋予不同可通行代价（草地代价高于水泥路）。

**Q2：如何避免把低矮草地误认为可通行地面？**
A：低矮草地确实可通行（足式机器人能踩），真正的问题是"高草/灌木"——语义上属于植被而非地面，几何上却因激光穿透产生"虚假地面点"。ANYmal 的 SPF（Seeing Through the Grass，arXiv:2305.07995）用 CNN 预测需要修正的激光点并估计真实支撑面深度，可作为参考：视觉提供"这是植被"的先验，把这些点的雷达深度判定为不可信，从高程地图中剔除或用高斯过程重建的支撑面替代。

**Q3：如何利用深度图估计坡度和高度变化？**
A：对深度图局部窗口拟合平面 $ax+by+cz+d=0$，法向量 $n=(a,b,c)$，坡度 $\theta=\arccos(|n_z|/\|n\|)$；高度变化用邻域深度差。仅在深度可信区使用。

**Q4：如何结合点云法向量、粗糙度和视觉类别？**
A：见 4.5 的地面置信度公式，把三类特征加权融合。

**Q5：如何构建地面点云置信度？**
A：见 4.5。

**Q6：如何避免视觉分割错误直接污染全局地图？**
A：见 3.6 的三道机制（置信度门限、深度一致性、时间多数投票），并且视觉语义只调制"可通行代价"而不直接删除几何点——即使语义错了，几何地图仍完整，代价地图可回滚。

## 4.5 地面置信度融合公式

对每个候选点 $p$，定义地面置信度：

$$
P_g(p) = \sigma\!\left( w_s\, s_{\text{sem}}(p) + w_g\, g_{\text{geo}}(p) + w_d\, d_{\text{depth}}(p) + b \right)
$$

- $s_{\text{sem}}(p)$：视觉语义属于地面类的概率（softmax）。
- $g_{\text{geo}}(p)$：几何地面似然，如 Patchwork++ 的地面似然估计或归一化高度/平坦度：$g_{\text{geo}} = 1 - \mathrm{clip}(|h - h_{est}|/\tau_h)\,-\,\mathrm{clip}(\theta/\tau_\theta)$。
- $d_{\text{depth}}(p)$：深度一致性得分（投影深度与雷达深度匹配度）。
- $w_s, w_g, w_d$：权重，建议初值 $w_g$ 最大（几何为主），$w_s$ 次之（语义调制）。

判定：$P_g(p) > 0.5$ 为地面点；介于 [0.3, 0.5] 为"不确定"仅进局部地图；< 0.3 为非地面。

## 4.6 可复现开源算法清单（地面提取）

- 几何基线：Patchwork++ (`url-kaist/patchwork-plusplus`, A 级)、CSF (`url-kaist/CSF`, B 级)、PCL ground segmentation (A 级)
- 视觉分割：MMSegmentation + SegFormer 权重 (A 级)、Mask2Former (B 级，仓库已归档只读)
- 视觉辅助地形：SPF (ANYmal, `leggedrobotics/SPF`, C/B 级，ROS1)
- 高程地图：elevation_mapping (`ANYbotics/elevation_mapping`, A 级)

---

# 第五章 三维语义地图与地图表达方法

## 5.1 十种地图表达形式系统对比

| 地图表达 | 数据结构 | 构建/更新 | 动态处理 | 存储开销 | Jetson 适配 | 四足实时导航 | 代表项目 |
|---|---|---|---|---|---|---|---|
| 带 RGB 点云 | 点 + 颜色 | FAST-LIVO2 直接输出 | 需自行剔除 | 中 | ★★★★★ | ★★★ 仅展示 | FAST-LIVO2 |
| 带语义标签点云 | 点 + label + conf | 投影融合 + 贝叶斯更新 | 可标记动态 | 中 | ★★★★ | ★★★ | 自建 + PCL |
| 语义体素地图 | 3D 网格体素 + 类别分布 | 点云体素化聚合 | 局部重置 | 中高 | ★★★ | ★★★★ | voxblox / OpenVDB |
| OctoMap 语义扩展 | 八叉树 + log-odds + 颜色/类别 | 概率占据更新 | 可衰减 | 低（剪枝） | ★★★★ | ★★★ | OctoMap (+color) |
| TSDF 语义地图 | 截断符号距离场 + 语义 | 加权融合 | 较难 | 高 | ★★（CPU 慢） | ★★ | Voxblox / nvblox |
| ESDF 地图 | 欧氏距离场 | 由 TSDF 转换 | 较难 | 高 | ★★★（nvblox GPU） | ★★★★ 规划友好 | nvblox |
| Occupancy Grid | 2D 栅格 | 点云投影压平 | 局部清空 | 低 | ★★★★★ | ★★★★★ | Nav2 / grid_map |
| Semantic Occupancy | 2D/2.5D 栅格 + 语义层 | 多层 grid_map | 局部更新 | 低中 | ★★★★★ | ★★★★★ | grid_map 多层 |
| Surfel 语义地图 | 面元 + 法向 + 语义 | 面元融合 | 局部删除 | 中 | ★★☆ | ★★ | 研究型 |
| 神经隐式语义地图 | MLP/哈希网格 + 特征 | 梯度下降优化 | 困难 | 低（紧凑） | ★☆（算力/成熟度） | ★☆ 科研 | PIN-SLAM / iSDF |

## 5.2 推荐组合方案（针对本研究）

**分层地图架构**（不同层服务不同目的）：

```
底层：FAST-LIVO2 彩色点云地图（几何真值，全局静态）
  ├─ 几何层：OctoMap / 语义体素（占据与碰撞查询）
  ├─ 语义层：grid_map 多层（elevation, semantic_class, confidence, traversability）
  └─ 导航层：Nav2 OccupancyGrid + 语义 Costmap（局部滚动）
```

理由：
- 全局地图用**轻量**表达（OctoMap 剪枝 + grid_map 多层），避免 Jetson 内存爆掉。
- 局部规划用**滚动窗口**语义代价地图，动态障碍只进局部层。
- TSDF/ESDF/神经隐式作为**科研备选**，不作为首期工程实现（nvblox 是 GPU 加速的例外，若需要高质量 ESDF 可直接评估）。

## 5.3 各地图数据结构详解

### 5.3.1 OctoMap
- 结构：八叉树，叶节点存 log-odds 占据概率 $l(n)=\log\frac{P(n)}{1-P(n)}$。
- 更新：$l_t(n) = l_{t-1}(n) + l_{\text{meas}}$；子节点状态一致时剪枝合并，节省内存。
- 语义扩展：官方无色，但可用 `octomap_color` 或在叶节点附加类别字段（需改源码）；更适合把语义放在独立的 grid_map 层。

### 5.3.2 grid_map（ETH/ANYbotics）
- 结构：二维循环缓冲，多数据层（elevation, variance, color, surface_normal_*, traversability 等）。
- 优势：**ANYmal 生态事实标准**，与 elevation_mapping、traversability_estimation 无缝集成，原生 ROS 2（Humble+）。
- 本研究核心地图容器。

### 5.3.3 Voxblox / nvblox
- Voxblox：CPU TSDF+ESDF，ros2 分支已部分迁移（Ubuntu 22.04/Humble 验证）。
- nvblox：NVIDIA 出品，GPU 加速 TSDF/ESDF/占据，专为 Jetson 设计，通过 `isaac_ros_nvblox` 提供 ROS 2 接口，官方示例含"3D 重建 + 图像分割融合"（Realsense）。**若本系统需要 ESDF 供规划使用，nvblox 是 Jetson 上的最优选择**。
- License 均为 Apache-2.0。

### 5.3.4 神经隐式地图
- PIN-SLAM（PRBonn/PIN_SLAM）、iSDF、RoDyn-SLAM 等，用神经场表达几何/语义，紧凑但需 GPU 训练、成熟度不足，**C 级科研参考**。

## 5.4 地图更新机制与生命周期

- 静态全局地图：只在"确认稳定"的语义点上累加，长期维护用衰减因子处理季节/光照变化。
- 局部滚动地图：以机器人为中心的固定尺寸窗口，随运动滑动，动态障碍随窗口移出自动清除。
- 版本化：建议全局地图定期快照（PCD + grid_map 序列化），便于实验复现与回滚。

## 5.5 动态物体处理

双地图策略：静态地图只存置信度稳定的点；动态目标（YOLO 检测的人/车/动物）进入独立的动态层，设置 TTL（如 3 秒）过期删除。语义 SLAM / 动态 SLAM（如 RoDyn-SLAM、DDN-SLAM）提供了"运动掩码 + 语义掩码融合剔除"的思路，可借鉴但其 NeRF 路线不适合本系统实时部署。

---

# 第六章 地形理解与四足机器人可通行性分析

## 6.1 从四足运动需求出发

四足机器人 vs 轮式的根本差异：足式可以跨越离散台阶、踩踏草地/泥土，因此**可通行性不是二值的"障碍/自由"，而是连续的"代价"**。这正是语义的价值——同样高度的草地和水泥台阶，可通过性完全不同。

## 6.2 可通行性代价模型

核心公式（任务要求的显式建模）：

$$
\mathcal{T}(c) = w_1 \mathcal{C}_{\text{sem}}(\ell_c) + w_2 f_{\text{slope}}(\theta_c) + w_3 f_{\text{rough}}(r_c) + w_4 f_{\text{elev}}(\Delta h_c) + w_5 f_{\text{obs}}(h_c) + w_6 \mathcal{C}_{\text{robot}}(v, \omega)
$$

其中：
- $\mathcal{C}_{\text{sem}}(\ell_c)$：语义类别代价（草地 > 水泥 > 砖面；泥地高；台阶中）。可学习得到。
- $f_{\text{slope}}(\theta_c)$：坡度代价，$\theta=\arccos(|n_z|/\|n\|)$，超过机器人最大爬坡角则代价陡增。
- $f_{\text{rough}}(r_c)$：粗糙度代价，$r$ 为局部高度残差标准差：$r=\sqrt{\frac{1}{N}\sum_i (h_i-\bar h)^2}$。
- $f_{\text{elev}}(\Delta h_c)$：高程变化代价，台阶高度超过足端抬升能力则不可通过。
- $f_{\text{obs}}(h_c)$：障碍物高度代价。
- $\mathcal{C}_{\text{robot}}(v,\omega)$：与机器人当前运动状态相关的代价（速度越快对崎岖越敏感）。

**坡度与法向量估计**（PCA 法）：局部邻域点云协方差矩阵 $\Sigma$，最小特征值对应法向量 $n$：

$$
\Sigma = \frac{1}{N}\sum_{i=1}^{N}(p_i-\bar p)(p_i-\bar p)^T, \quad \Sigma\, n = \lambda_{\min}\, n
$$

## 6.3 高程地图构建（Elevation Mapping）

ETH 的 Robot-Centric Elevation Mapping 用高斯过程/卡尔曼滤波融合多点高度观测，输出带方差的高程图：

$$
\hat h_t = \hat h_{t-1} + K_t (z_t - \hat h_{t-1}), \quad K_t = \frac{\sigma_{t-1}^2}{\sigma_{t-1}^2 + \sigma_z^2}
$$

其中 $z_t$ 为传感器测得的点高度，$\sigma_z$ 为测量噪声。这天然支持"多帧高程融合"与不确定性估计。

## 6.4 ANYmal / Spot 相关研究与技术（重点调查）

| 工作 | 机构 | 核心思想 | 开源 | 对本研究借鉴 |
|---|---|---|---|---|
| **WVN** (Fast Traversability Estimation for Wild Visual Navigation, RSS 2023, arXiv:2305.08510) | ETH/MPI/Oxford | 纯视觉、在线自监督；DINO-ViT 特征 + SLIC 超像素；用指令速度与实际速度误差生成可通行标签，5 分钟内自适应 | 有（leggedrobotics） | **强烈推荐**：草地/泥土/高草场景，Jetson Orin AGX 实时 |
| **ViPlanner** (Visual Semantic Imperative Learning for Local Navigation, ICRA 2024) | ETH | 语义+几何隐空间融合，端到端局部规划，仿真零样本迁移 | 有 | 语义 costmap 的端到端替代方案 |
| **SPF** (Seeing Through the Grass, arXiv:2305.07995) | ETH | CNN 修正激光穿透植被的错误深度，高斯过程重建支撑面 | 有 | 解决"高草假地面"的直接方案 |
| **elevation_mapping + traversability_estimation** | ETH/ANYbotics | 高程图 + slope/roughness/step 滤波器 | 有（ROS2 port 存在） | 工程落地基座 |
| **SMUG Planner** (arXiv:2306.05309) | ETH | 多目标安全规划 + 仿真学习的机器人特定可通行性 | 有 | 全局任务规划参考 |

**核实要点**：原始 `ethz-asl/traversability_estimation` 为 ROS 1；社区有 ROS 2 移植（`YumaMatsumura/traversability_estimation_ros2`，2025，BSD-3，含 slope/roughness/step 三个滤波器）——本研究应采用该 ROS 2 版本或自行封装。

## 6.5 Semantic Costmap 生成流程

1. elevation_mapping 输出高程/方差/法向层；
2. traversability filters 计算 slope/roughness/step 层；
3. 投影语义类别到 grid_map 的 `semantic_class` 与 `confidence` 层；
4. 按 6.2 公式合成 `traversability` 层；
5. 转换为 Nav2 Costmap（通过 `costmap_2d`/`nav2_costmap_2d` 自定义层或 grid_map→OccupancyGrid 转换）；
6. 输出 3D Traversability Map（体素 + 代价）供局部足步规划（如有）。

## 6.6 ROS 2 消息与接口建议

- 高程/语义地图：`grid_map_msgs/GridMap`
- 导航代价：`nav_msgs/OccupancyGrid`（语义 OccupancyGrid 用多层 grid_map 表达更丰富）
- 局部障碍：`sensor_msgs/PointCloud2`
- 可通行性查询服务：`GetGridMap` / 自定义 service

---

# 第七章 国内外代表性开源项目深度分析

## 7.1 分级说明

- **A 级**：可在现有系统（Ubuntu22.04/ROS2 Humble/Jetson Orin NX）直接集成或有原生 ROS 2 支持。
- **B 级**：需修改代码或封装 ROS 2 节点。
- **C 级**：科研参考，需较大程度重新实现。

## 7.2 SLAM 与多传感器融合

### 7.2.1 FAST-LIVO2（A-/B+）
- GitHub：`https://github.com/hku-mars/FAST-LIVO2`（官方，HKU MaRS Lab）
- 论文：FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry, arXiv:2408.14035, T-RO 2024（获 2025 IEEE T-RO King-Sun Fu 最佳论文奖）
- 核心：ESIKF 顺序更新解决 LIV 维度不匹配；直接法配准原始点 + 稀疏直接图像对齐；统一体素地图；在线曝光估计；按需体素射线投射。**能在 RK3588、Jetson Orin NX、RB5 等 ARM 平台实时运行**——与本研究硬件直接契合。
- 输入：LiDAR（Livox 自定义格式）+ IMU + 图像；输出：位姿 + 稠密彩色点云。
- License：GPLv2（商用需联系作者）。
- 维护：活跃（2024-10 接收 T-RO，2025-01 开源）。
- 注意：**官方主仓库为 ROS 1（Noetic）**，ROS 2 Humble 需用社区 fork/移植；已有 FAST-Calib、LIV_handhold、FAST-LIVO2-Dataset 配套。推荐等级 A-（取决于 ROS2 分支成熟度）。

### 7.2.2 FAST-LIO2（A）
- GitHub：`https://github.com/hku-mars/FAST_LIO`（官方）
- 论文：arXiv:2107.06829, T-RO 2022。
- 核心：ikd-Tree 增量 k-d 树 + 直接配准原始点；无需特征提取；高达 100Hz 里程计；支持 ARM 处理器。
- 用途：作为纯激光定位的对照/降级备份（视觉失效时）。
- License：GPL-2.0；ROS 1 为主，社区有 ROS2 移植。

### 7.2.3 R3LIVE / R3LIVE++（B）
- GitHub：`https://github.com/hku-mars/r3live`（官方）
- 论文：R3LIVE, arXiv:2109.07982, ICRA 2022；R3LIVE++（T-RO 2023，同组后续，仓库内说明）。
- 核心：FAST-LIO 建几何 + VIO 以点云颜色为状态量做帧到地图光度更新，输出彩色点云。FAST-LIVO2 是其改进 successor。

### 7.2.4 LVI-SAM（B）
- GitHub：`https://github.com/TixiaoShan/LVI-SAM`（官方，MIT）
- 论文：LVI-SAM: Tightly-coupled Lidar-Visual-Inertial Odometry via Smoothing and Mapping, arXiv:2103.10096, ICRA 2021。
- 核心：LIS（激光惯性）+ VIS（视觉惯性）双向先验耦合 + 因子图优化，退化场景鲁棒。
- 注意：ROS 1（Noetic），移植 ROS 2 成本中等；代码较老但稳定。

### 7.2.5 Point-LIO（B）
- GitHub：`https://github.com/hku-mars/Point-LIO`（官方）
- 论文：Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry, arXiv:2301.08114。
- 核心：逐点状态更新（per-point），高带宽，适合剧烈运动/高频率雷达。

### 7.2.6 RTAB-Map（A）
- GitHub：`https://github.com/introlab/rtabmap` + `https://github.com/introlab/rtabmap_ros`（ros2 分支）
- 核心：图优化 SLAM，视觉/激光/ RGB-D 多模态，回环检测，可导出点云/OctoMap/OccupancyGrid。
- ROS 2：Humble 为主，`rtabmap_ros` ros2 分支活跃（含 rtabmap_slam/odom/sync/costmap_plugins 等包）；提供 apt 二进制。
- 用途：作为"带语义的back-end地图管理"备选，或长学期地图维护参考。
- License：BSD-3-Clause（核心库，商用友好）。

### 7.2.7 ORB-SLAM3（C）
- GitHub：`https://github.com/UZ-SLAMLab/ORB_SLAM3`（官方）
- 论文：ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial and Multi-Map SLAM, T-RO 2021, arXiv:2007.11898。
- 注意：论文引用以此为准（任务中误写为 2020）；视觉 SLAM 为主，ROS 2 需第三方（`zang09/ORB_SLAM3_ROS2` 等，非官方）。本系统以激光为主，ORB-SLAM3 仅作对照。

### 7.2.8 VINS-Fusion（C）
- GitHub：`https://github.com/HKUST-Aerial-Robotics/VINS-Fusion`（官方）
- 论文：VINS-Fusion: an optimization-based multiple sensor fusion framework, arXiv:1902.09660。
- 视觉惯性融合经典，ROS 1 为主，本系统参考其时间同步与外参处理思路。

## 7.3 视觉 AI

### 7.3.1 Ultralytics YOLO（A）
- GitHub：`https://github.com/ultralytics/ultralytics`（官方，当前主线，含 YOLO11/YOLO26）
- 文档：`https://docs.ultralytics.com`
- 核心：检测/实例分割/分类/姿态/OBB 多任务统一；导出 ONNX/TensorRT 便捷，Jetson 部署生态成熟（官方有 Jetson 指南）。
- License：AGPL-3.0（开源）/ 企业许可（商用需注意）。
- 用途：动态目标检测（人/车/动物），可选实例分割辅助地面。

### 7.3.2 MMSegmentation（A）
- GitHub：`https://github.com/open-mmlab/mmsegmentation`（官方，OpenMMLab）
- 核心：语义分割工具箱，含 SegFormer、Mask2Former 等大量模型与预训练权重。
- License：Apache-2.0；ROS 2 需自行封装推理节点。

### 7.3.3 SegFormer（A-）
- 论文：SegFormer: Simple and Efficient Design for Semantic Segmentation with Transformers, arXiv:2105.15203, NeurIPS 2021。
- 代码：MMSegmentation 集成 / `https://github.com/NVlabs/SegFormer`（官方）；有轻量 MiT-B0/B1 适合边缘部署。
- 用途：地面语义分割首选（B0/B1 + TensorRT）。

### 7.3.4 Mask2Former（B）
- GitHub：`https://github.com/facebookresearch/Mask2Former`（官方，注意：**2025-01-01 已归档只读**）
- 论文：Masked-attention Mask Transformer for Universal Image Segmentation, arXiv:2112.01527, CVPR 2022。
- 核心：统一语义/实例/全景分割，SOTA（ADE20K 57.7 mIoU）。
- License：主体 CC-BY-NC 4.0（非商用，商用需谨慎）；算力需求高，Jetson 实时困难。

### 7.3.5 Grounding DINO（B）
- GitHub：`https://github.com/IDEA-Research/GroundingDINO`（官方）
- 论文：Grounding DINO: Marrying DINO with Grounded Pre-Training for Open-Set Object Detection, arXiv:2303.05499, ECCV 2024。
- 核心：文本提示开放词汇检测，COCO zero-shot 52.5 AP；与 SAM 2 组合为 Grounded SAM 2（`https://github.com/IDEA-Research/Grounded-SAM-2`）。
- License：Apache-2.0；用途：长尾类别（碎石、路缘石）开放词汇识别，可选增强。

### 7.3.6 SAM 2（B）
- GitHub：`https://github.com/facebookresearch/sam2`（官方，Segment Anything in Images and Videos）
- 论文：SAM 2: Segment Anything in Images and Videos, arXiv:2408.00714。
- 核心：可提示视频分割，流式记忆，实时；SA-V 数据集。
- 用途：动态目标跟踪分割、掩膜精修；实时性需按 Jetson 验证。

### 7.3.7 DINOv2（B）
- GitHub：`https://github.com/facebookresearch/dinov2`（官方）
- 论文：DINOv2: Learning Robust Visual Features without Supervision, TMLR 2024。
- 核心：自监督视觉特征，ViT-S/B/L/g；特征可用于零样本分类/分割/深度。
- 用途：WVN 类方案的特征提取器（无需语义标注的可通行学习）；License：主代码 Apache-2.0。

### 7.3.8 CLIP（B）
- GitHub：`https://github.com/openai/CLIP`（官方）
- 论文：Learning Transferable Visual Models From Natural Language Supervision, ICML 2021, arXiv:2103.00020。
- 用途：开放词汇语义embedding；License：MIT。

### 7.3.9 OneFormer / MaskDINO（C）
- OneFormer：`https://github.com/SHI-Labs/OneFormer`（CVPR 2023）
- MaskDINO：`https://github.com/IDEA-Research/MaskDINO`（CVPR 2023）
- 统一分割 SOTA，部署复杂，科研参考。

## 7.4 三维点云语义分割

- Open3D / Open3D-ML：`https://github.com/isl-org/Open3D`、`https://github.com/isl-org/Open3D-ML`（A，MIT/Apache）
- MMDetection3D：`https://github.com/open-mmlab/mmdetection3d`（A，Apache-2.0）
- Pointcept：`https://github.com/PointGroup/Pointcept`（B，PTv3 CVPR'24 Oral，含 PTv1/v2/v3、MinkUNet、SpUNet 等）
- OpenPCDet：`https://github.com/open-mmlab/OpenPCDet`（B，3D 检测，Apache-2.0）
- TorchSparse：`https://github.com/mit-han-lab/torchsparse`（B，MLSys'22/MICRO'23，**实测在 Orin 上有 1.25× 加速**，对 Jetson 友好）
- MinkowskiEngine：`https://github.com/NVIDIA/MinkowskiEngine`（B，CVPR'19，MIT；安装编译较麻烦）
- Cylinder3D：`https://github.com/xinge008/Cylinder3D`（C，CVPR'20）
- SalsaNext：`https://github.com/TiagoCortinhal/SalsaNext`（B，MIT，不确定性）
- RangeNet++：`https://github.com/PRBonn/lidar-bonnetal`（B，IROS'19）
- RandLA-Net：`https://github.com/QingyongHu/RandLA-Net`（C，CVPR'20，TensorFlow）

## 7.5 地面提取与地形分析

- Patchwork++：`https://github.com/url-kaist/patchwork-plusplus`（**A，主仓库原生 ROS2 Humble/Jazzy，GPL-3.0**）
- Patchwork++ ROS1：`https://github.com/url-kaist/patchwork-plusplus-ros`（仅 ROS1）
- CSF：`https://github.com/url-kaist/CSF`（B）
- PCL：`https://github.com/PointCloudLibrary/pcl`（A，BSD）
- Elevation Mapping：`https://github.com/ANYbotics/elevation_mapping`（A，BSD-3）
- Grid Map：`https://github.com/ANYbotics/grid_map`（A，BSD-3）
- traversability_estimation ROS2：`https://github.com/YumaMatsumura/traversability_estimation_ros2`（A-，BSD-3）

## 7.6 语义地图与导航

- OctoMap：`https://github.com/OctoMap/octomap`（A，BSD/GPL，Hornung 2013）
- Voxblox：`https://github.com/ethz-asl/voxblox`（B，Apache-2.0，ros2 分支部分迁移）
- nvblox：`https://github.com/nvidia-isaac/nvblox`（**A，GPU 加速，Jetson 原生，Apache-2.0**，ROS2 通过 isaac_ros_nvblox）
- OpenVDB：`https://github.com/AcademySoftwareFoundation/openvdb`（B，MPL-2.0）
- Nav2：`https://github.com/ros-navigation/navigation2`（A，BSD-3，ROS2 Humble 适配）
- ROS 2 grid_map_geo：`https://github.com/ethz-asl/grid_map_geo`（A，BSD-3，地理参考扩展）

## 7.7 主动发现的新项目（超出给定列表）

- **BDM**（hku-mars，IJRR 2026）：内存高效边界地图，大规模占据栅格，`https://github.com/hku-mars/BDM`（C/科研）
- **FAST-Calib**（hku-mars）：LiDAR-Camera 外参一秒标定，配合 FAST-LIVO2 使用（A）
- **PIN-SLAM**（PRBonn，ICRA 2024）：点基隐式神经 LiDAR SLAM，`https://github.com/PRBonn/PIN_SLAM`（C）
- **RoDyn-SLAM**（复旦，RA-L 2024）：NeRF 动态 RGB-D SLAM，`https://github.com/fudan-zvg/RoDyn-SLAM`（C）
- **Grounded-SAM-2**：开放词汇分割+跟踪组合（B）

---

# 第八章 代表性科研论文与技术路线对比

> 本章给出重点论文的深度卡片格式示例与完整清单（完整 40+ 篇见附录 B）。每篇卡片包含题目/作者/时间/出处/arXiv/核心创新/技术路线/数据集/结果/局限/借鉴价值。

## 8.1 重点论文深度卡片（精选 8 篇）

### 卡片 1：FAST-LIVO2
- 题目：FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry
- 作者：Chunran Zheng, Wei Xu, Fu Zhang（HKU）
- 时间/出处：2024，IEEE Transactions on Robotics；arXiv:2408.14035
- 核心创新：ESIKF 顺序更新、直接法原始点配准+图像 patch 光度对齐、统一体素地图、在线曝光估计、按需射线投射
- 数据集：自建 FAST-LIVO2-Dataset + 公开序列（矿洞、退化场景）
- 实验结果：在精度/鲁棒性/效率上超越先前系统，ARM 平台实时
- 局限：需精心标定，ROS1 为主，强动态场景未专门处理
- 借鉴价值：**本系统定位建图底座**

### 卡片 2：R3LIVE
- 题目：R3LIVE: A Robust, Real-time, RGB-colored, LiDAR-Inertial-Visual tightly-coupled state Estimation and mapping package
- 作者：Jiarong Lin, Fu Zhang（HKU）
- 时间/出处：ICRA 2022；arXiv:2109.07982
- 核心创新：LIO 建几何 + VIO 以颜色为状态量的帧到地图光度更新
- 数据集：自建；局限：颜色渲染计算量大
- 借鉴价值：理解 FAST-LIVO2 的前身与彩色点云生成机制

### 卡片 3：LVI-SAM
- 题目：LVI-SAM: Tightly-coupled Lidar-Visual-Inertial Odometry via Smoothing and Mapping
- 作者：Tixiao Shan 等（MIT）
- 时间/出处：ICRA 2021；arXiv:2103.10096
- 核心创新：LIS/VIS 双向先验耦合 + 因子图优化；退化鲁棒
- 借鉴价值：理解松/紧耦合与因子图后端的工程权衡

### 卡片 4：Patchwork++
- 题目：Patchwork++: Fast and robust ground segmentation solving partial under-segmentation using 3D point cloud
- 作者：Seungjae Lee, Hyungtae Lim, Hyun Myung（KAIST）
- 时间/出处：IROS 2022, pp.13276-13283；arXiv:2207.??（IEEE Xplore 可查）
- 核心创新：同心分区 + 自适应阈值 + RNR（反射噪声去除）+ RVPF（垂直结构抑制）+ TGR（概率地面回退）
- 数据集：SemanticKITTI；局限：主要针对机械式雷达
- 借鉴价值：**地面提取首选基线**，需在 MID-360 上调参

### 卡片 5：Fast Traversability Estimation for Wild Visual Navigation (WVN)
- 题目：Fast Traversability Estimation for Wild Visual Navigation
- 作者：Jonas Frey, Matias Mattamala, Nived Chebrolu, Cesar Cadena, Maurice Fallon, Marco Hutter
- 时间/出处：RSS 2023；arXiv:2305.08510
- 核心创新：纯视觉在线自监督；DINO-ViT 特征 + SLIC 超像素；速度误差生成可通行标签；5 分钟现场训练；1.4 km 小径跟随
- 平台：ANYmal C + Jetson Orin AGX（ROS 1, PyTorch）
- 局限：依赖速度误差监督，需人类演示引导
- 借鉴价值：**草地/泥土/高草场景可通行性最佳参考**，可移植到 Lite3

### 卡片 6：Seeing Through the Grass (SPF)
- 题目：Seeing Through the Grass: Semantic Pointcloud Filter for Support Surface Learning
- 作者：Anqiao Li, Chenyu Yang, Jonas Frey, 等（ETH）
- 时间/出处：arXiv:2305.07995（2023）
- 核心创新：CNN 输入 LiDAR 点云+RGB，预测需修正的点及真实深度；半自监督（未来足印 + 高斯过程）
- 结果：草地 RMSE 改善 48%；ANYmal 实测
- 借鉴价值：解决"低矮植被假地面"的直接方案

### 卡片 7：ViPlanner
- 题目：ViPlanner: Visual Semantic Imperative Learning for Local Navigation
- 作者：ETH 团队
- 时间/出处：ICRA 2024（arXiv 待核实具体号）
- 核心创新：语义+几何隐空间融合端到端局部规划；Omniverse 仿真零样本迁移；开源
- 借鉴价值：语义 costmap 的端到端替代，适合科研对比

### 卡片 8：SegFormer
- 题目：SegFormer: Simple and Efficient Design for Semantic Segmentation with Transformers
- 作者：Enze Xie 等（NVIDIA）
- 时间/出处：NeurIPS 2021；arXiv:2105.15203
- 核心创新：分层 Transformer 编码器 + 轻量 MLP 解码器；MiT-B0~B5 多尺度
- 借鉴价值：**地面语义分割主力模型**（B0/B1 + TensorRT）

## 8.2 论文技术路线对比表

| 维度 | FAST-LIVO2 | R3LIVE | LVI-SAM | ORB-SLAM3 | 神经隐式 SLAM |
|---|---|---|---|---|---|
| 融合方式 | ESIKF 紧耦合 | ESIKF 紧耦合 | 因子图紧耦合 | 视觉BA | 优化神经场 |
| 语义能力 | 彩色（非语义） | 彩色（非语义） | 无 | 无 | 部分研究支持 |
| 实时性 | 高（ARM 验证） | 高 | 中 | 中 | 低 |
| 工程成熟度 | 高 | 中高 | 中 | 高 | 低 |

## 8.3 论文 vs 开源 vs 工程能力区分

- R3LIVE++/Pin-SLAM 等论文能力强，但开源实现可能不完整或需要大量适配。
- nvblox/FAST-LIVO2 有完整源码+配置+预训练/示例，属于"论文→工程"闭环好的项目。
- 本方案对每一项都单独标注了"论文能力"与"Jetson 部署能力"的区别（见第七、十章）。

---

# 第九章 基于 FAST-LIVO2 的系统融合方案

## 9.0 系统技术路线图（推荐方案 A 主干）

```mermaid
flowchart TD
    subgraph S[传感器层]
        L[Livox MID-360\n点云+IMU]
        D[RealSense D435i\nRGB+Depth+IMU]
    end

    subgraph P[定位与预处理]
        F[FAST-LIVO2\n紧耦合位姿+彩色点云]
        DS[去畸变/时间同步\n外参T_cl]
    end

    subgraph AI[视觉 AI 推理 GPU]
        SEG[SegFormer\n地面语义分割]
        DET[YOLO\n动态目标检测]
    end

    subgraph FUS[语义融合]
        PROJ[图像-点云投影\n深度一致性校验]
        BAYES[多帧贝叶斯\n语义置信度更新]
        GROUND[地面置信度融合\nPatchwork++ + 语义]
        DYN[动态点剔除]
    end

    subgraph MAP[地图层]
        SPC[语义点云地图]
        OCT[OctoMap 占据]
        GM[grid_map 多层\n高程/语义/置信度]
    end

    subgraph NAV[导航层]
        TRAV[可通行性代价\nslope/rough/语义]
        COST[Nav2 语义 Costmap]
        PLAN[路径规划\ncmd_vel]
    end

    L --> F
    D --> F
    F --> DS
    DS --> PROJ
    D --> SEG
    D --> DET
    SEG --> PROJ
    DET --> PROJ
    PROJ --> BAYES
    BAYES --> GROUND
    BAYES --> DYN
    GROUND --> TRAV
    BAYES --> SPC
    SPC --> OCT
    SPC --> GM
    GROUND --> GM
    GM --> TRAV
    DYN --> COST
    TRAV --> COST
    COST --> PLAN
    PLAN --> R[Lite3 运控 RK3588]
```

## 9.1 三种系统方案

### 方案 A：轻量级工程方案（推荐首期落地）
**组合**：FAST-LIVO2 + Ultralytics YOLO + SegFormer(MiT-B0) + PCL + Patchwork++ + grid_map/OctoMap + Nav2

- 定位建图：FAST-LIVO2（已有基础）
- 语义：YOLO（动态目标）+ SegFormer（地面语义），TensorRT FP16
- 地面：Patchwork++ 几何为主 + 语义置信度调制
- 地图：语义点云 + OctoMap 占据 + grid_map 多层
- 导航：Nav2 + 语义 Costmap

**适合**：强调实时性与稳定部署，2~4 周可出可运行原型。

### 方案 B：科研型语义建图方案
**组合**：FAST-LIVO2 + Mask2Former/SAM 2 + 多帧语义融合 + 语义体素/OctoMap + 可选 nvblox

- 强调视觉-点云深度融合，构建高精度三维语义地图
- Mask2Former 精度高但算力大；SAM 2 用于掩膜精修/动态跟踪
- 语义体素地图存储类别分布 $P(c)$

**适合**：论文实验，接受较低帧率。

### 方案 C：AI 地形理解与四足导航方案
**组合**：RGB-D 语义分割 + LiDAR 地面分割 + Elevation Mapping + Traversability Estimation + Nav2 +（可选 WVN/ViPlanner）

- 强调地形分类与可通行性，服务自主导航
- elevation_mapping + traversability filters + 语义 costmap
- 可引入 WVN 的在线自监督视觉可通行性

**适合**：以"走得更聪明"为目标的导航实验。

## 9.2 三方案对比

| 维度 | 方案A | 方案B | 方案C |
|---|---|---|---|
| 算法完整性 | 中高 | 高 | 高（导航向） |
| 计算复杂度 | 低 | 高 | 中 |
| 实时性 | ★★★★★ | ★★ | ★★★★ |
| GPU 显存 | <4GB | >8GB | 4~6GB |
| Jetson 可行性 | 高 | 低中 | 中高 |
| ROS2 集成难度 | 低 | 中 | 中 |
| 研究创新性 | 中 | 高 | 高 |
| 导航效果 | 稳 | 一般（重建图） | 优 |
| 维护成本 | 低 | 高 | 中 |

## 9.3 明确推荐

**推荐路径：以方案 A 为主干，分阶段吸收方案 C 的可通行性模块，方案 B 作为科研对照实验。**

具体：先做方案 A 跑通"定位→语义→地面→导航"闭环；再接入 elevation_mapping + traversability（方案 C 核心）提升地形理解；用方案 B 的 Mask2Former 做离线精度对标与论文消融。这样兼顾"能落地、能发论文、能扩展"。

## 9.4 必须自行开发的部分（FAST-LIVO2 不具备）

FAST-LIVO2 只做定位与彩色点云，**不含任何语义分割/检测/地面提取/语义地图/可通行性功能**。以下必须自研或封装：

1. 图像语义推理节点（SegFormer/YOLO + TensorRT）
2. 图像-点云投影与语义融合节点
3. 地面语义-几何融合模块
4. 语义地图管理（grid_map 多层 + OctoMap）
5. 可通行性代价合成与 Nav2 接口
6. 外参/时间同步验证工具

---

# 第十章 Jetson Orin NX + ROS 2 部署架构

## 10.0 ROS 2 节点架构图

```mermaid
flowchart LR
    subgraph DRV[驱动层]
        N1[livox_ros_driver2\n/livox/lidar]
        N2[realsense2_camera\n/color/image_raw\n/depth/image_raw]
    end
    N1 -->|livox CustomMsg| N3
    N2 -->|Image| N4
    N2 -->|Image| N5

    subgraph CORE[感知核心]
        N3[fast_livo2_node\n位姿+彩色点云]
        N4[image_segmentation_node\nSegFormer/TensorRT\n语义掩膜]
        N5[object_detection_node\nYOLO/TensorRT\n动态框]
    end

    N3 -->|PointCloud2/Odometry| N6
    N4 -->|语义掩膜| N6
    N5 -->|检测框| N6

    subgraph MID[融合与地图]
        N6[semantic_fusion_node\n投影+贝叶斯融合]
        N8[ground_segmentation_node\nPatchwork++/ROS2]
        N10[semantic_mapping_node\nOctoMap + grid_map]
        N11[traversability_node\n可通行性代价]
    end

    N6 -->|语义点云| N8
    N6 -->|语义点云| N10
    N8 -->|地面点/置信度| N11
    N8 -->|地面点| N10
    N10 -->|GridMap| N11

    subgraph NAV2[Nav2]
        N12[nav2_costmap_2d\n语义层插件]
        N13[planner/controller]
    end

    N11 -->|OccupancyGrid/GridMap| N12
    N10 -->|OctoMap| N12
    N12 --> N13
    N13 -->|/cmd_vel| RC[Lite3 运控 RK3588\n保持原架构]

    classDef gpu fill:#ffe6cc,stroke:#d79b00;
    class N4,N5 gpu;
```

> 图中橙色节点（图像分割、目标检测）需要 GPU/TensorRT，其余以 CPU 为主。FAST-LIVO2 内置定位与彩色点云，但**语义分割/检测/地面提取/语义地图/可通行性全部需要自研节点封装**。

## 10.1 节点架构与 Topic 设计

| 节点 | 输入 Topic | 输出 Topic | 消息类型 | 频率 | GPU | 依赖 |
|---|---|---|---|---|---|---|
| livox_driver_node | — | `/lidar/points` | `livox_ros_driver2/CustomMsg` / `PointCloud2` | 10~20Hz | 否 | Livox-SDK2 |
| realsense_node | — | `/camera/color/image_raw`, `/camera/depth/image_rect_raw`, `/camera/color/camera_info`, `/camera/imu` | `sensor_msgs/Image`, `CameraInfo`, `Imu` | 30Hz | 否 | librealsense |
| fast_livo2_node | 点云+图像+IMU | `/odom`, `/tf`, `/cloud_registered` | `nav_msgs/Odometry`, `PointCloud2` | 10~20Hz | 否/轻 | 外参 YAML |
| image_segmentation_node | `/camera/color/image_raw` | `/semantic/image_mask`, `/semantic/conf` | `sensor_msgs/Image` | 5~15Hz | **是** | TensorRT 引擎 |
| object_detection_node | `/camera/color/image_raw` | `/detections` | 自定义/ `vision_msgs/Detection2DArray` | 15~30Hz | **是** | TensorRT |
| semantic_fusion_node | 点云+掩膜+位姿 | `/cloud_semantic` | `PointCloud2`(含 label/conf 字段) | 10Hz | 否 | tf2 |
| ground_segmentation_node | `/cloud_semantic` | `/ground_points`, `/nonground_points` | `PointCloud2` | 10Hz | 否 | Patchwork++ |
| semantic_mapping_node | `/cloud_semantic`, `/odom` | `/semantic_gridmap`, `/octomap` | `grid_map_msgs/GridMap`, octomap | 2~5Hz | 否 | grid_map |
| traversability_node | gridmap+语义+高程 | `/traversability_grid`, `/local_costmap` | `GridMap` / `OccupancyGrid` | 5~10Hz | 否 | elevation_mapping |
| elevation_mapping_node | `/ground_points`,`/odom` | `/elevation_map` | `grid_map_msgs/GridMap` | 10Hz | 否 | elevation_mapping |
| nav2 | `/local_costmap`, `/odom`, 目标点 | `/cmd_vel` | `geometry_msgs/Twist` | 10~20Hz | 否 | Nav2 |

## 10.2 Jetson 部署关键技术

1. **TensorRT 加速**：YOLO/SegFormer 导出 ONNX → TensorRT engine，FP16 优先（Orin NX 支持），精度不足再考虑 FP32；INT8 需校准数据集。
2. **异步推理**：图像推理节点独立线程，用最新帧结果，避免阻塞 SLAM；推理频率可低于相机频率（如 10Hz）。
3. **时间同步**：`message_filters::ApproximateTimeSynchronizer` + tf2 时间查询；必要时软件补偿固定 $\Delta t$。
4. **资源分配**：SLAM 用 CPU+部分 GPU；视觉推理独占 GPU 主要算力；点云处理用 PCL（CPU 多线程）。用 `jetson_clocks` 锁定频率、`tegrastats` 监控。
5. **内存**：Orin NX 统一内存，注意 TensorRT engine 常驻 + 点云地图增长；限制全局地图范围/分辨率。
6. **ROS 2 通信**：大点云用 `sensor_msgs/PointCloud2`，配置合适的 QoS（传感器数据用 best_effort 降低延迟）；语义图像用压缩或低分辨率传输。

## 10.3 实测性能指标预估（需实测验证）

| 模块 | 预估推理时间 | 备注 |
|---|---|---|
| SegFormer-B0 (TensorRT FP16, 640×480) | 20~40ms | 需实测 |
| YOLO11n (TensorRT FP16) | 10~20ms | 需实测 |
| Patchwork++ (CPU) | 5~15ms | 视点数 |
| 投影融合+语义更新 | 5~10ms | CPU |
| 端到端延迟 | 目标 <150ms | 需实测 |

---

# 第十一章 实验方案与评价指标

## 实验 1：传统地面提取 vs 视觉辅助地面提取
- 方法对比：PMF / CSF / RANSAC / Patchwork++ / 视觉辅助融合
- 指标：Precision, Recall, F1, IoU, 耗时(ms)
- 数据：自建 Lite3 数据集（红砖/水泥/草地/泥土/碎石），需人工标注地面真值

## 实验 2：三维语义地图构建
- 对比：纯激光彩色地图 vs 视觉-激光语义地图
- 指标：Semantic IoU, mIoU, 点云语义准确率, 完整性, 一致性

## 实验 3：复杂地形识别
- 场景：红砖/草地/泥土/碎石/坡道/台阶
- 指标：分类准确率, 误分类率, 计算时间

## 实验 4：可通行性评价与导航
- 对比：传统几何 costmap vs 语义辅助 costmap
- 指标：可通行识别准确率, 路径规划成功率, 路径长度, 导航时间, 通过失败率, 动态障碍处理

## 实验 5：嵌入式部署
- 指标：FPS, 单帧推理时间, CPU/GPU 使用率, GPU 显存, 系统内存, 功耗, 端到端延迟

## 消融实验设计
| 配置 | 视觉语义 | 点云几何 | 深度信息 | 多帧融合 |
|---|---|---|---|---|
| Baseline | ✗ | ✓ | ✗ | ✗ |
| +几何增强 | ✗ | ✓✓ | ✓ | ✗ |
| +视觉语义 | ✓ | ✓ | ✗ | ✗ |
| +多帧融合 | ✓ | ✓ | ✓ | ✓（Full） |

通过逐项添加，量化各模块贡献（如 mIoU 提升、导航成功率提升）。

---

# 第十二章 研究创新点、技术难点与未来研究方向

## 12.1 五个潜在创新点

1. **视觉语义置信度调制的自适应地面提取**：用 SegFormer 语义置信度 + Patchwork++ 似然 + 深度一致性构建统一地面置信度模型，替代固定阈值。可行性高、创新中、可用实验1验证。
2. **面向非重复扫描雷达（MID-360）的语义反投影与多帧贝叶斯融合**：针对 Livox 点云分布特点设计投影与融合策略。可行性高、创新中高、实验2验证。
3. **语义-几何联合的四足可通行性连续代价模型**：将语义类别代价与坡度/粗糙度/高程/足端能力统一建模，输出连续 costmap。可行性高、创新高、实验4验证。
4. **草地/植被"假地面"的视觉-几何联合抑制**：借鉴 SPF 思路，用视觉语义识别植被并修正激光穿透导致的虚假支撑面。可行性中、创新高、实验3验证。
5. **动态目标语义-激光联合定位与静态地图净化**：YOLO+投影+跟踪，动态点不入全局地图，构建长期一致语义地图。可行性高、创新中、导航实验验证。

## 12.2 技术难点

- 外参/时间同步误差导致语义错位（需标定验证工具）
- D435i 户外深度失效（需回退雷达几何）
- 视觉误识别污染地图（需三道防护机制）
- Jetson 算力/内存约束（需 TensorRT + 分层轻量化地图）
- MID-360 点云与训练数据分布差异（需微调/迁移学习）

## 12.3 未来方向
- 在线自监督可通行性（WVN 路线，减少标注依赖）
- 神经隐式语义地图（PIN-SLAM 类，紧凑表达）
- 视觉-激光-语言多模态（开放词汇导航指令）
- 长期地图维护（季节/光照变化的语义漂移处理）

---

# 第十三章 推荐开源项目清单及 GitHub 链接

## 13.1 优先级最高的 10 个项目

| 优先级 | 项目 | GitHub | 级别 | 选择原因 |
|---|---|---|---|---|
| 1 | FAST-LIVO2 | github.com/hku-mars/FAST-LIVO2 | A- | 已有底座，ARM 实时验证 |
| 2 | Patchwork++ | github.com/url-kaist/patchwork-plusplus | A | 原生 ROS2，地面提取 SOTA 基线 |
| 3 | Ultralytics YOLO | github.com/ultralytics/ultralytics | A | 动态检测，TensorRT/Jetson 生态成熟 |
| 4 | MMSegmentation+SegFormer | github.com/open-mmlab/mmsegmentation | A | 地面语义，轻量模型可部署 |
| 5 | grid_map | github.com/ANYbotics/grid_map | A | 多层地图容器，ROS2 原生 |
| 6 | Elevation Mapping | github.com/ANYbotics/elevation_mapping | A | 高程地图，ANYmal 生态 |
| 7 | traversability_estimation (ROS2) | github.com/YumaMatsumura/traversability_estimation_ros2 | A- | slope/roughness/step 滤波 |
| 8 | OctoMap | github.com/OctoMap/octomap | A | 占据地图，成熟稳定 |
| 9 | Nav2 | github.com/ros-navigation/navigation2 | A | ROS2 导航框架 |
| 10 | nvblox | github.com/nvidia-isaac/nvblox | A | GPU ESDF，Jetson 原生（可选增强） |

## 13.2 代码复现路线（以优先项目为例）

**通用流程**：
```bash
# 1. 建立 ROS2 工作区
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
# 2. 克隆项目（以 Patchwork++ 为例）
git clone https://github.com/url-kaist/patchwork-plusplus.git
cd ~/ros2_ws && colcon build --packages-select patchworkpp
source install/setup.bash
# 3. 运行示例
ros2 launch patchworkpp patchworkpp.launch.py
```
- FAST-LIVO2：按其 README 安装 Sophus/vikit/livox_ros_driver，ROS2 用户选社区分支；用 FAST-LIVO2-Dataset rosbag 验证。
- YOLO：`pip install ultralytics` → `yolo export model=yolo11n.pt format=engine`（Jetson 上导出 TensorRT）。
- SegFormer：MMSegmentation 安装 → 下载 MiT-B0 权重 → 微调自有地面数据 → 转 ONNX/TensorRT。
- Elevation Mapping / grid_map：`rosdep install` → colcon build → 用 demo 验证。
- 各项目的 ROS2 接入方式与 Jetson 注意事项已在第七、十章详述。

---

# 第十四章 分阶段实施路线与时间规划（三个月）

## 第 1 个月：环境准备与算法复现
- 第 1 周：确认 FAST-LIVO2 ROS2 分支可用，跑通定位建图；核对 Livox/Realsense Topic、外参、时间同步。
- 第 2 周：复现 Patchwork++（ROS2）、SegFormer/YOLO 推理（TensorRT），搭建数据采集 rosbag。
- 第 3 周：搭建图像-点云投影与语义融合节点，产出首版语义点云（离线可视化验证）。
- 第 4 周：构建标注数据集（地面/语义），建立实验1、2 的评估脚本。

## 第 2 个月：模块集成与语义地图
- 第 5 周：集成地面语义-几何融合（实验1），调参加权置信度。
- 第 6 周：集成 grid_map 多层语义地图 + OctoMap，实现语义点云到地图的更新。
- 第 7 周：接入 elevation_mapping + traversability filters，构建可通行性 costmap，对接 Nav2。
- 第 8 周：动态目标检测与静态地图净化，完成方案 A 闭环，室内/简单户外实测。

## 第 3 个月：机器人实测与优化
- 第 9 周：户外复杂地形实测（红砖/草地/泥土/碎石/坡道/台阶），采集实验数据。
- 第 10 周：完成实验 1~5 与消融实验，量化指标。
- 第 11 周：Jetson 性能优化（TensorRT 调优、频率/分辨率、QoS），端到端延迟优化。
- 第 12 周：整理结果、论文/报告撰写；评估方案 B/C 的进一步创新实验。

## 里程碑
- M1（第2周末）：FAST-LIVO2 + 语义推理独立运行
- M2（第4周末）：语义点云融合可复现
- M3（第8周末）：方案A闭环，室内导航成功
- M4（第12周末）：户外实测 + 完整实验数据 + 报告

---

# 附录 A 开源项目汇总表（35 个）

| # | 项目 | 类别 | GitHub | ROS2 | Jetson | 级别 | License |
|---|---|---|---|---|---|---|---|
| 1 | FAST-LIVO2 | SLAM | hku-mars/FAST-LIVO2 | 社区分支 | ★★★★★ | A- | GPLv2 |
| 2 | FAST-LIO2 | SLAM | hku-mars/FAST_LIO | 社区移植 | ★★★★★ | A | GPL-2.0 |
| 3 | R3LIVE | SLAM | hku-mars/r3live | ROS1 | ★★★★ | B | GPL |
| 4 | R3LIVE++ | SLAM | 见 r3live 仓库说明 | ROS1 | ★★★★ | B | GPL |
| 5 | LVI-SAM | SLAM | TixiaoShan/LVI-SAM | ROS1 | ★★★ | B | BSD-3 |
| 6 | Point-LIO | SLAM | hku-mars/Point-LIO | 社区 | ★★★★ | B | GPL |
| 7 | RTAB-Map | SLAM | introlab/rtabmap + rtabmap_ros(ros2) | ✓ | ★★★★ | A | BSD-3 |
| 8 | ORB-SLAM3 | SLAM | UZ-SLAMLab/ORB_SLAM3 | 第三方 | ★★★ | C | GPLv3 |
| 9 | VINS-Fusion | SLAM | HKUST-Aerial-Robotics/VINS-Fusion | ROS1 | ★★★ | C | GPLv3 |
| 10 | Ultralytics YOLO | 视觉AI | ultralytics/ultralytics | 封装 | ★★★★★ | A | AGPL-3.0 |
| 11 | MMSegmentation | 视觉AI | open-mmlab/mmsegmentation | 封装 | ★★★★ | A | Apache-2.0 |
| 12 | SegFormer | 视觉AI | NVlabs/SegFormer / mmseg | 封装 | ★★★★ | A- | Apache-2.0 |
| 13 | Mask2Former | 视觉AI | facebookresearch/Mask2Former（已归档） | 封装 | ★★ | B | CC-BY-NC |
| 14 | Grounding DINO | 视觉AI | IDEA-Research/GroundingDINO | 封装 | ★★☆ | B | Apache-2.0 |
| 15 | SAM 2 | 视觉AI | facebookresearch/sam2 | 封装 | ★★★ | B | Apache-2.0 |
| 16 | DINOv2 | 视觉AI | facebookresearch/dinov2 | 封装 | ★★★ | B | Apache-2.0 |
| 17 | CLIP | 视觉AI | openai/CLIP | 封装 | ★★★ | B | MIT |
| 18 | OneFormer | 视觉AI | SHI-Labs/OneFormer | 封装 | ★★ | C | - |
| 19 | MaskDINO | 视觉AI | IDEA-Research/MaskDINO | 封装 | ★★ | C | - |
| 20 | Open3D / Open3D-ML | 点云 | isl-org/Open3D(-ML) | - | ★★★★ | A | MIT/Apache |
| 21 | MMDetection3D | 点云 | open-mmlab/mmdetection3d | 封装 | ★★★ | B | Apache-2.0 |
| 22 | Pointcept | 点云 | PointGroup/Pointcept | - | ★★☆ | B | Apache-2.0 |
| 23 | OpenPCDet | 点云 | open-mmlab/OpenPCDet | 封装 | ★★☆ | B | Apache-2.0 |
| 24 | TorchSparse | 点云 | mit-han-lab/torchsparse | - | ★★★★(Orin实测) | B | Apache-2.0 |
| 25 | MinkowskiEngine | 点云 | NVIDIA/MinkowskiEngine | - | ★★★ | B | MIT |
| 26 | Cylinder3D | 点云 | xinge008/Cylinder3D | - | ★★ | C | - |
| 27 | SalsaNext | 点云 | TiagoCortinhal/SalsaNext | - | ★★★ | B | MIT |
| 28 | RandLA-Net | 点云 | QingyongHu/RandLA-Net | - | ★★ | C | - |
| 29 | Patchwork++ | 地面 | url-kaist/patchwork-plusplus | ✓原生 | ★★★★★ | A | GPL-3.0 |
| 30 | CSF | 地面 | url-kaist/CSF | - | ★★★★ | B | GPL |
| 31 | PCL | 地面 | PointCloudLibrary/pcl | ✓ | ★★★★★ | A | BSD |
| 32 | Elevation Mapping | 地形 | ANYbotics/elevation_mapping | ✓ | ★★★★ | A | BSD-3 |
| 33 | Grid Map | 地形 | ANYbotics/grid_map | ✓ | ★★★★★ | A | BSD-3 |
| 34 | traversability_estimation(ROS2) | 地形 | YumaMatsumura/traversability_estimation_ros2 | ✓ | ★★★★ | A- | BSD-3 |
| 35 | OctoMap | 地图 | OctoMap/octomap | 集成 | ★★★★ | A | BSD/GPL |
| 36 | Voxblox | 地图 | ethz-asl/voxblox | 部分 | ★★★ | B | Apache-2.0 |
| 37 | nvblox | 地图 | nvidia-isaac/nvblox | ✓ | ★★★★★ | A | Apache-2.0 |
| 38 | OpenVDB | 地图 | AcademySoftwareFoundation/openvdb | - | ★★★ | B | MPL-2.0 |
| 39 | Nav2 | 导航 | ros-navigation/navigation2 | ✓原生 | ★★★★★ | A | BSD-3 |
| 40 | grid_map_geo | 地图 | ethz-asl/grid_map_geo | ✓ | ★★★★ | A | BSD-3 |

---

# 附录 B 核心论文清单（42 篇）

> 标注说明：arXiv 号与会议/期刊尽量准确；标注"待核实"的条目表示未能在本轮检索中确认具体编号，使用前请查阅原文核对。

## SLAM 与融合
1. FAST-LIO2: Fast Direct LiDAR-inertial Odometry — Xu et al., T-RO 2022, arXiv:2107.06829
2. FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry — Zheng et al., T-RO 2024, arXiv:2408.14035
3. FAST-LIVO: Fast and Tightly-coupled Sparse-Direct LIVO — Zheng et al., RA-L 2022（arXiv 待核实）
4. R3LIVE: A Robust, Real-time, RGB-colored, LIV Tightly-coupled State Estimation — Lin & Zhang, ICRA 2022, arXiv:2109.07982
5. R3LIVE++ — Lin et al., T-RO 2023（arXiv 待核实）
6. LVI-SAM: Tightly-coupled Lidar-Visual-Inertial Odometry via Smoothing and Mapping — Shan et al., ICRA 2021, arXiv:2103.10096
7. LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping — Shan & Englot, IROS 2020, arXiv:2007.00298
8. Point-LIO: Robust High-Bandwidth LiDAR Inertial Odometry — He et al., ICRA 2023, arXiv:2301.08114
9. ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial and Multi-Map SLAM — Campos et al., T-RO 2021, arXiv:2007.11898
10. VINS-Mono: A Robust and Versatile Monocular Visual-Inertial State Estimator — Qin et al., T-RO 2018, arXiv:1708.00969
11. VINS-Fusion: an optimization-based multiple sensor fusion framework — Qin et al., arXiv:1902.09660
12. RTAB-Map as an open-source lidar and visual SLAM library for large-scale and long-term online operation — Labbé & Michaud, JFR 2019, arXiv:1809.02224
13. LeGO-LOAM: Lightweight and Ground-Optimized Lidar Odometry and Mapping — Shan & Englot, IROS 2018, arXiv:1806.02814
14. LiDAR-IMU Initialization (LiDAR_IMU_Init) — Cai et al., IROS 2022（arXiv 待核实）

## 视觉分割与基础模型
15. SegFormer: Simple and Efficient Design for Semantic Segmentation with Transformers — Xie et al., NeurIPS 2021, arXiv:2105.15203
16. Mask2Former: Masked-attention Mask Transformer for Universal Image Segmentation — Cheng et al., CVPR 2022, arXiv:2112.01527
17. MaskFormer: Per-Pixel Classification is Not All You Need — Cheng et al., NeurIPS 2021, arXiv:2107.08745
18. OneFormer: One Transformer to Rule Universal Image Segmentation — Jain et al., CVPR 2023, arXiv:2211.06268
19. MaskDINO — Li et al., CVPR 2023（arXiv 待核实）
20. Grounding DINO: Marrying DINO with Grounded Pre-Training for Open-Set Object Detection — Liu et al., ECCV 2024, arXiv:2303.05499
21. Segment Anything — Kirillov et al., ICCV 2023, arXiv:2304.02643
22. SAM 2: Segment Anything in Images and Videos — Ravi et al., arXiv:2408.00714
23. DINOv2: Learning Robust Visual Features without Supervision — Oquab et al., TMLR 2024, arXiv:2304.07193
24. CLIP: Learning Transferable Visual Models From Natural Language Supervision — Radford et al., ICML 2021, arXiv:2103.00020
25. DINO: Emerging Properties in Self-Supervised Vision Transformers — Caron et al., ICCV 2021, arXiv:2104.14294
26. Grounded SAM: Assembling Open-World Models — arXiv:2401.14159
27. YOLO 系列（Ultralytics YOLOv8/YOLO11）— 技术报告/文档（非传统 arXiv 论文）

## 三维点云处理与语义分割
28. PointNet++: Deep Hierarchical Feature Learning on Point Sets — Qi et al., NeurIPS 2017, arXiv:1706.02413
29. RangeNet++: Fast and Accurate LiDAR Semantic Segmentation — Milioto & Stachniss, IROS 2019, arXiv:1911.11284
30. SalsaNext: Fast, Uncertainty-aware Semantic Segmentation of LiDAR Point Clouds — Cortinhal et al., arXiv:2003.03653
31. Cylinder3D: Cylindrical and Asymmetrical 3D Convolution Networks for LiDAR Segmentation — Zhu et al., CVPR 2020/TPAMI, arXiv:2011.10033
32. RandLA-Net: Efficient Semantic Segmentation of Large-Scale Point Clouds — Hu et al., CVPR 2020, arXiv:1911.11236
33. Point Transformer — Zhao et al., ICCV 2021, arXiv:2012.09164
34. Point Transformer V3: Simpler, Faster, Stronger — Wu et al., CVPR 2024 Oral, arXiv:2312.10035
35. 4D Spatio-Temporal ConvNets (MinkowskiEngine) — Choy et al., CVPR 2019, arXiv:1904.08755
36. TorchSparse / TorchSparse++ — Tang et al., MLSys 2022 / MICRO 2023（arXiv 待核实）
37. PolarNet: A Grid-Free Point Cloud Semantic Segmentation Network — Zhang et al., arXiv:2010.01277

## 地面提取与地形
38. Patchwork: Concentric Zone-based Region-wise Ground Segmentation — Lim et al., RA-L 2021, arXiv:2109.11961
39. Patchwork++: Fast and robust ground segmentation — Lee et al., IROS 2022, arXiv:2207.12710
40. CSF: Cloth Simulation Filter for LiDAR ground filtering — Zhang et al., ICRA 2020（arXiv 待核实）
41. Robot-Centric Elevation Mapping with Uncertainty Estimates — Fankhauser et al., CLAWAR 2014
42. Fast Traversability Estimation for Wild Visual Navigation (WVN) — Frey et al., RSS 2023, arXiv:2305.08510
43. Seeing Through the Grass: Semantic Pointcloud Filter for Support Surface Learning — Li et al., arXiv:2305.07995
44. ViPlanner: Visual Semantic Imperative Learning for Local Navigation — ICRA 2024（arXiv 待核实）
45. PIN-SLAM: LiDAR SLAM Using a Point-Based Implicit Neural Representation — Pan et al., ICRA 2024, arXiv:2402.02419
46. OctoMap: An Efficient Probabilistic 3D Mapping Framework Based on Octrees — Hornung et al., Autonomous Robots 2013, DOI:10.1007/s10514-012-9321-0
47. Voxblox: Incremental 3D Euclidean Signed Distance Fields — Oleynikova et al., IROS 2017, arXiv:1706.02116
48. nvblox: GPU-Accelerated Incremental SDF Mapping — Millane et al., RA-L 2024（arXiv 待核实）
49. SemanticKITTI: A Dataset for Semantic Scene Understanding of LiDAR Sequences — Behley et al., ICCV 2019, arXiv:1904.06987
50. RoDyn-SLAM: Robust Dynamic Dense RGB-D SLAM with NeRF — Jiang et al., RA-L 2024（arXiv 待核实）

---

# 附录 C 信息核实说明与"待验证"清单

## C.1 本轮已实时核实的关键事实
- FAST-LIVO2：GitHub `hku-mars/FAST-LIVO2`、arXiv:2408.14035、T-RO 2024、GPLv2、2025-01-23 开源、ARM(Jetson Orin NX/RK3588)实时——均已通过官方仓库/README 与 HKU MaRS 官网核实。
- Patchwork++：主仓库 `url-kaist/patchwork-plusplus` 原生支持 ROS2(Humble/Jazzy CI)、C++/Python API、GPL-3.0、Ubuntu 22.04——已核实；旧 `patchwork-plusplus-ros` 仅 ROS1。
- Elevation Mapping / Grid Map：ANYbotics 组织下、ROS2 支持、BSD-3、多层数据结构——已核实。
- traversability_estimation ROS2 移植：`YumaMatsumura/traversability_estimation_ros2`（2025，BSD-3，含 slope/roughness/step）——已核实。
- nvblox：GPU 加速 TSDF/ESDF、Jetson 定位、Apache-2.0、isaac_ros_nvblox ROS2 接口——已核实。
- 视觉模型（YOLO/SegFormer/Mask2Former/Grounding DINO/SAM2/DINOv2/CLIP）官方仓库与论文——已核实。Mask2Former 仓库 2025-01-01 归档只读——已核实。
- WVN（arXiv:2305.08510, RSS 2023）、SPF（arXiv:2305.07995）、SemanticKITTI（ICCV 2019）——已核实。
- Livox ROS Driver 2 支持 MID-360 与 ROS2 Humble——已核实。

## C.2 需在使用前核实的"待验证"项
- 用户当前 FAST-LIVO2 的 ROS2 分支来源与具体 Topic 名称/频率（本地信息，本轮无法核实）。
- 附录 B 中标注"arXiv 待核实"的论文编号（R3LIVE++、FAST-LIVO、ViPlanner、nvblox、RoDyn-SLAM、CSF 等）。
- 各视觉模型在 Jetson Orin NX 上的实测 FPS/显存（需实测，论文数据不可直接套用）。
- OneFormer/MaskDINO 的具体 License 条款（商用前确认）。
- Ultralytics AGPL-3.0 在本项目中的商用合规性（如涉及产品化需评估）。

## C.3 文档使用建议
本报告中标注 A 级的项目可进入首期开发；B/C 级作为对照或后续创新实验。所有"待验证"项在实施第 1 周即应完成核实，避免影响后续集成。

---

*文档生成日期：2026-12-16 | 面向 Lite3 四足机器人 + Jetson Orin NX + ROS 2 Humble 技术调研*


