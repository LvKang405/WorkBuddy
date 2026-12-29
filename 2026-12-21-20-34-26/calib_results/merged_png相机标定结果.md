# merged_png 照片相机标定结果

## 数据源

- 路径：`F:\Data\Lite3\merged_png`
- 218 张 PNG，640×480 灰度图，7 组（`groupcalibrationdata1~7_left-xxxx.png`）
- 标定板：棋盘格 **16×11 方格**（用户给出），单格 **15 mm**

## 规格换算（关键）

OpenCV / ROS `camera_calibration` 要求填**内部角点数**，不是方格数：

| 你给的规格 | 算法参数 |
|---|---|
| 16×11 方格 | `--size 10x15`（横向 10 个内部角点 × 纵向 15 个） |
| 15 mm 方格 | `--square 0.015`（米） |

> 已实测验证：15×10 与 10×15 检出的角点集合一致，结果等价（棋盘格转置对称）；16×11 直接作为角点数则全部检测失败。

## 标定结果

使用 `calibrate_robust.py`（自动迭代剔除重投影误差 > 2.0 px 的误检/模糊视角）：

- 218/218 张全部检出角点
- 筛出 **115 张**高质量视角（7 组均有分布，确认为同一台相机）
- 最终取 80 张均匀采样做优化，**RMS 重投影误差 0.666 px**（优秀，< 0.5~1 px 为高质量）
- 直接标定（不剔除坏图）RMS 为 3.68 px，说明剔除步骤很必要

参数文件：`calib_results/intrinsics_merged_png.yaml`

| 参数 | 值 |
|---|---|
| camera_width / height | 640 / 480 |
| fx | 618.619593123669688 |
| fy | 617.250962291309975 |
| cx | 344.800979783922116 |
| cy | 253.277120558943892 |
| k1 | 0.160903677846451 |
| k2 | -0.368804730932740 |
| p1 | 0.004150423705141 |
| p2 | 0.007752197358657 |

畸变系数顺序与 FAST-Calib2 的 `cam_d0~cam_d3` 完全一致，无需转换。

## 如何应用到 FAST-Calib2

**1. 备份原配置**（官方示例数据用的内参别丢了）
```bash
cp ~/catkin_ws/src/FAST-Calib2/config/qr_params.yaml ~/catkin_ws/src/FAST-Calib2/config/qr_params.yaml.bak
```

**2. 把 `intrinsics_merged_png.yaml` 的 10 行参数覆盖到 `qr_params.yaml` 的 `# Camera intrinsics` 段**
即 `camera_width`、`camera_height`、`fx`、`fy`、`cx`、`cy`、`k1`、`k2`、`p1`、`p2`。

**3. 确保送给 FAST-Calib2 的图像分辨率就是 640×480**
代码里有硬性校验：`camera_width`/`camera_height` 必须与实际输入图像分辨率完全一致，否则直接报错退出。
缩放或裁剪图像后，内参必须同比换算或重新标定。

> 注意：这组内参对应的是你这台相机（从文件名看是 `_left` 左相机），**与官方 AVIA 示例数据的 2448×2048 内参完全不同**。用它跑官方示例会失败；要跑自己的数据，需配合同一相机的雷达 bag 和照片。

## 复现命令

```bash
# WSL 内，脚本已放在 /root/
python3 /root/calibrate_robust.py /mnt/f/Data/Lite3/merged_png \
  --size 10x15 --square 0.015 --thresh 2.0 \
  --out /root/intrinsics_final.yaml
```

通用离线标定脚本（不带外点剔除）：`/root/calibrate_from_photos.py <照片目录> --size 10x15 --square 0.015`
