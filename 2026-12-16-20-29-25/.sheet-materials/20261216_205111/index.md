# 素材清单

## 数据文件
- `projects.json` — 47 个唯一 GitHub 仓库的清单，来自报告 `视觉AI辅助激光雷达语义建图与四足机器人导航_技术调研报告.md` 正文"开源项目深度分析"章节与"附录A 开源项目汇总表"。字段：name(项目名)、category(类别)、url(GitHub链接)、grade(推荐级别)、license(许可证)、ros2(ROS2支持)、jetson(Jetson适配星级)、venue(论文/出处)、official(官方或第三方)、note(说明)。URL 均为原文提取的真实链接，纯文本写法。

## 来源与口径
- 报告中GitHub链接经 grep 提取并去重，共 47 个唯一仓库（`patchwork-plusplus.git` 为 clone 命令中的重复，已按同一仓库处理）。
- 项目的类别/级别/License/ROS2/Jetson 信息来自报告附录A与正文的深度分析段落，均为原文写法，未做数值换算。
- 无样式沿用要求，采用商务蓝默认风格。
