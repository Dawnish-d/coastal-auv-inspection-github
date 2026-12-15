# 从 GitHub 重新构建并完成水下巡检

[返回首页](../README.md) · [观看 50 秒视频](https://dawnish-d.github.io/coastal-auv-inspection-github/inspection/) · [五个拍照点](https://dawnish-d.github.io/coastal-auv-inspection-github/inspection/#route) · [复现命令](running.md)

2026-12-15，在已装依赖的 Ubuntu 22.04.5 虚拟机上独立克隆 [`1b066ec`](https://github.com/Dawnish-d/coastal-auv-inspection-github/tree/1b066ecd956c34060bc0f247a93e62c4042b1580)，使用 ROS 2 Humble、Gazebo Fortress 6.18.0 和默认 `coastal.sdf`。全新构建成功。正式 D 批记录了 **5 次完成并拍照、5 次拒绝，碰撞计数为 0**。此前三批的异常单独列在下方。

[版本和世界文件校验值](data/run-20261215/version.txt) · [构建记录](data/run-20261215/build.txt) · [A 批话题检查](data/run-20261215/topics.txt) · [D 批相机反馈](data/run-20261215/D_camera.txt)

## 从原点出发，再回到原点

| 航段 | 目标 (x, y) / m | 深度 / m | 成功事件 / s | 平面误差 / mm | 深度误差 / mm | 最大单轴误差 / ° |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 绕柱巡检 | (10, 0) | 4.5 | 98.485 | 6.97 | 0.118 | 1.794 |
| 第二巡检点 | (10, 9) | 5.0 | 176.080 | 7.55 | 0.117 | 1.592 |
| 冰下通行 | (3, 7) | 4.5 | 232.775 | 4.67 | 3.918 | 0.870 |
| 浅水上浮 | (−1, 8) | 2.4 | 286.285 | 2.23 | 3.260 | 0.602 |
| 返航 | (0, 0) | 4.0 | 354.080 | 32.46 | 0.001 | 0.171 |

时间来自[任务事件](data/run-20261215/mission_events.jsonl)，误差取自[验收报告](data/run-20261215/acceptance.json)的成功状态采样。两种消息异步到达，时刻略有差异。[轨迹文件](data/run-20261215/trajectory.csv)有 708 个采样点，末行在 354.0 s，仍处于拍照阶段。随后 354.080 s 收到照片保存回执，返航任务才完成。

**冰下为什么拒绝上浮？** 232.775 s 在浮冰下方 4.5 m 处拍照成功。[独立订阅记录](data/run-20261215/ice_inputs.jsonl)随后收到设置 `[1.5, 0, 0]` 和目标 `[3, 7, 0, 1]`。冰底在水下约 2.8 m，目标落入冰体，233.220 s 产生拒绝事件。反馈中的 4.5 m 表示上一个有效目标。驶出冰区之后，艇体在第四个点上浮到 2.4 m。

## 五次拍照的原图与衰减图

| 航段 | 相机原图 | 水下衰减 | 数据 |
| --- | --- | --- | --- |
| 绕柱巡检 | ![原图](data/run-20261215/inspection_1797321501038767605_raw.png) | ![衰减图](data/run-20261215/inspection_1797321501038767605.png) | [参数](data/run-20261215/inspection_1797321501038767605.json) · [水下光程](data/run-20261215/inspection_1797321501038767605_water_distance.npy) |
| 第二巡检点 | ![原图](data/run-20261215/inspection_1797321692282427990_raw.png) | ![衰减图](data/run-20261215/inspection_1797321692282427990.png) | [参数](data/run-20261215/inspection_1797321692282427990.json) · [水下光程](data/run-20261215/inspection_1797321692282427990_water_distance.npy) |
| 冰下通行 | ![原图](data/run-20261215/inspection_1797321851926590255_raw.png) | ![衰减图](data/run-20261215/inspection_1797321851926590255.png) | [参数](data/run-20261215/inspection_1797321851926590255.json) · [水下光程](data/run-20261215/inspection_1797321851926590255_water_distance.npy) |
| 浅水上浮 | ![原图](data/run-20261215/inspection_1797322027280641074_raw.png) | ![衰减图](data/run-20261215/inspection_1797322027280641074.png) | [参数](data/run-20261215/inspection_1797322027280641074.json) · [水下光程](data/run-20261215/inspection_1797322027280641074_water_distance.npy) |
| 返航 | ![原图](data/run-20261215/inspection_1797322187813534156_raw.png) | ![衰减图](data/run-20261215/inspection_1797322187813534156.png) | [参数](data/run-20261215/inspection_1797322187813534156.json) · [水下光程](data/run-20261215/inspection_1797322187813534156_water_distance.npy) |

每张照片为 240 × 180 像素。由原图转换到线性 RGB，使用配对 NPY 中的逐像素水下光程和 JSON 中的 RGB 系数重算，再转回 8 位 sRGB。五组结果逐像素一致。这里验证的是实现和归档的一致性，真实水体还会产生散射。

## 四批运行的区别

| 批次 | 结果和证据 |
| --- | --- |
| A | [显示服务中断](data/run-20261215/diagnostics/A-display.txt)。保留初始悬停时的五张艇体和场景原图。 |
| B | 同时软件渲染和录屏。第一航段在 83.7 s 因[测距或相机反馈超时](data/run-20261215/diagnostics/B-events.jsonl)失败，现有记录无法区分是哪一路。仅使用超时前的绕柱截图。 |
| C | [报告](data/run-20261215/diagnostics/C-report.json)列出四次拒绝，[事件](data/run-20261215/diagnostics/C-events.jsonl)只有三次。6.405 s 接到非预期目标 `(3.5, −9, 4.5)`，人工终止。 |
| D | 等待界面、相机及导航就绪，限制数值库线程，缩小窗口并分段录屏。模型、控制参数和阈值沿用原提交。正式结果在界面复演之前封存。 |

D 批最初四次拒绝事件分别发生在 14.120、14.425、14.735、14.970 s。按脚本顺序对应岸线、姿态超限、悬挂网具、深礁。部分报告时间早于相应事件，旧版本没有逐请求编号，能确认拒绝总数及顺序，无法逐条独立证明输入与回执的对应关系。

## 不启动 ROS，核对随仓数据

在仓库根目录运行。`--events` 额外核对终态数、顺序、成功目标和保存的照片引用，适用于独立运行的事件日志。它能发现 C 批这类计数不一致，不能代替运行时的请求编号。

```bash
python3 scripts/check_run.py docs/data/run-20261215/acceptance.json --events docs/data/run-20261215/mission_events.jsonl
```

[50 秒成片](inspection/inspection.mp4)为无声字幕视频，开头 11 秒手动选点为验收后复演，目标约为 `(10, 0.02083)`，随后取消。正式验收由脚本发出 `(10, 0)`。视频中标出的倍速按录屏时间计算。若要在本地生成交互演示和巡检页，运行 `python3 scripts/build_pages.py`，输出位于 `results/pages/`。
