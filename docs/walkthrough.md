# 从 RViz 选点到水下拍照

[返回首页](../README.md) · [运行命令](running.md) · [推进器布局](vehicle.md)

**[观看 50 秒巡检视频](https://dawnish-d.github.io/coastal-auv-inspection-github/inspection/)** · [按航迹查看五次拍照](https://dawnish-d.github.io/coastal-auv-inspection-github/inspection/#route) · [12 月 15 日独立复现](replication.md)

视频的前 11 秒演示面板设置与 RViz 选点，11 秒后展示正式验收中的绕柱、拍照、冰下通行与拒绝上浮。下面保留 12 月 8 日的完整界面截图，方便对照按钮和状态。

## 在哪儿航行

![近岸场景俯视，左侧岸坡，水下分布多处障碍](images/v2_ready_overview.png)

| 立柱、暗礁、管道和悬挂网具 | 浮冰的水上和水下部分 |
| --- | --- |
| ![Gazebo 障碍物近景](images/obstacles.png) | ![浮冰下方的黄色航行器](images/under-ice.png) |

水面为 z = 0。立柱从海床向上延伸，管道贴近海床，浮冰从水面向下伸入航道。两块[固定浮冰](data/ice_geometry.json)约有 91% 和 89% 的几何体积在水下。水平测距只能看到当前扫描高度的截面，因此变深前还要查已知的三维障碍范围。

## 发送一次巡检任务

1. 在面板填入目标深度 **4.5 m**、横滚 **8°**、俯仰 **−6°**，点“应用深度与姿态”。查看“已应用深度”是否更新。如果已有任务，先点“取消并保持”。
2. 在 RViz 选 **2D Goal Pose**，在 `(10, 0)` 附近按下鼠标，沿地图 +y 方向拖出箭头后松开，指定艏向 **90°**。
3. 看金色规划线和青色实际航迹。到达后，等待面板显示 `SUCCEEDED` 及照片文件名。需要返航时点“自主返航”，默认回到原点、深度 4 m、水平姿态、艏向 0°。

![同次任务的面板设置、RViz 目标、绕行航迹和拍照确认](images/mission.png)

这里是 2026-12-08 B 运行的手动选点记录。实际点击位置为 `(9.9583, 0)`。任务在仿真时间 255.71 s 收到拍照成功反馈，平面误差 8.24 mm。右下截图拍于继续保持后，界面已显示接近零的误差。可在[事件记录](data/mission-b.json)中对照 `progress` 与 `capture_state`，两处对应不同时间。

## 看懂任务进度

| 面板状态 | 当前动作 |
| --- | --- |
| `DEPTH` | 在起点调整到巡航深度，横滚和俯仰回正，等待艇速降低。 |
| `NAVIGATING` | Nav2 按当前航深规划、跟踪水平路线。 |
| `SETTLING` | 在终点调整深度和姿态。平面误差 < 0.25 m、深度误差 < 0.12 m、每轴姿态误差 < 3°、线速度 < 0.08 m/s，连续保持 3 s 仿真时间。 |
| `PHOTOGRAPH` | 请求相机保存衰减图并等待回执。 |
| `SUCCEEDED` | 收到对应请求的保存成功回执。 |

“进入手动模式”会取消当前自主任务。按住方向键移动，松开制动。目标深度范围为 1.2–7 m，横滚和俯仰各为 ±12°，具体位置还要满足净空要求。

## 为什么冰下能通行却不能上浮

[任务节点](../src/coastal_auv/coastal_auv/mission.py)取 **4 m、当前深度、目标深度三者的最大值**作为巡航深度。在起点和终点分别沿垂直方向采样 12 个位置检查净空。巡航期间按这个深度计算安全图。

![同一水平位置在4.5米成功，在1.5米被拒绝](images/clearance.png)

先到 `(3, 7)` 的 4.5 m 深处，再向同一点发出 1.5 m 目标。第二次请求被拒绝后，面板上的“已应用深度”为 1.5 m，“当前实际深度”仍在 4.5 m 左右。若要上浮，可改到无冰处 `(−1, 8)`，设为 2.4 m。

## 在 RViz 查看 SLAM

在 Displays 中取消“安全航深图”，勾选“SLAM 观测图”。红点是当前 `/scan` 测距，`/map` 是 SLAM Toolbox 累积的二维观测。显示开关不改变 Nav2 的地图来源。导航始终用 `/safe_map` 与测距障碍层，定位取 Gazebo 里程计，`map → odom` 固定。

![同次运行的 SLAM 观测图从局部到覆盖主要航道](images/mapping.png)

同次 B 运行的已观测栅格从 [387 格](data/slam-early.json) 增至 [16,362 格](data/slam-late.json)。计数反映观测范围，不能衡量定位精度。11 月验收的 [16,837 格](data/slam_updates.json)来自独立运行。

## 相机看到什么

![同一靶板在远近两处、零衰减和两种水质下的六幅照片](images/v2_scene_optical_comparison.png)

上排约 2.8 m，下排约 1.3 m。从左到右分别为零衰减、一般水质、浑水。在线性 RGB 中，各通道按 $I_c=I_{0,c}e^{-k_c d}$ 衰减，$d$ 为像素射线在水下的长度。两组水质系数分别为 `(0.22, 0.10, 0.065)` 与默认的 `(0.45, 0.20, 0.12)` m⁻¹。它们是仿真预设。对照数据见[光程和透射率](data/v2_scene_optical_validation.json)。

## 指令如何传到 Gazebo

![rqt_graph 中目标设置和速度指令汇入控制器，经桥接器发向 Gazebo](images/ros-graph.png)

图中只展开了第一路推力。面板发布 `/auv/goal_settings`，RViz 发布 `/goal_pose`。[任务节点](../src/coastal_auv/coastal_auv/mission.py)通过 `NavigateToPose` 请求水平导航，并通过 `/auv/control_target` 设置深度和姿态。控制器结合 `/cmd_vel` 与 `/odom`，经 [ROS–Gazebo 桥](../src/coastal_auv/config/bridge.yaml)发出八路推力。图中的记录节点用于采集截图和状态，正常启动无需额外运行。
