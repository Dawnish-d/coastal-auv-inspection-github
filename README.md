# 近岸水下航行器自主巡检

在 RViz 上选点、拖出艏向，在控制面板设定深度、横滚和俯仰。八推进器航行器会绕过障碍，在终点调整姿态、悬停拍照，最后可按指令返航。

**[▶ 观看 50 秒巡检实录](https://dawnish-d.github.io/coastal-auv-inspection-github/inspection/)** · **[旋转艇体，查看八路推力](https://dawnish-d.github.io/coastal-auv-inspection-github/)** · [操作图解](docs/walkthrough.md) · [安装与运行](docs/running.md) · [独立复现记录](docs/replication.md)

| [Gazebo 艇体近景 · 点击看视频](https://dawnish-d.github.io/coastal-auv-inspection-github/inspection/) | [推进器布局 · 点击旋转](https://dawnish-d.github.io/coastal-auv-inspection-github/) |
| --- | --- |
| [![Gazebo 左前上方近景](docs/inspection/front.png)](https://dawnish-d.github.io/coastal-auv-inspection-github/inspection/) | [![八路推力方向示意](docs/images/thrusters.png)](https://dawnish-d.github.io/coastal-auv-inspection-github/) |

在 Gazebo 俯视图中能看见六个球形标记，另两个横推藏在艇壳内。右图按关节坐标标出了全部八路。四个垂推负责升降、横滚和俯仰，两组水平推进器负责进退、侧移和转向。[查看六张仿真截图和安装坐标](docs/vehicle.md)

## 从绕柱到冰下悬停

视频中可直接跳到 **00:11 绕柱、00:19 定姿拍照、00:30 冰下通行、00:46 拒绝上浮**。前 11 秒是补录的操作演示，后续画面来自 12 月 15 日的正式仿真。[沿航迹查看五组相机原图和衰减图](https://dawnish-d.github.io/coastal-auv-inspection-github/inspection/#route)

| 独立复现 · 2026-12-15 | 结果 |
| --- | --- |
| 任务事件 | 5 次完成并拍照，5 次拒绝，碰撞计数 0 |
| 五次成功状态中的最大误差 | 平面 3.25 cm，深度 3.92 mm，单轴姿态 1.79° |
| [复现依据](docs/replication.md) | 从公开提交 `1b066ec` 重新构建，核对任务事件、轨迹与照片 |

从原点前往 `(10, 0)` 时，正中间的立柱挡住了直线航路。航行器向左绕过它，抵达后调整到深度 4.5 m、横滚 8°、俯仰 −6°、艏向 90°。接着前往第二个目标，再从浮冰下方穿过，驶出冰区后上浮，最后返航。

[![11 月 15 日基线。左图金色为规划路线、青色为实际航迹，右图为实测深度](docs/images/v2_scene_routes_and_depth.png)](docs/场景与控制改进验收.md)

**为什么能从冰下通过，却不能在原地上浮？** 在 `(3, 7)`，大块浮冰的底部到达水下 2.8 m。航行器可以在 4.5 m 深处停留，但请求 1.5 m 时目标落入冰体，系统拒绝执行。移到无冰的 `(−1, 8)` 后，航行器成功上浮到 2.4 m。

| Gazebo 中的冰下空间 | 同一点两次深度请求的反馈 |
| --- | --- |
| ![水面、浮冰水下部分与艇体](docs/images/under-ice.png) | ![深度4.5米成功，1.5米被拒绝](docs/images/clearance.png) |

上面的双图取自 [11 月 15 日基线实验](docs/场景与控制改进验收.md)，界面截图来自 [12 月 8 日操作演示](docs/walkthrough.md)。12 月 15 日的实测航迹和拍照点见[交互航迹图](https://dawnish-d.github.io/coastal-auv-inspection-github/inspection/#route)。

## 试一试

**[在线查看艇体和推力](https://dawnish-d.github.io/coastal-auv-inspection-github/)**，手机和电脑浏览器均可直接打开。拖动艇体旋转，点击“偏航 +”查看差推，选择“仿真记录”拖动时间轴，查看巡检中各路推力的变化。

**运行完整仿真**，使用 Ubuntu 22.04 桌面、ROS 2 Humble 和 Gazebo Fortress。首次使用请先按[安装指南](docs/running.md)装好依赖。

```bash
git clone https://github.com/Dawnish-d/coastal-auv-inspection-github.git
cd coastal-auv-inspection-github
source /opt/ros/humble/setup.bash
colcon build --symlink-install
bash scripts/start.sh
```

等面板出现任务状态、RViz 出现相机画面，再按[图示步骤](docs/walkthrough.md)发目标。只想核对实验曲线，可用 `python3 scripts/plot_scene_results.py --archive` 从随仓数据重绘。

## 工作原理

| 环节 | 实现与入口 |
| --- | --- |
| 深度与路径 | [任务节点](src/coastal_auv/coastal_auv/mission.py)检查起终点的变深通道。[安全图](src/coastal_auv/coastal_auv/safety_map.py)按巡航深度投影已知障碍，[Nav2](src/coastal_auv/config/nav2.yaml) 用 Navfn A* 规划水平路径、DWB 跟踪。 |
| 六自由度控制 | [控制器](src/coastal_auv/coastal_auv/controller.py)根据里程计反馈求合力与力矩，再经[分配矩阵](src/coastal_auv/coastal_auv/common.py)分配到八路推力。 |
| 定位与建图 | Gazebo 提供绝对里程计。SLAM Toolbox 用二维测距生成 `/map` 供观察。导航用 `/safe_map` 和测距障碍层，依赖预先测绘的场景。 |
| 水下相机 | [成像节点](src/coastal_auv/coastal_auv/perception.py)按每个像素在水中的光程衰减 RGB 三个通道。RViz 与巡检照片使用同一处理结果。 |

场景中的浮冰固定，水动力采用阻尼近似，光学模型仅模拟均匀水体中的直接光衰减。项目验证的是已知水域的分段变深、平面绕障和终点姿态控制。详见[场景定义](src/coastal_auv/worlds/coastal.sdf)和[控制对照与局限](docs/场景与控制改进验收.md)。

## 来源与许可

[MIT License](LICENSE) · [Tethys 艇体与上游许可](THIRD_PARTY_NOTICES.md) · [Gazebo 水下动力学](https://gazebosim.org/api/gazebo/6/underwater_vehicles.html) · [分层浮力示例](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/examples/worlds/graded_buoyancy.sdf)
