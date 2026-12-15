# 运行与复现

[返回首页](../README.md) · [图解操作](walkthrough.md) · [独立复现](replication.md) · [基线实验](场景与控制改进验收.md)

## 在线查看与离线使用

**[直接打开八推进器交互演示 ↗](https://dawnish-d.github.io/coastal-auv-inspection-github/)**。在浏览器中即可旋转艇体、切换六种动作和查看巡检记录，无需下载仓库。

<details>
<summary>可选：导出离线网页或重绘实验曲线</summary>

下载仓库 ZIP 并解压，或用 Git 克隆。在仓库根目录运行以下命令，Windows 可将 `python3` 换为 `py -3`。

```bash
python3 scripts/export_viewer.py
```

双击 `results/coastal-auv.html` 即可查看艇体和推力采样。这一步仅用 Python 标准库。若已有 NumPy、Matplotlib，可用归档数据重画航迹、深度和六组光学对照图。

```bash
python3 scripts/plot_scene_results.py --archive
```

结果写入 `results/archive_plots/`。输入为[验收路径](data/v2_scene_acceptance.json)、[仿真轨迹](data/trajectory.csv)、[光学对照数据](data/v2_scene_optical_validation.json)和[六张照片](data/optical/)。重绘使用仓库里的障碍配置，请在修改场景前运行。

</details>

## 安装仿真依赖

实验环境为 Ubuntu 22.04 桌面、[ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)、Gazebo Fortress。以下命令假定 ROS 2 软件源和 Humble 已安装。使用 Bash，在工作空间根目录执行，已有本地副本时省略克隆步骤。

```bash
git clone https://github.com/Dawnish-d/coastal-auv-inspection-github.git
cd coastal-auv-inspection-github
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep ros-humble-ros-gz
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
rosdep install --from-paths src --ignore-src -y --rosdistro humble
colcon build --symlink-install
```

[依赖声明](../src/coastal_auv/package.xml)包含导航、建图、桥接和图形组件。[联合启动文件](../src/coastal_auv/launch/inspection.launch.py)由脚本以 `full:=true` 启动。2026-12-15 在已安装依赖的 Ubuntu 22.04.5 虚拟机中从公开提交 `1b066ec` 全新构建并完成[独立验收](replication.md)。

## 启动与停止

终端 A 在仓库根目录运行以下命令，等待 Gazebo、RViz、面板全部就绪。

```bash
bash scripts/start.sh
```

终端 B 也在仓库根目录，依次执行以下命令检查仿真时钟、状态与相机。后面的验收命令沿用此终端。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=51
ros2 topic echo /clock --once
ros2 topic echo /auv/mission_status --once
ros2 topic echo /auv/camera_metrics --once
```

操作结束在终端 A 按 Ctrl+C。若仍有进程，在终端 B 运行 `python3 scripts/stop.py`。停止脚本会查找同名工程的启动进程树，避免同时运行多个副本。

## 自动验收

使用默认多障碍场景，等相机有反馈后，在终端 B 运行下面的命令。脚本会取消正在执行的任务，测试完一组再进入下一组。执行期间不要在面板或 RViz 发送新目标。

```bash
python3 scripts/acceptance.py --extended
python3 scripts/check_run.py results/acceptance.json
python3 scripts/optical_validation.py
```

第一条命令测试岸坡、越限姿态、网具、暗礁、两组巡检、冰下通行、上浮拒绝、浅水目标和返航。第二条核对全部十项结果，并检查碰撞计数及成功误差。第三条驶向靶板，采集两处距离、三种水质的照片。时间以仿真时钟为准，软件渲染可能比实时慢。

建议在光学测试和手动操作之前封存验收结果。单独一轮扩展验收可加 `--events results/本次目录/mission_events.jsonl` 核对完成与拒绝的次数和顺序。若混入其他目标，请单独重跑。连续拒绝时，单看报告中的 `passed` 可能重复计算上一次反馈，详见[异常复盘](replication.md)。

| 想查看的内容 | 默认位置 |
| --- | --- |
| 每轮任务与照片 | `results/日期_时间/` 下的 `mission_events.jsonl`、`trajectory.csv`、PNG 原图和处理图、光程 NPY、参数 JSON |
| 验收脚本汇总 | `results/acceptance.json` 和 `results/optical_validation.json`，再次运行相应脚本会覆盖 |
| 建图结果 | 运行 `python3 scripts/save_maps.py` 后查看 `results/maps/` |

若要用自己运行的数据重绘，在全新一轮启动时将终端 A 的命令换成 `COASTAL_RESULTS="$PWD/results/v2_scene" bash scripts/start.sh`。使用空的 `v2_scene` 目录，以免轨迹追加到旧记录。完成上面三条命令并停止仿真后，在终端 B 运行

```bash
cp results/acceptance.json results/optical_validation.json results/v2_scene/
python3 scripts/plot_scene_results.py
```

## 排查常见问题

| 现象 | 检查方法 |
| --- | --- |
| RViz 没有图像或任务无反馈 | 确认终端 B 使用域 51，`/clock` 持续变化，再看 `/auv/camera_metrics` 和 `/scan`。相机或测距超过 5 秒没有更新会触发任务保护。 |
| 深度输入后艇没动 | 应用设置只影响下一次目标。先取消当前任务，再应用并用 RViz 发目标。巡航时可能保持较深的深度，终点才上浮。 |
| 到点后还没拍照 | 查看 `/auv/mission_status` 中的误差与状态。稳定计时按仿真时间，超出任一阈值将重新计时。 |
| 想查看 SLAM | 关闭 RViz 的“安全航深图”，勾选“SLAM 观测图”。 |
| Gazebo 命令行找不到模型 | 从本次运行目录加载 `runtime.env`。启动脚本为 Gazebo 分配独立分区，并设置 `IGN_IP=127.0.0.1`。 |

## 修改与对照

- 调整[障碍配置](../src/coastal_auv/config/obstacles.json)后，在仓库根目录运行 `python3 scripts/build_scene.py`，重新构建并启动。生成器会更新世界与相关网格。请在改动前保留版本记录。
- 复现早期球形障碍布局时，先停止默认场景，再执行以下命令。它只切换世界与几何配置，仍使用当前控制器。历史两版控制器的[对照数据](data/v2_comparison.json)可供核对，完整的两份 `dynamics.jsonl` 另行归档。

```bash
COASTAL_SCENE=baseline COASTAL_PARTITION=coastal_auv_comparison bash scripts/start.sh world:=coastal_baseline.sdf
```

- 末端旋转与平面到点判定的容差均为 0.25 m。调整 [Nav2 参数](../src/coastal_auv/config/nav2.yaml)时一并核对 [SimpleGoalChecker](https://github.com/ros-navigation/navigation2/blob/humble/nav2_controller/plugins/simple_goal_checker.cpp) 和 [RotateToGoal](https://github.com/ros-navigation/navigation2/blob/humble/nav2_dwb_controller/dwb_critics/src/rotate_to_goal.cpp)。
