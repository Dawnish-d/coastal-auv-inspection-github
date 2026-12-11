# 近岸水下航行器自主巡检

基于 ROS 2 Humble、Ignition Gazebo Fortress 和 Nav2 的近岸水下航行器仿真实验，包含六自由度八推进器控制、多障碍绕行、深度姿态任务、冰下净空检查、巡检拍照及水下成像衰减。

![多障碍场景](docs/images/v2_ready_overview.png)

适用环境：Ubuntu 22.04、ROS 2 Humble、Ignition Gazebo Fortress，具有桌面图形环境。当前为2026-11-15多障碍与平滑控制版；2026-12-08补采报告素材；2026-12-11整理源码交付。完整实验日志与报告素材单独归档，不随源码仓库提交。

## 目录

```text
src/coastal_auv/      ROS 2 Python包：控制/任务/感知/面板/安全图
  config/            桥接、Nav2、SLAM、障碍及界面配置
  launch/            联合启动
  models/            艇体、地形、暗礁、冰体网格及材质
  worlds/            多障碍场景及原始对照场景
scripts/             启停、验收、场景生成与数据分析
docs/                历史验收记录、效果图与小型数据摘要
LICENSES/            上游资产许可证
```

## 安装依赖

先安装 Ubuntu 22.04 对应的 ROS 2 Humble 与 Gazebo Fortress / ROS–Gazebo 集成环境，再在**仓库根目录**执行：

```bash
source /opt/ros/humble/setup.bash
sudo apt install python3-colcon-common-extensions python3-rosdep
# 首次使用 rosdep 时执行；已经初始化过可跳过：
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
```

功能包依赖以 `src/coastal_auv/package.xml` 为准，包含 `ros_gz_sim`、`ros_gz_bridge`、`ros_gz_image`、Nav2、SLAM Toolbox、RViz、NumPy、OpenCV、Tk、Matplotlib 和 YAML。


## 构建和运行

```bash
cd /path/to/coastal-auv-inspection  # 改为你克隆后的仓库目录
source /opt/ros/humble/setup.bash
colcon build --symlink-install
bash scripts/start.sh
```

启动后会打开 Gazebo、RViz 和中文控制面板。首次加载软件渲染器需要等待传感器初始化。面板收到任务状态、RViz 出现处理后相机画面后即可操作。

```bash
python3 scripts/stop.py
```

停止脚本按本工程的 launch 进程树清理。ROS 域为 51，Gazebo 为每次启动生成带 `coastal_auv_v2` 前缀的独立分区，回环通信使用 `IGN_IP=127.0.0.1`。`start.sh` 为软件渲染设置两个工作线程。

## 体验流程

1. 在控制面板设置目标深度、横滚、俯仰，按应用设置。
2. 在 RViz 选择 `2D Goal Pose`，在可航区域点击位置，拖动箭头指定艏向。
3. 观察任务经过 `DEPTH`、`NAVIGATING`、`SETTLING`、`PHOTOGRAPH`、`SUCCEEDED`。黄色显示规划路径，青色显示实际航迹，艇位和终点箭头显示姿态。
4. 按返航，艇体回到 `(0, 0)`、深度 4 m、水平姿态和艏向 0，并执行稳定与拍照。
5. 按取消/保持会取消 Nav2，并保持当前位置、深度及姿态。进入手动后，按住方向按钮运动，松开制动。自主任务接管后使用自主速度输入。

深度从水面向下为正，单位米。横滚、俯仰输入单位度，艏向取 RViz 箭头绕地图 z 轴的角度。可选深度 1.2–7 m，横滚和俯仰各 ±12°。目标仍须通过海底、岸坡、障碍和转向空间检查。限值集中在 `common.py` 与面板，任务容差为 ROS 参数。

推荐演示目标 `(10, 0)`、深度 4.5 m、横滚 8°、俯仰 −6°、艏向 90°，以及 `(10, 9)`、深度 5 m、横滚 −7°、俯仰 5°、艏向 −90°。第一条起终点连线穿过立柱，需要绕行。岸上点 `(-10, 0)` 应收到拒绝反馈。

控制面板可设置水体 R/G/B 衰减系数，单位 m⁻¹，演示默认值为 `0.45 / 0.20 / 0.12`，一般水质预设为 `0.22 / 0.10 / 0.065`。数值越大，对应通道衰减越强。RViz 相机和巡检存图都读取 `/auv/camera/attenuated`。

## 输出

每次运行默认在 `results/日期_时间/` 写入事件日志、带仿真时间的位姿轨迹、巡检 PNG、原图、逐像素水中距离 NPY、相机与水体参数 JSON。可在启动前设置 `COASTAL_RESULTS` 改变输出目录。

验收脚本通过面板和 RViz 对应的公开话题输入目标。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=51
python3 scripts/acceptance.py
python3 scripts/optical_validation.py
```

`acceptance.py` 会取消当前任务，依次测试无效目标、两组有效目标和返航。`optical_validation.py` 会向固定彩色靶板移动，并记录两种距离、三组水体系数的照片。运行验收时请等待脚本结束，再手动发送目标。

## 系统组成

- `worlds/coastal.sdf` 包括有碰撞的海岸地形、沙脊凹坑、码头立柱、暗礁、坡坎、废弃管道、悬浮箱、悬挂网具、固定浮冰、边界、彩色靶板和半透明水面。水面位于 z=0。
- 八个实体推进器组成满秩六轴推力分配矩阵。深度与姿态闭环将目标力/力矩分配到推进器，每个推进器限制为 ±45 N。Gazebo Thruster 插件施加力，水动力插件提供阻尼，分层浮力按水/空气密度计算。
- `controller.py` 控制位置、速度、深度及三轴姿态。`mission.py` 串联安全变深、Nav2、末端稳定和照片保存，并处理取消、失败与传感器超时。
- `safety_map.py` 将已测绘的海底和障碍按实际水平巡航深度保守投影到 `/safe_map`。Nav2 使用该地图、测距障碍层及膨胀层，Navfn A* 负责规划，DWB 以支持低速倒退和侧移的配置负责水平跟踪。
- `slam_toolbox` 根据测距和里程计生成 `/map` 观测地图。仿真绝对里程计提供定位基准，`map → odom` 为固定变换，`odom → base_link` 来自 Gazebo。此配置用于已测绘试验场的控制和感知验证。部署至真实水域需要补充实际定位、测绘与误差评估。
- `perception.py` 用配准深度及相机视场角推导像素光线，截取水下段距离，在近似线性 RGB 上应用 `exp(-k*d)`，再编码回 sRGB。均匀水体直接光模型覆盖通道吸收，散射、悬浮颗粒及空间变化水质需要后续扩展。
- 复合任务完成需要平面误差 <0.25 m、深度误差 <0.12 m、各姿态误差 <3°、线速度 <0.08 m/s，连续保持 3 s 仿真时间。参数 `xy_tolerance`、`depth_tolerance`、`attitude_tolerance_deg`、`stable_seconds` 可调整。

## 参考与资产

Tethys 网格来自原 `ros2_ws9/src/submarine`，保留上游 MIT 许可证（`LICENSES/submarine-MIT.txt`），资产来源说明见 `THIRD_PARTY_NOTICES.md`。世界、八推进器布局、传感器、控制及巡检任务在本工程实现。物理环境与控制接口参考已有 ws9，导航和相机桥接参考 ws8、ws7。

分层浮力与水动力参数按 Fortress 官方示例配置。[水下动力学](https://gazebosim.org/api/gazebo/6/underwater_vehicles.html) [分层浮力示例](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/examples/worlds/graded_buoyancy.sdf)

Nav2 的平面到点检查与 DWB 原地旋转窗口须保持兼容。此工程将两处平面容差统一为 0.25 m，末端控制继续收敛后执行综合稳定判定。[SimpleGoalChecker](https://github.com/ros-navigation/navigation2/blob/humble/nav2_controller/plugins/simple_goal_checker.cpp) [RotateToGoal](https://github.com/ros-navigation/navigation2/blob/humble/nav2_dwb_controller/dwb_critics/src/rotate_to_goal.cpp)

## 多障碍场景和操作更新

默认场景包括三根海底立柱、两处不规则暗礁、坡坎、海底管道、悬浮箱、悬挂缆绳或网具，以及大小两块不规则浮冰。浮冰为固定静态模型，按约九成几何体积浸水摆放，水下轮廓更宽、更深。固定摆位用于复现实验。网具采用保守碰撞包络，冰与暗礁使用网格碰撞。管道位于 `(12,-10)` 一带海床上。

`config/obstacles.json` 是新增障碍的几何来源。修改后运行 `python3 scripts/build_scene.py`，再运行 `colcon build --symlink-install` 并重启。生成器更新视觉、碰撞和网格资源，端点净空及安全地图读取同一配置。

RViz 的「安全航深图」显示 `/safe_map`，「SLAM 观测图」显示 `/map`。默认开启安全图，查看 SLAM 时关闭安全图并勾选观测图。两者可分别切换。红色点为当前测距。水平测距对冰体的观测取决于所在高度，安全投影使用已测绘的冰体轮廓补足高度净空。

面板显示当前实际深度、下一任务已应用目标深度和当前任务终点深度。应用设置后，在 RViz 重新选择目标。已有任务先取消。最终深度可以小于中途安全巡航深度，任务在终点单独变深。冰下目标 `(3,7)`、深度4.5 m 可用于冰下通行，随后在同点请求深度1.5 m 应被拒绝。无冰的浅水演示目标为 `(-1,8)`、深度2.4 m。

巡航参考速度限制变化率，转弯减速，积分艏向相对实际艏向的超前量限制为0.16 rad。横滚和俯仰参考以约2°/s过渡，深度参考以0.18 m/s过渡。返航前等待深度、水平姿态和速度满足巡航条件，再交给Nav2。姿态积分保留静态修正，饱和时停止积累。

原场景的可重复对照入口如下。另起一轮前先停止当前仿真。

```bash
COASTAL_SCENE=baseline COASTAL_PARTITION=coastal_auv_comparison bash scripts/start.sh world:=coastal_baseline.sdf
```

新版扩展验收运行 `python3 scripts/acceptance.py --extended`，包含两组立柱绕行、冰下通行、冰底上浮目标拒绝、悬挂网具与暗礁目标拒绝、自定义浅水深度和返航。详见 `docs/场景与控制改进验收.md`。

Gazebo 命令行工具需要对应分区时，先 `source results/对应运行目录/runtime.env`。可通过 `COASTAL_PARTITION` 指定固定分区。

## 实验记录与复现边界

- [多障碍与平滑控制验收](docs/场景与控制改进验收.md)：当前场景与历史对照结果。
- [早期实施与验收](docs/实施与验收记录.md)：早期独立运行记录，不能与当前场景数据混为同一批次。
- `docs/data/` 保存小型历史JSON摘要，`docs/images/` 保存记录引用的真实仿真图片和数据曲线。
- `compare_dynamics.py`、绘图脚本需要各自对应的完整 `results/` 数据；源码包没有附带大日志，需先生成或从独立实验归档恢复，不会自动下载。
- 仿真定位使用 Gazebo 绝对里程计；`/map` 是SLAM观测图，`/safe_map` 是已测绘几何投影。浮冰固定摆位，光学模型采用均匀水体直接光衰减近似。

## 上传 GitHub

参阅 [上传与打包说明](docs/GITHUB上传说明.md)。本目录是源码仓库内容，不包含 GitHub 账号、访问令牌或预设远端地址。
