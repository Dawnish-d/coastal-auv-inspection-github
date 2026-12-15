# 八个推进器怎样控制六个自由度

[返回首页](../README.md) · [巡检视频](https://dawnish-d.github.io/coastal-auv-inspection-github/inspection/) · [操作图解](walkthrough.md) · [运行说明](running.md)

## 在 Gazebo 中观察艇体

| 左前上方 | 正俯视 · 艇艏朝左 |
| --- | --- |
| ![左前上方近景](inspection/front.png) | ![艇艏向左，艇体两侧各三个标记](inspection/top.png) |
| 左舷平视 | 艉部斜视 |
| ![球形标记在侧面有重叠](inspection/side.png) | ![尾翼和尾桨网格](inspection/aft.png) |
| 起点与立柱 | 绕行中的航行器 |
| ![起点看第一根立柱](inspection/pier.png) | ![绕行时立柱与艇体同框](inspection/pass.png) |

这六张图保留了 Gazebo 原始画面。前五张来自 A 批初始悬停，最后一张来自 B 批仿真时间约 37.5 s。首柱直径 2.30 m，透视会影响画面中的尺寸比例。[打开高清图集](https://dawnish-d.github.io/coastal-auv-inspection-github/inspection/#hull)

## 球形标记与推力方向

对照上下两张俯视图时留意艇艏方向。上方原图艇艏朝左，下方示意图艇艏朝右。原图中外侧六个球形标记分属垂推和纵推，T6、T7 位于艇壳内。下图按关节坐标显示全部通道。

[![点击打开交互演示。俯视图中艇艏向右，正向垂推朝向读者](images/thrusters-top.png)](https://dawnish-d.github.io/coastal-auv-inspection-github/)

艇艏在右，图的上方为左舷。艇体坐标系原点在 `base_link`，正 x 向前、正 y 向左、正 z 向上。所有推进器中心的 z 都是 0。⊙ 表示正推力朝向读者。面板的深度向下为正，方向与世界坐标 z 相反。

| 通道 | 位置 | x / m | y / m | 正推力 |
| --- | --- | ---: | ---: | --- |
| T0 | 艏部左舷 | 0.65 | 0.30 | +z |
| T1 | 艏部右舷 | 0.65 | −0.30 | +z |
| T2 | 艉部左舷 | −0.65 | 0.30 | +z |
| T3 | 艉部右舷 | −0.65 | −0.30 | +z |
| T4 | 中部左舷 | 0 | 0.30 | +x |
| T5 | 中部右舷 | 0 | −0.30 | +x |
| T6 | 艏部中线 | 0.65 | 0 | +y |
| T7 | 艉部中线 | −0.65 | 0 | +y |

图由[交互视图](model/viewer.js)读取 [Tethys 网格](../src/coastal_auv/models/meshes/tethys.dae)和[世界文件](../src/coastal_auv/worlds/coastal.sdf)绘制，颜色用于区分推力方向。Gazebo 用半径 0.07 m 的球体标记电机位置，关节轴给出正推力方向。艇壳网格自带的尾桨只参与外观显示，控制器没有第九路输出。前向 RGB-D 相机位于 `(0.95, 0, 0.05) m`。

## 动作是怎样合成的

以水平悬停为起点，先忽略阻力和其他轴的修正。给 T4 和 T5 各 10 N，合力向前 20 N，两个偏航力矩相互抵消。如果左舷后推、右舷前推，两者就会一起让艇艏向左转。T6 和 T7 也能参与转向，前者向左、后者向右。

| 希望产生的运动 | 正推 | 反推 |
| --- | --- | --- |
| 前进 | T4、T5 | — |
| 左移 | T6、T7 | — |
| 上浮 | T0、T1、T2、T3 | — |
| 正横滚，左舷上抬 | T0、T2 | T1、T3 |
| 正俯仰，艏部下压 | T2、T3 | T0、T1 |
| 正偏航，艏部向左 | T5、T6 | T4、T7 |

每路推力对合力的贡献由轴向决定，对力矩的贡献还取决于力臂。把位置向量和单位推力方向分别记为 $r_i$ 和 $d_i$，[分配矩阵](../src/coastal_auv/config/allocation.json)的第 $i$ 列为

$$
B_i = \begin{bmatrix} d_i \\ r_i \times d_i \end{bmatrix}, \qquad
w = B f, \qquad f_0 = B^+ w .
$$

六行依次表示三个力和三个力矩。矩阵大小为 6 × 8，秩为 6。[运行代码](../src/coastal_auv/coastal_auv/common.py)从位置与方向构造矩阵并求伪逆，JSON 保存对应数值供核对。若任一路的绝对值超过 45 N，[控制器](../src/coastal_auv/coastal_auv/controller.py)按相同比例缩小全部八路，保持合力和力矩之间的比例。

## 在浏览器里查看

**[打开八推进器交互演示 ↗](https://dawnish-d.github.io/coastal-auv-inspection-github/)**。手机或电脑浏览器均可直接查看，无需登录或安装软件。

1. 选择“布局”，切换斜视、俯视，或拖动旋转。关闭“编号与推力”可单看艇壳。
2. 点击任意轴，查看 20 N 单轴力或 10 N·m 单轴力矩的最小范数分配。箭头用于辨认方向，准确数值见下方读数。
3. 选择“仿真记录”。对比约 10 s 的变深和约 89 s 的末端调整，观察四路垂推如何从同向推力过渡到差推。此时显示的是控制器发出的指令，艇体视角由读者控制。

[推力采样](data/thrust.csv)来自 2026-11-15 多障碍任务的 `dynamics.jsonl`。按原记录每四行取一行，另保留任务状态变化和返航成功时的记录，共 1,748 行。时间取最近一次里程计时间，水深取控制器位置的 −z，八路取 `controller.thrust`，单位 N。各话题异步到达，首个返航成功样本的里程计时间为 345.835 s，任务时间为 345.81 s。
