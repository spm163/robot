# wall_climbing_robot_sim

本项目用于毕业设计第一阶段仿真验证，目标是在 **ROS2 Humble + Gazebo Classic + RViz2** 环境下，完成一个“爬壁机器人在二维平板船体外板表面进行自主定位与 S 形轨迹跟踪”的简化仿真系统。

当前阶段重点不是复杂三维曲面，也不是视觉 SLAM，而是先把下面这条链路完整跑通：

- Gazebo 中加载平板、圆柱障碍物、三轮机器人、IMU、摄像头
- 程序提前生成一条避障、不交叉的 S 形折线覆盖路径
- 机器人按固定路径点顺序执行“先转向、再直行”的稳定跟踪
- RViz 中显示绿色规划路径、红色实际轨迹和半透明障碍物安全区
- 发布 `/imu/data`、`/wheel/odom`、`/odom`、`/odometry/filtered`、`/camera/image_raw`、`/planned_path`、`/actual_path`、`/cmd_vel`
- 自动保存 CSV 数据，并生成轨迹对比图和误差曲线图

## 1. 项目目录

工作空间和包目录如下：

```text
wall_climbing_robot_ws/
└── src/
    └── wall_climbing_robot_sim/
        ├── CMakeLists.txt
        ├── package.xml
        ├── README.md
        ├── launch/
        │   ├── sim.launch.py
        │   └── generate_results.launch.py
        ├── urdf/
        │   └── wall_robot.urdf.xacro
        ├── worlds/
        │   └── flat_ship_plate.world
        ├── config/
        │   ├── ekf.yaml
        │   └── rviz_config.rviz
        ├── src/
        │   ├── s_path_generator.cpp
        │   ├── waypoint_follower.cpp
        │   ├── wheel_odom_node.cpp
        │   ├── path_recorder.cpp
        │   └── result_plotter.cpp
        ├── scripts/
        │   └── plot_results.py
        ├── data/
        │   ├── planned_path.csv
        │   ├── actual_path.csv
        │   └── error.csv
        └── results/
            ├── planned_path_table.csv
            ├── path_compare.png
            └── position_error.png
```

## 2. 功能概述

本项目各部分功能如下：

- `flat_ship_plate.world`
  Gazebo 仿真世界，包含与规划坐标统一的平板和圆柱障碍物。
- `wall_robot.urdf.xacro`
  三轮简化磁吸机器人模型，带可见轮子、磁吸模块、IMU、摄像头。
- `s_path_generator`
  生成统一参数下的 S 形折线路径，并发布障碍物安全区与平板边界 Marker。
- `waypoint_follower`
  订阅 `/planned_path`，按顺序执行“转向目标点 -> 直行到目标点”的状态机控制。
- `wheel_odom_node`
  根据 `/cmd_vel` 模拟轮式编码器，发布 `/wheel/odom`、`/odom` 和 `/joint_states`。
- `robot_localization EKF`
  融合 `/wheel/odom` 与 `/imu/data`，输出 `/odometry/filtered`。
- `path_recorder`
  记录实际轨迹，发布 `/actual_path`，并保存误差数据。
- `plot_results.py`
  读取 CSV，生成路径对比图与位置误差曲线。

## 2.1 统一仿真参数

本项目当前版本统一使用下面这一组参数，`world`、`launch`、路径规划、路径跟踪和 README 保持一致：

```text
plate_x_min = -4.0
plate_x_max = 4.0
plate_y_min = -2.5
plate_y_max = 2.5

obstacle_x = 1.5
obstacle_y = 0.0
obstacle_radius = 0.45
robot_radius = 0.25
safety_margin = 0.15
total_margin = robot_radius + safety_margin = 0.40
obstacle_safe_radius = obstacle_radius + total_margin = 0.85

track_spacing = 0.6

coverage_x_min = -4.0
coverage_x_max = 0.0
coverage_y_min = -2.4
coverage_y_max = 2.4

path_x_min = coverage_x_min + total_margin = -3.6
path_x_max = coverage_x_max - total_margin = -0.4
path_y_min = coverage_y_min + total_margin = -2.0
path_y_max = coverage_y_max - total_margin = 2.0

start_x = -3.6
start_y = -2.0
start_yaw = 0.0
spawn_z = 0.15
```

说明：

- Gazebo 灰色平板边界是 `x ∈ [-4.0, 4.0]`、`y ∈ [-2.5, 2.5]`
- 当前路径规划首先定义原始覆盖区域 `x ∈ [-4.0, 0.0]`、`y ∈ [-2.4, 2.4]`
- 然后引入机器人 footprint 约束：
  `robot_radius = 0.25 m`
  `safety_margin = 0.15 m`
  `total_margin = 0.40 m`
- 因此最终绿色路径点范围缩小为：
  `x ∈ [-3.6, -0.4]`
  `y ∈ [-2.0, 2.0]`
- Gazebo 黑色圆柱真实半径是 `0.45 m`
- RViz 中红色透明安全圆半径是 `0.85 m`
- 当前第一阶段只在障碍物左侧做稳定 S 形覆盖：
  `x ∈ [-3.6, -0.4]`
  `y ∈ [-2.0, 2.0]`
- 机器人启动点固定为路径第一个点 `(-3.6, -2.0)`
- 为了优先保证车体完全留在板内，当前版本会主动裁掉最后一整条贴近上边界的扫描线
- 因此 RViz 里的红圈比 Gazebo 黑色圆柱大是正常现象

## 3. 创建工作空间

先创建 ROS2 工作空间：

```bash
mkdir -p ~/wall_climbing_robot_ws/src
cd ~/wall_climbing_robot_ws/src
```

## 4. 放入项目包

将 `wall_climbing_robot_sim` 文件夹放入 `~/wall_climbing_robot_ws/src/` 目录下。

最终应满足：

```bash
~/wall_climbing_robot_ws/src/wall_climbing_robot_sim
```

## 5. 安装依赖

### 5.1 安装系统依赖

在 Ubuntu 22.04 + ROS2 Humble 环境中执行：

```bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-rviz2 \
  ros-humble-robot-localization \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs \
  ros-humble-nav-msgs \
  ros-humble-geometry-msgs \
  ros-humble-sensor-msgs \
  ros-humble-visualization-msgs \
  python3-pip
```

### 5.2 安装 Python 绘图依赖

```bash
pip3 install matplotlib pandas numpy
```

## 6. 编译

进入工作空间根目录编译：

```bash
cd ~/wall_climbing_robot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

建议使用 `--symlink-install`，这样仿真运行后生成的 CSV 和图像结果会直接回写到源码包中的 `data/` 和 `results/` 目录，更方便查看。

## 7. 运行仿真

运行主 launch 文件：

```bash
ros2 launch wall_climbing_robot_sim sim.launch.py
```

如果你想先做无界面排查，可以运行：

```bash
ros2 launch wall_climbing_robot_sim sim.launch.py gui:=false rviz:=false
```

如果你修改过模型或 launch 文件，建议先彻底关闭旧的 Gazebo、RViz 和相关 ROS2 进程，再重新 `source install/setup.bash` 后启动，避免旧模型实例残留影响结果。

启动后应自动打开：

- Gazebo 仿真环境
- RViz2 可视化界面
- 三轮机器人模型
- 平面船体外板
- 圆柱形障碍物
- IMU 话题
- 摄像头图像话题
- 轮式里程计话题
- EKF 融合定位话题
- S 形规划路径
- 实际运动轨迹

## 8. 查看话题

运行：

```bash
ros2 topic list
```

正常情况下应看到以下核心话题：

```text
/cmd_vel
/imu/data
/camera/image_raw
/wheel/odom
/odom
/odometry/filtered
/planned_path
/actual_path
/obstacle_safety_marker
```

也可以继续检查单个话题，例如：

```bash
ros2 topic echo /cmd_vel
ros2 topic echo /wheel/odom
ros2 topic echo /odometry/filtered
```

## 9. 查看摄像头图像

打开图像查看工具：

```bash
ros2 run rqt_image_view rqt_image_view
```

然后在界面中选择：

```text
/camera/image_raw
```

## 10. 查看 TF 树

运行：

```bash
ros2 run tf2_tools view_frames
```

理想情况下你会看到类似如下层次：

```text
map
└── odom
    └── base_link
        ├── imu_link
        ├── camera_link
        ├── front_left_wheel_link
        ├── front_right_wheel_link
        └── rear_wheel_link
```

## 11. 生成结果图

### 方法 1：直接运行 Python 脚本

```bash
python3 ~/wall_climbing_robot_ws/src/wall_climbing_robot_sim/scripts/plot_results.py
```

### 方法 2：运行结果绘图 launch

```bash
ros2 launch wall_climbing_robot_sim generate_results.launch.py
```

## 12. 结果文件说明

仿真运行并绘图后，主要结果文件包括：

- `results/planned_path_table.csv`
  规划路径点坐标表
- `results/path_compare.png`
  规划路径与实际轨迹对比图
- `results/position_error.png`
  位置跟踪误差曲线
- `data/planned_path.csv`
  规划路径原始数据
- `data/actual_path.csv`
  实际轨迹原始数据
- `data/error.csv`
  误差原始数据

如果你使用的是 `colcon build --symlink-install`，这些文件通常会直接出现在源码目录中。如果没有使用 `--symlink-install`，则结果也可能出现在：

```bash
~/wall_climbing_robot_ws/install/wall_climbing_robot_sim/share/wall_climbing_robot_sim/
```

## 13. 主要节点说明

### 13.1 `s_path_generator`

- 发布：`/planned_path`
- 发布：`/obstacle_safety_marker`
- 输出 CSV：
  `data/planned_path.csv`
  `results/planned_path_table.csv`
- 功能：
  在统一规划区域内生成 S 形折线覆盖路径
  当前阶段只生成障碍物左侧区域的 footprint 约束 S 形折线路径
  路径先按机器人半径和安全边距缩小，再生成覆盖扫描线
  对最上方贴近边界的最后一整条扫描线主动裁掉，避免最后一次拐弯和末端直线越界
  路径不进入圆柱安全区，绿色路径始终保持在红色安全圆之外
  发布半透明障碍物安全区 Marker，便于和 Gazebo 圆柱对齐
  发布灰色平板边界 Marker，便于直接检查路径是否超出平板
  路径以 `map` 为坐标系
  每 1 秒重复发布一次

### 13.2 `waypoint_follower`

- 订阅：
  `/planned_path`
  `/wheel/odom`
- 发布：
  `/cmd_vel`
- 功能：
  收到 `/planned_path` 和 `/wheel/odom` 后才初始化状态机
  控制器固定从 `planned_path[1]` 开始顺序执行，不做最近点搜索、不跳点
  对每个目标点采用“先原地转向，再直线行驶”的状态机控制
  若未收到路径或里程计，会持续打印 warning
  若机器人超出平板边界，则立即急停

### 13.3 `wheel_odom_node`

- 订阅：`/cmd_vel`
- 发布：
  `/wheel/odom`
  `/odom`
  `/joint_states`
- 功能：
  对三轮编码器进行简化模拟
  根据机器人速度积分得到轮式里程计
  初始位姿与 Gazebo spawn 保持一致：`(-3.6, -2.0, 0.0)`
  发布轮子关节角度，便于 RViz 中看到轮子转动

### 13.4 `path_recorder`

- 订阅：
  `/planned_path`
  `/wheel/odom`
- 发布：
  `/actual_path`
- 输出 CSV：
  `data/actual_path.csv`
  `data/error.csv`
- 功能：
  记录机器人实际运动轨迹
  默认基于 `/wheel/odom` 记录实际轨迹
  计算当前位置到规划路径的最近距离误差

### 13.5 `result_plotter` 与 `plot_results.py`

- 输入：
  `data/planned_path.csv`
  `data/actual_path.csv`
  `data/error.csv`
- 输出：
  `results/path_compare.png`
  `results/position_error.png`

## 14. Gazebo 场景说明

本项目 world 文件为：

```text
worlds/flat_ship_plate.world
```

场景参数如下：

- 平板尺寸：
  物理尺寸为 `8.0 m × 5.0 m`
  厚度 Z = 0.05 m
  Gazebo 平板边界为：
  `x = [-4.0, 4.0]`
  `y = [-2.5, 2.5]`
  原始覆盖区域为：
  `x = [-4.0, 0.0]`
  `y = [-2.4, 2.4]`
  考虑机器人 footprint 后，最终绿色路径点范围为：
  `x = [-3.6, -0.4]`
  `y = [-2.0, 2.0]`
- 平板颜色：浅灰色
- 圆柱障碍物中心：
  `x = 1.5, y = 0.0`
- 圆柱障碍物半径：
  `0.45 m`
- 路径规划安全半径：
  `0.85 m`
- 注意：
  Gazebo 黑色圆柱显示真实障碍物半径 `0.45 m`
  RViz 红色透明圆显示安全避障半径 `0.85 m`
  因此红圈比黑色圆柱大是正常现象
- 圆柱障碍物高度：
  `0.3 m`
- 障碍物颜色：深灰色

这个圆柱体用于模拟船体外板上的锚链孔区域。

## 15. 机器人模型说明

机器人 URDF 文件为：

```text
urdf/wall_robot.urdf.xacro
```

机器人模型特点：

- `base_link` 为简化矩形车体
- 车体尺寸约为：
  `0.6 m × 0.5 m × 0.15 m`
- 具有三个可见轮子：
  `front_left_wheel_link`
  `front_right_wheel_link`
  `rear_wheel_link`
- 每个轮子旁边带一个磁吸模块
- 机器人顶部有 `imu_link`
- 前方有 `camera_link`
- Gazebo 中挂载：
  IMU 插件
  Camera 插件
  Planar Move 平面运动插件

本项目为了优先保证“能跑、能看、能记录”，没有追求复杂真实动力学，而是采用“平面移动 + 里程计模拟 + EKF 融合”的简化实现方案。

## 16. RViz 显示内容

RViz 配置文件：

```text
config/rviz_config.rviz
```

固定坐标系：

```text
map
```

默认显示包括：

- RobotModel
- TF
- `/planned_path`
- `/actual_path`
- `/obstacle_safety_marker`
- Grid

颜色约定：

- 规划路径：绿色
- 实际轨迹：红色
- 平板边界：灰色矩形
- 障碍物安全区：半透明红色

## 17. 常见检查方法

如果启动后看不到轨迹或机器人不动，可以按下面顺序检查：

1. `ros2 topic list` 是否有 `/planned_path`
2. `ros2 topic echo /planned_path --once` 是否有路径数据
3. `ros2 topic echo /cmd_vel` 是否持续有速度指令
4. `ros2 topic echo /wheel/odom` 是否有里程计
5. `ros2 topic echo /odometry/filtered` 是否有 EKF 输出
   这是辅助融合定位输出，当前 `waypoint_follower` 不直接使用它做控制
6. Gazebo 中机器人是否正确生成在 `(-4.0, -2.4, 0.15)` 附近
7. RViz Fixed Frame 是否为 `map`

## 18. 截图建议

为了毕业设计汇报或论文撰写，建议保存以下截图或图表：

- Gazebo 仿真环境截图
- RViz 路径跟踪截图
- 机器人 URDF 模型截图
- 摄像头图像截图
- 轨迹对比图
- 误差曲线图
- 路径点坐标表格

## 19. 论文表述对应关系

本项目与毕业论文内容的对应关系如下：

| 论文内容 | 仿真实现 |
|---|---|
| 船体外板 | Gazebo 平面板 |
| 锚链孔 | 圆柱形障碍物 |
| 三轮磁吸机器人 | 三轮简化 URDF 模型 |
| IMU | Gazebo IMU 插件 |
| 轮式里程计 | `wheel_odom_node` |
| 融合定位 | `robot_localization EKF` |
| 视觉感知 | Gazebo 摄像头图像 |
| 遍历路径规划 | S 形覆盖路径 |
| 路径跟踪 | `waypoint_follower` |
| 轨迹分析 | `path_recorder + plot_results.py` |

## 20. 运行总结

完成编译并运行主 launch 后，你应该可以直接看到这样一个完整流程：

1. Gazebo 中出现平板、障碍物和三轮机器人。
2. RViz 中出现障碍物左侧的绿色 S 形规划路径和半透明障碍物安全区。
3. 机器人按“先转向、再直走”的方式沿折线路径运动。
4. RViz 中不断叠加红色实际轨迹。
5. `/wheel/odom`、`/imu/data`、`/odometry/filtered` 等话题同步更新，其中控制闭环当前优先使用 `/wheel/odom`。
6. 仿真结束后生成 CSV 结果和两张图。

这套实现非常适合作为毕业设计第一阶段“二维平板验证平台”，后续再逐步扩展到三维曲面船体、复杂障碍环境和更真实的感知定位算法。

## 21. Python 绘图环境问题排查

如果运行：

```bash
python3 src/wall_climbing_robot_sim/scripts/plot_results.py
```

出现类似下面的错误：

```text
AttributeError: _ARRAY_API not found
ImportError: numpy.core.multiarray failed to import
```

通常表示系统 `matplotlib` 和当前安装的 `NumPy 2.x` 不兼容。

推荐修复方式 1：

```bash
python3 -m pip install "numpy<2" --break-system-packages
```

更稳妥的修复方式 2：

```bash
python3 -m venv ~/ros_plot_env
source ~/ros_plot_env/bin/activate
pip install "numpy<2" matplotlib pandas
python3 ~/robot1/wall_climbing_robot_ws/src/wall_climbing_robot_sim/scripts/plot_results.py
```

如果使用虚拟环境，后续每次画图前先执行：

```bash
source ~/ros_plot_env/bin/activate
```
