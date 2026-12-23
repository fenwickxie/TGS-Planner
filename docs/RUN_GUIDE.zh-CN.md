# TGS-Planner 仿真与实车运行指南

本文按 ROS 2 Humble（Ubuntu 22.04）或 Jazzy（Ubuntu 24.04）说明运行步骤。命令默认在仓库根目录的 Bash 中执行。若使用 Jazzy，请将命令中的 `humble` 替换为 `jazzy`；ROS 2 安装和系统依赖请先按 [README 快速开始](../README.md#quick-start) 完成。

> **运行范围：** 仓库提供的是合成地图上的规划与 RViz 可视化演示，不包含 Gazebo/Isaac 等物理仿真器、机器人模型或运动控制器。实车运行时，TGS-Planner 负责全局路径和在线扫描融合；机器人驱动、定位、局部规划、运动控制与急停由外部系统提供。

## 一、合成场景仿真（规划与 RViz）

### 1. 安装 ROS 2 依赖

先按 ROS 官方文档配置对应发行版的 apt 源。选择 ROS 发行版并设置环境变量；Ubuntu 22.04 使用 `humble`，Ubuntu 24.04 改为 `jazzy`。本步骤及下面的安装命令请在同一个终端执行。

```bash
export ROS_DISTRO=humble
```

刷新 apt 软件包索引；此命令不会升级系统软件包。

```bash
sudo apt-get update
```

安装 ROS 2 构建工具、运行时消息/TF/launch 依赖和 RViz。`-y` 表示自动确认安装，`$ROS_DISTRO` 会展开为上一步设置的发行版名称。

```bash
sudo apt-get install -y python3-colcon-common-extensions \
  ros-$ROS_DISTRO-ros-base ros-$ROS_DISTRO-ament-cmake ros-$ROS_DISTRO-rclcpp \
  ros-$ROS_DISTRO-geometry-msgs ros-$ROS_DISTRO-nav-msgs ros-$ROS_DISTRO-sensor-msgs \
  ros-$ROS_DISTRO-std-msgs ros-$ROS_DISTRO-visualization-msgs \
  ros-$ROS_DISTRO-tf2 ros-$ROS_DISTRO-tf2-ros ros-$ROS_DISTRO-tf2-geometry-msgs \
  ros-$ROS_DISTRO-launch ros-$ROS_DISTRO-launch-ros ros-$ROS_DISTRO-ros2launch \
  ros-$ROS_DISTRO-rviz2
```

加载当前终端的 ROS 2 环境，使 ROS 命令和软件包可用。新开终端后需要重新执行。

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
```

### 2. 编译 ROS 2 工作区

下面命令默认在仓库根目录执行。安装编译器、CMake、建图器依赖及 Python 数据处理依赖：

```bash
sudo apt-get install -y build-essential cmake pkg-config libeigen3-dev zlib1g-dev \
  libpcl-dev libboost-dev libjsoncpp-dev libzip-dev libssl-dev \
  python3-numpy python3-scipy curl bzip2
```

运行仓库的依赖安装脚本，安装项目使用的固定版本 GEOS/Qhull 等建图依赖：

```bash
bash tools/setup_mapper_deps.sh
```

编译建图器、TGS 核心库和 ROS 2 节点；成功后会生成 `build_ros2/` 与 `install_ros2/`：

```bash
bash tools/build_ros2.sh
```

将编译出的 ROS 2 package 加入当前终端环境，以便后续找到节点和 launch 文件：

```bash
source install_ros2/setup.bash
```

如果依赖已经安装，可跳过对应的 apt 安装和依赖脚本；源码或配置更新后重新运行构建命令。

### 3. 启动合成楼梯演示

自动生成合成楼梯地图，启动全局规划节点并打开 RViz：

```bash
bash tools/demo_rviz_ros2.sh
```

脚本会在 `/tmp/tgs_synthetic_demo/` 生成示例楼梯地图；此演示关闭在线融合，不需要机器人、传感器或 rosbag。在 RViz 中选择 **Publish Point**，依次在可通行表面点击起点和终点，查看规划路径。再次点击会开始新的起终点选择。

只运行节点、不打开 RViz 时，执行以下命令；`--headless` 参数用于关闭 RViz，适合没有图形桌面的机器：

```bash
bash tools/demo_rviz_ros2.sh --headless
```

无界面时可以运行 ROS 2 导航回归测试，确认规划与融合接口。测试依赖 NumPy、rclpy 和 Python TF2 接口；若前面尚未安装这些测试依赖，先执行：

```bash
sudo apt-get install -y python3-numpy ros-$ROS_DISTRO-rclpy ros-$ROS_DISTRO-tf2-ros-py
```

确保测试进程使用本工作区编译出的 ROS package：

```bash
source install_ros2/setup.bash
```

对演示脚本生成的地图运行导航节点测试。最后一个参数是 `.tgs` 地图路径；测试会自行启动节点并检查接口行为：

```bash
python3 ros2/tgs_planner_ros2/test/test_navigation.py /tmp/tgs_synthetic_demo/stairs.tgs
```

按 `Ctrl+C` 结束演示或测试。更多 RViz 工具、话题及起终点输入格式见 [ROS 2 接口指南](ROS_GUIDE.md)。

## 二、实车运行

### 1. 准备 ROS 2、地图和机器人接口

实车需具备可用的 ROS 2 驱动/定位系统，并准备一份与现场一致的 `.tgs` 地图。机器人至少要向 TGS 提供：

- `Odometry`：机身位姿和时间戳；坐标系须与地图一致，或提供正确的 TF。
- `PointCloud2`：包含 `x`、`y`、`z` 的点云；传感器坐标系点云需要从传感器到地图及机身的 TF。
- `map` 到 `base_link`（或实际机身坐标系）的 TF。地图使用 Z 向上的坐标约定。

下面用仓库内的 Go2 双层室内测绘样例生成地图，便于先熟悉命令。替换为自己的数据时，PCD 与 TUM 轨迹必须配准在同一坐标系中，轨迹每行为 `t x y z qx qy qz qw`；`--sensor-height` 应改为实测值。

加载 ROS 2 Humble 环境：

```bash
source /opt/ros/humble/setup.bash
```

加载当前工作区的 ROS 2 package 环境；在新终端中同样需要执行：

```bash
source install_ros2/setup.bash
```

将仓库的 Python 模块目录加入导入路径，使 `python3 -m tgs_py` 能找到项目 CLI：

```bash
export PYTHONPATH="$PWD/python:${PYTHONPATH:-}"
```

指定 `tgs_py build` 使用本次编译出的建图器可执行文件：

```bash
export TGS_BUILD_BIN="$PWD/build_mapper/tgs_build"
```

用样例 PCD、匹配的传感器轨迹和四足建图配置生成地图。`--pcd`/`--trajectory` 指定输入；`--config` 指定四足参数；`--sensor-height` 是传感器离地高度（米）；`--out` 指定输出地图路径：

```bash
python3 -m tgs_py build \
  --pcd examples/real_world/indoor_two_floor.pcd \
  --trajectory examples/real_world/indoor_two_floor_trajectory.txt \
  --config config/tgs_mapping_quadruped.yaml \
  --sensor-height 0.406 \
  --out /tmp/indoor_two_floor.tgs
```

读取并打印生成地图的基本信息，确认文件可被 TGS 加载：

```bash
python3 -m tgs_py inspect /tmp/indoor_two_floor.tgs
```

结合原始轨迹审计地图，并检查机器人半径为 0.30 m 时的可通行性。`--radius` 指定审计使用的机器人半径：

```bash
python3 -m tgs_py audit /tmp/indoor_two_floor.tgs \
  --trajectory examples/real_world/indoor_two_floor_trajectory.txt \
  --sensor-height 0.406 --radius 0.30
```

示例传感器高度只适用于随仓库提供的数据，不应直接照搬到不同传感器安装的实车。如果还没有 `.tgs` 地图，可先按 README 完成包含 mapper 的完整构建。自有测绘数据的格式和 rosbag 导入方法见 [SLAM 接入指南](SLAM_GUIDE.md)。

### 2. 启动机器人驱动和定位

在机器人计算机上，先按机器人厂商/项目的说明启动驱动、定位和 TF 发布。它们的启动命令取决于具体硬件和 SLAM 软件，TGS 仓库不提供这些驱动命令。

在要检查机器人话题的终端中加载 ROS 2 环境：

```bash
source /opt/ros/humble/setup.bash
```

加载 TGS 工作区环境；如果只查看驱动话题且尚未在该计算机编译 TGS，可省略此命令：

```bash
source install_ros2/setup.bash
```

列出当前 ROS 2 网络中可发现的话题，用来确认驱动已启动及话题名称：

```bash
ros2 topic list
```

查询里程计话题的数据类型、发布者和订阅者数量。若驱动使用其他话题名，请将 `/odom` 替换为实际名称：

```bash
ros2 topic info /odom
```

查询点云话题的数据类型、发布者和订阅者数量。若驱动使用其他话题名，请将 `/points` 替换为实际名称：

```bash
ros2 topic info /points
```

持续查看 `map` 到 `base_link` 的 TF 变换；两个参数依次是目标坐标系和源坐标系。将它们替换为实际坐标系，按 `Ctrl+C` 退出：

```bash
ros2 run tf2_ros tf2_echo map base_link
```

确认里程计类型为 `nav_msgs/msg/Odometry`、点云类型为 `sensor_msgs/msg/PointCloud2`，且两者确有发布者。若机器人与运行 TGS 的计算机不在同一主机，还需确保 ROS_DOMAIN_ID、ROS 2/DDS 网络配置一致。只在确认话题类型、坐标系、时间戳和 TF 正确后继续。

### 3. 启动 TGS 全局规划与在线融合

在机器人计算机或可访问上述 ROS 2 话题的计算机上执行。以下命令假设使用 Humble、地图坐标系为 `map`、机身坐标系为 `base_link`。先加载 ROS 2 环境：

```bash
source /opt/ros/humble/setup.bash
```

加载当前工作区的 ROS 2 package 环境：

```bash
source install_ros2/setup.bash
```

启动 TGS 全局规划节点和在线点云融合节点。反斜杠 `\` 仅用于将同一条命令换行书写：

```bash
ros2 launch tgs_planner_ros2 tgs_ros2.launch.py \
  params_file:="$PWD/ros2/tgs_planner_ros2/config/tgs_planner_ros2_quadruped.yaml" \
  surface_map_file:=/tmp/indoor_two_floor.tgs \
  map_frame:=map robot_frame:=base_link \
  odom_topic:=/odom cloud_topic:=/points \
  enable_fusion:=true use_rviz:=true \
  rviz_config:="$PWD/rviz/tgs_ros2.rviz"
```

参数说明：`params_file` 指定四足 ROS 参数文件；`surface_map_file` 指定地图；`map_frame`/`robot_frame` 指定地图和机身坐标系；`odom_topic`/`cloud_topic` 指定里程计与点云输入话题；`enable_fusion:=true` 同时启动在线融合；`use_rviz:=true` 在本机打开 RViz；`rviz_config` 指定 RViz 配置文件。将地图路径和输入话题替换为现场实际值。

没有图形桌面的机器人计算机可在上面的 launch 命令中使用 `use_rviz:=false`。然后在已加入同一 ROS 2 网络的图形终端中分别执行以下命令加载环境：

```bash
source /opt/ros/humble/setup.bash
```

```bash
source install_ros2/setup.bash
```

使用仓库提供的配置文件启动 RViz，让它订阅 TGS 发布的话题：

```bash
rviz2 -d "$PWD/rviz/tgs_ros2.rviz"
```

`$PWD` 是执行命令时的当前目录，因此以上 launch 和 RViz 命令默认都在仓库根目录运行；否则请将其中的文件路径改为绝对路径。

### 4. 选取起点和目标并检查输出

在 RViz 将 Fixed Frame 设为地图坐标系，使用 **Publish Point** 在地图可通行表面依次点击起点和目标。也可以通过 `/clicked_point` 发布坐标。下面两组坐标仅对应上面生成的室内样例地图；使用自己的地图时，必须替换为该地图中的有效地表坐标。

发布起点。`ros2 topic pub` 参数依次为话题名、ROS 消息类型和消息内容；`--once` 表示只发送一条消息，`frame_id` 必须与地图坐标系一致，坐标单位为米：

```bash
ros2 topic pub --once /clicked_point geometry_msgs/msg/PointStamped \
  "{header: {frame_id: map}, point: {x: 2.22, y: 1.98, z: -0.40}}"
```

发布目标。第二次发布相同类型的消息会设置目标并触发路径规划；之后可再发布下一组起点和目标：

```bash
ros2 topic pub --once /clicked_point geometry_msgs/msg/PointStamped \
  "{header: {frame_id: map}, point: {x: 14.89, y: 8.56, z: 3.78}}"
```

查询规划器状态或失败原因：

```bash
ros2 topic echo --once /tgs/status
```

查看地面支撑高度路径：

```bash
ros2 topic echo --once /tgs/path
```

查看机身高度路径；通常由下游局部规划器作为路径输入之一：

```bash
ros2 topic echo --once /tgs/body_path
```

查看在线点云与地图融合的诊断信息：

```bash
ros2 topic echo --once /tgs/fusion_diagnostics
```

以上 `echo --once` 命令会等待对应话题的下一条消息，收到后打印一次并退出；需先完成起终点设置，并确保输入点云/里程计正在发布。若规划没有成功，先查看 `/tgs/status` 并核对地图坐标系、目标点位置、输入数据和 TF。

`/tgs/body_path` 和 `/tgs/reference` 可供外部局部规划器接入；`/tgs/obstacles` 等话题用于在线融合结果。TGS 不会把这些路径直接转换为速度或关节命令，也不会代替局部避障和急停。实车接入控制器前，应独立核对话题映射、路径坐标系、清路行为和机器人安全限制；首次测试应在受控、无障碍的安全区域进行，并确保急停可用。

结束时先停止外部运动控制，再在 TGS/RViz 终端按 `Ctrl+C`。需要清除当前路线时，向 TGS 发布空消息：

```bash
ros2 topic pub --once /tgs/clear std_msgs/msg/Empty "{}"
```

外部控制器必须在收到清空后的空路径时停止使用缓存的旧路径。更多话题定义及输入约束见 [ROS 2 接口指南](ROS_GUIDE.md)；四足参数和实车验收建议见 [四足工程配置与验收](ENGINEERING.md)。
