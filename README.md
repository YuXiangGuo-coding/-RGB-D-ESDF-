# 基于 RGB-D 与 ESDF 的机器人三维建图及导航感知系统

基于 **ROS 2 Humble、NVIDIA nvblox 和 Nav2**，从带相机内参及位姿的 RGB-D 观测建立 **TSDF 三维地图**，提取 **二维 ESDF 切片**，通过 `NvbloxCostmapLayer` 接入 Nav2。项目包含可在无显示服务器上运行的合成 RGB-D 场景、数据回放入口和可导出的评测结果。

```text
RGB-D + CameraInfo + TF → nvblox → TSDF 网格 / PLY
                               └→ 2D ESDF → Nav2 代价地图 → 规划 / 控制
                                                              ↓
                                             合成底盘 /cmd_vel → 里程计 + TF
```

合成场景使用针孔模型和射线与盒体求交，发布 RGB、以米为单位的浮点深度、相机内参、TF 和真值里程计。底盘接收 Nav2 的速度命令，发生几何接触时拦截平移并记录事件。合成模式不需要实体相机、Gazebo 或 Isaac Sim。nvblox 仍需兼容的 NVIDIA GPU。

## 服务器安装

目标环境为 Linux x86_64、Ubuntu 22.04、ROS 2 Humble、Isaac ROS 3.2。NVIDIA 建议 x86_64 使用 Ampere 或更新架构、显存至少 8 GB 的 GPU。按 [Isaac ROS 3.2 开发环境说明](https://nvidia-isaac-ros.github.io/v/release-3.2/getting_started/index.html) 配置 Docker、NVIDIA Container Toolkit 和宿主机驱动。先在服务器运行 `nvidia-smi`，进入 Isaac ROS 容器后再运行一次，确认容器能看到 GPU。更新型号的 GPU 请先核对 3.2 的 CUDA/架构兼容性。

**宿主机**准备工作区并进入开发容器：

```bash
export ISAAC_ROS_WS="$HOME/workspaces/isaac_ros-dev"
mkdir -p "$ISAAC_ROS_WS/src"
cd "$ISAAC_ROS_WS/src"
git clone -b release-3.2 https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_common.git
git clone https://github.com/YuXiangGuo-coding/-RGB-D-ESDF-.git rgbd_esdf_nav
cd "$ISAAC_ROS_WS"
./src/isaac_ros_common/scripts/run_dev.sh
```

**容器内**安装与 3.2 匹配的 nvblox、Nav2 及构建依赖。Isaac ROS apt 源按 [3.2 nvblox 安装文档](https://nvidia-isaac-ros.github.io/v/release-3.2/repositories_and_packages/isaac_ros_nvblox/isaac_ros_nvblox/index.html) 配置。如果服务器已有同版本的源码构建，加载其 overlay 即可。

```bash
sudo apt-get update
sudo apt-get install -y ros-humble-isaac-ros-nvblox \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-rosbag2 python3-colcon-common-extensions python3-numpy
source /opt/ros/humble/setup.bash
cd /workspaces/isaac_ros-dev
colcon build --symlink-install --packages-select rgbd_esdf_nav
source install/setup.bash
cd src/rgbd_esdf_nav
bash scripts/check_env.sh
```

## 一条命令跑合成场景

```bash
bash scripts/run_synthetic.sh runs/obstacle-005 0.05 true
```

脚本等待有效 ESDF 切片后执行两个导航目标，同时采样地图输出。结果目录必须是新目录，运行失败时保留日志。不同条件用不同目录，并在单一 ROS 域中顺序运行。共享服务器可在每个终端主动设置相同且未使用的 `ROS_DOMAIN_ID`。

| 输出 | 内容 |
|---|---|
| `navigation.json`、`navigation.csv` | 逐目标 Nav2 状态、耗时、里程计路径长度、采样数量、剔除跳点、合成场景接触事件 |
| `esdf_startup.json`、`esdf_run.json` | 有效切片数、已知栅格面积、到达间隔和 ROS 消息时间戳年龄 |
| `scene.ply`、`scene.nvblx` | 三维网格及 nvblox 序列化地图 |
| `settings.txt`、`gpu.csv`、`system.log` | 实验配置、GPU 信息、启动与节点日志 |

可运行 `bash scripts/run_synthetic.sh runs/clear-005 0.05 false` 得到同场景无障碍对照。比较体素分辨率时，同时固定场景、目标序列及软件环境，使用 `runs/obstacle-010 0.10 true` 重跑。导航成功率的分母是计划目标数，目标在同一次运行中顺序执行。接触事件计数来自合成几何，不等同于实机碰撞数据。ESDF 消息年龄和到达间隔分别使用 ROS 时钟和单调钟，不能直接解释为深度输入到地图输出的端到端处理延迟。采样时段固定为启动后 30 秒，导航日志另行覆盖整次任务。

## 回放公开 RGB-D 数据

从 [NVIDIA 3.2 Quickstart](https://nvidia-isaac-ros.github.io/v/release-3.2/repositories_and_packages/isaac_ros_nvblox/isaac_ros_nvblox/index.html#download-quickstart-assets) 获取官方录制数据，或使用自己的 ROS 2 bag。先用 `ros2 bag info /absolute/path/to/bag` 确认话题和类型。

```bash
ros2 launch rgbd_esdf_nav system.launch.py source:=bag \
  bag:=/absolute/path/to/bag global_frame:=odom
```

另一终端进入同一个容器环境，加载 ROS 和工作区后采样：

```bash
ros2 run rgbd_esdf_nav map_monitor --seconds 30 --output runs/replay-esdf.json \
  --ros-args -p use_sim_time:=true
```

回放默认使用 Isaac Sim 的前摄话题，可用 `depth:=`、`depth_info:=`、`color:=`、`color_info:=` 覆盖。根据包里的 TF 树调整 `global_frame`，确保该坐标系到深度光学坐标系在图像时间戳上可查。每路图像应与其 CameraInfo 同时间戳。深度支持 `32FC1`（米）或 `16UC1`（毫米），没有彩色图时传入 `use_color:=false`。回放提供录制位姿，闭环导航请用合成场景或有速度反馈的平台。

## 接入已有系统

`source:=live` 订阅已有 RGB-D 和 TF 数据。若接入导航，传入 `navigation:=true nav_params:=/absolute/path/to/platform.yaml`。参数文件应使用真实底盘的 footprint、里程计、控制器及坐标系，代价地图插件配置可参考 `config/nav2_synthetic.yaml`。已有 Nav2 栈时，只启动本项目的建图入口，并在现有栈的 costmap 中配置插件，避免启动两套控制器。

## 代码与测试

- `launch/system.launch.py` 负责数据源切换、话题 remap、nvblox 组件及 Nav2 启动。
- `rgbd_esdf_nav/simulation.py` 实现可离线测试的场景渲染、差速底盘运动和几何接触检测。
- `rgbd_esdf_nav/sim_node.py` 发布 RGB-D、TF 和里程计，并订阅 Nav2 的底盘速度命令。
- `rgbd_esdf_nav/map_monitor.py` 统计 ESDF 消息有效性、面积、周期和年龄。
- `rgbd_esdf_nav/nav_benchmark.py` 通过 NavigateToPose action 提交目标并导出评测结果。

仓库根目录运行 `python3 -m unittest discover -s tests -v` 可验证合成场景和指标逻辑。GPU 建图及导航链路使用上述合成评测脚本验证。仓库不附带预设性能成绩，实测以你的服务器产物为准。nvblox 建图算法和 Nav2 规划控制由上游提供，本项目实现数据源、接入配置及评测工具。

本仓库代码采用 Apache-2.0。上游依赖与下载的数据使用各自的许可。
