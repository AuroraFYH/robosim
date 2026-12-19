# T01 · 公园巡检仿真平台

Gazebo Classic 11.10.2 · ROS 2 Humble · Ubuntu 22.04 · CycloneDDS · zsh

![公园全景](docs/park.jpg)

## 第一次驾驶

本机已经构建。在图形桌面打开两个终端。终端一启动公园、仿真小车、双目、IMU、彩色、深度、独立真值和 RViz，默认不录包。

```zsh
~/robosim/sim.zsh scene:=park rviz:=true
```

等到 Successfully spawned entity，终端二运行 `~/robosim/keyboard.zsh`。焦点留在终端，橙色为车头。**i 前进，逗号倒车，j/l 原地左转或右转，u/o 前进转弯，k 请求停车。** 长按依赖键盘重复。松键约 0.7 仿真秒后开始减速，靠近障碍物请提前按 k。停止时先停遥控，再 Ctrl+C 停仿真。

| 实验 | 在 ~/robosim 下执行 |
|---|---|
| 基础场与 12 m 直道 | `./sim.zsh` |
| 公园闭环步道 | `./sim.zsh scene:=park` |
| 2 米棋盘工位 | `./sim.zsh x:=4.82` |
| 带噪 IMU | `./sim.zsh profile:=noisy` |
| 调整初始位姿 | `./sim.zsh x:=-3 y:=0.5 z:=0.142 yaw:=1.57` |
| 空场 | `./sim.zsh robot:=false` |
| 不开 Gazebo 窗口，保留相机渲染 | `./sim.zsh gui:=false`，仍需可用的显示服务 |
| 只做双目和 IMU 实验 | `./sim.zsh config:="$PWD/docs/examples/stereo_only.yaml"` |
| 显式低负载对照，四路 15 Hz | `./sim.zsh config:="$PWD/docs/examples/cameras15.yaml"` |

同时只启动一个仿真实例。项目使用域 42、回环、Gazebo 端口 11352 和 NVIDIA PRIME，不修改系统或用户配置。不要在同一域启动真车。gazebo_ros 的底层日志可能提示回环不支持多播，本机跨进程收发已验证。

## 三个动手实验

另开终端，先运行 `cd ~/robosim && source ./env.zsh`。只需给测试和 ROS 命令加载环境，启动与遥控脚本会自动加载。

1. **双目和深度**　在 2 米工位执行 `python3 tests/probe.py my_board 5`，打开 docs/evidence/my_board。左右图差约 9.59 px，深度约 2 m。查看消息时间戳，仿真频率和墙钟吞吐分别报告。
2. **闭环场地通行**　在默认公园起点、关闭遥控后执行 `python3 tests/park_loop.py`。脚本会独占控制，用真值作为测试夹具走约 60 m，不是自主定位或导航。运行前备份想保留的 docs/evidence/loop 数据。脚本覆盖同名测试输出。
3. **不录包保存轨迹**　执行 `python3 tools/export_tum.py log/my_run`，行驶后 Ctrl+C，得到 base.tum 和 imu.tum。按需录制与回放见[阶段 9](docs/reports/09-启动与回放.md)。

松键停止所有指令源后，用 `ros2 service call /rover/reset std_srvs/srv/Trigger '{}'` 恢复所有模型初始位姿，仿真时钟继续。只重置机器人位置不会重启传感器噪声序列。需要完全复现实验时重启仿真。

## 从源代码重建

在新 zsh 中使用系统 ROS 环境，不需要加载 open_vins 或 realsense_ws。依赖包括 Gazebo 11 开发库、gazebo_ros_pkgs、ROS 消息与 tf2_ros、CycloneDDS、teleop_twist_keyboard、RViz、rosbag2，以及 Python 的 NumPy、SciPy、PyYAML、OpenCV、psutil。画图另需 matplotlib 和中文字体。完整实测版本见[环境报告](docs/reports/00-环境检查.md)。

```zsh
cd ~/robosim
source /opt/ros/humble/setup.zsh
colcon build --symlink-install
python3 tests/test_model.py
./sim.zsh scene:=park rviz:=true
```

| 目录 | 责任 |
|---|---|
| [worlds](src/robot_gazebo/worlds) | 构建时离线生成 basic、park 两个 SDF |
| [models](src/robot_gazebo/models) | 底盘、轮地接触与差速插件 |
| [config](src/robot_gazebo/config) | 传感器、限速、时钟和 RViz |
| [scripts](src/robot_gazebo/scripts) | 模型生成、命令保护、ROS 传感器与真值转换 |
| [src](src/robot_gazebo/src) | C++ 物理步 IMU 与 RGB-D 配准 |
| [launch](src/robot_gazebo/launch) | 仿真后端和可选 RViz |
| [tests](tests) / [tools](tools) | 测试与独立数据工具 |

修改 C++ 或 world 后重新构建。模型与标定由同一份 [rig.yaml](src/robot_gazebo/config/rig.yaml) 生成，结果在 build/runtime/。下次启动会更新，请复制归档。用 `python3 tools/make_profile.py log/new.yaml --disable depth --imu-hz 100` 生成单独对照配置，再按脚本提示传给 config。IMU 频率需整除 1000 Hz。保持锁步以优先保证传感器更新率，开销过大时先关 GUI、RViz 和点云订阅，保留原参数做基准。

## 分阶段交付

[完整 ROS 接口](docs/接口.md) · [标定快照](docs/evidence/settled/calibration.yaml) · [实测 KLT 曲线](docs/evidence/loop/klt.png)

[00 环境](docs/reports/00-环境检查.md) · [01 选型](docs/reports/01-技术选型.md) · [02 基础场](docs/reports/02-工作空间与基础场.md) · [03 底盘](docs/reports/03-底盘与遥控.md) · [04 双目与 IMU](docs/reports/04-双目与IMU.md) · [05 RGB-D](docs/reports/05-RGB深度与点云.md) · [06 标定](docs/reports/06-标定与TF.md) · [07 真值](docs/reports/07-真值与轨迹.md) · [08 公园](docs/reports/08-公园巡检场景.md) · [09 回放](docs/reports/09-启动与回放.md) · [10 验收与交接](docs/reports/10-验收与交接.md)

平台不运行 OpenVINS、RTAB-Map、Nav2、EKF、RTK、激光雷达或轮速里程计。未来算法仅需 ROS 接口与标定，不得订阅 /sim/truth 或将 /ground_truth 作为观测。

[三距离验证](docs/reports/04-双目与IMU.md) · [最终 RViz 截图](docs/rviz-final.jpg)。RViz 默认单图像面板，展开 Color → Topic 切换左右目或深度。当前版本曾在双图像面板退出时出现异常，单窗口已复测正常。
