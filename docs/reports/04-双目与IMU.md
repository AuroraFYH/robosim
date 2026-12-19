# 04｜验证双目视差与惯性采样

**设计**　[rig.py](../../src/robot_gazebo/scripts/rig.py) 用同一个 multicamera 更新两个真实视点。右相机沿机体 −Y 移动 49.910614 mm。L8 渲染经插件转为 mono8。两光轴平行，零畸变，左右独立光学帧和投影矩阵。普通灰度渲染没有模拟主动红外投射、太阳光干扰和曝光。

## 先做 2 米标靶实验

从工作空间运行 `./sim.zsh gui:=false x:=4.82`。左目在底盘前方 0.18 m，光心 x=5.00，棋盘 x=7.00。另一个终端运行以下命令。

```zsh
cd ~/robosim
source ./env.zsh
python3 tests/probe.py board_check 5
```

| 观察量 | 预期 | 最终接触参数下的 5 秒短测 |
|---|---|---|
| 左右图像 | 640×480，30 Hz | 各 150 帧，150 对完全同戳 |
| 左减右水平视差中位数 | fx·B/Z = 9.5901 px | 9.5272 px，误差 0.0629 px |
| 纵向绝对残差中位数 | 接近零 | 0.0124 px |
| IMU 时间差 | 5 ms | 最小和最大均为 5 ms，200 Hz |
| 水平静止比力 | [0,0,+9.81] m/s² | [0.000000002,0.000000795,9.810000] |
| 旋转方向 | 左转为正 | 公园左转最高 0.743 rad/s，转动时与真值插值比较的绝对误差中位数 0.0000023 rad/s |

[左目实拍](../evidence/settled/infra1.png) · [右目实拍](../evidence/settled/infra2.png) · [采样数据](../evidence/settled/metrics.json) · [运动数据](../evidence/loop/summary.json)

## 排查过程

1. 本机锁步运行中，原生 ROS IMU 桥的 3391 条消息时间戳全为 0。见[原始时间戳](../evidence/initial/timestamps.npz)。监测端订阅 /clock 时也曾误用可靠 QoS，改为 best effort。两个问题分别处理。
2. [物理步采样插件](../../src/robot_gazebo/src/imu.cpp) 读取 IMU 安装点世界线速度，每 5 个 1 ms 物理步求速度差除以真实时间差，减重力并转入 IMU 系。角速度同样转入安装系。只发比力与角速度，姿态协方差首项 −1。输出时间取 Gazebo SimTime，无墙钟补戳。
3. 刚体静止抖动会在速度差分时放大。原始配置静止横向加速度标准差约 0.23 m/s²，换 world 求解器后升至 2.80。最终用 quick 100 次迭代并调整轮地刚度、阻尼和接触深度，理想档静止残差接近数值精度。
4. `profile:=noisy` 启用固定种子白噪声、常值偏置和按 √dt 累积的独立随机游走。配置值是实验设定，未按真机 Allan 方差辨识。每次重新启动重置随机序列，位置重置不重置漂移。

**注意**　首轮失败的 metrics.json 将除零产生的无穷值记为 null，原始时间戳保留供复查。2 米测试验证一个工位，不能外推为真实相机在全部距离上的精度。

## 带噪对照

基础场、Gazebo GUI 与 RViz 全开，`profile:=noisy`。12 仿真秒内 2400 条 IMU，三轴加速度标准差分别 0.02053、0.01972、0.01991 m/s²，角速率标准差 0.00205、0.00196、0.00197 rad/s，符合注入量级。360 对同戳双目，右目在窗口起点多一帧，重叠部分无时间缺口。未对随机游走做长时间 Allan 方差拟合。[数据](../evidence/noisy/metrics.json) · [带噪标定](../evidence/noisy/calibration.yaml)

## 三个距离复测

默认棋盘检测在 4 m 时未找到完整棋盘，启用 OpenCV 的 EXHAUSTIVE 与 ACCURACY 后，三个距离均检出。启动基础场后在第二个终端执行 `cd ~/robosim && source ./env.zsh && python3 tests/range_sweep.py`。测试会移动小车再重置，请退出其他控制源。复测与上面单次 2 m 窗口使用的检测精度设置不同。

| 工位 | 理论视差 px | 复测视差 px | 纵向绝对残差中位数 px | 中央 Z，米 |
|---|---:|---:|---:|---:|
| [1 m](../evidence/range1/metrics.json) | 19.1802 | 19.2445 | 0.0090 | 1.000001 |
| [2 m](../evidence/range2/metrics.json) | 9.5901 | 9.5100 | 0.0090 | 2.000001 |
| [4 m](../evidence/range4/metrics.json) | 4.7951 | 4.7522 | 0.0034 | 4.000001 |

三个工位同时收到五个静态传感器变换和独立的显示原点。按单帧角点中位数检测，水平误差均低于 0.1 px，未检验所有画面边缘的畸变。
