# 05｜彩色相机、深度与配准

**目标**　保留不同视场角和不同光心，原始深度、彩色和对齐深度都给出独立 CameraInfo。复测使用 [阶段 4 的 2 米工位](04-双目与IMU.md)。

| 输出 | 格式与单位 | 几何 |
|---|---|---|
| color/image_raw | rgb8 | 水平约 55.68°，左目左侧 15 mm |
| depth/image_rect_raw | 32FC1，米 | 水平约 79.57°，与左目同光心，近远 0.2–10 m |
| aligned_depth_to_color/image_raw | 32FC1，米 | 以彩色相机的光轴 Z 表示，孔洞 NaN |
| /sim/depth/points | PointCloud2，米 | Gazebo 原生深度插件按需生成，使用深度光学系 |

[配准内核](../../src/robot_gazebo/src/align.cpp) 将每个有效深度像素的半像素边界反投影，按 T_color_depth 变换，用彩色 K 投影到目标网格。用投影包围框近似覆盖，重叠处保留最近表面。深度时刻不变，运动时若修改通道时间偏移，几何配准不会自动补偿运动。大角度外参变化时需复查边缘覆盖。

**实测**　2 m 工位原始和对齐图中央 40×40 区域中位数均为 2.0000012 m。彩色 30 Hz。公园运行时执行 `source ./env.zsh && python3 tests/cloud.py`，同戳点云 640×480，196060 个共同有效点的 Z 与原深度绝对差均值 0。两者同源，这项测试确认编码和单位一致。标靶距离另由已知场景提供。

[RGB 样本](../evidence/settled/color.png) · [深度样本](../evidence/settled/depth.png) · [配准样本](../evidence/settled/aligned_depth_to_color.png) · [点云验证](../evidence/cloud.json)

保存的 PNG 将深度转换为毫米方便查看。ROS 在线值始终为米，不要套用真机 16UC1 的 0.001 比例。渲染深度直接来自几何，不包含双目弱纹理失效、反光、飞点或实际室外测距衰减。

**边缘复核**　以第 240 行、2 m ± 20 mm 取标靶，原深度覆盖 x=186…453，配准后 x=113…535。RGB 木板左右边界约为 113、535。可复查三张样图。该工位验证了物体边界的横向移动与尺度变化，其他复杂遮挡仍需逐场检查。

使用 `python3 tests/check_alignment.py` 补测配准内核。恒等变换、NaN/Inf/零无效深度以及不同深度落入同一像素时保留近点三项均通过。
