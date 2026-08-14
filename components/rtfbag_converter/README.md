# perceptioncalibration_new

该转换器源于 conchpilot2.0 的 `modules/perception/calibration/src/bags_converter.cpp`，
在 GroundExtractor 内作为独立版本维护，不覆盖 `bin/perceptioncalibration_occ`。

本版本的关键差异：

- 由根目录 `rtf2ros.sh` 通过 `--event-map` 显式读取项目根目录
  `event_map_topic.yaml`；
- `event_map_topic.yaml` 的 IMU 项必须显式声明 `navsat_fix`、`odometry`、
  `ins_status` 三个 `derived_topics`；转换器校验角色、类型和话题唯一性，并
  严格按配置写出，不再在代码中暗藏派生话题名；
- 编码相机实际写出的 `midrange_camera/ffmpeg` 也以 `ffmpeg`
  `derived_topic` 显式配置，不再只靠代码追加隐藏后缀；
- 同时匹配 `rtfbag info` 显示的完整事件名及方括号内的服务实例名；
- 同时解码 ConchPilot 5.0.7 的 32 字节点布局和 ConchPilot 6.1 的
  20 字节紧凑点布局；
- 对编码相机统计读取与 JPEG 落盘数量，存在编码消息却没有图片时返回失败；
- 对雷达消息数、有效点数和空帧数做完整性检查，禁止把全空 `.bin` 当作成功；
- 每次转换先重建对应 bag 的输出目录，避免重复运行时 IMU.csv 追加重复数据；
- 输出每个 bag 的匹配消息数、雷达点数、IMU 消息数和成功保存图片数。
- 可通过 `--mcap-output <目录>` 在同一遍 RTF 读取中并行生成标准 ROS2
  MCAP bag，不依赖 `rosbag2_storage_mcap` 写入插件；
- MCAP 中四路雷达使用 `sensor_msgs/msg/PointCloud2`，IMU 使用
  `sensor_msgs/msg/Imu`，编码相机原样封装为
  `ffmpeg_image_transport_msgs/msg/FFMPEGPacket`（`encoding=hevc`，话题后缀
  `/ffmpeg`），解码相机使用 `sensor_msgs/msg/Image`
  （`encoding=bgr8`）；
- RTF 是按消息完成/到达顺序读取的，而 ROS record time 表示采样时刻。MCAP
  消息会先落入同目录临时文件，结束时按 record time 稳定排序后提交，保证
  即使播放器回退到物理文件顺序也不会发生时间倒退；成功或异常退出都会清理
  暂存文件。转换时需预留约一份未压缩消息量的额外临时磁盘空间；
- 写入器不生成可选的 MCAP Chunk Message Index，rosbag2 会提示回退到文件
  顺序；这只影响随机定位性能，不影响播放时序，因为文件顺序已经严格排序；
- 雷达 MCAP 的 `header.stamp` 是扫描首点时间；逐点 `timestamp` 是相对
  header 的 `float32` 秒数。ConchPilot 6.1 的 10 us 点偏移会被完整保留，
  不再把 Unix 绝对秒压入精度不足的 `float32`；
- 6.1 紧凑布局严格采用最新 ARXML 的 `uint16 timestamp`（10 us）和
  `double point_timestamp_start`；要求 DDS 完整消费载荷，并逐帧校验坐标、
  帧长和 `point_timestamp_start/offset/header` 时间包络；不能匹配时直接失败，不会静默
  套用旧 ARXML；
- 6.1 紧凑格式和 ConchPilot5 旧格式会分别执行完整载荷与语义校验，再选择
  唯一合法布局；禁止仅因错误反序列化结果“点数组非空”就选择旧格式；
- 编码相机的每条 H265 消息都会直接写入 MCAP，不受 JPEG 解码首个
  GOP 丢帧影响，也不会重新编码或扩大 MCAP 存储。

## IMU 规范化契约

车辆 CGI-610 驱动在写入 `tstDriverImuMsg`/rtfbag 前，已把传感器原生
RFU（x 右、y 前、z 上）改写成兼容戴世的 FRD（x 前、y 右、z 下）：

```text
stored = [native_y, native_x, -native_z]
```

ROS2 MCAP 的 `imu_data` 不再直接搬运这些字段，而是输出严格合法的
`sensor_msgs/msg/Imu`：

- `frame_id=imu_link_rfu`，所有向量和姿态统一在传感器原生 RFU 坐标系；
- 角速度使用 raw 通道并执行
  `rad/s = [stored_y, stored_x, -stored_z] * pi/180`；
- 线加速度使用 raw 通道并执行
  `m/s^2 = [stored_y, stored_x, -stored_z]`；车端已完成 g 到 m/s² 的换算；
- 姿态写为单位四元数，表示 RFU 传感器坐标到 ENU 导航坐标的旋转；
- 姿态 sigma 在有效时写为弧度平方的对角协方差，未知的陀螺仪和
  加速度计协方差保持全零。

样例 rtfbag 中，raw 加速度在静止/低动态时的模长约为 `9.8 m/s²`，恢复为
RFU 后 z 约为 `+9.8 m/s²`，说明重力响应已经存在，不能再固定增加重力。
`f_accel_x/y/z` 是 CGI-610 通过另一个 CAN ID 给出的 vehicle 通道，不用于
标准 IMU 的 SLAM 积分。当前仓库中没有 CGI-610 设备固件，不能从驱动源码
断言该通道具体采用了哪一种融合、滤波或重力补偿算法。

`ACCEL_VEHILCE_ID` 与 `ACCEL_RAW_ID` 是独立 CAN 通道。旧 MCAP 的
`linear_acceleration` 直接使用前者，新 MCAP 使用后者，所以旧/新数值并不
满足严格的“交换 xy、翻转 z、再补一个固定 g”的代数关系。车辆有俯仰或
横滚时重力会投影到三个轴。样例数据与“vehicle 通道近似为去重力的车辆
加速度”这一模型高度吻合，但这是数据检验结果，不是驱动中的计算；剩余
差异的成因需要 CGI-610 协议说明或设备固件才能确定。

`tstDriverImuMsg` 只提供位置、速度和姿态 sigma，没有角速度或加速度测量
sigma/covariance。姿态 sigma 非零时会换算为 `rad²` 写入；陀螺仪和
加速度计协方差全零表示“来源未提供”，不会把位置、日期或其他 INS 字段
伪装成协方差。

同一条 `tstDriverImuMsg` 中的 RTK/INS 结果不会再丢弃。由于
`sensor_msgs/msg/Imu` 没有经纬度、位置、速度或定位模式字段，转换器使用
与 `imu_data` 完全相同的时间戳额外发布三个标准 ROS2 话题：

| 话题 | 类型 | 内容 |
|---|---|---|
| `imu_data/navsat_fix` | `sensor_msgs/msg/NavSatFix` | `d_pos_lat/lon`、`f_pos_alt` 和 E/N/U 位置 sigma |
| `imu_data/odometry` | `nav_msgs/msg/Odometry` | INS 局部位姿、三轴速度和位姿 covariance |
| `imu_data/ins_status` | `diagnostic_msgs/msg/DiagnosticArray` | 厂商定位模式、卫星数、标量速度和速度 sigma |

局部地图平移严格沿用原流程，不能改成从经纬度重新投影，也不能使用始终
为零的 `st_point_3d.z`：

```text
odometry.pose.pose.position.x = st_point_3d.x
odometry.pose.pose.position.y = st_point_3d.y
odometry.pose.pose.position.z = f_pos_alt
```

`Odometry.header.frame_id=ins_local_enu`，
`child_frame_id=vehicle_rear_axle_rfu`。平移仍严格是
`[st_point_3d.x, st_point_3d.y, f_pos_alt]`；该参考点不是物理 IMU，SLAM
应使用标定杆臂转换后再与 IMU 状态比较或对齐。
位置 sigma 在非零时平方后写入 E/N/U 对角项；当前样例中的 sigma 为零，
因此保持“来源未提供”，不会伪造精度。详细字段契约和目标帧实测结果见
[`IMU_DATA_FLOW_ANALYSIS.md`](../IMU_DATA_FLOW_ANALYSIS.md)。
LiDAR 当前实包的 1200 帧结构审计、旧/新 MCAP 对比和两个 LIVO 的消费契约见
[`LIVO_IMU_LIDAR_AUDIT.md`](../../LIVO_IMU_LIDAR_AUDIT.md)。

播放编码相机 MCAP 时，RViz 的 `Image` 显示可以通过 image_transport
直接订阅 H265 传输话题并在 RViz 进程内解码：

```bash
rviz2 -d <GroundExtractor目录>/resources/rviz/midrange_camera.rviz
ros2 bag play <MCAP目录>
```

随项目提供的 RViz 配置已添加 `Image` 显示并订阅
`/midrange_camera/ffmpeg`。也可手动在 RViz 中添加 `Image` 显示并选择
该话题。RViz 会从话题后缀识别 `ffmpeg` transport；无需另启
`image_transport republish`，也避免了 1920x1080、30 FPS 的 BGR 原始图像
在 DDS 中产生约 187 MB/s 的额外传输。

如果其他节点必须消费 `sensor_msgs/msg/Image`，再按需启动转换节点：

```bash
ros2 run image_transport republish ffmpeg raw --ros-args \
  --remap in/ffmpeg:=/midrange_camera/ffmpeg \
  --remap out:=/midrange_camera/image_raw \
  -p "in.ffmpeg.decoders.hevc:=hevc_cuvid,hevc_qsv,hevc_v4l2m2m,hevc"
```

此时其他节点订阅 `/midrange_camera/image_raw`。运行环境需要
`ros-humble-ffmpeg-image-transport` 和
`ros-humble-ffmpeg-image-transport-msgs`。

构建：

```bash
./build.sh
```

该组件由根 CMake 工程统一构建。它使用 `clip_converter.cpp` 和
`vendor/generated` 中项目内置的必要 MDC 消息定义，不读取 `fusiondet`、
其他 ConchPilot 工程或 ROS2/ros2_msgs。`build.sh` 使用当前容器的 MDC SDK
生成并安装 `bin/perceptioncalibration_new`。

旧的 `bin/perceptioncalibration_occ` 不会被覆盖，也不参与 `rtfbag->clip`。
