# RTF → ROS2 → MY-LIVO IMU/INS/LiDAR 审计与修正说明

日期：2026-08-11

## 1. 结论

1. 当前 ConchPilot 6.1 RTF 的雷达载荷不是仓库内旧 ARXML 描述的
   `SinglePoint{float intensity,uint32 ring,uint16 column,double timestamp}`，而是
   20 字节紧凑点：`float x/y/z + uint8 intensity/ring + uint16 column +
   uint16 time-offset + 2 字节结构尾部填充`。该结论同时由最新驱动 ARXML、
   四种雷达驱动的赋值代码和当前 RTF 实包完整解码证明，不依赖旧 SLAM 猜测。
2. 当前 RTF 实包的消息头是约晚于扫描参考时刻 100 ms 的完成时刻；另有
   `point_timestamp_start`（首点绝对时刻），每点偏移刻度为 10 us。新版 MCAP 应把
   `header.stamp` 写成首个保留点时刻，把逐点字段写成相对 header 的秒数。
3. 旧 MCAP 把约 `1.7859e9 s` 的 Unix 绝对秒写进 `float32`，该数量级的
   相邻可表示值相差约 128 s，帧内 0.1 s 时间全部消失。这个信息不能从旧
   MCAP 无损恢复，必须从 RTF 重新转包。
4. RTF 消息按完成/到达顺序出现，而规范化后的 MCAP record time 是采样
   时刻，不能边读边直接写。转换器现用磁盘暂存消息，并在结束时按 record
   time 稳定排序；1 秒实包的物理顺序回退由 28 次降为 0 次。
5. `/imu_data` 应使用 `f_angle_rate_raw_*` 和 `f_accel_raw_*`，撤销车端
   FRD 兼容换轴并转 SI；raw 加速度已含完整重力响应，不能再加一个固定 g。
6. 组合导航结果使用独立标准话题。Odometry 平移严格保留
   `[st_point_3d.x, st_point_3d.y, f_pos_alt]`，其物理参考点标为
   `vehicle_rear_axle_rfu`；LIVO 再按标定杆臂转换到 IMU 中心。

## 2. 当前 RTF 雷达结构是如何核实的

### 2.1 旧定义确实不匹配当前包

旧生成定义位于：

- `/home/project/conchpilot2.0/arxml_610/generated/includes/impl_type_singlepoint.h`
- `/home/project/conchpilot2.0/arxml_610/generated/includes/impl_type_tstdriverlidarmsg.h`

它描述 32 字节左右的点和绝对 `double timestamp`。用该类型解当前 `_549`
RTF，`st_data.size()` 为 0；用紧凑布局解码时，DDS 解码器消费字节数与 RTF
载荷字节数完全相等。首帧前雷达为：

```text
payload_bytes       = 707586
decoded_bytes       = 707586
point_count         = 35377
20 * point_count    = 707540
固定头/序列开销     = 46 bytes
```

所以 20 字节点布局不是依据旧 SLAM 源码猜出来的。

### 2.2 最新驱动和 ARXML 的直接证据

用户给出的 `/home/lhx/docker/conchpilot2.0-develop_project_6.0.2` 在本机不存在；
同名完整工程实际位于
`/home/project/conchpilot2.0-develop_project_6.0.2`。以下均引用该最新工程：

- `arxml/610/common/data_type/mdc_data_type.arxml:447-492` 明确定义
  `SinglePoint = float x/y/z + uint8 intensity/ring + uint16 column +
  uint16 timestamp`；C++ plane 对象因 4 字节对齐带 2 字节尾部填充，实包每点
  恰为 20 字节。
- `driver_lidar_service_interface.arxml:70-76` 在消息头和点数组之间定义
  `double point_timestamp_start`。
- Hesai 驱动 `hesai_driver_application.cpp:35-47,145-169` 明确令
  `header = first_point_time + 0.1 s`、`point_timestamp_start = first_point_time`、
  `point.timestamp = (point_time-first_point_time)*100000`。
- Ouster 驱动 `ouster_driver_application.cpp:188-233` 同样令 header 比首点晚
  100 ms，并以 `(timestamp[v]-timestamp[0])/10000 ns` 生成 10 us 计数。
- Robosense 和 Inno 驱动分别在
  `robosense_driver_application.cpp:147-158`、
  `inno_driver_application.cpp:109-126` 设置同一语义。
- 最新定位消费者 `localization_application.cpp:2418` 直接使用
  `point_timestamp_start + single_point.timestamp * 1e-5` 还原逐点绝对时间。

因此字段含义是确定的：消息 header 是发送/扫描完成侧时间，不能作为首点时间；
`point_timestamp_start` 才是首点绝对秒，逐点 `timestamp` 是无符号 16 位、
单位 10 us 的相对计数。转换器此前将末字段声明为 `uint32` 虽因小端平台尾部
填充为零而得到了相同数值，但类型不严谨；现已精确改为 `uint16`，并保留
`sizeof(point)==20` 静态断言和完整载荷校验。

### 2.3 对完整 30 秒、四路共 1200 帧的独立实包扫描

扫描对象：

`Perception_wuhu_29_ConchPilot6.1_2026.07.18_V6.1.1_hotfix01_2026-08-05-14-10-01_549.bag`

| 雷达 | 帧数/完整解码 | 每帧点数 | header-point_timestamp_start | 10 us 换算后的点跨度 |
|---|---:|---:|---:|---:|
| back | 300/300 | 34023–38583 | 99.939–100.106 ms | 99.930–100.100 ms |
| front | 300/300 | 31436–38608 | 固定 99.999905 ms | 51.950–100.330 ms |
| front_left | 300/300 | 33384–37750 | 99.944–100.049 ms | 99.920–100.040 ms |
| front_right | 300/300 | 27596–35372 | 99.956–100.031 ms | 99.930–100.010 ms |

所有 1200 帧的首点偏移都是该帧最小偏移，末点都是最大偏移。部分环形雷达
中间点按 ring/column 交织，偏移不保证按序单调，所以不能用“点数组下标线性
铺满 100 ms”替代真实偏移。10 us 刻度使三路完整扫描的最大偏移与约 100 ms
帧周期闭合；1 us 或 100 us 均无法闭合。

首帧前雷达的精确值为：

```text
RTF header                 1785910201.0007679
point_timestamp_start      1785910200.9007680
header - point start       0.0999999046 s
point offset min/max       0 / 5195 ticks
实际保留点跨度              0.05195 s
```

### 2.4 旧公司 SLAM 代码的正确定位

早期工程可读取的副本是 `/home/project/conchpilot2.0`。其中
`localization_application.cpp:1955-2017` 遍历每个旧式
`SinglePoint.timestamp`，取最小/最大点时刻，并令
`curvature=point.timestamp-min_timestamp`；`2046-2048` 再把点云头设为最小
点时刻并单独保存结束时刻。`lio_imu_process.cpp:187-219` 用 curvature 做逐点
去畸变。这证明算法需要“扫描起点 + 每点相对时间”，但不证明当前 RTF 仍是
旧 `double timestamp` 布局。

## 3. GroundExtractor 的 LiDAR 修正

实现位于 `components/rtfbag_converter/clip_converter.cpp`：

- 92–175：按最新 ARXML 定义实包匹配的 20 字节紧凑 DDS 布局，其中逐点
  时间为 `uint16` 10 us 计数；
- 621–740：要求 DDS 恰好消费完整载荷，并逐帧校验有限坐标、时钟先后关系、
  最大帧长及扫描末点不能明显晚于完成时刻；结构错位或时钟损坏立即失败；
- 两种历史布局都会独立执行“完整消费载荷 + 本布局字段/时间语义”校验，并
  优先采用最新 ARXML 的紧凑布局。旧反序列化器即使碰巧产生非空点数组，也
  不再能据此把 6.1 帧误判成 ConchPilot5；
- 707–747：紧凑格式取 `point_timestamp_start + min_offset*1e-5`；旧标准格式则取
  所有绝对 `double timestamp` 的最小/最大值；
- 785–803：输出每点相对首点秒数；
- ROS2 `PointCloud2.header.stamp` 和 MCAP record time 均为扫描首点时刻。
- MCAP 消息先写入同目录临时暂存文件，完成后按 record time 和原始同时间
  顺序稳定归并，避免无消息索引的播放器按文件顺序读到时间倒退；提交成功后
  临时文件自动删除。转换期间应预留约一份未压缩 MCAP 消息量的额外磁盘空间。

当前轻量写入器生成的是 MCAP 规范允许的无 Chunk Message Index 文件，
`rosbag2_storage_mcap` 会提示回退到文件顺序。该提示影响随机定位性能，不再
影响播放时间正确性，因为物理文件顺序已经严格按 record time 排好；本次没有
为消除一条性能提示而引入 ROS MCAP 插件运行时依赖。

ROS 点字段保持：

```text
x/y/z/intensity : float32
ring            : uint32
timestamp       : float32 relative seconds from header.stamp
point_step      : 24 bytes
```

`float32` 在 0–0.1 s 相对范围足以精确保存 10 us 刻度；问题只发生在把 Unix
绝对秒塞入 `float32` 时。

同一帧新旧结果：

| 项目 | 旧 MCAP/当前磁盘过渡包 | 新转换器 |
|---|---:|---:|
| header/record time | 1785910201.000767946 | 1785910200.900768000 |
| 第一点 timestamp | 1785910144.0 | 0.0 |
| 最后点 timestamp | 1785910144.0 | 0.0519500002 |

当前 `/home/project/data/haibo/wuhu_livo/ros2bag` 是过渡包：IMU 已更新，但
LiDAR 仍是上表旧格式。因此必须用当前转换器重新生成，才能得到精确点时。

## 4. IMU 的真实字段链路

车端 `cgi.cpp:194-205` 的 `ACCEL_VEHILCE_ID` 和 `cgi.cpp:235-243` 的
`ACCEL_RAW_ID` 是两个独立 CAN ID。仓库内没有一段程序把 raw 比力计算成
vehicle 加速度，也没有设备固件可说明 CGI-610 内部滤波算法。因此不能声称
“本仓库把 raw 融合成 vehicle”，更不能用 vehicle 通道反推 raw 通道。

车端对 raw 的已知操作只有：

```text
stored_FRD_accel = [native_RFU_y, native_RFU_x, -native_RFU_z] * 0.0001 * 9.806
stored_FRD_gyro  = [native_RFU_y, native_RFU_x, -native_RFU_z] * 0.01 deg/s
```

GroundExtractor 执行逆变换：

```text
ROS RFU accel = [stored_y, stored_x, -stored_z]                 m/s^2
ROS RFU gyro  = [stored_y, stored_x, -stored_z] * pi/180       rad/s
```

这与公司 LIO 的 `lio_odometry.cpp:1026-1032` 完全一致。时间戳
`1785910200769999872` 的实包值为：

```text
rtfbag stored raw accel = [-0.2127902, 0.2422082, -9.7952137]
new ROS RFU accel       = [ 0.2422082,-0.2127902,  9.7952137]
old vehicle-channel ROS = [-0.1098272,-0.0333404,  0.1108078]
```

raw 静态模长约为 g，z 的重力响应未被删除；固定再加 9.806 会重复加重力。
旧/新 xy 相差零点几，说明它们来自不同 CAN 通道，而不是同一数据漏做换轴。

`tstDriverImuMsg` 有位置、速度、姿态 sigma，但没有 raw 陀螺或加速度测量
sigma/covariance。因此：姿态 sigma 有效时转为 `rad²`；角速度和线加速度
covariance 全零表示来源未提供，而不是人为认定传感器方差为零。

## 5. RTK/INS 话题与参考点

`event_map_topic.yaml` 现在显式声明全部派生产物：

- `imu_data/navsat_fix`：经纬高与位置 sigma；
- `imu_data/odometry`：局部位姿、速度与位姿 covariance；
- `imu_data/ins_status`：定位模式、卫星数、标量速度及速度 sigma；
- `midrange_camera/ffmpeg`：编码相机实际 MCAP 话题。

转换器会校验角色、类型、完整性和话题唯一性；缺少派生声明会直接失败。
Odometry 始终保持：

```text
header.frame_id                 = ins_local_enu
child_frame_id                  = vehicle_rear_axle_rfu
pose.position.x/y/z             = st_point_3d.x / st_point_3d.y / f_pos_alt
```

没有在转包器中擅自改变平移。LIVO 使用标定：

```text
l_imu_to_rear = [0.579,2.995,1.006] + [0.325,-7.674,-2.705]
              = [0.904,-4.679,-1.699] m
p_world_imu   = p_world_rear - R_world_rear * l_imu_to_rear
```

LiDAR/相机外参也同步改到 IMU 中心，保证状态、传感器量和参考轨迹在同一物理点。

## 6. 两个 MY-LIVO 的核查和修改

### MY-LIVO1.0

原项目已经使用标准 `/imu_data` 和独立 `/imu_data/odometry`，但仍把新包点时
按 100 ms 线性重建，且后轴到 IMU 转换默认关闭。补丁改为：

- 优先直接使用相对秒点时；
- 新包 header 不再减 100 ms；
- 后轴杆臂默认启用；
- 校验标准/旧兼容 Odometry frame 后再做杆臂变换。

### MY-LIVO2.0

原 `MY-LIVO111` 仍从 Imu quaternion/covariance 解析旧伪装 INS 字段，并对
加速度换轴、丢弃 z 动态、再次补重力。补丁改为：

- `/imu_data` 使用 identity 轴、`rad/s`、三轴 raw specific force、不补 g；
- 独立订阅 `/imu_data/odometry`，使用标准四元数与位置；
- 统一转换后轴位姿和传感器外参到 IMU 中心；
- 删除重复的零 `imu_to_antenna_m`（YAML 后值覆盖前值会使杆臂失效）；
- 使用真实逐点相对时间。

两个项目都兼容磁盘上现有过渡包：若点时是巨大绝对 `float32`，会自动把帧头
按旧结束时刻减一个扫描周期并用点序退化估算；若 Odometry 仍误标
`imu_link_rfu`，会警告后按后轴处理。该兼容路径不能恢复已丢失的真实点偏移，
只用于重新转包前临时运行。

## 7. 验证结果

- GroundExtractor 干净临时构建通过；`rtfbag_imu_normalizer_tests` 通过；
- 新转换器运行时检查通过，配置列出 10 个显式话题；
- 1 秒实包：40 帧 LiDAR、101 IMU、各 101 条三类 INS 派生消息，共 444 条；
- 同一 1 秒包在物理 MCAP 顺序中 444 条 record time 严格非递减，回退 0 次；
- 用户报告曾在 `_551` 中途触发
  `ConchPilot5 标准雷达逐点时间与帧头不在同一时间包络`。根因是旧布局
  反序列化器对某个 6.1 载荷碰巧解析出非空数组，旧判定没有检查其是否完整、
  合法。修正后完整 30 秒 `_551` 实测：四路 LiDAR 各 300 帧，共 1200 帧、
  34,568,878 点、0 空帧，全部识别为 6.1 紧凑布局；3000 条 IMU 及各 3000 条
  三类 INS 派生消息全部生成，MCAP 共 13,200 条且 record time 回退 0 次；
- 新前雷达首帧：header `1785910200.900768000`、点时
  `0 ... 0.0519500002 s`；
- 新 IMU 对应帧 `[0.2422082,-0.2127902,9.7952137] m/s²`；
- 新 Odometry `ins_local_enu -> vehicle_rear_axle_rfu`，平移
  `[-65.7025986,-279.9814148,45.1920013]`；
- 1 秒相机实包产生 31 条 `midrange_camera/ffmpeg`，配置与 MCAP 一致；
- MY-LIVO1.0 临时副本完整编译通过；
- MY-LIVO2.0 临时副本完整编译通过，`reference_frame_conversion_test` 通过；
- 两个项目 launch Python 语法检查通过。

## 8. 目录改名与部署限制

当前执行环境只允许写 `/home/project/groundextractor_1` 和 `/tmp`，不能写
`/home/project`，所以未伪称已经完成两个原目录的改名或原地修改。经过实际
编译验证的修改已制作为补丁：

- `livo_migration/MY-LIVO1.0.patch`
- `livo_migration/MY-LIVO2.0.patch`
- `livo_migration/MY-LIVO2.0_README.md`
- `livo_migration/MY-LIVO2.0_DELETE_MANIFEST.txt`

在具有 `/home/project` 写权限的环境中执行：

```bash
mv /home/project/MY-LIVO /home/project/MY-LIVO1.0
patch -d /home/project/MY-LIVO1.0 -p1 \
  < /home/project/groundextractor_1/livo_migration/MY-LIVO1.0.patch

mv /home/project/MY-LIVO111 /home/project/MY-LIVO2.0
patch -d /home/project/MY-LIVO2.0 -p1 \
  < /home/project/groundextractor_1/livo_migration/MY-LIVO2.0.patch
cp /home/project/groundextractor_1/livo_migration/MY-LIVO2.0_README.md \
  /home/project/MY-LIVO2.0/README.md
```

补丁均已对当前两个源目录执行 `patch --dry-run`。删除清单只列出文档和构建/
运行产物；应在改名、补丁和构建通过后再按清单逐项删除。

重新生成精确点时 MCAP 时应写到新目录，核查后再替换过渡包：

```bash
cd /home/project/groundextractor_1
./rtf2ros.sh \
  --output /home/project/data/haibo/wuhu_livo/data_clip_new \
  --mcap-output /home/project/data/haibo/wuhu_livo/ros2bag_new \
  --workers 1 -- /home/project/data/haibo/wuhu_livo/rtfbag
```
