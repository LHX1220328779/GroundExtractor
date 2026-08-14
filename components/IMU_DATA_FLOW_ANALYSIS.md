# CGI-610 IMU 数据全链路、旧/新 MCAP 差异与重力说明

## 1. 先给出明确结论

1. 在已检查的 `/home/project/conchpilot2.0` 源码中，**不存在“把 raw 原始比力计算成 `ACCEL_VEHILCE_ID` 车辆加速度”的程序或函数**。CGI-610 组合导航设备通过两个独立 CAN ID 发送两路加速度：`0x322` 是 raw 通道，`0x329` 是 vehicle 通道。车端驱动只分别解包、换轴、改符号和换单位。
2. 因此，之前把 `f_accel_x/y/z` 简称为“由车端融合得到的车辆加速度”不够严谨。准确说法是：**它是 CGI-610 设备直接提供的车辆坐标系加速度通道**。样例数据高度符合“该通道近似去除了姿态投影重力”的模型，但设备到底使用了什么融合、滤波、标定或补偿算法，本仓库没有固件或接口说明，不能凭源码下结论。
3. raw 加速度最初解包到 `st_accel_raw.accel_raw_x/y/z`，随后车端存入 `st_driver_imu_msg.f_accel_raw_x/y/z`。当前 rtfbag 转换器确实直接读取后者，完全不读取 `f_accel_x/y/z` 来生成 ROS `linear_acceleration`。
4. 当前转换不是“拿旧 MCAP 的加速度交换 xy、翻转 z、补重力”。它是从 rtfbag 中的另一组 raw 字段重新生成：

   ```text
   new_rfu = [f_accel_raw_y, f_accel_raw_x, -f_accel_raw_z]
   ```

   对时间戳 `1785910200769999872`，rtfbag raw 字段为 `[-0.212790, 0.242208, -9.795214]`，严格得到新 MCAP `[0.242208, -0.212790, 9.795214]`，没有额外补 `9.8`。
5. 旧 MCAP 的 `[-0.109827, -0.033340, 0.110808]` 与同帧 rtfbag 的 **vehicle 字段**逐项相等。它与 raw 是两个来源，不能拿旧值直接反推新值。
6. 你看到 x、y 相差零点几并不等于换轴代码错误。把旧值先恢复到与新值相同的 RFU 坐标后，同帧差值为 `[0.275549, -0.102963, 9.906021]`。该帧 roll 为 `-1.33°`、pitch 为 `-0.81°`，重力在 RFU 三轴上的投影为 `[0.227605, -0.138587, 9.802379] m/s²`。所以重力并非只影响 z；一度左右的安装/车身倾角就会在水平轴产生约 `0.17 m/s²` 的分量。
7. `tstDriverImuMsg` 没有陀螺仪或加速度计的 sigma/covariance 字段。三个样例包共 8999 帧中，已有的姿态、位置、速度 sigma 也全部为零。因此新 MCAP 的角速度和线加速度协方差全零表示“源数据未提供”，不是覆盖了原本的非零值。

以下内容把源码事实、实包测量和不能确定的部分分开说明。

## 2. 端到端数据流

```text
CGI-610 设备内部
  ├─ CAN 0x322: AccelIMURaw ──> st_accel_raw ──> f_accel_raw_* ──┐
  ├─ CAN 0x329: AccelVehicle ─> st_accel_vehicle -> f_accel_* ───┤
  ├─ CAN 0x321: AngRateRaw ───> st_ang_rate_raw -> f_angle_rate_raw_*
  └─ CAN 0x32C: AngRateVehicle -> st_angle_rate -> f_angle_rate_* │
                                                                  v
                         同一个 tstDriverImuMsg 快照 -> AP/DDS Event
                                                                  v
                                rtfbag record 原样记录该 Event
                                                                  v
                  rtfbag_converter 反序列化为 message
                    ├─ IMU.csv: UTC、INS 姿态、位置
                    └─ ROS Imu: 只选 raw 加速度和 raw 角速度
                               -> 恢复 RFU、角速度转 rad/s
                               -> ROS2 MCAP /imu_data
```

这里最重要的是：raw 和 vehicle 是两条**并行输入链路**，不是本驱动中的前后处理关系。

## 3. CGI 驱动到底接收了什么

### 3.1 四个 CAN ID 是相互独立的

[cgi_config.h](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi_config.h:17) 定义了：

| CAN ID | 宏 | 驱动中的含义 | 解包临时变量 | 最终消息字段 |
|---|---|---|---|---|
| `0x321` | `ANG_RATE_RAW_ID` | raw 角速度 | `st_ang_rate_raw` | `f_angle_rate_raw_x/y/z` |
| `0x322` | `ACCEL_RAW_ID` | raw 加速度 | `st_accel_raw` | `f_accel_raw_x/y/z` |
| `0x329` | `ACCEL_VEHILCE_ID` | vehicle 加速度 | `st_accel_vehicle` | `f_accel_x/y/z` |
| `0x32C` | `ANG_RATE_VEHICLE_ID` | vehicle 角速度 | `st_angle_rate` | `f_angle_rate_x/y/z` |

`VEHILCE` 是源代码中的拼写，实际就是 vehicle。四个不同结构体可在 [cgi.h](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi.h:146) 看到；聚合消息 `st_driver_imu_msg` 在同文件 [第 226 行](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi.h:226)。

### 3.2 解包函数没有融合、滤波或重力处理

CAN 回调在 [cgi.cpp](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi.cpp:95) 按 `element.canId` 进入不同 `case`。

文件内还有面向 `canfd_frame` 的另一套入口 [cgi.cpp:298](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi.cpp:298)；其 vehicle、raw 加速度和 raw 角速度分支位于第 449—497 行，执行的公式与上面的 `ElementS` 入口逐字相同。无论运行配置进入哪一个接收入口，都没有额外的 raw→vehicle 计算。

- vehicle 加速度解包函数位于 [cgi_610.c:631](/home/project/conchpilot2.0/utils/cgi_tools/src/cgi_610.c:631)。
- raw 加速度解包函数位于 [cgi_610.c:1488](/home/project/conchpilot2.0/utils/cgi_tools/src/cgi_610.c:1488)。
- raw 角速度解包函数位于 [cgi_610.c:1613](/home/project/conchpilot2.0/utils/cgi_tools/src/cgi_610.c:1613)。

这些函数只做三件事：从 8 字节 CAN payload 中取位、将三个 20 位数做符号扩展、写入 `int32_t` 成员。函数内没有 raw/vehicle 互相引用，没有姿态输入，也没有滤波器、重力常量、积分或标定矩阵。

这也是为什么不能指出一个“车端 raw 转 vehicle 的核心函数”：**这个函数在当前工程中根本不存在**。如果 vehicle 通道确实由 raw、GNSS、姿态等融合产生，那么计算发生在 CGI-610 设备固件内部，发生在 CAN 数据进入 ConchPilot 之前。

## 4. 车端真正执行的数值变换

### 4.1 raw 加速度

源码核心是 [cgi.cpp:235](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi.cpp:235)：

```cpp
cgi_610_accel_imu_raw_unpack(&st_accel_raw, &(element.data[0]), 8);
st_driver_imu_msg.f_accel_raw_x =
    st_accel_raw.accel_raw_y * 0.0001 * 9.806;
st_driver_imu_msg.f_accel_raw_y =
    st_accel_raw.accel_raw_x * 0.0001 * 9.806;
st_driver_imu_msg.f_accel_raw_z =
    -st_accel_raw.accel_raw_z * 0.0001 * 9.806;
```

设 CGI-610 原生三轴为：

```text
H = [Hx, Hy, Hz] = [x右, y前, z上]
```

每个整数单位是 `0.0001 g`。车端存入 rtfbag 前改成兼容戴世的：

```text
D = [Dx, Dy, Dz] = [x前, y右, z下]
D = 0.0001 * 9.806 * [Hy, Hx, -Hz]   (m/s²)
```

因此车端只做了：

1. x、y 交换；
2. z 取反；
3. `g` 换算为 `m/s²`。

它没有删除 z 数据，也没有在这里减去重力。

### 4.2 vehicle 加速度

独立的 [cgi.cpp:194](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi.cpp:194) 对 CAN `0x329` 执行完全相同的坐标和单位改写：

```cpp
cgi_610_accel_vehicle_unpack(&st_accel_vehicle, &(element.data[0]), 8);
st_driver_imu_msg.f_accel_x =
    st_accel_vehicle.accel_y * 0.0001 * 9.806;
st_driver_imu_msg.f_accel_y =
    st_accel_vehicle.accel_x * 0.0001 * 9.806;
st_driver_imu_msg.f_accel_z =
    -st_accel_vehicle.accel_z * 0.0001 * 9.806;
```

注意它的输入是 `st_accel_vehicle`，不是 `st_accel_raw`。这段代码不能证明 vehicle 数据是否融合、如何去重力，只能证明驱动收到设备已生成的 vehicle 数值后进行了换轴和换单位。

### 4.3 raw 角速度

[cgi.cpp:225](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi.cpp:225) 的公式为：

```text
stored_raw_gyro_deg_s = 0.01 * [native_y, native_x, -native_z]
```

单位在 rtfbag 中仍是 `deg/s`。当前转换器随后再乘 `π/180`，得到 ROS 要求的 `rad/s`。

### 4.4 vehicle 角速度的一个特别注意点

[cgi.cpp:217](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi.cpp:217) 对 `ANG_RATE_VEHICLE_ID` 只乘 `0.01`，没有像 raw 分支那样交换 xy 或翻转 z，旁边也没有坐标注释。因此仅凭这份代码不能可靠声明该 CAN 帧原始轴定义。当前 MCAP 不使用该通道，避免了把未证实的轴约定带入 SLAM。

## 5. 这些字段怎样进入 rtfbag

驱动不是每收到一个加速度 CAN 帧就发布一次消息，而是持续更新静态聚合对象 `st_driver_imu_msg`。收到 `DATE_TIME_ID` 时，[cgi.cpp:121](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi.cpp:121) 写入时间字段，并在 [第 143—146 行](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi.cpp:143) 把当时整个对象的快照压入队列。

[imu.cpp:170](/home/project/conchpilot2.0/modules/driver/imu/src/imu.cpp:170) 的发布线程从队列取出 `tstDriverImuMsg`，调用 `EventSend` 发到 AP/DDS 服务。车端录包脚本 [Sensor_record.sh](/home/project/conchpilot2.0/shell_files/record/Sensor_record.sh:2) 让 `rtfbag record` 订阅这个 IMU Event。

所以 rtfbag 中保存的是车端已经换轴、改符号、换单位后的 `tstDriverImuMsg`，但 raw 和 vehicle 两组字段都仍然存在。rtfbag 录制环节没有再次计算加速度。

另一个细节是：各 CAN ID 分别更新同一个聚合对象，时间帧触发快照。rtfbag 内没有四个 CAN 帧各自的原始接收时间，因而离线阶段无法证明同一条 `tstDriverImuMsg` 内的 raw、vehicle 和姿态是否来自严格同一采样时刻；这是一项数据格式限制，不把它武断认定为本次差值的原因。

## 6. raw 数据到底存在哪些变量中

raw 加速度有三个层级：

| 阶段 | 变量 | 坐标/单位 | 生命周期 |
|---|---|---|---|
| CAN 解包后 | `st_accel_raw.accel_raw_x/y/z` | CGI 原生 RFU，整数，`0.0001 g/count` | 驱动内部临时结构体 |
| AP 消息及 rtfbag | `st_driver_imu_msg.f_accel_raw_x/y/z` | 兼容戴世的 FRD，`m/s²` | 被序列化保存 |
| 转包反序列化后 | `message.f_accel_raw_x/y/z` | 与 rtfbag 完全相同的 FRD，`m/s²` | 转换器内存 |
| 新 ROS Imu | `linear_acceleration.x/y/z` | 恢复 CGI 原生 RFU，`m/s²` | MCAP 输出 |

raw 角速度同理：

```text
st_ang_rate_raw.ang_rate_raw_*       原生 RFU 整数
    -> st_driver_imu_msg.f_angle_rate_raw_*   FRD, deg/s
    -> message.f_angle_rate_raw_*             FRD, deg/s
    -> angular_velocity                       RFU, rad/s
```

`tstDriverImuMsg` 的完整字段布局可见 [impl_type_tstdriverimumsg.h](/home/project/groundextractor_1/components/rtfbag_converter/vendor/generated/impl_type_tstdriverimumsg.h:17)。raw 与非 raw 字段是同时存在的六加六个独立浮点数，不是共用同一块变量。

## 7. 当前转换器是否绕过了 vehicle 通道

答案是**是**，而且是显式绕过。

[clip_converter.cpp:873](/home/project/groundextractor_1/components/rtfbag_converter/clip_converter.cpp:873) 先把 Event 反序列化为 `message`。生成 ROS IMU 时，[第 933 行](/home/project/groundextractor_1/components/rtfbag_converter/clip_converter.cpp:933) 只传入：

```cpp
message.f_angle_rate_raw_x/y/z
message.f_accel_raw_x/y/z
```

没有传入 `message.f_angle_rate_x/y/z` 或 `message.f_accel_x/y/z`。

[imu_normalizer.hpp:106](/home/project/groundextractor_1/components/rtfbag_converter/imu_normalizer.hpp:106) 撤销车端对 raw 的 RFU→FRD 改写：

```text
ROS acceleration RFU = [stored_raw_y, stored_raw_x, -stored_raw_z]
ROS gyro RFU         = [stored_raw_y, stored_raw_x, -stored_raw_z] * π/180
```

这个映射不是猜测。车端自己的 SLAM/LIO 路径 [lio_odometry.cpp:1026](/home/project/conchpilot2.0/modules/localization/src/odometry/lio_odometry.cpp:1026) 消费 raw 字段时使用了同一组 `x=y、y=x、z=-z` 公式。当前转换器只是把该既有消费逻辑移到离线转包阶段。

新 MCAP 使用 `frame_id=imu_link_rfu`，明确表示 `x右、y前、z上`。ROS 消息允许传感器拥有自己的坐标系；如果某个下游 SLAM 强制要求常见的车体 FLU（x前、y左、z上），应通过静态 TF 表达 `imu_link_rfu -> base_link`，或显式再转换：

```text
FLU = [RFU_y, -RFU_x, RFU_z]
```

不能把 RFU 数值直接标成 `base_link`，否则才会造成真正的轴语义错误。

## 8. 为什么不再给 z 固定补一个重力

以目标时间戳为例，rtfbag 的 raw FRD 是：

```text
[-0.212790206, 0.242208198, -9.795213699] m/s²
```

撤销车端换轴后得到 RFU：

```text
[0.242208198, -0.212790206, 9.795213699] m/s²
```

z 已经接近 `+g`。如果再固定加 `9.806`，z 会接近 `19.60 m/s²`，反而重复加入重力。

更严格地说，加速度计测得的是比力。若导航世界系为 ENU，静止时重力向下，而 RFU 加速度计的静止响应向上。车体有倾角时，这个响应在三轴都有分量，不是 `[0,0,g]`。按照本工程姿态旋转 `Rz(-heading) * Ry(roll) * Rx(pitch)`，重力响应在 RFU 中为：

```text
g_body = 9.806 * [-sin(roll), cos(roll)*sin(pitch),
                  cos(roll)*cos(pitch)]
```

因此不能只操作 z；必须考虑 roll 和 pitch。

## 9. 时间戳 1785910200769999872 的逐层核对

### 9.1 rtfbag、旧 MCAP、新 MCAP

| 数据 | x | y | z | 坐标/来源 |
|---|---:|---:|---:|---|
| rtfbag vehicle 字段 | -0.109827198 | -0.033340398 | 0.110807799 | 存储 FRD，CAN `0x329` |
| 旧 MCAP | -0.109827198 | -0.033340398 | 0.110807799 | 与上一行逐项相等 |
| rtfbag raw 字段 | -0.212790206 | 0.242208198 | -9.795213699 | 存储 FRD，CAN `0x322` |
| 新 MCAP | 0.242208198 | -0.212790206 | 9.795213699 | raw 恢复为 RFU |

新 MCAP 的每一项都能由 rtfbag raw 字段直接验证：

```text
new.x = raw_stored.y  =  0.242208198
new.y = raw_stored.x  = -0.212790206
new.z = -raw_stored.z =  9.795213699
```

所以“交换 xy、z 取反”实际完全成立；错误在于把旧 MCAP 的 vehicle 数值误当成了 raw 输入。

### 9.2 先统一坐标再比较

旧 MCAP 保存的是存储 FRD 数值，新 MCAP 是 RFU。先把旧 vehicle 数据也恢复到 RFU：

```text
vehicle_rfu = [old.y, old.x, -old.z]
            = [-0.033340398, -0.109827198, -0.110807799]

raw_rfu - vehicle_rfu
            = [0.275548596, -0.102963008, 9.906021498]
```

该帧姿态是：

```text
pitch = -0.81°, roll = -1.33°, heading = 55.46°
```

heading 不改变重力在传感器本体轴上的投影。代入上一节公式：

```text
g_body = [0.227605057, -0.138587095, 9.802378566]
```

若仅作为数据检验，假设 vehicle 通道近似表示不含重力响应的车辆加速度，则：

```text
vehicle_rfu + g_body
  = [0.194264659, -0.248414293, 9.691570767]

raw_rfu - (vehicle_rfu + g_body)
  = [0.047943539, 0.035624087, 0.103642932]
```

这说明本帧中 x、y 的主要差异与倾角造成的重力水平分量一致。它也说明“只在 z 加一个固定重力”的模型是不对的。

最后一行仍有约 `[0.048, 0.036, 0.104] m/s²` 的残差。源码没有足够信息把它唯一归因于零偏、标定、滤波、杆臂或采样不同步中的任何一种，因此本文不做这种猜测。

## 10. 整个 _549 包的差值统计

对源 rtfbag 的 2999 条 IMU Event 逐条反序列化，并在统一 RFU 坐标下比较。下表的 `p50`、`p95`、`max` 都是绝对值统计，单位为 `m/s²`。

### 10.1 raw 与 vehicle 直接在相同 RFU 下相减

| 轴 | 平均绝对差 | RMS | p50 | p95 | max |
|---|---:|---:|---:|---:|---:|
| x（右） | 0.2584 | 0.2896 | 0.2706 | 0.4452 | 0.6560 |
| y（前） | 0.1425 | 0.1863 | 0.1059 | 0.4158 | 0.5668 |
| z（上） | 9.9021 | 9.9021 | 9.9031 | 9.9099 | 9.9207 |

因此你看到 x、y 差零点几在这 30 秒数据中是持续存在的，不是单帧异常。

### 10.2 减去姿态投影重力后的模型残差

检验模型为：

```text
residual = raw_rfu - (vehicle_rfu + g_body)
```

| 轴 | 平均绝对残差 | RMS | p50 | p95 | max |
|---|---:|---:|---:|---:|---:|
| x（右） | 0.0463 | 0.0471 | 0.0465 | 0.0533 | 0.3674 |
| y（前） | 0.0362 | 0.0370 | 0.0362 | 0.0492 | 0.0680 |
| z（上） | 0.1019 | 0.1024 | 0.1023 | 0.1083 | 0.4552 |

另外，raw 三轴模长的中位数为 `9.9042 m/s²`，vehicle 三轴模长中位数为 `0.9549 m/s²`。这些实包结果强烈支持：

- raw 通道包含重力响应；
- vehicle 通道与“去掉姿态投影重力后的运动加速度”很接近；
- 水平轴零点几的差异主要是重力因车体倾斜投影到 x、y；
- 小的稳定残差真实存在，但现有源码无法给出其设备内部成因。

这是一项**数据模型验证**，不是找到了设备固件中的 raw→vehicle 算法。两者必须区分。

## 11. 角速度怎样处理

目标帧 rtfbag raw 角速度 FRD 为：

```text
[-0.12, -0.02, 0.13] deg/s
```

当前转换器先恢复 RFU，再转 SI：

```text
RFU deg/s = [-0.02, -0.12, -0.13]
RFU rad/s = [-0.000349066, -0.002094395, -0.002268928]
```

这与车端 LIO 的字段映射一致。vehicle 角速度同帧为 `[-0.13, -0.11, -0.11] deg/s`，但由于它来自 CAN `0x32C` 且驱动没有给出可靠轴注释，当前转换器不使用它。

## 12. 姿态、时间与协方差

### 12.1 姿态

ROS `orientation` 不是对角速度积分得到的，而是直接使用组合导航消息中的 `pitch`、`roll`、`heading`，按：

```text
R_world_sensor = Rz(-heading) * Ry(roll) * Rx(pitch)
```

转换为单位四元数。该逻辑在 [clip_converter.cpp:882](/home/project/groundextractor_1/components/rtfbag_converter/clip_converter.cpp:882) 和 [imu_normalizer.hpp:72](/home/project/groundextractor_1/components/rtfbag_converter/imu_normalizer.hpp:72)。

### 12.2 时间戳

车端消息同时含 `d_time` 和 GPS 日历字段。当前转包使用 `century/year/month/day/hour/minute/second + f_time_h_second` 生成 UTC Unix 纳秒，见 [clip_converter.cpp:891](/home/project/groundextractor_1/components/rtfbag_converter/clip_converter.cpp:891)，没有使用 `d_time`。目标值就是 `1785910200769999872`。

### 12.3 协方差

消息结构只含：

```text
f_pos_e_sigma, f_pos_n_sigma, f_pos_u_sigma
f_vel_sigma
f_angle_heading_sigma, f_angle_pitch_sigma, f_roll_sigma
```

它没有 `accel_sigma`、`gyro_sigma`、加速度协方差或角速度协方差。位置和速度 sigma 也不能冒充 IMU 测量协方差。

已逐帧检查三包：

| 包 | IMU 帧数 | 姿态 sigma 非零帧 | 位置 sigma 非零帧 | 速度 sigma 非零帧 |
|---|---:|---:|---:|---:|
| `_549` | 2999 | 0 | 0 | 0 |
| `_550` | 3000 | 0 | 0 | 0 |
| `_551` | 3000 | 0 | 0 | 0 |
| 合计 | 8999 | 0 | 0 | 0 |

当前实现的行为是：

- 若未来姿态 sigma 非零，将 degree 转 rad 后平方，写到 `orientation_covariance` 对角线；
- 当前三包的姿态 sigma 都是零，所以姿态协方差也是全零；
- `angular_velocity_covariance` 和 `linear_acceleration_covariance` 全零，因为源消息根本没有对应信息。

这不是“手动把原始非零协方差清零”。旧 MCAP 中曾出现的非零矩阵是把日期、状态、速度等不相关 payload 塞入 covariance，语义错误，不能保留。

## 13. 哪些是确定事实，哪些仍不能确定

### 源码能够确定

- raw/vehicle 加速度来自不同 CAN ID、不同解包结构体、不同消息字段；
- 解包函数只取位和符号扩展；
- raw 加速度在车端被交换 xy、翻转 z、从 g 换到 m/s²；
- raw 角速度在车端被交换 xy、翻转 z，并保留 deg/s；
- 时间 CAN 帧触发整个消息快照入队，DDS Event 被 rtfbag 记录；
- 当前转包只读取 raw 字段，并严格撤销车端轴变换；
- 源消息没有陀螺仪/加速度计 covariance。

### 实包能够确定

- 目标帧旧 MCAP 精确对应 rtfbag vehicle 字段；
- 目标帧新 MCAP 精确对应 rtfbag raw 字段的 xy 交换和 z 翻转；
- raw 的 z 已含约 `+g`，不能固定再加一次；
- 2999 帧中 raw/vehicle 差值与姿态投影重力高度一致；
- 三包 8999 帧中的已有 sigma 全为零。

### 当前资料不能确定

- CGI-610 固件用什么算法生成 `AccelVehicle`；
- 它是否以及如何使用 GNSS、轮速、姿态、杆臂补偿、滤波和零偏估计；
- raw 是否已在设备内部做过厂家标定或数字滤波；
- 模型残差约 `0.04/0.04/0.10 m/s²` 的唯一物理来源；
- 不同 CAN ID 在设备端的精确采样时刻和发布相位。

若必须回答这些设备内部问题，需要 CGI-610 的 CAN/ICD 文档中对 `AccelIMURaw`、`AccelVehicle` 的正式定义，或对应设备固件源码。ConchPilot 驱动本身无法提供这些答案。

## 14. 最终建议

对于需要自行进行 IMU 预积分、重力估计和状态估计的主流 SLAM，继续使用当前新 MCAP 的 raw 通道是正确方向：

- 不使用旧 MCAP 的 vehicle 加速度代替原始加速度计测量；
- 保留 raw 中已经存在的重力响应，不固定补 `9.8`；
- raw 角速度统一为 `rad/s`；
- 用 `imu_link_rfu` 明确当前三轴，并给要求 FLU 的 SLAM 配置正确静态 TF；
- 协方差未知时保持全零，不伪造数值；
- 不把旧、新 MCAP 的同名 x/y 直接相减，比较前先统一数据源和坐标系。

本次还同步修正了转换器源码和 README 中“驱动已经完成融合/去重力”的过度表述，改为区分“源码事实”和“样例数据支持的模型”。

## 15. RTK/INS 数据怎样进入新 MCAP

### 15.1 为什么不能塞进 `sensor_msgs/msg/Imu`

`tstDriverImuMsg` 名字虽然带有 `Imu`，实际同时承载原始 IMU 和组合导航
RTK/INS 结果。ROS 的 `sensor_msgs/msg/Imu` 只定义姿态、角速度、线加速度
以及这三类量的 covariance，没有经纬度、平移、线速度、卫星数或定位模式
字段。

因此不能把 RTK 数据继续塞到 `Imu` 的 covariance 中。那样既会破坏
covariance 的数学语义，也会令标准 SLAM/ROS 节点把经纬度、日期或状态值
误当成方差。当前实现保留 `imu_data` 作为规范 IMU，并为每条相同源 Event
以**完全相同的纳秒时间戳**派生三个标准 ROS2 话题：

| 输出话题 | ROS2 类型 | 用途 |
|---|---|---|
| `imu_data` | `sensor_msgs/msg/Imu` | raw 比力、raw 角速度和 INS 姿态 |
| `imu_data/navsat_fix` | `sensor_msgs/msg/NavSatFix` | 全球经纬高及位置精度 |
| `imu_data/odometry` | `nav_msgs/msg/Odometry` | 已有局部平面位姿和速度 |
| `imu_data/ins_status` | `diagnostic_msgs/msg/DiagnosticArray` | 厂商定位模式、卫星数、标量速度及速度 sigma |

这里没有引入项目私有消息类型，ROS2 环境只需标准的 `sensor_msgs`、
`nav_msgs` 和 `diagnostic_msgs` 即可解析和播放。

旧 MCAP 的 `metadata.yaml` 只有 `imu_data`，没有任何 NavSatFix 或
Odometry 话题，所以此前 RTK 位置确实没有以可用的 ROS 字段保留下来；
新输出增加上述三个同时间戳话题，不改变原 `imu_data` 话题名。

### 15.2 局部地图平移是不允许改变的契约

用户指定的原有地图平移规则在 CSV、`pose.json` 生成链路和新 Odometry 中
保持一致：

```text
map translation x = st_point_3d.x
map translation y = st_point_3d.y
map translation z = f_pos_alt
```

对应的 ROS 字段是：

```text
imu_data/odometry.pose.pose.position.x = message.st_point_3d.x
imu_data/odometry.pose.pose.position.y = message.st_point_3d.y
imu_data/odometry.pose.pose.position.z = message.f_pos_alt
```

实现见 [clip_converter.cpp:878](/home/project/groundextractor_1/components/rtfbag_converter/clip_converter.cpp:878)
和 [clip_converter.cpp:995](/home/project/groundextractor_1/components/rtfbag_converter/clip_converter.cpp:995)。

这个规则有两个容易混淆、但必须明确的细节：

1. 不从 `d_pos_lon/d_pos_lat` 在转包阶段重新投影 x/y。车端已经在
   [cgi.cpp:174](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi.cpp:174)
   调用 `vLongitudeLatitudeToPoint3D`，结果保存到 `st_point_3d`。
2. 不把 `st_point_3d.z` 写入地图 z。上游投影函数明确在
   [common_function.cpp:729](/home/project/conchpilot2.0/modules/common/planner/common_function.cpp:729)
   写 `x=East`、`y=North`、`z=0`；地图 z 始终使用融合高程
   `f_pos_alt`。

`Odometry.header.frame_id` 为 `ins_local_enu`，表示这组 x/y 属于上游 INS
配置原点下的东/北局部平面；`child_frame_id` 为
`vehicle_rear_axle_rfu`。这是有意修正：平移严格保留后轴参考点，不能在尚未
应用杆臂时冒充 `imu_link_rfu`。转换器不减首帧、不改变原点，也不把局部
位置改成“相对本包起点”；需要 IMU 中心轨迹的 SLAM 必须根据标定执行
`p_world_imu = p_world_rear - R_world_rear * l_imu_to_rear`。

### 15.3 `NavSatFix` 的逐字段映射

| rtfbag 字段 | `NavSatFix` 字段 | 处理 |
|---|---|---|
| `d_pos_lat` | `latitude` | 原样，degree |
| `d_pos_lon` | `longitude` | 原样，degree |
| `f_pos_alt` | `altitude` | 原样，m；不擅自改变高程基准 |
| `f_pos_e_sigma` | `position_covariance[0]` | 大于 0 时平方为 East 方差 |
| `f_pos_n_sigma` | `position_covariance[4]` | 大于 0 时平方为 North 方差 |
| `f_pos_u_sigma` | `position_covariance[8]` | 大于 0 时平方为 Up 方差 |
| `i8_ins_pos_mode` | `status.status` | 0 映射 `STATUS_NO_FIX`，非 0 映射 `STATUS_FIX` |

`NavSatStatus` 无法无损表达 CGI-610 的厂商模式，所以这里只做最低限度的
有解/无解映射，原始 `i8_ins_pos_mode` 仍完整保存在 `ins_status`。
源消息没有 GPS/北斗/GLONASS 星座位，因此 `status.service=0`，表示未知，
不臆造接收机服务类型。

标准 `NavSatFix.altitude` 的名义基准是 WGS84 椭球，但当前仓库和
`tstDriverImuMsg` 没有说明 `f_pos_alt` 究竟是椭球高、海拔高还是设备配置
后的融合高程。转换器按用户要求原样保留该值，不擅自做大地水准面修正；
使用绝对高程的消费者应再向设备 ICD 核实其基准。`d_pos_lat/lon` 正是车端
投影为 `st_point_3d.x/y` 的来源，因此 `NavSatFix.header.frame_id` 与局部
Odometry 一致使用 `vehicle_rear_axle_rfu`，不会在未应用杆臂时虚构为物理
IMU 中心。

只有 E/N/U 三个 sigma 都大于零时，`position_covariance_type` 才写
`DIAGONAL_KNOWN`；否则写 `UNKNOWN`。样例包三项均为零，所以 covariance
为零且类型为 `UNKNOWN`，不是转换器删除了非零精度。

### 15.4 `Odometry` 的逐字段映射

| rtfbag 字段 | `Odometry` 字段 | 处理 |
|---|---|---|
| `st_point_3d.x/y` | `pose.pose.position.x/y` | 原样；上游局部 East/North |
| `f_pos_alt` | `pose.pose.position.z` | 原样；融合高程 |
| `pitch/roll/heading` | `pose.pose.orientation` | 与 `imu_data.orientation` 相同的 RFU→ENU 单位四元数 |
| `f_pos_e/n/u_sigma` | `pose.covariance` 的 x/y/z 对角项 | 大于 0 时平方 |
| `f_angle_pitch/roll/heading_sigma` | `pose.covariance` 的 rot-x/y/z 对角项 | degree→radian 后平方 |
| `f_vel_lateral/forward/under` | `twist.twist.linear` | 先组成 ENU `[lateral, forward, -under]`，再旋转到 child RFU |

车端速度映射可直接在 [cgi.cpp:183](/home/project/conchpilot2.0/modules/driver/imu/imu_type/cgi/cgi.cpp:183)
核实：`forward=vel_n`、`lateral=vel_e`、`under=-vel_u`。ROS
`nav_msgs/msg/Odometry` 约定 twist 表达在 `child_frame_id`，所以实现使用
姿态逆旋转把导航 ENU 速度转入后轴 RFU 轴；后轴 RFU 与物理 IMU RFU 轴平行，
但原点不同，不能因此把位姿参考点标成 IMU。也不能直接把 ENU 数值贴上
RFU 标签。

源结构只保留一个标量 `f_vel_sigma`，尽管原 CAN 帧还存在 E/N/U 独立
sigma，驱动没有把这三项写进 `tstDriverImuMsg`。因此转换器不能可靠构造
三轴速度 covariance，`twist.covariance` 保持未知；没有丢弃的标量
`f_vel_sigma` 原值保存在 `ins_status`。

### 15.5 定位状态怎样无损保留

`imu_data/ins_status` 是 `diagnostic_msgs/msg/DiagnosticArray`。其中一条
`DiagnosticStatus` 使用以下 key/value：

| key | rtfbag 来源 |
|---|---|
| `ins_pos_mode` | `i8_ins_pos_mode` 原始整数 |
| `gps_num_sats` | `u8_gps_num_sats` 原始整数 |
| `speed_mps` | `f_vel_base` 原始浮点数 |
| `velocity_sigma_mps` | `f_vel_sigma` 原始浮点数 |

模式为 0 时诊断等级为 `WARN`，否则为 `OK`。这只是方便通用 ROS 工具显示；
厂商模式的精确信息以 `ins_pos_mode` 的原值为准，不根据未知枚举含义做扩展
解释。

### 15.6 指定时间戳的实际 MCAP 验证

对原始 `_549.rtfbag` 重新转包后，在时间戳
`1785910200769999872` 直接解析 MCAP CDR，得到：

```text
imu_data:
  acceleration = [0.2422081977, -0.2127902061, 9.7952136993]

imu_data/navsat_fix:
  latitude, longitude, altitude
    = [31.1342593300, 118.1782479600, 45.1920013428]

imu_data/odometry:
  position
    = [-65.7025985718, -279.9814147949, 45.1920013428]

imu_data/ins_status:
  ins_pos_mode=4, gps_num_sats=34,
  speed_mps=0, velocity_sigma_mps=0
```

同一帧直接反序列化 rtfbag 的源字段为：

```text
st_point_3d.x/y = [-65.7025985718, -279.9814147949]
f_pos_alt        = 45.1920013428
```

两组值逐项一致，明确验证了 Odometry 的 x/y 没有被重算或交换，z 也没有
取 `st_point_3d.z=0`，而是继续使用 `f_pos_alt`。

完整 30 秒样例中，每个输入 IMU Event 都生成四条同时间戳消息：四个话题
各 `2999` 帧，MCAP 总计 `11996` 条，未再丢失 RTK/INS 位置结果。消息 schema
和 CDR 编码同时经过单元测试，并对上述目标帧做了低层逐字段读取验证。
