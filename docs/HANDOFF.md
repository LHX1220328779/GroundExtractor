# 交接说明

## 模块边界

- `dataset/hb_dataset_processor`：对应 `tool_HbDataset/tools/main.py + utils.py` 的实际调用链。
- `inference/pillar_preprocessor`：硬体素化和 10 维 pillar 特征装饰。
- `inference/onnx_session`：ONNX Runtime 会话与名称驱动的输入/输出绑定。
- `inference/centerpoint_decoder`：10 个检测任务的 Top-K、框解码和旋转 NMS。
- `inference/sanet_inference`：OCC 掩码、检测/OCC/语义 PCD 输出。
- `postprocess/ground_refiner`：BEV 连通域修正、坡面恢复、裁剪和输出筛选；会剥离旧框线点，只保存所有角点都在裁剪矩形内且类别为 `cone`、`warning_signs`、`stone` 的检测框线，并同步写出过滤后的 `det/*.json`；不执行检测框删除或绿色体素采样。
- `postprocess/global_noise_filter`：统一生成红点小簇删除、保留红区内绿点删除、锥桶/警示牌/石头低置信检测框内点删除、保留类别检测框外黄点小簇删除和绿色浮点删除的索引计划，不复制整张地图；锥桶与警示牌过滤配置彼此独立；检测框线点和其他白点不参与框内上方 3/4 非白点数统计，但激活删除时会随框内点一起删除；红/黄点使用同类稀疏 XY 单元连通算法。
- `postprocess/manual_box_editor`：全局地图 XY 多框选择后的地面平面拟合、非 label=1 点压平/改绿，以及框除和噪点过滤共用的内存撤销/重做与显式保存。
- `postprocess/scene_merger`：使用 `pose × bodyToImu` 将多场景 refined_frames 直接合成全局地图；不写 local_maps，绿色体素采样按场景在内存中执行。
- `ui/pipeline_controller`：后台流水线、暂停/取消、逐帧参数热更新。
- `ui/main_window + point_cloud_view`：统一 Qt UI、OpenGL 3.3 VAO 点云显示、三维视角交互和 XY 框选交互。

## 任务与可视化操作

- 阶段行左侧无文字复选框只控制“一键运行”的阶段组合；每行“运行”始终只启动对应阶段。`rtfbag->clip` 位于首行，外部转换进程及其子进程统一受暂停、继续和取消控制。
- “路径配置”内的 rtfbag 与 data_clip 使用统一“添加路径”选择器，文件和目录可混选，并支持 Ctrl/Shift 多选。首次选择 rtfbag 后，data_clip、data_merged 及全部后续输出默认推导到 rtfbag 同级目录，之后仍可独立修改。
- rtfbag 转换默认 3 路有限并发、硬上限 4 路。24 核实机 6 包含落盘基准中，2/3/4 路分别为 12.02/8.37/8.00 秒，三路后收益明显收敛，因此不按 CPU 核数继续铺满。可用 `RTF2ROS_WORKERS` 或 `--workers` 调整。
- 逐帧精修可视化顶部提供“上一帧 / 自动 / 下一帧”。“自动”仅对精修 PCD 生效，保持高亮期间离线浏览已保存的前后 PCD，不重算、不覆盖；文件名下拉框按顺序列出全部 PCD，当前项居中高亮，也可输入部分文件名后回车检索跳转。
- 独立推理只从“标准数据”根目录接受 `<scene>/lidars/LIDAR_CAR/*.bin`；独立精修只从“推理输出”的 `<scene>/pcd/*.pcd` 读取；独立地图合并只从“精修输出”读取。已选单文件仅在位于对应阶段根目录内时作为子集过滤，其他选中数据不会污染阶段输入。一键运行使用本次上游阶段生成的文件清单，因此不会混入旧输出。
- 暂停、继续、取消使用线程安全直接控制，不进入被长任务阻塞的 Qt 队列；ONNX 单帧不可中断，最迟在当前帧结束后响应。
- OCC推理、逐帧精修、合并地图的“可视化”默认关闭并互斥。运行中开启从下一帧显示，运行后开启扫描本地输出；关闭立即清空窗口。“上一帧/下一帧”在逐帧精修执行或当前帧重算期间禁用。
- 参数变更会进入运行任务的下一帧；空闲修改参数时 220ms 防抖重算当前预览但不自动覆盖保存结果。“上一帧/下一帧”直接读取已保存 PCD；重算期间帧标题始终保持“文件名（序号/总数）”，不追加动态状态文字。
- “全局精修”不属于一键流水线阶段。它从“全局地图输出/global_map.pcd”加载一次内存工作副本，页顶“运行”统一执行已开启的红点、检测框、黄点和绿点过滤，并把整次运行记录为一个撤销快照；重新合图/一键运行会丢弃旧内存副本并重新读取磁盘地图。
- 点云视图使用虚拟轨迹球：开始左键旋转时，以视口中心射线命中的可见点作为新焦点并补偿平移，画面不会因换旋转中心跳动；右键/中键平移，滚轮缩放。
- 地图“可视化”只显示“全局地图输出/global_map.pcd”，开启后切换为“全局地图”单窗口；全局精修继续显示尚未保存的内存版本。
- “全局精修 → 全局框除 → 投影”直接加载全局地图，投影中心使用切换前屏幕中心对应的世界 XY，并沿用当前屏幕左右/上下方向建立投影坐标，缩放由当前三维视野高度推导，不会回跳到点云包围盒、旋转 pivot 或固定世界 XY 方向：左键拖白色虚线框、右键沿当前投影方向平移、滚轮缩放；允许多框。退出投影后，三维窗口继承退出前的投影视角中心和缩放，不再恢复进入投影前的旧 3D 位姿。白框是全部自动过滤的硬保护区；只有用户主动点击“确认”时，才使用框内 `label=1` 点拟合中心化平面并将框内全部非 `label=1` 点投影改绿。
- 页顶“回退/前进”按操作顺序统一管理框除和噪点过滤；这些操作都不触碰磁盘。只有页顶“保存”会把当前内存版本一次性写回 `global_map.pcd`，切换地图、重新合图和退出时会保护未保存编辑。

## 输出结构

文件夹输入保持场景层级。标准数据输出为 `<scene>/{meta.json,pose.json,calib.json,cameras,lidars}`；推理输出为 `<scene>/{det,occ,pcd}`；精修输出为 `<scene>/*.pcd`；“全局地图输出”为固定的 `global_map.pcd`，不再生成 local_maps。

`meta.json` 是同步后的帧清单，不负责执行时间匹配。数据整理阶段分别把雷达、同录制序号的 `Camera_*.bag` 图像匹配到最近 IMU，再按 `lidar_sampling_stride` 和 `image_sampling_stride` 独立抽帧；`pose.json` 以传感器时间戳为键保存匹配后的 IMU 位姿、实际 IMU 时间戳和时间差。`sampling_stride` 继续等于雷达步长以兼容旧链路。参数或 `time_sync_schema` 变化后会重建场景；独立合图仍只读取当前 `LIDAR_TOP` 清单与已有 `refined_frames` 的交集。

手动标定的数据边界由当前 `rtfbag` 输入决定：转换完成后仅加载同名 `data_clip/<bag名>`。切换或清空 rtfbag/data_clip 输入会清空旧标定工作区；禁止把不同工程根目录或不同车辆原始标定对应的轨迹放入同一标定窗口。

多文件输入默认以文件名保存；同名文件在输入清单阶段添加稳定序号，避免覆盖。所有输出都经过目标根目录约束，不允许 `..` 逃逸。

## CPU/GPU 策略

`config.yaml` 保存 `backend: "cpu"`，且 `SettingsCodec::defaults()` 会再次强制 CPU。GPU 项仅在运行库报告 `CUDAExecutionProvider` 时可选；手动选中后初始化失败会直接显示错误，不会静默回退，也不会被“保存参数”写成下次默认。本机真实帧线程扫描采用 `cpu_threads=10`，避免过多线程争抢内存带宽。

性能实现避免以满核换吞吐：pillar 特征直接写连续输入缓冲区；逐帧精修按文件并行；合图从 refined_frames 直接读取并按点数分块变换；绿色体素采样按场景在内存中执行；全局地图 UI 默认全量显示；PCD 保存使用大缓冲写入。

PointPillars 使用半开区间过滤。对于最大边界内侧的 float32 点，除法可能向上舍入一格；预处理会把这种数值误差归入最后一个合法体素，并在送入 ONNX 前再次校验全部 ScatterND 索引。

## 统一配置

- 项目根目录 `config.yaml` 是唯一默认参数源；旧的资源 JSON 已删除。
- YAML 按“流水线、数据整理、推理、逐帧精修、地图合并、全局精修”分类，并为每项保留中文含义与调参技巧。
- 参数页固定为“数据、推理、逐帧精修、合并地图、全局精修”；功能块标题自带开关和悬停说明，底部“重置/保存”固定可见。
- CLI 与 UI 都只读取可执行文件目录上一级（项目根目录）的 `config.yaml`；不读取 `bin/config.yaml` 或安装目录副本。

## 数值一致性注意事项

- 标定矩阵保持 Python 的 `float32 -> float64` 舍入顺序。
- 雷达和图像分别直接匹配最近 IMU；等距离时选择前一条 IMU。图像不再先匹配雷达，因此可独立保留 30Hz 数据。
- 体素范围使用最小边界包含、最大边界不包含；保存范围沿用 Python 的双边包含。
- pillar padding 复制第一个真实柱，防止 scatter 被零柱覆盖。
- 检测头先做模型内部 `score > 0.1`，再应用 UI 最终阈值。
- OCC 掩码保留原脚本按 `(grid_size - 1)` 计算 interval 的行为。
- 地图合并坐标和绿色体素尺寸保持 float64，避免 0.3m 边界因 float32 参数落入相邻体素；全局框除保存时继续保留原文件的高精度 x/y。

## 发布检查

1. Release 构建和 `ctest` 必须通过。
2. 用同一帧比较 Python/C++ pillar 有效数、检测框数量/分数、OCC 标签和 PCD 点数。
3. 用至少两个完整场景核对 `meta/pose/calib`、精修统计、全局地图相对位置及 lidar-后轴中心 检测框对齐。
4. 在目标机器检查中文字体、OpenGL 3.3 和 ONNX Runtime provider。
5. `ctest` 同时覆盖核心算法、五阶段独立调度、重算覆盖保存、全局内存编辑与显式保存、中心射线焦点和 UI 控件接线。

## 部署与环境基线

根目录 `build.sh` 是企业交接环境入口，只检测、报告并安装依赖，不负责编译项目：

```bash
bash ./build.sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
./bin/groundextractor
```

脚本以自身位置计算项目根，不依赖目录名。它不会调用 CMake、CTest 或安装项目；交接包应预先包含经验证的 `bin/groundextractor`。

`rtf2ros.sh` 位于包根，标准入口为 `bin/groundextractor`、`rtf2ros.sh` 与 `bin/perceptioncalibration_new`。UI 优先查找包根脚本，同时兼容旧包把脚本放在 `bin` 的布局。旧的 `bin/perceptioncalibration_occ` 被保留但不再由该脚本调用。运行时不会使用编译机源码路径。

脚本会自动补齐部署依赖，而不是只打印提示。Debian/Ubuntu 系统包清单为：

```bash
build-essential cmake pkg-config qtbase5-dev libqt5opengl5-dev \
libopencv-dev libeigen3-dev libyaml-cpp-dev libgl1-mesa-dev util-linux
```

`build.sh` 不检测或配置 ROS，但会在当前容器中构建主程序和
`perceptioncalibration_new`。转换器是
`components/rtfbag_converter` 下的正式 CMake 组件，已移除 ROS2、
`ros2_msgs`、PCL 及 `fusiondet` 构建产物依赖；所需 MDC 消息定义保存在该
组件的 `vendor/generated`。构建仍要求目标容器具备与运行环境一致的华为
MDC SDK、OpenCV、FFmpeg 和 yaml-cpp。话题只默认读取包根
`event_map_topic.yaml`，由 `rtf2ros.sh` 显式传参。可用
`./rtf2ros.sh --check-runtime`
检查动态库、事件映射和话题支持。

配置和业务数据路径保持原项目语义。交接脚本只处理环境依赖，不改写数据目录、模型路径或 `config.yaml`。

当前验证环境基线：Ubuntu 22.04、CMake 3.22.1、G++ 11.4、Qt 5.15.3、OpenCV 4.5.4、Eigen 3.4.0、yaml-cpp 0.7.0。可用 `DRY_RUN=ON bash ./build.sh` 做无安装审计。
