# GroundExtractor 交接说明

GroundExtractor 是矿区点云数据交付的 Qt/C++17 桌面工具。当前版本以 UI 操作为主线，覆盖 rtfbag 转换、标准数据生成、OCC 推理、逐帧精修、地图合并和全局精修。默认配置只读取项目根目录 `config.yaml`。

## 1. 快速启动

```bash
cd <GroundExtractor项目目录>

# 只检查依赖，不安装、不编译
DRY_RUN=ON bash ./build.sh

# 安装依赖、使用当前容器 SDK 编译、测试并安装到 ./bin
bash ./build.sh

# 启动 UI
./bin/groundextractor
```

`build.sh` 是标准构建入口。它会同时生成主程序和
`bin/perceptioncalibration_new`，禁止复用其他容器中复制来的转换器。

### 项目结构

```text
GroundExtractor/
├── components/rtfbag_converter/  # 独立生产组件及其项目内 MDC 消息定义
├── include/groundextractor/      # 公共 C++ 接口，按业务域分层
├── src/                          # 主程序实现，目录与公共接口对应
├── tests/                        # 单元测试和 UI 冒烟测试
├── resources/                    # RViz 等运行辅助资源
├── scripts/                      # 运行时审计等运维脚本
├── third_party/                  # 固定版本第三方 SDK
├── bin/                          # build.sh 安装后的可交付运行文件
├── event_map_topic.yaml          # rtfbag 话题配置唯一默认来源
├── config.yaml                   # 应用参数
├── build.sh                      # 标准构建入口
└── rtf2ros.sh                    # UI/命令行转换入口
```

`build/` 只保存可删除、可重建的中间产物；生产源码不再放在 `tools/`，
也不会直接把编译中间产物写入 `bin/`。

## 2. UI 总览

主界面分为左侧控制区和右侧可视化区。

| 区域 | 作用 |
| --- | --- |
| 左侧 `运行` 页 | 路径配置、阶段勾选、单阶段运行、一键运行、暂停、取消。 |
| 左侧 `参数` 页 | 数据、推理、逐帧精修、合并地图、全局精修参数。底部固定 `重置/保存`。 |
| 右侧顶部 | 状态、上一帧、自动、下一帧、可编辑帧选择框、帧序号。 |
| 右侧中部 | 双窗口点云预览或全局地图窗口。 |
| 右侧底部 | BEV 连通域掩码、处理日志、总进度条。 |

可视化默认关闭。只有点击对应阶段右侧 `可视化` 后，才会实时读取和显示点云，避免大数据下 UI 传输开销过高。

## 3. `运行` 页操作

### 3.1 顶部任务控制

| 按钮 | 行为 |
| --- | --- |
| `一键运行` | 按当前勾选状态串行执行处理阶段。 |
| `暂停` | 暂停阶段间和可检查点任务；ONNX 单帧会在当前帧结束后响应。 |
| `取消` | 请求取消当前任务；已写出的完整文件不会回滚。 |

### 3.2 路径配置

`路径配置` 合并了输入、输出和依赖路径。`添加路径` 支持文件和文件夹混选，文件选择窗口支持 Shift/Ctrl 多选。

| UI 字段 | 用法 |
| --- | --- |
| `rtfbag目录` | rtfbag 输入。可选择 `.bag` 文件、rtfbag 文件夹或包含 bag 的目录。第一次添加后自动推导输出路径。 |
| `data_clip目录` | 原始数据合并阶段输入。可选择整个 `data_clip`，也可选择多个 scene/bag 子目录。 |
| `data_clip输出` | rtfbag 转换输出，默认 `<rtfbag父级>/data_clip`。 |
| `data_merged输出` | 标准数据输出，默认 `<rtfbag父级>/data_merged`。 |
| `推理输出` | ONNX 推理输出，默认 `<rtfbag父级>/data_output/by_onnx`。 |
| `逐帧精修输出` | 精修帧输出，默认 `<rtfbag父级>/data_output/refined_frames`。 |
| `全局地图输出` | 全局地图目录，默认 `<rtfbag父级>/data_output/global_map`。 |
| `lidar-后轴中心全局检测框JSON` | 标定后全局检测框账本，默认 `<rtfbag父级>/data_output/global_detection_boxes_lidar-后轴中心.json`；原始 `global_detection_boxes.json` 保留且不更新。 |
| `位姿根目录` | 合图和全局检测框投影使用的 pose 根目录；默认跟随 `data_merged输出`。 |
| `标定目录` | 原始数据合并使用的标定目录。 |
| `sensor-imu标定目录` | 展示预期保存位置。命中 `<标定包>/calibration/perception_truckXX.json` 后，保存目标固定为同一标定包的 `sensor-imu_calibration/perception_truckXX.json`；只有点击“保存外参”时才创建文件。文件保存 `front_lidar→IMU` 及由原始 `tf_lidar_to_camera` 推导的 `midrange_camera→IMU`。 |
| `ONNX 模型` | `.onnx` 模型路径；无效时推理阶段会拒绝运行。 |

路径自动推导规则：从第一次选择的 rtfbag 路径向上查找名为 `rtfbag` 的目录，取其父目录作为数据根；如果找不到，则使用所选路径父级作为数据根。

#### 前激光 lidar-后轴中心 手动标定

`rtfbag→clip` 只转换数据，不创建或覆盖手动标定 JSON。数据页中的标定卡片只扫描 `front_lidar/*.bin`，提供 X/Y/Z（米）和 Roll/Pitch/Yaw（度）六个参数的实时点云预览。只有点击“保存外参”后才创建 `sensor-imu_calibration` 文件，后续数据整理和局部/全局合图优先读取该文件；“重置为原始标定”只恢复界面参数，不写文件。保存时日志包含 ISO 时间戳和六个外参数值。

切换矿山 rtfbag 工程时，程序会立即卸载上一工程的 IMU 轨迹、框选、右侧点云和标定路径。打开标定工程只按当前 rtfbag 文件名读取 `data_clip输出/<当前bag名>`，不会递归混扫同级旧矿山；跨多个工程根目录或多个车辆标定文件的混合输入会被拒绝并提示分开处理。

### 3.3 处理阶段

每行左侧勾选框决定是否参与 `一键运行`；右侧 `运行` 只运行该单阶段。

| 阶段 | 输入 | 输出 | 说明 |
| --- | --- | --- | --- |
| `rtfbag->clip` | `rtfbag目录` | `data_clip输出` | 调用项目根目录的 `rtf2ros.sh` 和 `bin/perceptioncalibration_new`。日志显示转换进度，支持暂停/取消控制。 |
| `原始数据合并` | `data_clip目录` 或 `data_clip输出` | `data_merged输出` | 四雷达同步、坐标变换、去车身、相机/IMU 同步。 |
| `OCC推理` | `data_merged输出` | `推理输出` | C++ 体素化、ONNX Runtime、CenterPoint 解码、NMS、det/occ/pcd 保存。可开启可视化。 |
| `逐帧精修` | `推理输出` | `逐帧精修输出` | 红区修正、坡面恢复、裁剪和输出筛选。日志只输出阶段实时性汇总，不刷每帧明细。可开启可视化。 |
| `合并地图` | `逐帧精修输出` + `位姿根目录` | `全局地图输出`、`lidar-后轴中心全局检测框JSON` | 从 refined_frames 直接合成 global map。可开启全局地图可视化。 |

`OCC推理`、`逐帧精修`、`合并地图` 右侧有 `可视化` 按钮：按下后常亮，再次点击关闭并清空对应窗口。

## 4. 右侧可视化操作

### 4.1 双窗口点云预览

用于 OCC 推理和逐帧精修。

- 左窗口：`处理前 / 原始点云`。
- 右窗口：`处理后 / 实时结果`。
- 两个窗口同步旋转、平移、缩放和焦点。
- 切换帧或刷新当前帧时保留当前视角。

鼠标操作：

| 操作 | 行为 |
| --- | --- |
| 左键拖动 | 三维旋转。 |
| 右键或中键拖动 | 平移。 |
| 滚轮 | 缩放。 |
| 双击 | 重置视角。 |

### 4.2 帧浏览

右上方帧选择区用于离线浏览已保存结果。

| 控件 | 行为 |
| --- | --- |
| `上一帧` / `下一帧` | 读取上一帧或下一帧已保存 PCD，不重新计算。 |
| `自动` | 仅用于离线逐帧精修浏览，按顺序自动翻帧。 |
| 可编辑下拉框 | 输入完整或部分 PCD 文件名后回车检索；也可下拉选择。 |
| 帧序号 | 显示当前位置和总帧数。 |

### 4.3 全局地图窗口

用于合并地图可视化和全局精修。

- 默认全量显示全局地图，不按 60 万点截断。
- 检测框从 `global_detection_boxes_lidar-后轴中心.json` 的 `keep` 框动态绘制；“框随点云保存”默认开启，可控制保存 PCD 时是否嵌入白色框线点。
- 关闭合并地图可视化会清空窗口，不改写文件。

## 5. `参数` 页操作

参数页有五个页签：`数据`、`推理`、`逐帧精修`、`合并地图`、`全局精修`。底部 `重置` 重新读取根目录 `config.yaml`，`保存` 将当前 UI 参数写回根目录 `config.yaml`。

### 5.1 数据

| 参数 | 说明 |
| --- | --- |
| `并行任务数` | 数据合并阶段文件级并行数；机械盘建议 2~4，NVMe 可提高。 |
| `雷达抽帧步长` | 雷达每 N 帧取一帧；越小越密，后续点云推理耗时近似线性增加。变化后会重建场景，保证 BIN、pose.json 与 meta.json 同步。 |
| `图像抽帧步长` | 图像每 N 帧取一帧；默认 1，保留所有可解码图像。图像独立匹配最近 IMU，不再受雷达帧率或雷达抽帧步长限制。 |
| `雷达同步/ms` | 四雷达最近邻最大时间差；错位时降低，丢帧多时谨慎提高。 |
| `图像-IMU同步/ms` | 图像匹配最近 IMU 的最大时间差；高速场景不建议过大。 |
| `雷达-IMU同步/ms` | 雷达匹配最近 IMU 的最大时间差；异常时优先修复时间源。 |
| `合并四雷达` | 关闭时要求输入已有可用合并 bin。 |
| `复制相机` | 纯点云交付可关闭；完整数据集保持开启。 |
| `跳过完整输出` | 已有完整输出时跳过；参数变化后复算需关闭。 |
| `允许清理源目录` | 危险项，默认关闭。 |
| `车身N XYZ最小/最大` | 车体坐标删除盒，范围过大会误删真实目标。 |

### 5.2 推理

| 参数 | 说明 |
| --- | --- |
| `推理设备` | 默认 CPU；GPU 只有当前 ONNX Runtime 带 `CUDAExecutionProvider` 时可选。 |
| `CPU 线程` | ORT intra-op 线程数；当前实测推荐 10，0 表示 ORT 自动。 |
| `图间线程` | inter-op 线程；单帧流式通常保持 0。 |
| `ORT 并行图执行` | 默认关闭，只在基准确认更快后开启。 |
| `加载维数` | 当前 BIN 为 xyzirt=6。 |
| `使用维数` | 模型使用 xyz+intensity=4。 |
| `每柱最大点`、`最大柱数` | ONNX 模型契约参数，不能随意改。 |
| `检测阈值`、`NMS IoU`、`NMS 前/后上限` | 控制检测召回、重复框和 CPU NMS 开销。 |
| `保存检测`、`保存 OCC`、`保存语义 PCD`、`保存 BEV 图片` | 控制推理输出内容。 |
| `PCD 显示模式` | 原始点语义着色或 OCC 体素叠加；后处理使用语义 PCD。 |

### 5.3 逐帧精修

| 功能块 | 参数 | 说明 |
| --- | --- | --- |
| `低矮红区修正` | 高度模式、BEV 网格、膨胀格数、面积阈值、高度阈值、区域高度统计、连通邻域 | 修正低矮稀疏 unfree 区域。 |
| `坡面恢复` | 坡面恢复格、坡面 Z 跨度 | 防止坡面被低矮红区修正误改。 |
| `绿色降采样` | `合图绿色采样/m` | 从 refined_frames 直接合图时，按场景在内存中对绿色地面做一次体素过滤。 |
| `红色降采样` | `合图红色采样/m` | 与绿色过滤并行但使用独立阈值和独立体素占用表，对红色障碍点做体素过滤。 |
| `输出筛选与裁剪` | 仅保留关键标签、局部矩形裁剪、前向/后向距离、完整宽度、跳过已有精修 | 控制精修输出和后续合图输入。 |

逐帧精修阶段不再执行检测框删除。检测框过滤集中在全局精修中处理。

### 5.4 合并地图

| 参数 | 说明 |
| --- | --- |
| `四元数顺序` | 当前数据通常为 `xyzw`；错误会导致地图旋转畸变。 |
| `位姿方向` | 默认 `pose_to_world`；仅当数据定义相反时改为 `world_to_pose`。 |
| `相对首帧` | 便于局部查看，但会改变绝对坐标。 |
| `位姿容差/ms` | PCD 与最近 pose 的最大时间差。 |

### 5.5 全局精修

全局精修读取 `全局地图输出/global_map.pcd`，并使用 `全局检测框JSON` 管理检测框显示。所有操作先生成内存快照，只有点击顶部 `保存` 才写回磁盘。

顶部按钮：

| 按钮 | 行为 |
| --- | --- |
| `运行` | 执行已开启的红点、检测框、黄点、绿点过滤，生成内存快照。 |
| `回退` | 撤销上一次全局精修内存操作。 |
| `前进` | 重做被撤销的操作。 |
| `保存` | 将当前内存点云一次性写回 `global_map.pcd`。 |

功能块：

| 功能块 | 操作/参数 | 说明 |
| --- | --- | --- |
| `全局框除` | `投影`、`确认`、`清空框` | 投影后左键画多个虚线框，右键平移，滚轮缩放；确认后按当前投影视角四边形处理框内非 label=1 点。 |
| `红点过滤` | 相邻点半径、小簇删除阈值、删除红区内绿点、红区网格、红区外扩格数 | 删除稀疏红点簇，并可删除保留红区内的绿点。 |
| `检测框过滤` | `打印`、Z/XY 外扩、锥桶/警示牌/石头开关、分数阈值、上部点数、误检过滤 | 只处理 cone、warning_signs、stone。框内上方 3/4 非白点数低且低置信时删除框内点，并把 JSON 对应框标记为 delete。 |
| `黄点过滤` | 相邻点半径、小簇删除阈值 | 聚类并删除小黄点簇；保留类别框内黄点受保护。 |
| `绿点过滤` | XY 网格边长、Z 跨度触发、最低点上方删除 | 删除地面上方漂浮的 label=1 绿点。 |
| `显示点大小` | 点大小 | 只影响可视化，不改变保存结果。 |

检测框 `打印` 开启后，在全局地图窗口点击检测框线附近，日志会输出 label、分数、上方 3/4 非白点数、阈值和删除判断。

## 6. 标准生产流程

1. 编辑项目根目录 `event_map_topic.yaml`，确认 rtfbag 转换话题。它是默认话题配置的唯一权威来源，`rtf2ros.sh` 会把其绝对路径显式传给转换器并校验全部映射。编码相机必须声明为 `CameraPublishEncodedStruct`。例如 `topic_name: "71"` 会解码为 `data_clip/<bag>/71/*.jpeg`，但不会自动进入后续四雷达/OCC 处理。事件名既可直接使用 `rtfbag info` 打印的完整名称，也兼容历史配置中的方括号内服务实例名。雷达转换器同时识别 ConchPilot 5.0.7 的标准点布局和 ConchPilot 6.1 的紧凑点布局。
2. 启动 UI，进入 `运行 -> 路径配置`。
3. 在 `rtfbag目录` 添加 rtfbag 文件或目录；检查自动生成的各输出路径。
4. 检查 `ONNX 模型` 是否指向实际 `.onnx` 文件。
5. 单独运行 `rtfbag->clip`，确认 `data_clip` 生成。
6. 单独运行 `原始数据合并`，确认 `data_merged` 生成。
7. 开启 `OCC推理` 可视化，运行推理并检查前后点云。
8. 开启 `逐帧精修` 可视化，运行精修；使用上一帧/下一帧/自动检查保存结果。
9. 运行 `合并地图`，开启全局地图可视化，检查全量地图和检测框。
10. 进入 `参数 -> 全局精修`，按需运行过滤或人工框除。
11. 全局精修确认无误后点击 `保存`。

需要批处理时，可勾选阶段后点击 `一键运行`。建议首次接手时先按单阶段运行，确认每段输入输出正确后再使用一键运行。

## 7. 输出结构

```text
<rtfbag父级>/
├── data_clip/
├── data_merged/
└── data_output/
    ├── by_onnx/
    ├── refined_frames/
    ├── global_map/
    │   └── global_map.pcd
    ├── global_detection_boxes.json
    └── global_detection_boxes_lidar-后轴中心.json
```

说明：

- `global_map.pcd` 直接由 refined_frames 变换合成；不再产生 local_maps。
- `global_detection_boxes.json` 保留原始坐标且不更新。
- `global_detection_boxes_lidar-后轴中心.json` 使用与地图一致的 `pose × bodyToImu` 坐标链；后续 UI 只读取其中 `state=keep` 的框。
- 检测框过滤删除框内真实点云，同时把对应 JSON 框标记为 `delete`。

## 8. 编译、依赖和 ONNX Runtime

### 8.1 build.sh

`build.sh` 检查并可自动安装：

```text
build-essential cmake pkg-config
qtbase5-dev libqt5opengl5-dev
libopencv-dev libeigen3-dev libyaml-cpp-dev libgl1-mesa-dev
libavcodec-dev libavutil-dev libswscale-dev
util-linux
```

控制项：

| 环境变量 | 默认 | 作用 |
| --- | --- | --- |
| `DRY_RUN` | `OFF` | `ON` 时只打印缺失依赖，不安装。 |
| `AUTO_INSTALL_DEPS` | `ON` | `OFF` 时发现缺失依赖直接失败。 |
| `ONNXRUNTIME_ROOT` | 空 | 指向外部 ONNX Runtime SDK。 |
| `GROUNDEXTRACTOR_ENABLE_ONNXRUNTIME` | `ON` | `OFF` 时跳过 build.sh 的 ONNX Runtime SDK 检查。 |
| `MDC_PLATFORM_ROOT` | `/opt/platform/mdc_platform` | 当前容器的华为 MDC SDK 根目录。 |
| `RUN_TESTS` | `ON` | 构建后运行全部自动化测试。 |
| `CLEAN_BUILD` | `ON` | 清理旧 build 缓存，保证不复用其他容器的目标文件。 |
| `BUILD_JOBS` | CPU 核数 | 并行编译任务数。 |

`build.sh` 完整执行 CMake 配置、编译、测试、安装和运行时审计。MDC SDK
属于专有依赖，不能通过 apt 自动安装；缺少时构建会明确指出缺失路径。

### 8.2 ONNX Runtime 当前结论

当前配置可用，无需额外配置：

- 项目内置 CPU 版 ONNX Runtime：`third_party/onnxruntime`。
- CMake 优先使用 `ONNXRUNTIME_ROOT`，否则使用项目内置 SDK。
- 构建时会把 `libonnxruntime.so.1` 和所有 `libonnxruntime_providers_*.so` 链接到 `bin/`。
- 可执行文件带 `$ORIGIN` RUNPATH，因此从 `./bin/groundextractor` 启动不需要手动设置 `LD_LIBRARY_PATH`。

只做非推理构建时可关闭：

```bash
cmake -S . -B build -DGROUNDEXTRACTOR_ENABLE_ONNXRUNTIME=OFF
```

关闭后 OCC 推理不可用，不建议生产使用。

### 8.3 GPU 推理

当前内置 ONNX Runtime 是 CPU 版，GPU 在 UI 中会显示不可用。若要启用 GPU：

1. 安装与机器 CUDA/cuDNN 匹配的 GPU 版 ONNX Runtime。
2. 设置 `ONNXRUNTIME_ROOT=/path/to/onnxruntime-gpu`。
3. 重新执行 CMake 配置和编译。
4. 在 UI `参数 -> 推理 -> 推理设备` 手动选择 GPU。

程序启动始终强制 CPU；GPU 必须由用户在本次 UI 会话手动选择。

## 9. 常见问题

| 现象 | 处理 |
| --- | --- |
| `build.sh` 提示缺系统依赖 | 运行 `bash ./build.sh` 自动安装，或 `AUTO_INSTALL_DEPS=OFF` 后手动安装打印出的包。 |
| `build.sh` 提示找不到 ONNX Runtime | 确认 `third_party/onnxruntime` 存在，或设置 `ONNXRUNTIME_ROOT`。 |
| UI 提示模型无效 | 在 `路径配置 -> ONNX 模型` 选择存在的 `.onnx` 文件。 |
| GPU 不可选 | 当前是 CPU 版 ONNX Runtime；换 GPU 版 SDK 后重新 CMake/编译。 |
| `无法读取转换器支持的话题列表` | 旧转换器来自其他容器或配置无效。先在当前容器执行 `./build.sh`，再运行 `./rtf2ros.sh --check-runtime`；脚本会保留转换器原始错误。 |
| rtfbag 转换运行失败 | 先运行 `./rtf2ros.sh --check-runtime`。转换器不依赖 ROS2、`ros2_msgs` 或 `fusiondet`，但目标容器必须有与其 ABI 匹配的 MDC SDK 和系统 OpenCV/FFmpeg/yaml-cpp。 |
| 精修日志没有逐帧详情 | 当前版本刻意隐藏逐帧刷屏日志，只保留最终实时性汇总。 |
| 全局精修结果没有落盘 | 全局精修默认只改内存，必须点击 `保存`。 |
| 检测框过滤后框仍显示 | 检查 `global_detection_boxes_lidar-后轴中心.json` 中对应框是否仍为 `keep`；UI 只显示 keep 框。 |
| `config.yaml` 不生效 | 从 `./bin/groundextractor` 启动；程序读取 `bin` 上一级的根目录 `config.yaml`。 |
| `无法连接图形显示` | 在已登录桌面的普通用户终端运行；必须使用 root 时，先由桌面用户执行 `xhost +SI:localuser:root`，并保留 `DISPLAY/XAUTHORITY`。 |

## 10. 交接验收命令

```bash
cd <GroundExtractor项目目录>
bash -n build.sh rtf2ros.sh scripts/check_runtime.sh
DRY_RUN=ON ./build.sh
BUILD_JOBS=4 ./build.sh
./rtf2ros.sh --check-runtime
ldd ./bin/groundextractor | grep -E 'onnx|not found' || true
ldd ./bin/perceptioncalibration_new | grep 'not found' || true
readelf -d ./bin/groundextractor | grep -E 'RPATH|RUNPATH' || true
```

预期：

- `build.sh` 针对当前环境重新生成主程序与 `perceptioncalibration_new`。
- 测试全部通过。
- `ldd` 中 `libonnxruntime.so.1` 指向 `./bin/libonnxruntime.so.1`。
- 无 `not found`。
- RUNPATH 含 `$ORIGIN`。
