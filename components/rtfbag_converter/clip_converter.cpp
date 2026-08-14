#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/avutil.h>
#include <libswscale/swscale.h>
}

#include <Eigen/Dense>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

#include <ara/camera/impl_type_camerapublishdecodedstruct.h>
#include <ara/camera/impl_type_camerapublishencodedstruct.h>
#include <impl_type_tstdriverimumsg.h>
#include <impl_type_tstdriverlidarmsg.h>
#include <rtf/rtfbag/RtfBagReader.h>
#include <vrtf/vcc/serialize/dds_serialize.h>

#include "imu_normalizer.hpp"
#include "mcap_ros2_writer.hpp"

namespace fs = std::filesystem;

namespace {

constexpr const char* kLidarType =
    "/Conch/Driver/Lidar/DriverLidarMsgDataType/tstDriverLidarMsg";
// IMU/INS 数据源：event_map_topic.yaml 将车辆 RTF 中的
// /Conch/Imu/ImuApplication/Service/Host/ImuServiceProvider/...
// 映射到这个 tstDriverImuMsg DDS 类型。它不是一颗裸 IMU 的纯陀螺仪/
// 加速度计输出，而是同时包含上游组合导航的定位/姿态/速度、独立 raw 惯导
// 通道、vehicle 通道、质量指标和轮速。下游地图主要使用其中的 INS 位姿，不会在本项目中
// 再用加速度或角速度积分定位。
constexpr const char* kImuType =
    "/Conch/Imu/ImuMsgDataType/tstDriverImuMsg";
constexpr const char* kEncodedCameraType =
    "/HuaweiMDC/PlatformServiceInterface/CameraMsgDataType/"
    "CameraPublishEncodedStruct";
constexpr const char* kDecodedCameraType =
    "/HuaweiMDC/PlatformServiceInterface/CameraMsgDataType/"
    "CameraPublishDecodedStruct";
constexpr double kDegreesToRadians = 0.017453292519943295;
constexpr const char* kRtkLocalFrameId = "ins_local_enu";
constexpr const char* kInsStatusType =
    "diagnostic_msgs/msg/DiagnosticArray";
// 只用于拒绝明显错位的 DDS 布局或损坏时钟。正常样例是 10 Hz、约 0.1 s；
// 放宽到 2 s 以兼容更慢的雷达，但绝不允许把任意整数误当作帧内时间。
constexpr double kMaximumLidarFrameDurationSeconds = 2.0;
constexpr double kLidarCompletionToleranceSeconds = 0.02;
// 当前组合导航以 100 Hz 发布。允许最多跨过一个丢失样本，但不允许用一个
// 相距很远的未来 IMU 冒充扫描右侧包络。
constexpr std::uint64_t kMaximumImuBracketGapNanoseconds = 25000000ULL;

struct MapInfo {
  std::string topic;
  std::string type;
  struct DerivedTopic {
    std::string topic;
    std::string type;
  };
  std::map<std::string, DerivedTopic> derivedTopics;
};

struct Options {
  bool list{false};
  bool requireLidarImuCoverage{false};
  double durationSeconds{std::numeric_limits<double>::infinity()};
  std::set<std::string> selectedEvents;
  std::vector<fs::path> imuLookaheadBags;
  fs::path eventMap;
  fs::path input;
  fs::path output;
  fs::path mcapOutput;
};

struct CompactSinglePointV61 {
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
  std::uint8_t intensity{0U};
  std::uint8_t ring{0U};
  std::uint16_t column{0U};
  // ARXML SinglePoint.timestamp: UInt16, unit 10 us.  The C++ object still
  // occupies 20 bytes because the plane type has two bytes of tail padding.
  std::uint16_t timeOffset10Us{0U};

  static bool IsPlane() { return true; }
  using IsEnumerableTag = void;

  template <typename F>
  void enumerate(F& function) {
    function(x);
    function(y);
    function(z);
    function(intensity);
    function(ring);
    function(column);
    function(timeOffset10Us);
  }

  template <typename F>
  void enumerate(F& function) const {
    function(x);
    function(y);
    function(z);
    function(intensity);
    function(ring);
    function(column);
    function(timeOffset10Us);
  }
};

static_assert(sizeof(CompactSinglePointV61) == 20U,
              "Current ARXML lidar point plus tail padding must be 20 bytes");

using CompactPointCloudV61 = ara::core::Vector<CompactSinglePointV61>;

struct CompactDriverLidarMsgV61 {
  ::Header header;
  ::UInt32 height{0U};
  ::UInt32 width{0U};
  bool isBigEndian{false};
  bool isDense{false};
  ::UInt32 pointStep{0U};
  ::UInt32 rowStep{0U};
  // ARXML tstDriverLidarMsg.point_timestamp_start: absolute time of the
  // first point, in seconds.  It is deliberately not the message header.
  double pointTimestampStart{0.0};
  CompactPointCloudV61 points;

  static bool IsPlane() { return false; }
  using IsEnumerableTag = void;

  template <typename F>
  void enumerate(F& function) {
    function(header);
    function(height);
    function(width);
    function(isBigEndian);
    function(isDense);
    function(pointStep);
    function(rowStep);
    function(pointTimestampStart);
    function(points);
  }

  template <typename F>
  void enumerate(F& function) const {
    function(header);
    function(height);
    function(width);
    function(isBigEndian);
    function(isDense);
    function(pointStep);
    function(rowStep);
    function(pointTimestampStart);
    function(points);
  }
};

struct H265Decoder {
  AVCodecContext* context{nullptr};
  AVFrame* frame{nullptr};
  AVPacket* packet{nullptr};
  SwsContext* scaler{nullptr};

  H265Decoder() {
    const AVCodec* codec = avcodec_find_decoder(AV_CODEC_ID_HEVC);
    if (codec == nullptr) {
      throw std::runtime_error("找不到 H265 解码器");
    }
    context = avcodec_alloc_context3(codec);
    frame = av_frame_alloc();
    packet = av_packet_alloc();
    if (context == nullptr || frame == nullptr || packet == nullptr ||
        avcodec_open2(context, codec, nullptr) < 0) {
      throw std::runtime_error("无法初始化 H265 解码器");
    }
  }

  ~H265Decoder() {
    if (scaler != nullptr) sws_freeContext(scaler);
    if (frame != nullptr) av_frame_free(&frame);
    if (packet != nullptr) av_packet_free(&packet);
    if (context != nullptr) avcodec_free_context(&context);
  }

  std::optional<cv::Mat> decode(const std::uint8_t* bytes, std::size_t size) {
    av_packet_unref(packet);
    packet->data = const_cast<std::uint8_t*>(bytes);
    packet->size = static_cast<int>(size);
    if (avcodec_send_packet(context, packet) < 0) return std::nullopt;
    if (avcodec_receive_frame(context, frame) < 0) return std::nullopt;

    scaler = sws_getCachedContext(
        scaler, frame->width, frame->height,
        static_cast<AVPixelFormat>(frame->format), frame->width, frame->height,
        AV_PIX_FMT_BGR24, SWS_BILINEAR, nullptr, nullptr, nullptr);
    if (scaler == nullptr) {
      throw std::runtime_error("无法创建 H265 色彩转换器");
    }

    cv::Mat image(frame->height, frame->width, CV_8UC3);
    std::uint8_t* outputData[4] = {image.data, nullptr, nullptr, nullptr};
    int outputStride[4] = {static_cast<int>(image.step), 0, 0, 0};
    sws_scale(scaler, frame->data, frame->linesize, 0, frame->height,
              outputData, outputStride);
    return image;
  }
};

void info(const std::string& message) {
  std::cout << "[Info]: " << message << '\n';
}

void error(const std::string& message) {
  std::cerr << "[Error]: " << message << '\n';
}

double varianceOrZero(double sigma) {
  if (!std::isfinite(sigma) || sigma < 0.0) {
    throw std::invalid_argument("INS sigma is invalid");
  }
  return sigma > 0.0 ? sigma * sigma : 0.0;
}

std::string usage() {
  return
      "用法: perceptioncalibration_new [--event-map YAML] [--save] "
      "[--mcap-output 目录] [--require-lidar-imu-coverage] "
      "[--imu-lookahead-bag 下一段.bag] [-D 秒] [-e event ...] "
      "<输入.bag> <输出目录.bag>\n"
      "      perceptioncalibration_new [--event-map YAML] --list\n";
}

std::string normalizeEventName(const std::string& event) {
  const std::size_t begin = event.find('[');
  const std::size_t end = event.find(']', begin);
  if (begin != std::string::npos && end != std::string::npos && end > begin) {
    return event.substr(begin + 1U, end - begin - 1U);
  }
  return event;
}

bool supportedType(const std::string& type) {
  return type == kLidarType || type == kImuType ||
         type == kEncodedCameraType || type == kDecodedCameraType;
}

fs::path defaultEventMapPath() {
  std::error_code error;
  const fs::path executable = fs::canonical("/proc/self/exe", error);
  if (!error && executable.has_parent_path() &&
      executable.parent_path().has_parent_path()) {
    return executable.parent_path().parent_path() / "event_map_topic.yaml";
  }
  return fs::current_path() / "event_map_topic.yaml";
}

std::map<std::string, MapInfo> loadEventMap(const fs::path& configuredPath) {
  const fs::path path =
      configuredPath.empty() ? defaultEventMapPath() : configuredPath;
  if (!fs::is_regular_file(path)) {
    throw std::runtime_error(
        "找不到事件映射: " + path.string() +
        "；默认配置必须位于项目根目录 event_map_topic.yaml");
  }
  YAML::Node root = YAML::LoadFile(path.string());
  if (!root.IsSequence()) {
    throw std::runtime_error("事件映射根节点不是数组: " + path.string());
  }

  std::map<std::string, MapInfo> mappings;
  const std::map<std::string, std::string> expectedImuDerivedTypes{
      {"navsat_fix", "sensor_msgs/msg/NavSatFix"},
      {"odometry", "nav_msgs/msg/Odometry"},
      {"ins_status", kInsStatusType}};
  const std::map<std::string, std::string> expectedEncodedCameraDerivedTypes{
      {"ffmpeg", "ffmpeg_image_transport_msgs/msg/FFMPEGPacket"}};
  std::set<std::string> outputTopics;
  for (const YAML::Node& item : root) {
    const std::string event = item["event_name"].as<std::string>();
    const std::string topic = item["topic_name"].as<std::string>();
    const std::string type = item["type"].as<std::string>();
    if (event.empty() || topic.empty() || type.empty()) {
      throw std::runtime_error("事件映射包含空字段: " + path.string());
    }
    if (!supportedType(type)) {
      throw std::runtime_error("当前 clip 转换器不支持配置的数据类型: " +
                               type + "（topic=" + topic + "）");
    }
    if (!outputTopics.insert(topic).second) {
      throw std::runtime_error("事件映射包含重复输出话题: " + topic);
    }

    MapInfo mapping{topic, type, {}};
    const std::map<std::string, std::string>* expectedDerivedTypes = nullptr;
    if (type == kImuType) {
      expectedDerivedTypes = &expectedImuDerivedTypes;
    } else if (type == kEncodedCameraType) {
      expectedDerivedTypes = &expectedEncodedCameraDerivedTypes;
    }
    const YAML::Node derived = item["derived_topics"];
    if (derived) {
      if (expectedDerivedTypes == nullptr) {
        throw std::runtime_error(
            "当前类型不允许声明 derived_topics: " + topic);
      }
      if (!derived.IsSequence()) {
        throw std::runtime_error("derived_topics 必须是数组: " + topic);
      }
      for (const YAML::Node& output : derived) {
        const std::string role = output["role"].as<std::string>();
        const std::string derivedTopic =
            output["topic_name"].as<std::string>();
        const std::string derivedType = output["type"].as<std::string>();
        const auto expected = expectedDerivedTypes->find(role);
        if (expected == expectedDerivedTypes->end()) {
          throw std::runtime_error("不支持的派生话题角色: " + role);
        }
        if (derivedTopic.empty() || derivedType != expected->second) {
          throw std::runtime_error(
              "派生话题 " + role + " 必须声明为 " +
              expected->second + " 且 topic_name 非空");
        }
        if (!mapping.derivedTopics
                 .emplace(role,
                          MapInfo::DerivedTopic{derivedTopic, derivedType})
                 .second) {
          throw std::runtime_error("重复的派生话题角色: " + role);
        }
        if (!outputTopics.insert(derivedTopic).second) {
          throw std::runtime_error("事件映射包含重复输出话题: " +
                                   derivedTopic);
        }
      }
    }
    if (type == kImuType &&
        mapping.derivedTopics.size() != expectedImuDerivedTypes.size()) {
      throw std::runtime_error(
          "tstDriverImuMsg 必须显式配置 navsat_fix、odometry、ins_status "
          "三个 derived_topics，禁止配置与实际 MCAP 内容不一致");
    }
    if (type == kEncodedCameraType &&
        mapping.derivedTopics.size() !=
            expectedEncodedCameraDerivedTypes.size()) {
      throw std::runtime_error(
          "CameraPublishEncodedStruct 必须显式配置 ffmpeg derived_topic，"
          "禁止配置与实际 MCAP 内容不一致");
    }
    mappings[event] = std::move(mapping);
  }
  if (mappings.empty()) {
    throw std::runtime_error("事件映射为空: " + path.string());
  }
  return mappings;
}

Options parseOptions(int argc, char** argv) {
  Options options;
  std::vector<std::string> positional;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "-h" || argument == "--help") {
      std::cout << usage();
      std::exit(0);
    }
    if (argument == "-l" || argument == "--list") {
      options.list = true;
      continue;
    }
    if (argument == "--event-map") {
      if (++index >= argc) {
        throw std::runtime_error("--event-map 缺少 YAML 路径");
      }
      options.eventMap = argv[index];
      continue;
    }
    if (argument == "--save" || argument == "-f" || argument == "--file") {
      continue;
    }
    if (argument == "--mcap-output") {
      if (++index >= argc) {
        throw std::runtime_error("--mcap-output 缺少输出目录");
      }
      options.mcapOutput = argv[index];
      continue;
    }
    if (argument == "--require-lidar-imu-coverage") {
      options.requireLidarImuCoverage = true;
      continue;
    }
    if (argument == "--imu-lookahead-bag") {
      if (++index >= argc) {
        throw std::runtime_error("--imu-lookahead-bag 缺少 rtfbag 路径");
      }
      options.imuLookaheadBags.emplace_back(argv[index]);
      options.requireLidarImuCoverage = true;
      continue;
    }
    if (argument == "-D" || argument == "--duration") {
      if (++index >= argc) throw std::runtime_error("-D/--duration 缺少秒数");
      options.durationSeconds = std::stod(argv[index]);
      if (options.durationSeconds < 0.0) {
        throw std::runtime_error("转换时长不能为负数");
      }
      continue;
    }
    if (argument == "-e" || argument == "--events") {
      while (index + 1 < argc && argv[index + 1][0] != '-') {
        options.selectedEvents.insert(argv[++index]);
      }
      continue;
    }
    if (!argument.empty() && argument[0] == '-') {
      throw std::runtime_error("不支持的参数: " + argument);
    }
    positional.push_back(argument);
  }

  if (!options.list) {
    if (positional.size() != 2U) {
      throw std::runtime_error("必须提供输入 bag 与输出目录\n" + usage());
    }
    options.input = positional[0];
    options.output = positional[1];
  }
  return options;
}

std::uint64_t nanosecondTimestamp(const ::Header& header) {
  return static_cast<std::uint64_t>(header.stamp.sec) * 1000000000ULL +
         static_cast<std::uint64_t>(header.stamp.nsec);
}

std::uint64_t nanosecondTimestamp(
    const ara::camera::CameraHeaderStruct& header) {
  return static_cast<std::uint64_t>(header.Stamp.Sec) * 1000000000ULL +
         static_cast<std::uint64_t>(header.Stamp.Nsec);
}

std::uint64_t nanosecondsFromSeconds(double seconds) {
  if (!std::isfinite(seconds) || seconds < 0.0 ||
      seconds > static_cast<double>(
                    std::numeric_limits<std::int64_t>::max()) *
                    1.0e-9) {
    throw std::runtime_error("雷达扫描起始时间无效");
  }
  return static_cast<std::uint64_t>(std::llround(seconds * 1.0e9));
}

std::string timestampName(std::uint64_t timestamp, const char* extension) {
  return std::to_string(timestamp) + extension;
}

bool isH265KeyFrame(const std::uint8_t* data, std::size_t size) {
  if (data == nullptr || size < 2U) return false;
  bool foundAnnexBStartCode = false;
  for (std::size_t index = 0U; index + 3U < size; ++index) {
    std::size_t nalOffset = 0U;
    if (data[index] == 0U && data[index + 1U] == 0U &&
        data[index + 2U] == 1U) {
      nalOffset = index + 3U;
    } else if (index + 4U < size && data[index] == 0U &&
               data[index + 1U] == 0U && data[index + 2U] == 0U &&
               data[index + 3U] == 1U) {
      nalOffset = index + 4U;
    }
    if (nalOffset == 0U || nalOffset >= size) continue;
    foundAnnexBStartCode = true;
    const std::uint8_t nalType =
        static_cast<std::uint8_t>((data[nalOffset] >> 1U) & 0x3FU);
    if (nalType >= 16U && nalType <= 23U) return true;
    index = nalOffset;
  }
  if (!foundAnnexBStartCode) {
    const std::uint8_t nalType =
        static_cast<std::uint8_t>((data[0] >> 1U) & 0x3FU);
    return nalType >= 16U && nalType <= 23U;
  }
  return false;
}

Eigen::Matrix4f poseMatrix(float x, float y, float z, float pitchDegrees,
                           float rollDegrees, float yawDegrees) {
  const float pitch = pitchDegrees * kDegreesToRadians;
  const float roll = rollDegrees * kDegreesToRadians;
  const float yaw = yawDegrees * kDegreesToRadians;
  Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
  // 当前数据约定为 R = Rz(yaw) * Ry(roll) * Rx(pitch)。注意参数名沿用
  // 上游字段，但这里实际把 pitch 绕 X、roll 绕 Y、heading 的相反数绕 Z。
  // 修改旋转顺序、轴或 heading 符号都会整体改变最终地图方向。
  transform.block<3, 3>(0, 0) =
      Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix() *
      Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitY()).toRotationMatrix() *
      Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitX()).toRotationMatrix();
  transform.block<3, 1>(0, 3) = Eigen::Vector3f{x, y, z};
  return transform;
}

class Converter {
 public:
  Converter(Options options, std::map<std::string, MapInfo> mappings)
      : options_(std::move(options)), mappings_(std::move(mappings)) {}

  int run() {
    if (!fs::is_regular_file(options_.input)) {
      throw std::runtime_error("输入 rtfbag 不存在: " + options_.input.string());
    }
    if (!options_.mcapOutput.empty() &&
        options_.mcapOutput.lexically_normal() ==
            options_.output.lexically_normal()) {
      throw std::runtime_error("data_clip 与 ROS2 MCAP 输出目录不能相同");
    }

    if (options_.requireLidarImuCoverage) {
      appendImuCoverage(options_.input);
      for (const fs::path& lookahead : options_.imuLookaheadBags) {
        if (!fs::is_regular_file(lookahead)) {
          throw std::runtime_error("IMU 前视 rtfbag 不存在: " +
                                   lookahead.string());
        }
        appendImuCoverage(lookahead);
      }
      std::sort(imuCoverageTimestamps_.begin(),
                imuCoverageTimestamps_.end());
      imuCoverageTimestamps_.erase(
          std::unique(imuCoverageTimestamps_.begin(),
                      imuCoverageTimestamps_.end()),
          imuCoverageTimestamps_.end());
      if (!imuCoverageTimestamps_.empty()) {
        info("Lidar/IMU coverage: samples=" +
             std::to_string(imuCoverageTimestamps_.size()) +
             ", first_ns=" +
             std::to_string(imuCoverageTimestamps_.front()) +
             ", last_ns=" +
             std::to_string(imuCoverageTimestamps_.back()));
      }
    }

    fs::remove_all(options_.output);
    fs::create_directories(options_.output);
    if (!options_.mcapOutput.empty()) {
      fs::remove_all(options_.mcapOutput);
      fs::create_directories(options_.mcapOutput);
      mcapWriter_ =
          std::make_unique<groundextractor::rtf2ros::McapRos2Writer>(
              options_.mcapOutput);
    }
    rtf::rtfbag::RtfBagReader reader(options_.input.string());
    if (reader.Init() !=
        rtf::rtfbag::RtfBagReader::ErrorCode::SUCCESS) {
      throw std::runtime_error("初始化 RtfBagReader 失败");
    }

    info("Converting " + options_.input.string() + " to " +
         options_.output.string());
    rtf::rtfbag::RtfBagReader::EventMsg event;
    double endMilliseconds = std::numeric_limits<double>::infinity();
    bool firstMatched = true;
    while (reader.ReadEventMsg(event) !=
           rtf::rtfbag::RtfBagReader::ErrorCode::WRONG_READ) {
      const auto mapping = findMapping(event.GetEventName());
      if (mapping == nullptr || !selected(event.GetEventName(), *mapping)) {
        continue;
      }
      if (firstMatched) {
        endMilliseconds =
            static_cast<double>(event.GetTimeStamp()) +
            options_.durationSeconds * 1000.0;
        firstMatched = false;
      }
      if (static_cast<double>(event.GetTimeStamp()) > endMilliseconds) break;

      ++matchedMessages_;
      if (mapping->type == kLidarType) {
        convertLidar(event, *mapping);
      } else if (mapping->type == kImuType) {
        convertImu(event, *mapping);
      } else if (mapping->type == kEncodedCameraType) {
        convertEncodedCamera(event, *mapping);
      } else if (mapping->type == kDecodedCameraType) {
        convertDecodedCamera(event, *mapping);
      }
    }

    if (imuOutput_.is_open()) {
      imuOutput_.close();
      if (!imuOutput_) throw std::runtime_error("写入 IMU.csv 失败");
    }
    if (matchedMessages_ == 0U) {
      throw std::runtime_error(
          "bag 中没有匹配 event_map_topic.yaml 的事件");
    }
    if (lidarMessages_ > droppedLidarWithoutImuCoverage_ &&
        lidarPoints_ == 0U) {
      throw std::runtime_error(
          "读取到雷达消息，但所有点云均为空；载荷布局不受支持");
    }
    if (encodedCameraMessages_ > 0U && savedImages_ == 0U) {
      throw std::runtime_error(
          "读取到编码图像消息，但没有成功解码任何图像");
    }
    if (mcapWriter_) mcapWriter_->finalize();

    info("Summary: matched=" + std::to_string(matchedMessages_) +
         ", lidar_messages=" + std::to_string(lidarMessages_) +
         ", written_lidar_messages=" +
         std::to_string(lidarMessages_ - droppedLidarWithoutImuCoverage_) +
         ", dropped_lidar_without_imu_coverage=" +
         std::to_string(droppedLidarWithoutImuCoverage_) +
         ", lidar_points=" + std::to_string(lidarPoints_) +
         ", empty_lidar_messages=" + std::to_string(emptyLidarMessages_) +
         ", imu_messages=" + std::to_string(imuMessages_) +
         ", navsat_fix_messages=" + std::to_string(navSatFixMessages_) +
         ", odometry_messages=" + std::to_string(odometryMessages_) +
         ", ins_status_messages=" + std::to_string(insStatusMessages_) +
         ", encoded_camera=" + std::to_string(encodedCameraMessages_) +
         ", saved_images=" + std::to_string(savedImages_) +
         ", mcap_messages=" +
         std::to_string(mcapWriter_ ? mcapWriter_->messageCount() : 0U));
    return 0;
  }

 private:
  void appendImuCoverage(const fs::path& input) {
    rtf::rtfbag::RtfBagReader reader(input.string());
    if (reader.Init() !=
        rtf::rtfbag::RtfBagReader::ErrorCode::SUCCESS) {
      throw std::runtime_error("IMU 包络预扫描失败: " + input.string());
    }

    std::set<std::string> imuEvents;
    const auto addImuEvent = [this, &imuEvents](const std::string& eventName) {
      const MapInfo* mapping = findMapping(eventName);
      if (mapping != nullptr && mapping->type == kImuType) {
        imuEvents.insert(eventName);
      }
    };
    const auto bagInfo = reader.GetBagInfo();
    for (const auto& entry : bagInfo.GetEventInfoList()) {
      addImuEvent(entry.first);
    }
    for (const auto& entry : bagInfo.GetMultiEventInfoList()) {
      addImuEvent(entry.first);
    }

    for (const std::string& eventName : imuEvents) {
      rtf::rtfbag::RtfBagReader::EventMsg event;
      while (true) {
        const auto result = reader.ReadEventMsg(eventName, event);
        if (result == rtf::rtfbag::RtfBagReader::ErrorCode::WRONG_READ) {
          break;
        }
        if (result != rtf::rtfbag::RtfBagReader::ErrorCode::SUCCESS &&
            result !=
                rtf::rtfbag::RtfBagReader::ErrorCode::HAS_NEXT_FRAME &&
            result != rtf::rtfbag::RtfBagReader::ErrorCode::LAST_FRAME) {
          throw std::runtime_error(
              "无法读取 IMU 包络 event（错误码=" +
              std::to_string(static_cast<unsigned int>(result)) +
              "）: " + eventName);
        }
        vrtf::serialize::dds::Deserializer<tstDriverImuMsg> deserializer(
            event.GetBuffer().data(), event.GetBufferSize());
        const tstDriverImuMsg message = deserializer.GetValue();
        imuCoverageTimestamps_.push_back(
            groundextractor::rtf2ros::imuTimestampNanoseconds(
                message.i8_time_century, message.i8_time_year,
                message.i8_time_month, message.i8_time_day,
                message.i8_time_hour, message.i8_time_minute,
                message.i8_time_second, message.f_time_h_second));
        if (result == rtf::rtfbag::RtfBagReader::ErrorCode::LAST_FRAME) {
          break;
        }
      }
    }
  }

  bool hasImuEnvelope(std::uint64_t scanStart,
                      std::uint64_t scanEnd) const {
    if (imuCoverageTimestamps_.empty() || scanEnd < scanStart) return false;

    const auto afterStart = std::upper_bound(
        imuCoverageTimestamps_.begin(), imuCoverageTimestamps_.end(),
        scanStart);
    if (afterStart == imuCoverageTimestamps_.begin()) return false;
    const std::uint64_t left = *std::prev(afterStart);

    const auto atOrAfterEnd = std::lower_bound(
        imuCoverageTimestamps_.begin(), imuCoverageTimestamps_.end(),
        scanEnd);
    if (atOrAfterEnd == imuCoverageTimestamps_.end()) return false;
    const std::uint64_t right = *atOrAfterEnd;
    return scanStart - left <= kMaximumImuBracketGapNanoseconds &&
           right - scanEnd <= kMaximumImuBracketGapNanoseconds;
  }

  const MapInfo* findMapping(const std::string& rawEvent) const {
    auto position = mappings_.find(rawEvent);
    if (position != mappings_.end()) return &position->second;
    position = mappings_.find(normalizeEventName(rawEvent));
    return position == mappings_.end() ? nullptr : &position->second;
  }

  bool selected(const std::string& rawEvent, const MapInfo& mapping) const {
    if (options_.selectedEvents.empty()) return true;
    if (options_.selectedEvents.count(rawEvent) > 0U ||
           options_.selectedEvents.count(normalizeEventName(rawEvent)) > 0U ||
           options_.selectedEvents.count(mapping.topic) > 0U) {
      return true;
    }
    return std::any_of(
        mapping.derivedTopics.begin(), mapping.derivedTopics.end(),
        [this](const auto& entry) {
          return options_.selectedEvents.count(entry.second.topic) > 0U;
        });
  }

  void convertLidar(const rtf::rtfbag::RtfBagReader::EventMsg& event,
                    const MapInfo& mapping) {
    const auto* bytes = event.GetBuffer().data();
    const std::size_t byteCount = event.GetBufferSize();
    vrtf::serialize::dds::Deserializer<tstDriverLidarMsg> standardDeserializer(
        bytes, byteCount);
    const std::size_t standardDecodedSize = standardDeserializer.GetSize();
    const tstDriverLidarMsg standard = standardDeserializer.GetValue();

    vrtf::serialize::dds::Deserializer<CompactDriverLidarMsgV61>
        compactDeserializer(bytes, byteCount);
    const std::size_t compactDecodedSize = compactDeserializer.GetSize();
    CompactDriverLidarMsgV61 compactCandidate = compactDeserializer.GetValue();

    // Never select a layout merely because a mismatched deserializer happened
    // to produce a non-empty vector.  Both layouts must consume the complete
    // DDS payload and satisfy their own field/time contract.  Prefer the
    // current ARXML layout when it is valid.
    bool compactLayout = false;
    bool compactExactButInvalid = false;
    CompactDriverLidarMsgV61 compact;
    if (compactDecodedSize == byteCount) {
      const double candidateHeaderSeconds =
          static_cast<double>(compactCandidate.header.stamp.sec) +
          static_cast<double>(compactCandidate.header.stamp.nsec) * 1.0e-9;
      bool finitePoints = true;
      bool validTimeEnvelope =
          std::isfinite(candidateHeaderSeconds) &&
          candidateHeaderSeconds > 0.0;
      if (!compactCandidate.points.empty()) {
        const auto [minimum, maximum] = std::minmax_element(
            compactCandidate.points.begin(), compactCandidate.points.end(),
            [](const CompactSinglePointV61& left,
               const CompactSinglePointV61& right) {
              return left.timeOffset10Us < right.timeOffset10Us;
            });
        finitePoints = std::all_of(
            compactCandidate.points.begin(), compactCandidate.points.end(),
            [](const CompactSinglePointV61& point) {
              return std::isfinite(point.x) && std::isfinite(point.y) &&
                     std::isfinite(point.z);
            });
        const double candidateScanStart =
            compactCandidate.pointTimestampStart +
            static_cast<double>(minimum->timeOffset10Us) * 1.0e-5;
        const double candidateScanEnd =
            compactCandidate.pointTimestampStart +
            static_cast<double>(maximum->timeOffset10Us) * 1.0e-5;
        const double candidateSpan = candidateScanEnd - candidateScanStart;
        const double headerMinusFrame =
            candidateHeaderSeconds - compactCandidate.pointTimestampStart;
        validTimeEnvelope = validTimeEnvelope &&
            std::isfinite(candidateHeaderSeconds) &&
            std::isfinite(compactCandidate.pointTimestampStart) &&
            compactCandidate.pointTimestampStart > 0.0 &&
            headerMinusFrame >= -kLidarCompletionToleranceSeconds &&
            headerMinusFrame <= kMaximumLidarFrameDurationSeconds &&
            candidateSpan >= 0.0 &&
            candidateSpan <= kMaximumLidarFrameDurationSeconds &&
            candidateScanStart <=
                candidateHeaderSeconds + kLidarCompletionToleranceSeconds &&
            candidateScanEnd <=
                candidateHeaderSeconds + kLidarCompletionToleranceSeconds;
      }
      if (finitePoints && validTimeEnvelope) {
        compactLayout = true;
        compact = std::move(compactCandidate);
      } else {
        compactExactButInvalid = true;
      }
    }

    bool standardLayout = false;
    bool standardExactButInvalid = false;
    if (!compactLayout && standardDecodedSize == byteCount) {
      const double standardHeaderSeconds =
          static_cast<double>(standard.st_header.stamp.sec) +
          static_cast<double>(standard.st_header.stamp.nsec) * 1.0e-9;
      bool validStandard = std::isfinite(standardHeaderSeconds) &&
                           standardHeaderSeconds > 0.0;
      double minimumPointTime = std::numeric_limits<double>::infinity();
      double maximumPointTime = -std::numeric_limits<double>::infinity();
      for (const SinglePoint& point : standard.st_data) {
        validStandard = validStandard && std::isfinite(point.x) &&
                        std::isfinite(point.y) && std::isfinite(point.z) &&
                        std::isfinite(point.timestamp);
        minimumPointTime = std::min(minimumPointTime, point.timestamp);
        maximumPointTime = std::max(maximumPointTime, point.timestamp);
      }
      if (!standard.st_data.empty()) {
        validStandard = validStandard &&
                        maximumPointTime >= minimumPointTime &&
                        maximumPointTime - minimumPointTime <=
                            kMaximumLidarFrameDurationSeconds &&
                        std::abs(standardHeaderSeconds - minimumPointTime) <=
                            kMaximumLidarFrameDurationSeconds &&
                        std::abs(standardHeaderSeconds - maximumPointTime) <=
                            kMaximumLidarFrameDurationSeconds;
      }
      if (validStandard) {
        standardLayout = true;
      } else {
        standardExactButInvalid = true;
      }
    }

    if (!compactLayout && !standardLayout) {
      const std::string sizes =
          " (payload=" + std::to_string(byteCount) +
          ", compact_decoded=" + std::to_string(compactDecodedSize) +
          ", standard_decoded=" + std::to_string(standardDecodedSize) + ")";
      if (compactExactButInvalid) {
        throw std::runtime_error(
            "ConchPilot6.1 紧凑雷达已完整解码，但点或时间包络无效: " +
            mapping.topic + sizes);
      }
      if (standardExactButInvalid) {
        throw std::runtime_error(
            "ConchPilot5 标准雷达已完整解码，但点或时间包络无效: " +
            mapping.topic + sizes);
      }
      throw std::runtime_error("无法按受支持的雷达 DDS 布局完整解码: " +
                               mapping.topic + sizes);
    }

    const std::size_t pointCount =
        compactLayout ? compact.points.size() : standard.st_data.size();
    ++lidarMessages_;

    if (reportedLidarTopics_.insert(mapping.topic).second) {
      const auto height = compactLayout ? compact.height : standard.u32_height;
      const auto width = compactLayout ? compact.width : standard.u32_width;
      info("Lidar topic=" + mapping.topic + ", layout=" +
           (compactLayout ? "ConchPilot6.1-compact"
                          : "ConchPilot5-standard") +
           ", payload_bytes=" + std::to_string(byteCount) +
           ", height=" + std::to_string(height) +
           ", width=" + std::to_string(width) +
           ", decoded_points=" + std::to_string(pointCount));
    }

    const ::Header& header = compactLayout ? compact.header : standard.st_header;
    const double headerSeconds =
        static_cast<double>(header.stamp.sec) +
        static_cast<double>(header.stamp.nsec) * 1.0e-9;
    double scanStartSeconds = headerSeconds;
    double scanEndSeconds = headerSeconds;
    std::uint32_t compactMinimumOffset10Us = 0U;
    if (compactLayout && !compact.points.empty()) {
      const auto [minimum, maximum] = std::minmax_element(
          compact.points.begin(), compact.points.end(),
          [](const CompactSinglePointV61& left,
             const CompactSinglePointV61& right) {
            return left.timeOffset10Us < right.timeOffset10Us;
          });
      compactMinimumOffset10Us = minimum->timeOffset10Us;
      scanStartSeconds =
          compact.pointTimestampStart +
          static_cast<double>(compactMinimumOffset10Us) * 1.0e-5;
      scanEndSeconds =
          compact.pointTimestampStart +
          static_cast<double>(maximum->timeOffset10Us) * 1.0e-5;
    } else if (standardLayout && !standard.st_data.empty()) {
      scanStartSeconds = std::numeric_limits<double>::infinity();
      scanEndSeconds = -std::numeric_limits<double>::infinity();
      for (const SinglePoint& point : standard.st_data) {
        if (!std::isfinite(point.timestamp)) {
          throw std::runtime_error(
              "ConchPilot5 标准雷达存在非有限逐点时间戳: " +
              mapping.topic);
        }
        scanStartSeconds = std::min(scanStartSeconds, point.timestamp);
        scanEndSeconds = std::max(scanEndSeconds, point.timestamp);
      }
      if (!std::isfinite(scanStartSeconds) ||
          !std::isfinite(scanEndSeconds)) {
        scanStartSeconds = headerSeconds;
        scanEndSeconds = headerSeconds;
      }
      if (scanEndSeconds - scanStartSeconds >
              kMaximumLidarFrameDurationSeconds ||
          std::abs(headerSeconds - scanStartSeconds) >
              kMaximumLidarFrameDurationSeconds ||
          std::abs(headerSeconds - scanEndSeconds) >
              kMaximumLidarFrameDurationSeconds) {
        throw std::runtime_error(
            "ConchPilot5 标准雷达逐点时间与帧头不在同一时间包络: " +
            mapping.topic);
      }
    }
    const std::uint64_t scanStartNanoseconds =
        nanosecondsFromSeconds(scanStartSeconds);
    const std::uint64_t scanEndNanoseconds =
        nanosecondsFromSeconds(scanEndSeconds);
    if (options_.requireLidarImuCoverage &&
        !hasImuEnvelope(scanStartNanoseconds, scanEndNanoseconds)) {
      ++droppedLidarWithoutImuCoverage_;
      if (reportedDroppedLidarTopics_.insert(mapping.topic).second) {
        info("Dropping lidar frames without a real IMU envelope: topic=" +
             mapping.topic + ", first_scan_start_ns=" +
             std::to_string(scanStartNanoseconds) +
             ", first_scan_end_ns=" + std::to_string(scanEndNanoseconds));
      }
      return;
    }
    lidarPoints_ += pointCount;
    if (pointCount == 0U) ++emptyLidarMessages_;

    const fs::path directory = options_.output / mapping.topic;
    fs::create_directories(directory);
    const fs::path output =
        directory / timestampName(nanosecondTimestamp(header), ".bin");
    std::ofstream stream(output, std::ios::binary | std::ios::trunc);
    if (!stream) {
      throw std::runtime_error("无法创建雷达文件: " + output.string());
    }

    if (pointCount >
        std::numeric_limits<std::uint32_t>::max() / 24U) {
      throw std::runtime_error("单帧雷达点数超过 ROS2 PointCloud2 上限");
    }
    std::vector<std::uint8_t> rosPointBytes;
    if (mcapWriter_) rosPointBytes.reserve(pointCount * 24U);
    const auto writePoint = [&stream, &rosPointBytes, this](
                                float x, float y, float z, float intensity,
                                std::uint32_t ring,
                                float relativeTimeSeconds) {
      stream.write(reinterpret_cast<const char*>(&x), sizeof(x));
      stream.write(reinterpret_cast<const char*>(&y), sizeof(y));
      stream.write(reinterpret_cast<const char*>(&z), sizeof(z));
      stream.write(reinterpret_cast<const char*>(&intensity),
                   sizeof(intensity));
      stream.write(reinterpret_cast<const char*>(&ring), sizeof(ring));
      stream.write(reinterpret_cast<const char*>(&relativeTimeSeconds),
                   sizeof(relativeTimeSeconds));
      if (mcapWriter_) {
        groundextractor::rtf2ros::appendPointField(rosPointBytes, x);
        groundextractor::rtf2ros::appendPointField(rosPointBytes, y);
        groundextractor::rtf2ros::appendPointField(rosPointBytes, z);
        groundextractor::rtf2ros::appendPointField(rosPointBytes, intensity);
        groundextractor::rtf2ros::appendPointField(rosPointBytes, ring);
        groundextractor::rtf2ros::appendPointField(rosPointBytes,
                                                   relativeTimeSeconds);
      }
    };

    if (compactLayout) {
      for (const CompactSinglePointV61& point : compact.points) {
        const float relativeTimeSeconds = static_cast<float>(
            static_cast<double>(point.timeOffset10Us -
                                compactMinimumOffset10Us) *
            1.0e-5);
        writePoint(point.x, point.y, point.z,
                   static_cast<float>(point.intensity),
                   static_cast<std::uint32_t>(point.ring),
                   relativeTimeSeconds);
      }
    } else {
      for (const SinglePoint& point : standard.st_data) {
        const float relativeTimeSeconds =
            std::isfinite(point.timestamp)
                ? static_cast<float>(point.timestamp - scanStartSeconds)
                : 0.0F;
        writePoint(point.x, point.y, point.z, point.intensity, point.ring,
                   relativeTimeSeconds);
      }
    }
    if (!stream) {
      throw std::runtime_error("写入雷达文件失败: " + output.string());
    }
    if (mcapWriter_) {
      mcapWriter_->write(
          mapping.topic, "sensor_msgs/msg/PointCloud2",
          groundextractor::rtf2ros::pointCloud2Schema(),
          scanStartNanoseconds,
          groundextractor::rtf2ros::pointCloud2Message(
              scanStartNanoseconds, mapping.topic, rosPointBytes,
              static_cast<std::uint32_t>(pointCount)));
    }
    if (reportedLidarTimingTopics_.insert(mapping.topic).second) {
      info("Lidar timing topic=" + mapping.topic +
           ", header_minus_scan_start_ms=" +
           std::to_string((headerSeconds - scanStartSeconds) * 1000.0) +
           ", point_span_ms=" +
           std::to_string((scanEndSeconds - scanStartSeconds) * 1000.0) +
           "; ROS2 header=scan_start, point timestamp=relative_seconds");
    }
  }

  void convertImu(const rtf::rtfbag::RtfBagReader::EventMsg& event,
                  const MapInfo& mapping) {
    // tstDriverImuMsg 字段说明（准确单位、轴正方向和状态枚举仍应以车辆/INS
    // 接口 ICD 为准；本仓库只有生成的数据结构，没有厂家单位定义）：
    //
    // 1. 融合位置和姿态
    //    d_pos_lon / d_pos_lat : 经度、纬度；写入 NavSatFix。
    //    f_pos_alt             : 融合高程；作为地图平移 z 使用。
    //    st_point_3d.x/y       : INS 已给出的局部平面坐标；作为地图平移 x/y。
    //    st_point_3d.z         : 上游固定写 0；Odometry 的 z 使用 f_pos_alt。
    //    f_angle_pitch/roll/
    //    heading               : 融合俯仰、横滚、航向角；按“度”转换，
    //                            生成 Rz(-heading)*Ry(roll)*Rx(pitch)。
    //
    // 2. 时间和定位质量
    //    i8_time_century/year/month/day/hour/minute/second +
    //    f_time_h_second       : 组合为 UTC Unix 纳秒，作为同步主时间戳。
    //    d_time                : 上游另一时间字段，本项目未使用。
    //    i8_ins_pos_mode       : 厂商 INS 定位模式，写入 ins_status；NavSatFix
    //                            只据 0/非 0 映射为 NO_FIX/FIX。
    //    u8_gps_num_sats       : 卫星数，写入 ins_status。
    //
    // 3. 运动量
    //    f_angle_rate_x/y/z、f_accel_x/y/z : CGI-610 通过独立 CAN ID 给出的
    //                            vehicle 通道。驱动源码未展示该通道在设备内部
    //                            的生成算法；样例数据表明其不等同于 raw 通道。
    //    f_vel_forward/lateral/
    //    under/base            : E/N/D 速度与速度标量；E/N/U 向量旋转到传感器
    //                            RFU 后写入 Odometry，标量写入 ins_status。
    //
    // 4. 原始量、精度和车轮信息
    //    f_angle_rate_raw_x/y/z、f_accel_raw_x/y/z : CGI-610 标为 raw 的独立
    //                            CAN 通道；MCAP 的标准 Imu 使用这些量。
    //    f_pos_e/n/u_sigma、f_vel_sigma、
    //    f_angle_heading/pitch_sigma、f_roll_sigma : 位置/速度/姿态精度指标。
    //    d_wheel_speed_fl/fr/rl/rr                 : 四轮轮速。
    //    ui16_wheel_pluse_counter_lf/lr/rf/rr      : 四轮脉冲计数。
    //
    // 因此，本项目所谓“IMU 位姿”实际是 INS 融合结果，不是通过本项目对
    // accelerometer/gyroscope 做积分得到的。
    vrtf::serialize::dds::Deserializer<tstDriverImuMsg> deserializer(
        event.GetBuffer().data(), event.GetBufferSize());
    const tstDriverImuMsg message = deserializer.GetValue();
    ++imuMessages_;

    // A malformed navigation snapshot must not become a syntactically valid
    // ROS message: downstream filters otherwise have no way to distinguish it
    // from a real high-dynamic sample.  Zero sigma is valid and means unknown;
    // NaN/Inf or a negative sigma is corruption.
    const std::array<double, 28> finiteValues{
        message.d_pos_lon,
        message.d_pos_lat,
        message.f_pos_alt,
        message.st_point_3d.x,
        message.st_point_3d.y,
        message.f_angle_pitch,
        message.f_angle_roll,
        message.f_angle_heading,
        message.f_angle_rate_raw_x,
        message.f_angle_rate_raw_y,
        message.f_angle_rate_raw_z,
        message.f_accel_raw_x,
        message.f_accel_raw_y,
        message.f_accel_raw_z,
        message.f_vel_lateral,
        message.f_vel_forward,
        message.f_vel_under,
        message.f_vel_base,
        message.f_pos_e_sigma,
        message.f_pos_n_sigma,
        message.f_pos_u_sigma,
        message.f_vel_sigma,
        message.f_angle_heading_sigma,
        message.f_angle_pitch_sigma,
        message.f_roll_sigma,
        message.f_time_h_second,
        message.d_time,
        message.st_point_3d.z};
    if (!std::all_of(finiteValues.begin(), finiteValues.end(),
                     [](double value) { return std::isfinite(value); }) ||
        message.d_pos_lat < -90.0 || message.d_pos_lat > 90.0 ||
        message.d_pos_lon < -180.0 || message.d_pos_lon > 180.0 ||
        message.f_pos_e_sigma < 0.0F || message.f_pos_n_sigma < 0.0F ||
        message.f_pos_u_sigma < 0.0F || message.f_vel_sigma < 0.0F ||
        message.f_angle_heading_sigma < 0.0F ||
        message.f_angle_pitch_sigma < 0.0F || message.f_roll_sigma < 0.0F) {
      throw std::runtime_error("IMU/INS 消息包含无效数值");
    }

    // CSV/pose.json 真正使用的世界位姿：
    // translation = [st_point_3d.x, st_point_3d.y, f_pos_alt]。
    // 项目不会从 d_pos_lat/d_pos_lon 推导矿山局部坐标。因此仅当上游 INS
    // 的 st_point_3d 原点被配置为矿山原点时，默认输出才是矿山原点坐标。
    const Eigen::Matrix4f transform =
        poseMatrix(message.st_point_3d.x, message.st_point_3d.y,
                   message.f_pos_alt, message.f_angle_pitch,
                   message.f_angle_roll, -message.f_angle_heading);
    const Eigen::Quaternionf quaternion(transform.block<3, 3>(0, 0));
    const Eigen::Vector3f translation = transform.block<3, 1>(0, 3);

    // 使用消息内部 UTC 日历时间而不是 RTF 收包时间或 d_time。雷达/相机随后
    // 都按这个纳秒时间轴寻找最近的 IMU 位姿。
    const std::uint64_t timestamp =
        groundextractor::rtf2ros::imuTimestampNanoseconds(
            message.i8_time_century, message.i8_time_year,
            message.i8_time_month, message.i8_time_day,
            message.i8_time_hour, message.i8_time_minute,
            message.i8_time_second, message.f_time_h_second);

    if (!imuOutput_.is_open()) {
      const fs::path directory = options_.output / "imu";
      fs::create_directories(directory);
      imuOutput_.open(directory / "IMU.csv",
                      std::ios::out | std::ios::trunc);
      if (!imuOutput_) throw std::runtime_error("无法创建 IMU.csv");
      imuOutput_ << std::setprecision(9);
    }
    // IMU.csv 固定契约：
    // timestamp_ns,qx,qy,qz,qw,tx,ty,tz
    // 四元数表示 IMU/INS 局部坐标到上游导航世界坐标的旋转，平移保留上游
    // st_point_3d/alt 的原点；这里不减首帧，也不改变为车辆起点坐标。
    imuOutput_ << timestamp << ',' << quaternion.x() << ',' << quaternion.y()
               << ',' << quaternion.z() << ',' << quaternion.w() << ','
               << translation.x() << ',' << translation.y() << ','
               << translation.z() << '\n';

    if (mcapWriter_) {
      // CGI-610 在车端把原生 RFU(x右/y前/z上) raw 量改成了兼容戴世的
      // FRD(x前/y右/z下)。这里撤销该重排，并把 deg/s 转成 ROS 要求的
      // rad/s。车端代码已把 raw 加速度从 g 换算为 m/s^2；样例包中该通道
      // 静止/低动态时的模长约为 g，不能再给 z 轴固定加 9.8。该映射与车端
      // lio_odometry.cpp 的消费逻辑一致。
      // 注意 f_accel_x/y/z 和 f_accel_raw_x/y/z 来自两个独立 CAN 通道；
      // 前者不能靠交换 xy、翻转 z、再固定补 g 精确重构后者。旧 MCAP 使用
      // 的是前者，因此旧/新数值只能按各自 rtfbag 源字段核对，不能互相反推。
      const groundextractor::rtf2ros::NormalizedImuSample normalized =
          groundextractor::rtf2ros::normalizeStoredImu({
              message.f_angle_pitch,
              message.f_angle_roll,
              message.f_angle_heading,
              message.f_angle_pitch_sigma,
              message.f_roll_sigma,
              message.f_angle_heading_sigma,
              {message.f_angle_rate_raw_x, message.f_angle_rate_raw_y,
               message.f_angle_rate_raw_z},
              {message.f_accel_raw_x, message.f_accel_raw_y,
               message.f_accel_raw_z}});
      groundextractor::rtf2ros::RosImuValues values;
      values.orientation = normalized.orientation;
      values.orientationCovariance = normalized.orientationCovariance;
      values.angularVelocity = normalized.angularVelocityRadiansPerSecond;
      // tstDriverImuMsg 没有陀螺或加速度计 sigma/covariance 字段；位置、
      // 速度和姿态 sigma 不能冒充原始 IMU 测量协方差。ROS 约定全零表示
      // 协方差未知，故保留 RosImuValues 对应矩阵的默认零值。
      values.linearAcceleration =
          normalized.linearAccelerationMetersPerSecondSquared;
      mcapWriter_->write(
          mapping.topic, "sensor_msgs/msg/Imu",
          groundextractor::rtf2ros::imuSchema(),
          timestamp,
          groundextractor::rtf2ros::imuMessage(
              timestamp,
              groundextractor::rtf2ros::kNormalizedImuFrameId, values));

      // RTK/INS 信息不能塞入 sensor_msgs/Imu 的 covariance。使用与 IMU
      // 相同的时间戳发布三个语义独立的消息：经纬高、局部位姿/速度，以及
      // ROS 标准状态枚举无法无损表达的厂商模式和卫星数。
      groundextractor::rtf2ros::RosNavSatFixValues navSat;
      navSat.status = message.i8_ins_pos_mode == 0 ? -1 : 0;
      // 原消息没有星座服务位，保持 0（未知），不臆造 GPS/北斗类型。
      navSat.service = 0U;
      navSat.latitude = message.d_pos_lat;
      navSat.longitude = message.d_pos_lon;
      navSat.altitude = message.f_pos_alt;
      navSat.positionCovariance[0] =
          varianceOrZero(message.f_pos_e_sigma);
      navSat.positionCovariance[4] =
          varianceOrZero(message.f_pos_n_sigma);
      navSat.positionCovariance[8] =
          varianceOrZero(message.f_pos_u_sigma);
      // NavSatFix: 0=UNKNOWN, 2=DIAGONAL_KNOWN。任一 sigma 为 0 时不能
      // 宣称完整三轴对角协方差已知。
      navSat.positionCovarianceType =
          message.f_pos_e_sigma > 0.0F && message.f_pos_n_sigma > 0.0F &&
                  message.f_pos_u_sigma > 0.0F
              ? 2U
              : 0U;
      mcapWriter_->write(
          mapping.derivedTopics.at("navsat_fix").topic,
          mapping.derivedTopics.at("navsat_fix").type,
          groundextractor::rtf2ros::navSatFixSchema(),
          timestamp,
          groundextractor::rtf2ros::navSatFixMessage(
              timestamp,
              groundextractor::rtf2ros::kInsPoseReferenceFrameId, navSat));
      ++navSatFixMessages_;

      groundextractor::rtf2ros::RosOdometryValues odometry;
      // 平移来自后轴参考点，不能把 child_frame_id 冒充物理 IMU；两者仅轴向
      // 同为 RFU。LIVO 必须应用标定杆臂后才得到 IMU 中心位姿。
      odometry.childFrameId =
          groundextractor::rtf2ros::kInsPoseReferenceFrameId;
      odometry.position = {message.st_point_3d.x, message.st_point_3d.y,
                           message.f_pos_alt};
      odometry.orientation = normalized.orientation;
      // nav_msgs/Odometry covariance order: x,y,z,rot_x,rot_y,rot_z。
      odometry.poseCovariance[0] = varianceOrZero(message.f_pos_e_sigma);
      odometry.poseCovariance[7] = varianceOrZero(message.f_pos_n_sigma);
      odometry.poseCovariance[14] = varianceOrZero(message.f_pos_u_sigma);
      odometry.poseCovariance[21] =
          groundextractor::rtf2ros::varianceFromDegrees(
              message.f_angle_pitch_sigma);
      odometry.poseCovariance[28] =
          groundextractor::rtf2ros::varianceFromDegrees(
              message.f_roll_sigma);
      odometry.poseCovariance[35] =
          groundextractor::rtf2ros::varianceFromDegrees(
              message.f_angle_heading_sigma);

      // 源速度是导航 ENU：lateral=East、forward=North、under=Down。
      // Odometry 规范要求 twist 使用 child_frame_id，故用姿态的逆旋转将
      // ENU 速度转到 child 的同向 RFU 轴，而不是把 ENU 分量直接冒充本体速度。
      const Eigen::Vector3f velocityEnu{message.f_vel_lateral,
                                        message.f_vel_forward,
                                        -message.f_vel_under};
      const Eigen::Vector3f velocityRfu =
          transform.block<3, 3>(0, 0).transpose() * velocityEnu;
      odometry.linearVelocity = {velocityRfu.x(), velocityRfu.y(),
                                 velocityRfu.z()};
      // rtfbag 只保留一个总速度 sigma，无法可靠生成三轴 twist covariance；
      // 该 sigma 原值在 ins_status 中保留，Odometry twist covariance 为未知。
      mcapWriter_->write(
          mapping.derivedTopics.at("odometry").topic,
          mapping.derivedTopics.at("odometry").type,
          groundextractor::rtf2ros::odometrySchema(),
          timestamp,
          groundextractor::rtf2ros::odometryMessage(
              timestamp, kRtkLocalFrameId,
              odometry));
      ++odometryMessages_;

      const groundextractor::rtf2ros::InsStatusValues insStatus{
          message.i8_ins_pos_mode, message.u8_gps_num_sats,
          message.f_vel_base, message.f_vel_sigma};
      mcapWriter_->write(
          mapping.derivedTopics.at("ins_status").topic,
          mapping.derivedTopics.at("ins_status").type,
          groundextractor::rtf2ros::diagnosticArraySchema(),
          timestamp,
          groundextractor::rtf2ros::insStatusMessage(
              timestamp,
              groundextractor::rtf2ros::kNormalizedImuFrameId, insStatus));
      ++insStatusMessages_;
    }
  }

  void convertEncodedCamera(
      const rtf::rtfbag::RtfBagReader::EventMsg& event,
      const MapInfo& mapping) {
    ++encodedCameraMessages_;
    vrtf::serialize::dds::Deserializer<
        ara::camera::CameraPublishEncodedStruct>
        deserializer(event.GetBuffer().data(), event.GetBufferSize());
    const auto message = deserializer.GetValue();
    const std::uint64_t timestamp =
        nanosecondTimestamp(message.CameraHeader);
    auto& decoder = cameraDecoders_[mapping.topic];
    if (!decoder) decoder = std::make_unique<H265Decoder>();
    const std::optional<cv::Mat> image =
        decoder->decode(message.RawData.data(), message.RawData.size());
    auto& dimensions = cameraDimensions_[mapping.topic];
    if (image.has_value()) {
      dimensions.first = static_cast<std::int32_t>(image->cols);
      dimensions.second = static_cast<std::int32_t>(image->rows);
    }
    if (mcapWriter_) {
      const std::uint64_t pts = cameraPacketPts_[mapping.topic]++;
      mcapWriter_->write(
          mapping.derivedTopics.at("ffmpeg").topic,
          mapping.derivedTopics.at("ffmpeg").type,
          groundextractor::rtf2ros::ffmpegPacketSchema(), timestamp,
          groundextractor::rtf2ros::ffmpegPacketMessage(
              timestamp, mapping.topic, dimensions.first, dimensions.second,
              "hevc", pts,
              isH265KeyFrame(message.RawData.data(), message.RawData.size())
                  ? AV_PKT_FLAG_KEY
                  : 0U,
              message.RawData.data(), message.RawData.size()));
    }
    if (!image.has_value()) return;
    saveImage(mapping.topic, timestamp, *image);
  }

  void convertDecodedCamera(
      const rtf::rtfbag::RtfBagReader::EventMsg& event,
      const MapInfo& mapping) {
    vrtf::serialize::dds::Deserializer<
        ara::camera::CameraPublishDecodedStruct>
        deserializer(event.GetBuffer().data(), event.GetBufferSize());
    const auto message = deserializer.GetValue();
    const std::size_t expected =
        static_cast<std::size_t>(message.Width) *
        static_cast<std::size_t>(message.Height) * 3U / 2U;
    if (message.Width == 0U || message.Height == 0U ||
        message.RawData.size() < expected) {
      throw std::runtime_error("解码相机消息尺寸无效: topic=" +
                               mapping.topic);
    }
    cv::Mat yuv(static_cast<int>(message.Height * 3U / 2U),
                static_cast<int>(message.Width), CV_8UC1,
                const_cast<std::uint8_t*>(message.RawData.data()));
    cv::Mat image;
    cv::cvtColor(yuv, image, cv::COLOR_YUV2BGR_NV12);
    const std::uint64_t timestamp =
        nanosecondTimestamp(message.CameraHeader);
    if (mcapWriter_) {
      mcapWriter_->write(
          mapping.topic, "sensor_msgs/msg/Image",
          groundextractor::rtf2ros::imageSchema(), timestamp,
          groundextractor::rtf2ros::imageMessage(
              timestamp, mapping.topic, static_cast<std::uint32_t>(image.rows),
              static_cast<std::uint32_t>(image.cols), "bgr8",
              static_cast<std::uint32_t>(image.step), image.data,
              image.total() * image.elemSize()));
    }
    saveImage(mapping.topic, timestamp, image);
  }

  void saveImage(const std::string& topic, std::uint64_t timestamp,
                 const cv::Mat& image) {
    const fs::path directory = options_.output / topic;
    fs::create_directories(directory);
    const fs::path output =
        directory / timestampName(timestamp, ".jpeg");
    if (!cv::imwrite(output.string(), image)) {
      throw std::runtime_error("写入图像失败: " + output.string());
    }
    ++savedImages_;
  }

  Options options_;
  std::map<std::string, MapInfo> mappings_;
  std::ofstream imuOutput_;
  std::unordered_map<std::string, std::unique_ptr<H265Decoder>>
      cameraDecoders_;
  std::unordered_map<std::string, std::pair<std::int32_t, std::int32_t>>
      cameraDimensions_;
  std::unordered_map<std::string, std::uint64_t> cameraPacketPts_;
  std::vector<std::uint64_t> imuCoverageTimestamps_;
  std::set<std::string> reportedLidarTopics_;
  std::set<std::string> reportedLidarTimingTopics_;
  std::set<std::string> reportedDroppedLidarTopics_;
  std::unique_ptr<groundextractor::rtf2ros::McapRos2Writer> mcapWriter_;
  std::size_t matchedMessages_{0U};
  std::size_t lidarMessages_{0U};
  std::size_t lidarPoints_{0U};
  std::size_t emptyLidarMessages_{0U};
  std::size_t droppedLidarWithoutImuCoverage_{0U};
  std::size_t imuMessages_{0U};
  std::size_t navSatFixMessages_{0U};
  std::size_t odometryMessages_{0U};
  std::size_t insStatusMessages_{0U};
  std::size_t encodedCameraMessages_{0U};
  std::size_t savedImages_{0U};
};

}  // namespace

int main(int argc, char** argv) {
  try {
    Options options = parseOptions(argc, argv);
    std::map<std::string, MapInfo> mappings = loadEventMap(options.eventMap);
    if (options.list) {
      std::cout << "Supported events:\n";
      for (const auto& [event, mapping] : mappings) {
        std::cout << event << " -> " << mapping.topic << " as ["
                  << mapping.type << "]\n";
        for (const auto& [role, output] : mapping.derivedTopics) {
          std::cout << "  derived " << role << " -> " << output.topic
                    << " as [" << output.type << "]\n";
        }
      }
      return 0;
    }
    return Converter(std::move(options), std::move(mappings)).run();
  } catch (const std::exception& exception) {
    error(exception.what());
    return 1;
  }
}
