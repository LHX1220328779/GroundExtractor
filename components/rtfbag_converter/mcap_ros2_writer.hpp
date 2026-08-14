#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace groundextractor::rtf2ros {

namespace fs = std::filesystem;

class CdrWriter {
 public:
  CdrWriter() : bytes_{0x00U, 0x01U, 0x00U, 0x00U} {}

  void boolean(bool value) { bytes_.push_back(value ? 1U : 0U); }
  void int8(std::int8_t value) {
    bytes_.push_back(static_cast<std::uint8_t>(value));
  }
  void uint8(std::uint8_t value) { bytes_.push_back(value); }
  void uint16(std::uint16_t value) { primitive(value); }
  void int32(std::int32_t value) { primitive(value); }
  void uint32(std::uint32_t value) { primitive(value); }
  void uint64(std::uint64_t value) { primitive(value); }
  void float32(float value) { primitive(value); }
  void float64(double value) { primitive(value); }

  void string(const std::string& value) {
    align(4U);
    if (value.size() >= std::numeric_limits<std::uint32_t>::max()) {
      throw std::runtime_error("ROS2 CDR 字符串过长");
    }
    uint32(static_cast<std::uint32_t>(value.size() + 1U));
    bytes_.insert(bytes_.end(), value.begin(), value.end());
    bytes_.push_back(0U);
  }

  void byteSequence(const std::uint8_t* data, std::size_t size) {
    align(4U);
    if (size > std::numeric_limits<std::uint32_t>::max()) {
      throw std::runtime_error("ROS2 CDR 字节序列过长");
    }
    uint32(static_cast<std::uint32_t>(size));
    if (size > 0U) bytes_.insert(bytes_.end(), data, data + size);
  }

  void byteSequence(const std::vector<std::uint8_t>& data) {
    byteSequence(data.data(), data.size());
  }

  [[nodiscard]] const std::vector<std::uint8_t>& bytes() const {
    return bytes_;
  }

 private:
  template <typename T>
  void primitive(T value) {
    static_assert(std::is_trivially_copyable_v<T>);
    align(sizeof(T));
    const auto* begin = reinterpret_cast<const std::uint8_t*>(&value);
    bytes_.insert(bytes_.end(), begin, begin + sizeof(T));
  }

  void align(std::size_t alignment) {
    const std::size_t payloadSize = bytes_.size() - 4U;
    const std::size_t padding =
        (alignment - payloadSize % alignment) % alignment;
    bytes_.insert(bytes_.end(), padding, 0U);
  }

  std::vector<std::uint8_t> bytes_;
};

inline void writeHeader(CdrWriter& writer, std::uint64_t timestamp,
                        const std::string& frameId) {
  writer.int32(static_cast<std::int32_t>(timestamp / 1000000000ULL));
  writer.uint32(static_cast<std::uint32_t>(timestamp % 1000000000ULL));
  writer.string(frameId);
}

inline std::vector<std::uint8_t> pointCloud2Message(
    std::uint64_t timestamp, const std::string& frameId,
    const std::vector<std::uint8_t>& points, std::uint32_t pointCount) {
  constexpr std::uint32_t kPointStep = 24U;
  if (pointCount >
      std::numeric_limits<std::uint32_t>::max() / kPointStep) {
    throw std::runtime_error("PointCloud2 row_step 超出 uint32 范围");
  }
  if (points.size() != static_cast<std::size_t>(pointCount) * kPointStep) {
    throw std::runtime_error("PointCloud2 点数据尺寸与点数不一致");
  }
  CdrWriter writer;
  writeHeader(writer, timestamp, frameId);
  writer.uint32(1U);
  writer.uint32(pointCount);
  writer.uint32(6U);
  const auto field = [&writer](const std::string& name, std::uint32_t offset,
                               std::uint8_t datatype) {
    writer.string(name);
    writer.uint32(offset);
    writer.uint8(datatype);
    writer.uint32(1U);
  };
  field("x", 0U, 7U);
  field("y", 4U, 7U);
  field("z", 8U, 7U);
  field("intensity", 12U, 7U);
  field("ring", 16U, 6U);
  field("timestamp", 20U, 7U);
  writer.boolean(false);  // is_bigendian
  writer.uint32(kPointStep);
  writer.uint32(pointCount * kPointStep);
  writer.byteSequence(points);
  // Conservatively retain is_dense=false: XYZ has been validated, but the
  // converter does not invent validity guarantees for every auxiliary field.
  writer.boolean(false);  // is_dense
  return writer.bytes();
}

inline std::vector<std::uint8_t> ffmpegPacketMessage(
    std::uint64_t timestamp, const std::string& frameId, std::int32_t width,
    std::int32_t height, const std::string& encoding, std::uint64_t pts,
    std::uint8_t flags, const std::uint8_t* data, std::size_t size) {
  CdrWriter writer;
  writeHeader(writer, timestamp, frameId);
  writer.int32(width);
  writer.int32(height);
  writer.string(encoding);
  writer.uint64(pts);
  writer.uint8(flags);
  writer.boolean(false);
  writer.byteSequence(data, size);
  return writer.bytes();
}

inline std::vector<std::uint8_t> imageMessage(
    std::uint64_t timestamp, const std::string& frameId, std::uint32_t height,
    std::uint32_t width, const std::string& encoding, std::uint32_t step,
    const std::uint8_t* data, std::size_t size) {
  CdrWriter writer;
  writeHeader(writer, timestamp, frameId);
  writer.uint32(height);
  writer.uint32(width);
  writer.string(encoding);
  writer.uint8(0U);
  writer.uint32(step);
  writer.byteSequence(data, size);
  return writer.bytes();
}

struct RosImuValues {
  std::array<double, 4> orientation{};
  std::array<double, 9> orientationCovariance{};
  std::array<double, 3> angularVelocity{};
  std::array<double, 9> angularVelocityCovariance{};
  std::array<double, 3> linearAcceleration{};
  std::array<double, 9> linearAccelerationCovariance{};
};

struct RosNavSatFixValues {
  // sensor_msgs/NavSatStatus only distinguishes no fix/fix/SBAS/GBAS.  The
  // exact proprietary INS mode is carried by InsStatusValues below.
  std::int8_t status{-1};
  std::uint16_t service{0U};
  double latitude{};
  double longitude{};
  double altitude{};
  std::array<double, 9> positionCovariance{};
  std::uint8_t positionCovarianceType{0U};
};

struct RosOdometryValues {
  std::string childFrameId;
  std::array<double, 3> position{};
  std::array<double, 4> orientation{};
  std::array<double, 36> poseCovariance{};
  std::array<double, 3> linearVelocity{};
  std::array<double, 3> angularVelocity{};
  std::array<double, 36> twistCovariance{};
};

struct InsStatusValues {
  std::int8_t insPosMode{};
  std::uint8_t gpsNumSats{};
  float speedMetersPerSecond{};
  float velocitySigmaMetersPerSecond{};
};

inline std::vector<std::uint8_t> imuMessage(
    std::uint64_t timestamp, const std::string& frameId,
    const RosImuValues& values) {
  CdrWriter writer;
  writeHeader(writer, timestamp, frameId);
  for (double value : values.orientation) writer.float64(value);
  for (double value : values.orientationCovariance) writer.float64(value);
  for (double value : values.angularVelocity) writer.float64(value);
  for (double value : values.angularVelocityCovariance) writer.float64(value);
  for (double value : values.linearAcceleration) writer.float64(value);
  for (double value : values.linearAccelerationCovariance)
    writer.float64(value);
  return writer.bytes();
}

inline std::vector<std::uint8_t> navSatFixMessage(
    std::uint64_t timestamp, const std::string& frameId,
    const RosNavSatFixValues& values) {
  CdrWriter writer;
  writeHeader(writer, timestamp, frameId);
  writer.int8(values.status);
  writer.uint16(values.service);
  writer.float64(values.latitude);
  writer.float64(values.longitude);
  writer.float64(values.altitude);
  for (double value : values.positionCovariance) writer.float64(value);
  writer.uint8(values.positionCovarianceType);
  return writer.bytes();
}

inline std::vector<std::uint8_t> odometryMessage(
    std::uint64_t timestamp, const std::string& frameId,
    const RosOdometryValues& values) {
  CdrWriter writer;
  writeHeader(writer, timestamp, frameId);
  writer.string(values.childFrameId);
  for (double value : values.position) writer.float64(value);
  for (double value : values.orientation) writer.float64(value);
  for (double value : values.poseCovariance) writer.float64(value);
  for (double value : values.linearVelocity) writer.float64(value);
  for (double value : values.angularVelocity) writer.float64(value);
  for (double value : values.twistCovariance) writer.float64(value);
  return writer.bytes();
}

inline std::vector<std::uint8_t> insStatusMessage(
    std::uint64_t timestamp, const std::string& frameId,
    const InsStatusValues& values) {
  CdrWriter writer;
  writeHeader(writer, timestamp, frameId);
  writer.uint32(1U);
  // diagnostic_msgs/DiagnosticStatus: OK=0, WARN=1。车端仅明确将模式 0
  // 视为没有导航解；精确厂商模式仍以下面的 key/value 原样保留。
  writer.uint8(values.insPosMode == 0 ? 1U : 0U);
  writer.string("CGI-610 INS/RTK");
  writer.string(values.insPosMode == 0 ? "no navigation solution"
                                       : "navigation solution available");
  writer.string("CGI-610");
  writer.uint32(4U);
  const auto keyValue = [&writer](const std::string& key,
                                  const std::string& value) {
    writer.string(key);
    writer.string(value);
  };
  keyValue("ins_pos_mode", std::to_string(values.insPosMode));
  keyValue("gps_num_sats", std::to_string(values.gpsNumSats));
  const auto floatText = [](float value) {
    std::ostringstream stream;
    stream << std::setprecision(std::numeric_limits<float>::max_digits10)
           << value;
    return stream.str();
  };
  keyValue("speed_mps", floatText(values.speedMetersPerSecond));
  keyValue("velocity_sigma_mps",
           floatText(values.velocitySigmaMetersPerSecond));
  return writer.bytes();
}

inline const std::string& pointCloud2Schema() {
  static const std::string schema = R"(# This message holds a collection of N-dimensional points.
std_msgs/Header header
uint32 height
uint32 width
sensor_msgs/PointField[] fields
bool is_bigendian
uint32 point_step
uint32 row_step
uint8[] data
bool is_dense
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: sensor_msgs/PointField
uint8 INT8=1
uint8 UINT8=2
uint8 INT16=3
uint8 UINT16=4
uint8 INT32=5
uint8 UINT32=6
uint8 FLOAT32=7
uint8 FLOAT64=8
string name
uint32 offset
uint8 datatype
uint32 count
)";
  return schema;
}

inline const std::string& ffmpegPacketSchema() {
  static const std::string schema = R"(std_msgs/Header header
int32 width
int32 height
string encoding
uint64 pts
uint8 flags
bool is_bigendian
uint8[] data
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
)";
  return schema;
}

inline const std::string& imageSchema() {
  static const std::string schema = R"(std_msgs/Header header
uint32 height
uint32 width
string encoding
uint8 is_bigendian
uint32 step
uint8[] data
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
)";
  return schema;
}

inline const std::string& imuSchema() {
  static const std::string schema = R"(std_msgs/Header header
geometry_msgs/Quaternion orientation
float64[9] orientation_covariance
geometry_msgs/Vector3 angular_velocity
float64[9] angular_velocity_covariance
geometry_msgs/Vector3 linear_acceleration
float64[9] linear_acceleration_covariance
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: geometry_msgs/Quaternion
float64 x
float64 y
float64 z
float64 w
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z
)";
  return schema;
}

inline const std::string& navSatFixSchema() {
  static const std::string schema = R"(# Navigation Satellite fix for any Global Navigation Satellite System.
std_msgs/Header header
sensor_msgs/NavSatStatus status
float64 latitude
float64 longitude
float64 altitude
float64[9] position_covariance
uint8 COVARIANCE_TYPE_UNKNOWN=0
uint8 COVARIANCE_TYPE_APPROXIMATED=1
uint8 COVARIANCE_TYPE_DIAGONAL_KNOWN=2
uint8 COVARIANCE_TYPE_KNOWN=3
uint8 position_covariance_type
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: sensor_msgs/NavSatStatus
int8 STATUS_NO_FIX=-1
int8 STATUS_FIX=0
int8 STATUS_SBAS_FIX=1
int8 STATUS_GBAS_FIX=2
int8 status
uint16 SERVICE_GPS=1
uint16 SERVICE_GLONASS=2
uint16 SERVICE_COMPASS=4
uint16 SERVICE_GALILEO=8
uint16 service
)";
  return schema;
}

inline const std::string& odometrySchema() {
  static const std::string schema = R"(# This represents an estimate of a position and velocity in free space.
std_msgs/Header header
string child_frame_id
geometry_msgs/PoseWithCovariance pose
geometry_msgs/TwistWithCovariance twist
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: geometry_msgs/PoseWithCovariance
geometry_msgs/Pose pose
float64[36] covariance
================================================================================
MSG: geometry_msgs/Pose
geometry_msgs/Point position
geometry_msgs/Quaternion orientation
================================================================================
MSG: geometry_msgs/Point
float64 x
float64 y
float64 z
================================================================================
MSG: geometry_msgs/Quaternion
float64 x
float64 y
float64 z
float64 w
================================================================================
MSG: geometry_msgs/TwistWithCovariance
geometry_msgs/Twist twist
float64[36] covariance
================================================================================
MSG: geometry_msgs/Twist
geometry_msgs/Vector3 linear
geometry_msgs/Vector3 angular
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z
)";
  return schema;
}

inline const std::string& diagnosticArraySchema() {
  static const std::string schema = R"(# This message is used to send diagnostic information about the state of the robot.
std_msgs/Header header
diagnostic_msgs/DiagnosticStatus[] status
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: diagnostic_msgs/DiagnosticStatus
byte OK=0
byte WARN=1
byte ERROR=2
byte STALE=3
byte level
string name
string message
string hardware_id
diagnostic_msgs/KeyValue[] values
================================================================================
MSG: diagnostic_msgs/KeyValue
string key
string value
)";
  return schema;
}

class McapRos2Writer {
 public:
  explicit McapRos2Writer(fs::path outputDirectory)
      : outputDirectory_(std::move(outputDirectory)) {
    fs::create_directories(outputDirectory_);
    std::string stem = outputDirectory_.filename().string();
    if (stem.empty()) stem = "ros2bag";
    relativeMcapPath_ = stem + "_0.mcap";
    finalMcapPath_ = outputDirectory_ / relativeMcapPath_;
    temporaryMcapPath_ = finalMcapPath_;
    temporaryMcapPath_ += ".tmp";
    messageSpoolPath_ = finalMcapPath_;
    messageSpoolPath_ += ".messages.tmp";
    stream_.open(temporaryMcapPath_,
                 std::ios::binary | std::ios::out | std::ios::trunc);
    if (!stream_) {
      throw std::runtime_error("无法创建 MCAP 文件: " +
                               temporaryMcapPath_.string());
    }
    messageSpool_.open(messageSpoolPath_,
                       std::ios::binary | std::ios::out | std::ios::trunc);
    if (!messageSpool_) {
      stream_.close();
      std::error_code cleanupError;
      fs::remove(temporaryMcapPath_, cleanupError);
      throw std::runtime_error("无法创建 MCAP 消息暂存文件: " +
                               messageSpoolPath_.string());
    }
    writeMagic();
    std::vector<std::uint8_t> header;
    appendString(header, "ros2");
    appendString(header, "groundextractor/perceptioncalibration_new");
    writeRecord(0x01U, header);
  }

  McapRos2Writer(const McapRos2Writer&) = delete;
  McapRos2Writer& operator=(const McapRos2Writer&) = delete;

  ~McapRos2Writer() {
    if (stream_.is_open()) stream_.close();
    if (messageSpool_.is_open()) messageSpool_.close();
    if (!finalized_) {
      std::error_code error;
      fs::remove(temporaryMcapPath_, error);
    }
    std::error_code spoolError;
    fs::remove(messageSpoolPath_, spoolError);
  }

  void write(const std::string& topic, const std::string& type,
             const std::string& schema, std::uint64_t timestamp,
             const std::vector<std::uint8_t>& serializedMessage) {
    const std::uint16_t channelId = ensureChannel(topic, type, schema);
    std::vector<std::uint8_t> message;
    appendLittle(message, channelId);
    appendLittle(message, channels_.at(topic).sequence++);
    appendLittle(message, timestamp);
    appendLittle(message, timestamp);
    message.insert(message.end(), serializedMessage.begin(),
                   serializedMessage.end());
    const std::streampos position = messageSpool_.tellp();
    const std::streamoff offset = static_cast<std::streamoff>(position);
    if (offset < 0) {
      throw std::runtime_error("获取 MCAP 消息暂存偏移失败");
    }
    messageSpool_.write(reinterpret_cast<const char*>(message.data()),
                        static_cast<std::streamsize>(message.size()));
    if (!messageSpool_) {
      throw std::runtime_error("写入 MCAP 消息暂存文件失败");
    }
    pendingMessages_.push_back(PendingMessage{
        timestamp, messageCount_, channelId,
        static_cast<std::uint64_t>(offset),
        static_cast<std::uint64_t>(message.size())});
    ++messageCount_;
    ++channels_.at(topic).messageCount;
    startingTime_ = std::min(startingTime_, timestamp);
    endingTime_ = std::max(endingTime_, timestamp);
  }

  void finalize() {
    if (finalized_) return;
    flushMessagesInTimestampOrder();
    std::vector<std::uint8_t> dataEnd;
    appendLittle(dataEnd, std::uint32_t{0U});
    writeRecord(0x0FU, dataEnd);
    const std::uint64_t summaryStart = currentOffset();
    const std::uint64_t summaryOffsetStart = writeSummary(summaryStart);
    std::vector<std::uint8_t> footer;
    appendLittle(footer, summaryStart);
    appendLittle(footer, summaryOffsetStart);
    appendLittle(footer, std::uint32_t{0U});
    writeRecord(0x02U, footer);
    writeMagic();
    stream_.flush();
    if (!stream_) throw std::runtime_error("写入 MCAP 文件失败");
    stream_.close();

    std::error_code error;
    fs::remove(finalMcapPath_, error);
    error.clear();
    fs::rename(temporaryMcapPath_, finalMcapPath_, error);
    if (error) {
      throw std::runtime_error("提交 MCAP 文件失败: " + error.message());
    }
    error.clear();
    fs::remove(messageSpoolPath_, error);
    writeMetadata();
    finalized_ = true;
  }

  [[nodiscard]] std::size_t messageCount() const { return messageCount_; }
  [[nodiscard]] const fs::path& mcapPath() const { return finalMcapPath_; }

 private:
  struct SchemaInfo {
    std::uint16_t id{0U};
    std::string definition;
  };

  struct ChannelInfo {
    std::uint16_t id{0U};
    std::uint16_t schemaId{0U};
    std::string type;
    std::uint32_t sequence{0U};
    std::size_t messageCount{0U};
  };

  struct PendingMessage {
    std::uint64_t timestamp{0U};
    std::size_t insertionOrder{0U};
    std::uint16_t channelId{0U};
    std::uint64_t offset{0U};
    std::uint64_t size{0U};
  };

  struct ChunkIndexInfo {
    std::uint64_t messageStartTime{0U};
    std::uint64_t messageEndTime{0U};
    std::uint64_t chunkStartOffset{0U};
    std::uint64_t chunkLength{0U};
    std::map<std::uint16_t, std::uint64_t> messageIndexOffsets;
    std::uint64_t messageIndexLength{0U};
    std::uint64_t uncompressedSize{0U};
  };

  void flushMessagesInTimestampOrder() {
    messageSpool_.flush();
    if (!messageSpool_) {
      throw std::runtime_error("刷新 MCAP 消息暂存文件失败");
    }
    messageSpool_.close();

    std::stable_sort(
        pendingMessages_.begin(), pendingMessages_.end(),
        [](const PendingMessage& left, const PendingMessage& right) {
          if (left.timestamp != right.timestamp) {
            return left.timestamp < right.timestamp;
          }
          return left.insertionOrder < right.insertionOrder;
        });

    std::ifstream spool(messageSpoolPath_, std::ios::binary | std::ios::in);
    if (!spool) {
      throw std::runtime_error("无法读取 MCAP 消息暂存文件: " +
                               messageSpoolPath_.string());
    }
    // ROS2's MCAP storage plugin can sequentially read unchunked records, but
    // it cannot seek efficiently and emits "no message indices found".  Keep
    // the existing globally time-sorted spool, then package it into bounded,
    // uncompressed chunks with per-channel message indexes.  Uncompressed
    // chunks preserve every CDR byte while avoiding a ROS2 dependency in the
    // vehicle-side conversion environment.
    constexpr std::uint64_t kMaximumChunkRecordsBytes = 64ULL * 1024ULL * 1024ULL;
    std::vector<std::uint8_t> payload;
    std::size_t begin = 0U;
    while (begin < pendingMessages_.size()) {
      std::size_t end = begin;
      std::uint64_t recordsSize = 0U;
      while (end < pendingMessages_.size()) {
        const PendingMessage& pending = pendingMessages_[end];
        if (pending.size > std::numeric_limits<std::uint64_t>::max() - 9U) {
          throw std::runtime_error("单条 MCAP 消息长度溢出");
        }
        const std::uint64_t recordSize = pending.size + 9U;
        if (end > begin &&
            (recordSize > kMaximumChunkRecordsBytes ||
             recordsSize > kMaximumChunkRecordsBytes - recordSize)) {
          break;
        }
        if (recordsSize >
            std::numeric_limits<std::uint64_t>::max() - recordSize) {
          throw std::runtime_error("MCAP chunk 长度溢出");
        }
        recordsSize += recordSize;
        ++end;
        if (recordsSize >= kMaximumChunkRecordsBytes) break;
      }

      ChunkIndexInfo chunk;
      chunk.messageStartTime = pendingMessages_[begin].timestamp;
      chunk.messageEndTime = pendingMessages_[end - 1U].timestamp;
      chunk.chunkStartOffset = currentOffset();
      chunk.uncompressedSize = recordsSize;

      // Chunk payload: start/end/uncompressed-size/crc/compression/data-size,
      // followed by a concatenation of complete MCAP Message records.
      constexpr std::uint64_t kChunkFieldsSize = 40U;
      writeRecordHeader(0x06U, kChunkFieldsSize + recordsSize);
      writeStreamPrimitive(chunk.messageStartTime);
      writeStreamPrimitive(chunk.messageEndTime);
      writeStreamPrimitive(recordsSize);
      writeStreamPrimitive(std::uint32_t{0U});  // no uncompressed CRC
      writeStreamPrimitive(std::uint32_t{0U});  // compression=""
      writeStreamPrimitive(recordsSize);        // uncompressed data length

      std::map<std::uint16_t,
               std::vector<std::pair<std::uint64_t, std::uint64_t>>>
          indexes;
      std::uint64_t chunkRecordOffset = 0U;
      for (std::size_t index = begin; index < end; ++index) {
        const PendingMessage& pending = pendingMessages_[index];
        if (pending.size >
            static_cast<std::uint64_t>(
                std::numeric_limits<std::streamsize>::max()) ||
            pending.offset > static_cast<std::uint64_t>(
                                 std::numeric_limits<std::streamoff>::max())) {
          throw std::runtime_error("单条 MCAP 消息超过流读取上限");
        }
        payload.resize(static_cast<std::size_t>(pending.size));
        spool.seekg(static_cast<std::streamoff>(pending.offset),
                    std::ios::beg);
        spool.read(reinterpret_cast<char*>(payload.data()),
                   static_cast<std::streamsize>(payload.size()));
        if (!spool) {
          throw std::runtime_error("读取 MCAP 消息暂存文件失败");
        }
        indexes[pending.channelId].emplace_back(pending.timestamp,
                                                chunkRecordOffset);
        writeRecord(0x05U, payload);
        chunkRecordOffset += pending.size + 9U;
      }
      if (chunkRecordOffset != recordsSize) {
        throw std::runtime_error("MCAP chunk 记录长度不一致");
      }
      chunk.chunkLength = currentOffset() - chunk.chunkStartOffset;

      const std::uint64_t messageIndexStart = currentOffset();
      for (const auto& [channelId, entries] : indexes) {
        chunk.messageIndexOffsets[channelId] = currentOffset();
        if (entries.size() >
            std::numeric_limits<std::uint32_t>::max() / 16U) {
          throw std::runtime_error("MCAP message index 数量超限");
        }
        std::vector<std::uint8_t> indexPayload;
        appendLittle(indexPayload, channelId);
        appendLittle(indexPayload,
                     static_cast<std::uint32_t>(entries.size() * 16U));
        for (const auto& [timestamp, offset] : entries) {
          appendLittle(indexPayload, timestamp);
          appendLittle(indexPayload, offset);
        }
        writeRecord(0x07U, indexPayload);
      }
      chunk.messageIndexLength = currentOffset() - messageIndexStart;
      chunkIndices_.push_back(std::move(chunk));
      begin = end;
    }
  }

  template <typename T>
  static void appendLittle(std::vector<std::uint8_t>& output, T value) {
    static_assert(std::is_trivially_copyable_v<T>);
    const auto* begin = reinterpret_cast<const std::uint8_t*>(&value);
    output.insert(output.end(), begin, begin + sizeof(T));
  }

  static void appendString(std::vector<std::uint8_t>& output,
                           const std::string& value) {
    if (value.size() > std::numeric_limits<std::uint32_t>::max()) {
      throw std::runtime_error("MCAP 字符串过长");
    }
    appendLittle(output, static_cast<std::uint32_t>(value.size()));
    output.insert(output.end(), value.begin(), value.end());
  }

  static void appendBytes(std::vector<std::uint8_t>& output,
                          const std::string& value) {
    appendString(output, value);
  }

  [[nodiscard]] std::uint64_t currentOffset() {
    const std::streampos position = stream_.tellp();
    const std::streamoff offset = static_cast<std::streamoff>(position);
    if (offset < 0) throw std::runtime_error("获取 MCAP 输出偏移失败");
    return static_cast<std::uint64_t>(offset);
  }

  template <typename T>
  void writeStreamPrimitive(T value) {
    static_assert(std::is_trivially_copyable_v<T>);
    stream_.write(reinterpret_cast<const char*>(&value), sizeof(value));
    if (!stream_) throw std::runtime_error("MCAP 记录写入失败");
  }

  void writeRecordHeader(std::uint8_t opcode, std::uint64_t length) {
    stream_.put(static_cast<char>(opcode));
    writeStreamPrimitive(length);
  }

  std::uint64_t writeSummary(std::uint64_t summaryStart) {
    struct SummaryGroup {
      std::uint8_t opcode{0U};
      std::uint64_t start{0U};
      std::uint64_t length{0U};
    };
    std::vector<SummaryGroup> groups;
    const auto beginGroup = [this]() { return currentOffset(); };
    const auto endGroup = [this, &groups](std::uint8_t opcode,
                                          std::uint64_t start) {
      groups.push_back(SummaryGroup{opcode, start, currentOffset() - start});
    };

    std::uint64_t groupStart = beginGroup();
    for (const auto& [type, schema] : schemas_) {
      std::vector<std::uint8_t> payload;
      appendLittle(payload, schema.id);
      appendString(payload, type);
      appendString(payload, "ros2msg");
      appendBytes(payload, schema.definition);
      writeRecord(0x03U, payload);
    }
    endGroup(0x03U, groupStart);

    groupStart = beginGroup();
    for (const auto& [topic, channel] : channels_) {
      std::vector<std::uint8_t> payload;
      appendLittle(payload, channel.id);
      appendLittle(payload, channel.schemaId);
      appendString(payload, topic);
      appendString(payload, "cdr");
      appendLittle(payload, std::uint32_t{0U});
      writeRecord(0x04U, payload);
    }
    endGroup(0x04U, groupStart);

    groupStart = beginGroup();
    if (schemas_.size() > std::numeric_limits<std::uint16_t>::max() ||
        channels_.size() > std::numeric_limits<std::uint32_t>::max() ||
        chunkIndices_.size() > std::numeric_limits<std::uint32_t>::max() ||
        channels_.size() > std::numeric_limits<std::uint32_t>::max() / 10U) {
      throw std::runtime_error("MCAP statistics 数量超限");
    }
    std::vector<std::uint8_t> statistics;
    appendLittle(statistics, static_cast<std::uint64_t>(messageCount_));
    appendLittle(statistics, static_cast<std::uint16_t>(schemas_.size()));
    appendLittle(statistics, static_cast<std::uint32_t>(channels_.size()));
    appendLittle(statistics, std::uint32_t{0U});  // attachments
    appendLittle(statistics, std::uint32_t{0U});  // metadata
    appendLittle(statistics,
                 static_cast<std::uint32_t>(chunkIndices_.size()));
    appendLittle(statistics,
                 messageCount_ == 0U ? std::uint64_t{0U} : startingTime_);
    appendLittle(statistics,
                 messageCount_ == 0U ? std::uint64_t{0U} : endingTime_);
    appendLittle(statistics,
                 static_cast<std::uint32_t>(channels_.size() * 10U));
    for (const auto& [topic, channel] : channels_) {
      (void)topic;
      appendLittle(statistics, channel.id);
      appendLittle(statistics,
                   static_cast<std::uint64_t>(channel.messageCount));
    }
    writeRecord(0x0BU, statistics);
    endGroup(0x0BU, groupStart);

    groupStart = beginGroup();
    for (const ChunkIndexInfo& chunk : chunkIndices_) {
      if (chunk.messageIndexOffsets.size() >
          std::numeric_limits<std::uint32_t>::max() / 10U) {
        throw std::runtime_error("MCAP chunk index 数量超限");
      }
      std::vector<std::uint8_t> payload;
      appendLittle(payload, chunk.messageStartTime);
      appendLittle(payload, chunk.messageEndTime);
      appendLittle(payload, chunk.chunkStartOffset);
      appendLittle(payload, chunk.chunkLength);
      appendLittle(
          payload,
          static_cast<std::uint32_t>(chunk.messageIndexOffsets.size() * 10U));
      for (const auto& [channelId, offset] : chunk.messageIndexOffsets) {
        appendLittle(payload, channelId);
        appendLittle(payload, offset);
      }
      appendLittle(payload, chunk.messageIndexLength);
      appendString(payload, "");  // uncompressed
      appendLittle(payload, chunk.uncompressedSize);
      appendLittle(payload, chunk.uncompressedSize);
      writeRecord(0x08U, payload);
    }
    endGroup(0x08U, groupStart);

    if (currentOffset() < summaryStart) {
      throw std::runtime_error("MCAP summary 偏移无效");
    }
    const std::uint64_t summaryOffsetStart = currentOffset();
    for (const SummaryGroup& group : groups) {
      std::vector<std::uint8_t> payload;
      payload.push_back(group.opcode);
      appendLittle(payload, group.start);
      appendLittle(payload, group.length);
      writeRecord(0x0EU, payload);
    }
    return summaryOffsetStart;
  }

  void writeMagic() {
    static constexpr std::array<std::uint8_t, 8> magic{
        0x89U, 0x4DU, 0x43U, 0x41U, 0x50U, 0x30U, 0x0DU, 0x0AU};
    stream_.write(reinterpret_cast<const char*>(magic.data()),
                  static_cast<std::streamsize>(magic.size()));
  }

  void writeRecord(std::uint8_t opcode,
                   const std::vector<std::uint8_t>& payload) {
    stream_.put(static_cast<char>(opcode));
    const std::uint64_t length = payload.size();
    stream_.write(reinterpret_cast<const char*>(&length), sizeof(length));
    if (!payload.empty()) {
      stream_.write(reinterpret_cast<const char*>(payload.data()),
                    static_cast<std::streamsize>(payload.size()));
    }
    if (!stream_) throw std::runtime_error("MCAP 记录写入失败");
  }

  std::uint16_t ensureSchema(const std::string& type,
                             const std::string& definition) {
    const auto existing = schemas_.find(type);
    if (existing != schemas_.end()) {
      if (existing->second.definition != definition) {
        throw std::runtime_error("同一 ROS2 类型出现不同 schema: " + type);
      }
      return existing->second.id;
    }
    if (nextSchemaId_ == 0U) throw std::runtime_error("MCAP schema 数量超限");
    const std::uint16_t id = nextSchemaId_++;
    std::vector<std::uint8_t> payload;
    appendLittle(payload, id);
    appendString(payload, type);
    appendString(payload, "ros2msg");
    appendBytes(payload, definition);
    writeRecord(0x03U, payload);
    schemas_.emplace(type, SchemaInfo{id, definition});
    return id;
  }

  std::uint16_t ensureChannel(const std::string& topic,
                              const std::string& type,
                              const std::string& schema) {
    const auto existing = channels_.find(topic);
    if (existing != channels_.end()) {
      if (existing->second.type != type) {
        throw std::runtime_error("同一 ROS2 topic 出现不同类型: " + topic);
      }
      return existing->second.id;
    }
    if (nextChannelId_ == 0U) throw std::runtime_error("MCAP channel 数量超限");
    const std::uint16_t schemaId = ensureSchema(type, schema);
    const std::uint16_t id = nextChannelId_++;
    std::vector<std::uint8_t> payload;
    appendLittle(payload, id);
    appendLittle(payload, schemaId);
    appendString(payload, topic);
    appendString(payload, "cdr");
    appendLittle(payload, std::uint32_t{0U});
    writeRecord(0x04U, payload);
    channels_.emplace(topic, ChannelInfo{id, schemaId, type, 0U, 0U});
    return id;
  }

  static std::string yamlQuoted(const std::string& value) {
    std::string result{"\""};
    for (const char character : value) {
      if (character == '\\' || character == '"') result.push_back('\\');
      result.push_back(character);
    }
    result.push_back('"');
    return result;
  }

  void writeMetadata() {
    const fs::path temporary = outputDirectory_ / "metadata.yaml.tmp";
    const fs::path target = outputDirectory_ / "metadata.yaml";
    std::ofstream metadata(temporary, std::ios::out | std::ios::trunc);
    if (!metadata) {
      throw std::runtime_error("无法创建 ROS2 bag metadata.yaml");
    }
    const std::uint64_t start =
        startingTime_ == std::numeric_limits<std::uint64_t>::max()
            ? 0U
            : startingTime_;
    const std::uint64_t duration =
        messageCount_ == 0U ? 0U : endingTime_ - start;
    metadata << "rosbag2_bagfile_information:\n"
             << "  version: 5\n"
             << "  storage_identifier: mcap\n"
             << "  duration:\n"
             << "    nanoseconds: " << duration << "\n"
             << "  starting_time:\n"
             << "    nanoseconds_since_epoch: " << start << "\n"
             << "  message_count: " << messageCount_ << "\n"
             << "  topics_with_message_count:\n";
    for (const auto& [topic, channel] : channels_) {
      metadata << "    - topic_metadata:\n"
               << "        name: " << yamlQuoted(topic) << "\n"
               << "        type: " << yamlQuoted(channel.type) << "\n"
               << "        serialization_format: cdr\n"
               << "        offered_qos_profiles: \"\"\n"
               << "      message_count: " << channel.messageCount << "\n";
    }
    metadata << "  compression_format: \"\"\n"
             << "  compression_mode: \"\"\n"
             << "  relative_file_paths:\n"
             << "    - " << yamlQuoted(relativeMcapPath_) << "\n"
             << "  files:\n"
             << "    - path: " << yamlQuoted(relativeMcapPath_) << "\n"
             << "      starting_time:\n"
             << "        nanoseconds_since_epoch: " << start << "\n"
             << "      duration:\n"
             << "        nanoseconds: " << duration << "\n"
             << "      message_count: " << messageCount_ << "\n";
    metadata.flush();
    if (!metadata) throw std::runtime_error("写入 ROS2 bag metadata.yaml 失败");
    metadata.close();
    std::error_code error;
    fs::remove(target, error);
    error.clear();
    fs::rename(temporary, target, error);
    if (error) {
      throw std::runtime_error("提交 ROS2 bag metadata.yaml 失败: " +
                               error.message());
    }
  }

  fs::path outputDirectory_;
  std::string relativeMcapPath_;
  fs::path finalMcapPath_;
  fs::path temporaryMcapPath_;
  fs::path messageSpoolPath_;
  std::ofstream stream_;
  std::ofstream messageSpool_;
  std::vector<PendingMessage> pendingMessages_;
  std::vector<ChunkIndexInfo> chunkIndices_;
  bool finalized_{false};
  std::uint16_t nextSchemaId_{1U};
  std::uint16_t nextChannelId_{1U};
  std::map<std::string, SchemaInfo> schemas_;
  std::map<std::string, ChannelInfo> channels_;
  std::size_t messageCount_{0U};
  std::uint64_t startingTime_{std::numeric_limits<std::uint64_t>::max()};
  std::uint64_t endingTime_{0U};
};

template <typename T>
inline void appendPointField(std::vector<std::uint8_t>& output, T value) {
  static_assert(std::is_trivially_copyable_v<T>);
  const auto* begin = reinterpret_cast<const std::uint8_t*>(&value);
  output.insert(output.end(), begin, begin + sizeof(T));
}

}  // namespace groundextractor::rtf2ros
