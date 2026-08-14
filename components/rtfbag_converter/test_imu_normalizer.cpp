#include "imu_normalizer.hpp"
#include "mcap_ros2_writer.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void expectNear(double actual, double expected, double tolerance,
                const char* label) {
  if (std::abs(actual - expected) > tolerance) {
    throw std::runtime_error(label);
  }
}

class CdrReader {
 public:
  explicit CdrReader(const std::vector<std::uint8_t>& bytes) : bytes_(bytes) {
    if (bytes_.size() < 4U) throw std::runtime_error("short CDR header");
  }

  std::int8_t int8() { return primitive<std::int8_t>(); }
  std::uint8_t uint8() { return primitive<std::uint8_t>(); }
  std::uint16_t uint16() { return primitive<std::uint16_t>(); }
  std::int32_t int32() { return primitive<std::int32_t>(); }
  std::uint32_t uint32() { return primitive<std::uint32_t>(); }
  float float32() { return primitive<float>(); }
  double float64() { return primitive<double>(); }

  std::string string() {
    const std::uint32_t size = uint32();
    if (size == 0U || offset_ + size > bytes_.size()) {
      throw std::runtime_error("invalid CDR string");
    }
    std::string value(reinterpret_cast<const char*>(bytes_.data() + offset_),
                      size - 1U);
    offset_ += size;
    return value;
  }

 private:
  template <typename T>
  T primitive() {
    const std::size_t payloadOffset = offset_ - 4U;
    const std::size_t padding =
        (sizeof(T) - payloadOffset % sizeof(T)) % sizeof(T);
    offset_ += padding;
    if (offset_ + sizeof(T) > bytes_.size()) {
      throw std::runtime_error("short CDR primitive");
    }
    T value{};
    std::memcpy(&value, bytes_.data() + offset_, sizeof(T));
    offset_ += sizeof(T);
    return value;
  }

  const std::vector<std::uint8_t>& bytes_;
  std::size_t offset_{4U};
};

void expectHeader(CdrReader& reader, const char* frameId) {
  if (reader.int32() != 1785910200 || reader.uint32() != 770000000U ||
      reader.string() != frameId) {
    throw std::runtime_error("invalid ROS header CDR");
  }
}

}  // namespace

int main(int argc, char** argv) {
  constexpr std::uint64_t kFixtureTimestamp = 1785910200770000000ULL;
  if (groundextractor::rtf2ros::imuTimestampNanoseconds(
          20, 26, 8, 5, 6, 10, 0,
          static_cast<float>(0.77)) != kFixtureTimestamp) {
    throw std::runtime_error("integer-centisecond IMU timestamp");
  }
  bool rejectedSubCentisecond = false;
  try {
    (void)groundextractor::rtf2ros::imuTimestampNanoseconds(
        20, 26, 8, 5, 6, 10, 0, 0.771);
  } catch (const std::invalid_argument&) {
    rejectedSubCentisecond = true;
  }
  if (!rejectedSubCentisecond) {
    throw std::runtime_error("accepted false sub-centisecond precision");
  }
  bool rejectedInvalidCalendar = false;
  try {
    (void)groundextractor::rtf2ros::imuTimestampNanoseconds(
        20, 26, 2, 30, 6, 10, 0, 0.77);
  } catch (const std::invalid_argument&) {
    rejectedInvalidCalendar = true;
  }
  if (!rejectedInvalidCalendar) {
    throw std::runtime_error("accepted invalid IMU calendar timestamp");
  }
  // Unit-vector fixture: stored FRD = [forward, right, down] must be restored
  // to the physical sensor RFU = [right, forward, up], for both polar vectors.
  groundextractor::rtf2ros::StoredImuSample axes;
  axes.rawAngularRateDegreesPerSecond = {1.0, 2.0, 3.0};
  axes.rawSpecificForceMetersPerSecondSquared = {4.0, 5.0, 6.0};
  const auto normalizedAxes =
      groundextractor::rtf2ros::normalizeStoredImu(axes);
  expectNear(normalizedAxes.angularVelocityRadiansPerSecond[0],
             2.0 * groundextractor::rtf2ros::kImuDegreesToRadians, 0.0,
             "axis angular x");
  expectNear(normalizedAxes.angularVelocityRadiansPerSecond[1],
             1.0 * groundextractor::rtf2ros::kImuDegreesToRadians, 0.0,
             "axis angular y");
  expectNear(normalizedAxes.angularVelocityRadiansPerSecond[2],
             -3.0 * groundextractor::rtf2ros::kImuDegreesToRadians, 0.0,
             "axis angular z");
  expectNear(normalizedAxes.linearAccelerationMetersPerSecondSquared[0], 5.0,
             0.0, "axis acceleration x");
  expectNear(normalizedAxes.linearAccelerationMetersPerSecondSquared[1], 4.0,
             0.0, "axis acceleration y");
  expectNear(normalizedAxes.linearAccelerationMetersPerSecondSquared[2], -6.0,
             0.0, "axis acceleration z");

  groundextractor::rtf2ros::StoredImuSample sample;
  sample.pitchDegrees = -0.81;
  sample.rollDegrees = -1.33000004;
  sample.headingDegrees = 55.45999908;
  sample.pitchSigmaDegrees = 0.1;
  sample.rollSigmaDegrees = 0.2;
  sample.headingSigmaDegrees = 0.3;
  // The first real IMU payload in the Wuhu _549 RTF bag. Keeping this fixture
  // here makes the old/new single-frame comparison reproducible without the
  // proprietary RtfBagReader runtime.
  sample.rawAngularRateDegreesPerSecond = {
      -0.11999999731779099, -0.019999999552965164,
      0.12999999523162842};
  sample.rawSpecificForceMetersPerSecondSquared = {
      -0.21279020607471466, 0.24220819771289825,
      -9.79521369934082};

  const auto result = groundextractor::rtf2ros::normalizeStoredImu(sample);
  expectNear(result.orientation[0], -0.011656568881149475, 1.0e-12,
             "orientation x");
  expectNear(result.orientation[1], -0.0069841520021134, 1.0e-12,
             "orientation y");
  expectNear(result.orientation[2], -0.4653352185292735, 1.0e-12,
             "orientation z");
  expectNear(result.orientation[3], 0.8850302144102447, 1.0e-12,
             "orientation w");

  expectNear(result.angularVelocityRadiansPerSecond[0],
             -0.00034906584259663615, 1.0e-15, "angular x");
  expectNear(result.angularVelocityRadiansPerSecond[1],
             -0.002094395055579817, 1.0e-15, "angular y");
  expectNear(result.angularVelocityRadiansPerSecond[2],
             -0.0022689279443688444, 1.0e-15, "angular z");
  expectNear(result.linearAccelerationMetersPerSecondSquared[0],
             0.24220819771289825, 1.0e-14, "acceleration x");
  expectNear(result.linearAccelerationMetersPerSecondSquared[1],
             -0.21279020607471466, 1.0e-14, "acceleration y");
  expectNear(result.linearAccelerationMetersPerSecondSquared[2],
             9.79521369934082, 1.0e-14, "acceleration z gravity");

  expectNear(result.orientationCovariance[0],
             std::pow(0.1 * groundextractor::rtf2ros::kImuDegreesToRadians,
                      2.0),
             1.0e-20, "pitch variance");
  expectNear(result.orientationCovariance[4],
             std::pow(0.2 * groundextractor::rtf2ros::kImuDegreesToRadians,
                      2.0),
             1.0e-20, "roll variance");
  expectNear(result.orientationCovariance[8],
             std::pow(0.3 * groundextractor::rtf2ros::kImuDegreesToRadians,
                      2.0),
             1.0e-20, "heading variance");
  for (std::size_t index = 0; index < result.orientationCovariance.size();
       ++index) {
    if (index == 0U || index == 4U || index == 8U) continue;
    expectNear(result.orientationCovariance[index], 0.0, 0.0,
               "off-diagonal orientation covariance");
  }

  // Exercise the standard RTK/INS ROS serializers independently of the
  // proprietary RTF reader.
  groundextractor::rtf2ros::RosNavSatFixValues navSat;
  navSat.status = 0;
  navSat.latitude = 31.13425933;
  navSat.longitude = 118.17824796;
  navSat.altitude = 45.192001342773438;
  const auto navSatBytes = groundextractor::rtf2ros::navSatFixMessage(
      kFixtureTimestamp,
      groundextractor::rtf2ros::kInsPoseReferenceFrameId, navSat);
  if (navSatBytes.empty()) throw std::runtime_error("empty NavSatFix CDR");
  CdrReader navSatReader(navSatBytes);
  expectHeader(navSatReader,
               groundextractor::rtf2ros::kInsPoseReferenceFrameId);
  if (navSatReader.int8() != 0 || navSatReader.uint16() != 0U) {
    throw std::runtime_error("invalid NavSatStatus CDR");
  }
  expectNear(navSatReader.float64(), navSat.latitude, 0.0,
             "NavSatFix latitude CDR");
  expectNear(navSatReader.float64(), navSat.longitude, 0.0,
             "NavSatFix longitude CDR");
  expectNear(navSatReader.float64(), navSat.altitude, 0.0,
             "NavSatFix altitude CDR");
  for (std::size_t index = 0; index < 9U; ++index) {
    expectNear(navSatReader.float64(), 0.0, 0.0,
               "NavSatFix covariance CDR");
  }
  if (navSatReader.uint8() != 0U) {
    throw std::runtime_error("invalid NavSatFix covariance type CDR");
  }

  groundextractor::rtf2ros::RosOdometryValues odometry;
  odometry.childFrameId =
      groundextractor::rtf2ros::kInsPoseReferenceFrameId;
  odometry.position = {-65.702598571777344, -279.98141479492188,
                       45.192001342773438};
  odometry.orientation = result.orientation;
  const auto odometryBytes = groundextractor::rtf2ros::odometryMessage(
      kFixtureTimestamp, "ins_local_enu", odometry);
  if (odometryBytes.empty()) throw std::runtime_error("empty Odometry CDR");
  CdrReader odometryReader(odometryBytes);
  expectHeader(odometryReader, "ins_local_enu");
  if (odometryReader.string() !=
      groundextractor::rtf2ros::kInsPoseReferenceFrameId) {
    throw std::runtime_error("invalid Odometry child frame CDR");
  }
  for (double expected : odometry.position) {
    expectNear(odometryReader.float64(), expected, 0.0,
               "Odometry position CDR");
  }
  for (double expected : odometry.orientation) {
    expectNear(odometryReader.float64(), expected, 0.0,
               "Odometry orientation CDR");
  }

  const groundextractor::rtf2ros::InsStatusValues insStatus{4, 34U, 0.0F,
                                                            0.0F};
  const auto statusBytes = groundextractor::rtf2ros::insStatusMessage(
      kFixtureTimestamp,
      groundextractor::rtf2ros::kNormalizedImuFrameId, insStatus);
  if (statusBytes.empty()) throw std::runtime_error("empty InsStatus CDR");
  CdrReader statusReader(statusBytes);
  expectHeader(statusReader,
               groundextractor::rtf2ros::kNormalizedImuFrameId);
  if (statusReader.uint32() != 1U || statusReader.uint8() != 0U ||
      statusReader.string() != "CGI-610 INS/RTK" ||
      statusReader.string() != "navigation solution available" ||
      statusReader.string() != "CGI-610" ||
      statusReader.uint32() != 4U) {
    throw std::runtime_error("invalid INS DiagnosticArray CDR");
  }
  const std::array<std::pair<std::string, std::string>, 4> expectedStatus{{
      {"ins_pos_mode", "4"},
      {"gps_num_sats", "34"},
      {"speed_mps", "0"},
      {"velocity_sigma_mps", "0"}}};
  for (const auto& [key, value] : expectedStatus) {
    if (statusReader.string() != key || statusReader.string() != value) {
      throw std::runtime_error("invalid INS diagnostic key/value CDR");
    }
  }

  // Supplying an output directory writes a one-message ROS2 MCAP fixture using
  // the exact production CDR and MCAP writers. Normal CTest execution omits it.
  if (argc == 2) {
    constexpr std::uint64_t timestamp = kFixtureTimestamp;
    groundextractor::rtf2ros::RosImuValues values;
    values.orientation = result.orientation;
    values.orientationCovariance = result.orientationCovariance;
    values.angularVelocity = result.angularVelocityRadiansPerSecond;
    values.linearAcceleration =
        result.linearAccelerationMetersPerSecondSquared;
    groundextractor::rtf2ros::McapRos2Writer writer{
        std::filesystem::path(argv[1])};
    writer.write(
        "imu_data", "sensor_msgs/msg/Imu",
        groundextractor::rtf2ros::imuSchema(), timestamp,
        groundextractor::rtf2ros::imuMessage(
            timestamp, groundextractor::rtf2ros::kNormalizedImuFrameId,
            values));
    writer.write("imu_data/navsat_fix", "sensor_msgs/msg/NavSatFix",
                 groundextractor::rtf2ros::navSatFixSchema(), timestamp,
                 navSatBytes);
    writer.write("imu_data/odometry", "nav_msgs/msg/Odometry",
                 groundextractor::rtf2ros::odometrySchema(), timestamp,
                 odometryBytes);
    writer.write("imu_data/ins_status",
                 "diagnostic_msgs/msg/DiagnosticArray",
                 groundextractor::rtf2ros::diagnosticArraySchema(), timestamp,
                 statusBytes);
    writer.finalize();
  } else if (argc != 1) {
    throw std::runtime_error("expected zero or one output-directory argument");
  }
  return 0;
}
