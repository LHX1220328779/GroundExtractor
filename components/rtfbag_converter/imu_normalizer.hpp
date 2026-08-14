#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <limits>
#include <stdexcept>

namespace groundextractor::rtf2ros {

// The normalized vectors and orientation all use the physical CGI-610 sensor
// frame: x=right, y=forward, z=up.  Keeping the frame name in the normalizer
// prevents the MCAP writer and tests from silently describing different axes.
inline constexpr char kNormalizedImuFrameId[] = "imu_link_rfu";
// st_point_3d/f_pos_alt and the projected lat/lon share the upstream configured
// navigation target point. On this truck that point is the rear-axle centre;
// it must not be labelled as the physical IMU centre before lever-arm removal.
inline constexpr char kInsPoseReferenceFrameId[] =
    "vehicle_rear_axle_rfu";

// CGI-610 在写入 tstDriverImuMsg 前把传感器原生 RFU
// (x=right, y=forward, z=up) 改成了兼容戴世的 FRD
// (x=forward, y=right, z=down)。这里的输入名称刻意使用 stored，避免把
// rtfbag 字段误认为最终 ROS 坐标。
struct StoredImuSample {
  double pitchDegrees{0.0};
  double rollDegrees{0.0};
  double headingDegrees{0.0};
  double pitchSigmaDegrees{0.0};
  double rollSigmaDegrees{0.0};
  double headingSigmaDegrees{0.0};
  std::array<double, 3> rawAngularRateDegreesPerSecond{};
  std::array<double, 3> rawSpecificForceMetersPerSecondSquared{};
};

struct NormalizedImuSample {
  // Quaternion of sensor RFU -> navigation ENU, in ROS xyzw order.
  std::array<double, 4> orientation{};
  std::array<double, 9> orientationCovariance{};
  // Sensor-native RFU axes; angular velocity is converted to SI rad/s.
  std::array<double, 3> angularVelocityRadiansPerSecond{};
  std::array<double, 3> linearAccelerationMetersPerSecondSquared{};
};

inline constexpr double kImuDegreesToRadians =
    0.017453292519943295769236907684886;

// The vehicle driver stores GNSS time as calendar fields plus a Float32
// hundredth-of-second value.  Reconstruct it with integer centiseconds.  A
// direct `(double_seconds * 1e9)` conversion creates fake +/-384 ns jitter at
// current Unix epochs even though the source clock only resolves 10 ms.
inline std::uint64_t imuTimestampNanoseconds(
    int century, int year, int month, int day, int hour, int minute,
    int second, double fractionalSecond) {
  if (!std::isfinite(fractionalSecond)) {
    throw std::invalid_argument("IMU fractional second is not finite");
  }
  const long long centiseconds = std::llround(fractionalSecond * 100.0);
  if (centiseconds < 0LL || centiseconds > 99LL ||
      std::abs(fractionalSecond -
               static_cast<double>(centiseconds) * 0.01) > 1.0e-5) {
    throw std::invalid_argument(
        "IMU fractional second is not a hundredth-of-second value");
  }

  std::tm calendar{};
  calendar.tm_year = century * 100 + year - 1900;
  calendar.tm_mon = month - 1;
  calendar.tm_mday = day;
  calendar.tm_hour = hour;
  calendar.tm_min = minute;
  calendar.tm_sec = second;
  calendar.tm_isdst = 0;
  const std::tm expected = calendar;
  const std::time_t wholeSeconds = timegm(&calendar);
  if (wholeSeconds < 0 || calendar.tm_year != expected.tm_year ||
      calendar.tm_mon != expected.tm_mon ||
      calendar.tm_mday != expected.tm_mday ||
      calendar.tm_hour != expected.tm_hour ||
      calendar.tm_min != expected.tm_min ||
      calendar.tm_sec != expected.tm_sec) {
    throw std::invalid_argument("IMU calendar timestamp is invalid");
  }

  constexpr std::uint64_t kNanosecondsPerSecond = 1000000000ULL;
  constexpr std::uint64_t kNanosecondsPerCentisecond = 10000000ULL;
  const auto seconds = static_cast<std::uint64_t>(wholeSeconds);
  if (seconds >
      (std::numeric_limits<std::uint64_t>::max() -
       static_cast<std::uint64_t>(centiseconds) *
           kNanosecondsPerCentisecond) /
          kNanosecondsPerSecond) {
    throw std::overflow_error("IMU timestamp exceeds uint64 nanoseconds");
  }
  return seconds * kNanosecondsPerSecond +
         static_cast<std::uint64_t>(centiseconds) *
             kNanosecondsPerCentisecond;
}

inline bool finiteStoredImuSample(const StoredImuSample& sample) {
  const std::array<double, 12> values{
      sample.pitchDegrees,
      sample.rollDegrees,
      sample.headingDegrees,
      sample.pitchSigmaDegrees,
      sample.rollSigmaDegrees,
      sample.headingSigmaDegrees,
      sample.rawAngularRateDegreesPerSecond[0],
      sample.rawAngularRateDegreesPerSecond[1],
      sample.rawAngularRateDegreesPerSecond[2],
      sample.rawSpecificForceMetersPerSecondSquared[0],
      sample.rawSpecificForceMetersPerSecondSquared[1],
      sample.rawSpecificForceMetersPerSecondSquared[2]};
  for (const double value : values) {
    if (!std::isfinite(value)) return false;
  }
  return true;
}

inline double varianceFromDegrees(double sigmaDegrees) {
  if (!std::isfinite(sigmaDegrees) || sigmaDegrees < 0.0) {
    throw std::invalid_argument("orientation sigma is invalid");
  }
  if (sigmaDegrees == 0.0) return 0.0;
  const double sigmaRadians = sigmaDegrees * kImuDegreesToRadians;
  return sigmaRadians * sigmaRadians;
}

inline NormalizedImuSample normalizeStoredImu(
    const StoredImuSample& sample) {
  if (!finiteStoredImuSample(sample)) {
    throw std::invalid_argument("IMU sample contains a non-finite value");
  }

  NormalizedImuSample result;

  // The navigation solution uses ENU world coordinates and an RFU sensor frame:
  // R_world_sensor = Rz(-heading) * Ry(roll) * Rx(pitch).
  const double x = sample.pitchDegrees * kImuDegreesToRadians;
  const double y = sample.rollDegrees * kImuDegreesToRadians;
  const double z = -sample.headingDegrees * kImuDegreesToRadians;
  const double cx = std::cos(x * 0.5);
  const double sx = std::sin(x * 0.5);
  const double cy = std::cos(y * 0.5);
  const double sy = std::sin(y * 0.5);
  const double cz = std::cos(z * 0.5);
  const double sz = std::sin(z * 0.5);
  result.orientation = {
      sx * cy * cz - cx * sy * sz,
      cx * sy * cz + sx * cy * sz,
      cx * cy * sz - sx * sy * cz,
      cx * cy * cz + sx * sy * sz};

  // Covariance must contain variances in SI units, not the unrelated INS
  // payload formerly stored here. The zero entries mean "unknown" in Imu.msg.
  result.orientationCovariance[0] =
      varianceFromDegrees(sample.pitchSigmaDegrees);
  result.orientationCovariance[4] =
      varianceFromDegrees(sample.rollSigmaDegrees);
  result.orientationCovariance[8] =
      varianceFromDegrees(sample.headingSigmaDegrees);

  // Undo the vehicle-side RFU -> FRD compatibility rewrite:
  //   stored = [native_y, native_x, -native_z]
  //   native = [stored_y, stored_x, -stored_z]
  // This is a proper rotation (determinant +1), so it applies identically to
  // acceleration and angular velocity.
  result.angularVelocityRadiansPerSecond = {
      sample.rawAngularRateDegreesPerSecond[1] * kImuDegreesToRadians,
      sample.rawAngularRateDegreesPerSecond[0] * kImuDegreesToRadians,
      -sample.rawAngularRateDegreesPerSecond[2] * kImuDegreesToRadians};
  result.linearAccelerationMetersPerSecondSquared = {
      sample.rawSpecificForceMetersPerSecondSquared[1],
      sample.rawSpecificForceMetersPerSecondSquared[0],
      -sample.rawSpecificForceMetersPerSecondSquared[2]};

  // sensor_msgs/Imu.linear_acceleration carries the accelerometer measurement,
  // not an INS gravity-compensated vehicle acceleration.  This raw channel is
  // specific force and already contains the gravity response: a level,
  // stationary unit produces approximately +g on native RFU z after the
  // transform above. Adding 9.8 again would double gravity.
  return result;
}

}  // namespace groundextractor::rtf2ros
