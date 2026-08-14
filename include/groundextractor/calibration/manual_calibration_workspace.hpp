#pragma once

#include "groundextractor/core/types.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <QPointF>

#include <array>

namespace groundextractor {

struct CalibrationTrajectoryPoint {
  std::int64_t timestamp{};
  Eigen::Quaterniond imuRotation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d imuTranslation{Eigen::Vector3d::Zero()};
  fs::path lidarFile;
};

struct CalibrationCloudPreview {
  std::vector<PreviewPoint> points;
  std::size_t selectedTrajectoryPoints{};
  std::size_t matchedLidarFrames{};
  std::size_t loadedLidarFrames{};
  bool frameLimitApplied{false};
};

class ManualCalibrationWorkspace {
 public:
  [[nodiscard]] static std::vector<fs::path> convertedBagDirectories(
      const std::vector<InputItem>& rtfInputs, const fs::path& dataClipRoot);
  void load(const std::vector<fs::path>& bagDirectories,
            std::int64_t lidarToleranceNs = 100'000'000,
            bool smoothNavigationTrajectory = false,
            const std::string& lidarDirectory = "front_lidar");
  void setSmoothNavigationTrajectory(bool enabled);
  void clear() noexcept {
    trajectory_.clear();
    rawTrajectory_.clear();
    origin_.setZero();
  }

  [[nodiscard]] bool empty() const noexcept { return trajectory_.empty(); }
  [[nodiscard]] const std::vector<CalibrationTrajectoryPoint>& trajectory() const noexcept {
    return trajectory_;
  }
  [[nodiscard]] std::vector<PreviewPoint> trajectoryPreview(
      const std::vector<std::size_t>& selected = {}) const;
  [[nodiscard]] std::vector<std::size_t> selectTrajectory(
      const std::vector<std::array<QPointF, 4>>& polygons) const;
  [[nodiscard]] CalibrationCloudPreview buildCloudPreview(
      const std::vector<std::size_t>& selected,
      const Eigen::Matrix4d& lidarToImu,
      std::size_t maximumPoints = 2'000'000U,
      std::size_t maximumFrames = 160U) const;

 private:
  std::vector<CalibrationTrajectoryPoint> trajectory_;
  std::vector<CalibrationTrajectoryPoint> rawTrajectory_;
  Eigen::Vector3d origin_{Eigen::Vector3d::Zero()};
};

}  // namespace groundextractor
