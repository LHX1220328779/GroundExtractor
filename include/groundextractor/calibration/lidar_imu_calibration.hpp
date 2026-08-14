#pragma once

#include "groundextractor/core/types.hpp"

#include <Eigen/Core>

namespace groundextractor {

// 原始文件保存四路雷达到车辆后轴的初始外参。手动标定文件单独保存，
// 用当前参考雷达的修正结果同步更新四路雷达到同一后轴的外参；原始文件不改动。
class LidarImuCalibration {
 public:
  static fs::path findSourceFile(const fs::path& bag, const fs::path& calibrationRoot);
  static fs::path findGeneratedFile(const fs::path& bag, const fs::path& generatedRoot);
  // 严格按车辆号查找；候选多于一个时拒绝猜测。
  static fs::path findGeneratedFileForTruck(const std::string& truck,
                                            const fs::path& generatedRoot);
  static fs::path generatedPath(const fs::path& sourceFile, const fs::path& generatedRoot);

  static Eigen::Matrix4d readTransform(
      const fs::path& file,
      const QString& lidarKey = QStringLiteral("transform_matrix_lidar_6"));
  static Eigen::Matrix4d readMidrangeCameraToImu(const fs::path& file);
  static Eigen::Matrix4d readSourceTransform(
      const fs::path& file,
      const QString& lidarKey = QStringLiteral("transform_matrix_lidar_6"));
  // 兼容既有调用名。组合导航原点就是车辆后轴，LIDAR_CAR 也已经位于后轴
  // 坐标系，因此下游矩阵恒为单位阵，避免重复施加雷达到后轴的外参。
  static Eigen::Matrix4d readBodyToImu(const fs::path& generatedFile,
                                       const fs::path& sourceFile = {});
  // 优先读取新字段 LIDAR_REAR_AXLE；同时兼容旧数据中的历史字段名。
  static Eigen::Matrix4d readSceneBodyToImu(const fs::path& sceneCalibrationFile);
  static bool writeTransform(const fs::path& sourceFile, const fs::path& destination,
                             const Eigen::Matrix4d& transform, QString* error = nullptr,
                             const QString& lidarKey =
                                 QStringLiteral("transform_matrix_lidar_6"));
  static bool containsLidarToRearAxleTransforms(const fs::path& generatedFile);
  static Eigen::Vector3d rpyFromTransform(const Eigen::Matrix4d& transform);
};

}  // namespace groundextractor
