#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstdint>
#include <cstddef>
#include <vector>

namespace groundextractor {

// 对组合导航位置做纯内存平滑。时间戳和原始文件均不改变。
[[nodiscard]] std::vector<Eigen::Vector3d> smoothNavigationTranslations(
    const std::vector<std::int64_t>& timestamps,
    const std::vector<Eigen::Vector3d>& translations,
    double maximumVehicleSpeedMetersPerSecond = 20.0 / 3.6);

// 与手动标定页一致的全局一对一最近邻：每个 lidar 和每个组合导航点
// 最多使用一次。返回值按 lidar 顺序保存匹配的导航点下标，未匹配为 npos。
[[nodiscard]] std::vector<std::size_t> matchLidarToNavigationOneToOne(
    const std::vector<std::int64_t>& lidarTimestamps,
    const std::vector<std::int64_t>& navigationTimestamps,
    std::int64_t toleranceNs);

inline constexpr std::size_t kUnmatchedNavigationIndex =
    static_cast<std::size_t>(-1);

// 标定预览和合图共用的运动关键帧筛选。输入按时间排序；首帧保留，之后
// 相对上一个保留帧满足位移/姿态/时间任一阈值时保留。
[[nodiscard]] std::vector<std::size_t> selectNavigationMotionKeyframes(
    const std::vector<std::int64_t>& timestamps,
    const std::vector<Eigen::Vector3d>& translations,
    const std::vector<Eigen::Quaterniond>& rotations);

}  // namespace groundextractor
