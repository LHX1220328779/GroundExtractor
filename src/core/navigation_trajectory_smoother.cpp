#include "groundextractor/core/navigation_trajectory_smoother.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {

struct NavigationMatchCandidate {
  std::int64_t difference{};
  std::size_t lidarIndex{};
  std::size_t navigationIndex{};
};

}  // namespace

namespace groundextractor {

namespace {

double quaternionDistanceDegrees(const Eigen::Quaterniond& left,
                                 const Eigen::Quaterniond& right) {
  const double dot = std::clamp(std::abs(left.dot(right)), 0.0, 1.0);
  return 2.0 * std::acos(dot) * 180.0 / M_PI;
}

}  // namespace

std::vector<std::size_t> selectNavigationMotionKeyframes(
    const std::vector<std::int64_t>& timestamps,
    const std::vector<Eigen::Vector3d>& translations,
    const std::vector<Eigen::Quaterniond>& rotations) {
  if (timestamps.size() != translations.size() ||
      timestamps.size() != rotations.size())
    throw std::invalid_argument("运动筛选的时间戳、位置与姿态数量不一致");
  std::vector<std::size_t> accepted;
  for (std::size_t index = 0U; index < timestamps.size(); ++index) {
    if (accepted.empty()) {
      accepted.push_back(index);
      continue;
    }
    const std::size_t previous = accepted.back();
    const double distance = (translations[index] - translations[previous]).norm();
    const double angle = quaternionDistanceDegrees(rotations[index], rotations[previous]);
    const double seconds = static_cast<double>(
        timestamps[index] - timestamps[previous]) * 1e-9;
    if (distance >= 0.3 || angle >= 10.0 || seconds >= 30.0)
      accepted.push_back(index);
  }
  return accepted;
}

std::vector<std::size_t> matchLidarToNavigationOneToOne(
    const std::vector<std::int64_t>& lidarTimestamps,
    const std::vector<std::int64_t>& navigationTimestamps,
    std::int64_t toleranceNs) {
  const std::int64_t tolerance = std::max<std::int64_t>(0, toleranceNs);
  std::vector<NavigationMatchCandidate> candidates;
  for (std::size_t lidarIndex = 0U; lidarIndex < lidarTimestamps.size(); ++lidarIndex) {
    const std::int64_t lidarTimestamp = lidarTimestamps[lidarIndex];
    const auto first = std::lower_bound(
        navigationTimestamps.begin(), navigationTimestamps.end(),
        lidarTimestamp - tolerance);
    for (auto iterator = first;
         iterator != navigationTimestamps.end() &&
         *iterator <= lidarTimestamp + tolerance; ++iterator) {
      candidates.push_back({std::llabs(*iterator - lidarTimestamp), lidarIndex,
                            static_cast<std::size_t>(
                                iterator - navigationTimestamps.begin())});
    }
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const NavigationMatchCandidate& left,
               const NavigationMatchCandidate& right) {
              if (left.difference != right.difference)
                return left.difference < right.difference;
              if (left.lidarIndex != right.lidarIndex)
                return left.lidarIndex < right.lidarIndex;
              return left.navigationIndex < right.navigationIndex;
            });
  std::vector<std::size_t> matches(lidarTimestamps.size(),
                                   kUnmatchedNavigationIndex);
  std::vector<bool> navigationUsed(navigationTimestamps.size(), false);
  for (const NavigationMatchCandidate& candidate : candidates) {
    if (matches[candidate.lidarIndex] != kUnmatchedNavigationIndex ||
        navigationUsed[candidate.navigationIndex])
      continue;
    matches[candidate.lidarIndex] = candidate.navigationIndex;
    navigationUsed[candidate.navigationIndex] = true;
  }
  return matches;
}

std::vector<Eigen::Vector3d> smoothNavigationTranslations(
    const std::vector<std::int64_t>& timestamps,
    const std::vector<Eigen::Vector3d>& translations,
    double maximumVehicleSpeedMetersPerSecond) {
  if (timestamps.size() != translations.size())
    throw std::invalid_argument("组合导航平滑的时间戳与位置数量不一致");
  if (translations.size() < 3U) return translations;

  std::vector<Eigen::Vector3d> cleaned = translations;
  const double speedLimit = std::max(0.1, maximumVehicleSpeedMetersPerSecond);
  // 百吨级矿车不可能在一个采样间隔内先跃迁、再立刻跃回。以 20 km/h
  // 物理上限加 25% 时间戳/测量余量识别这种孤立 XYZ 跳点，并用两侧时刻
  // 线性插值替代；只修改内存副本。
  for (int pass = 0; pass < 2; ++pass) {
    for (std::size_t index = 1U; index + 1U < cleaned.size(); ++index) {
      const double beforeSeconds =
          static_cast<double>(timestamps[index] - timestamps[index - 1U]) * 1e-9;
      const double afterSeconds =
          static_cast<double>(timestamps[index + 1U] - timestamps[index]) * 1e-9;
      if (beforeSeconds <= 0.0 || afterSeconds <= 0.0) continue;
      const double beforeSpeed =
          (cleaned[index] - cleaned[index - 1U]).norm() / beforeSeconds;
      const double afterSpeed =
          (cleaned[index + 1U] - cleaned[index]).norm() / afterSeconds;
      if (beforeSpeed <= speedLimit * 1.25 || afterSpeed <= speedLimit * 1.25)
        continue;
      const double ratio = beforeSeconds / (beforeSeconds + afterSeconds);
      const Eigen::Vector3d predicted =
          cleaned[index - 1U] + ratio * (cleaned[index + 1U] - cleaned[index - 1U]);
      const double allowedResidual =
          std::max(0.05, speedLimit * std::min(beforeSeconds, afterSeconds) * 0.35);
      if ((cleaned[index] - predicted).norm() > allowedResidual)
        cleaned[index] = predicted;
    }
  }

  // 对约每十帧出现的周期性孤立误差，再做局部线性残差检测。候选点不参与
  // 自身预测；只有明显偏离前后趋势的点被替换，真实持续转弯/上下坡不会被
  // 当作单点脉冲删除。
  for (int pass = 0; pass < 2; ++pass) {
    const std::vector<Eigen::Vector3d> source = cleaned;
    for (std::size_t index = 2U; index + 2U < source.size(); ++index) {
      const double spanSeconds = static_cast<double>(
          timestamps[index + 2U] - timestamps[index - 2U]) * 1e-9;
      if (spanSeconds <= 0.0) continue;
      const double ratio = static_cast<double>(
          timestamps[index] - timestamps[index - 2U]) /
          static_cast<double>(timestamps[index + 2U] - timestamps[index - 2U]);
      const Eigen::Vector3d predicted = source[index - 2U] +
          ratio * (source[index + 2U] - source[index - 2U]);
      const Eigen::Vector3d nearPredicted = 0.5 *
          (source[index - 1U] + source[index + 1U]);
      const Eigen::Vector3d robustPrediction = 0.5 * (predicted + nearPredicted);
      const double localStep = std::max(
          (source[index - 1U] - source[index - 2U]).norm(),
          (source[index + 2U] - source[index + 1U]).norm());
      const double threshold = std::max(0.04, localStep * 2.5);
      if ((source[index] - robustPrediction).norm() > threshold)
        cleaned[index] = robustPrediction;
    }
  }

  // 再以约 21 个 100 Hz 采样点（约 0.2 秒）的局部一次回归抑制残余抖动。
  // 一次模型保留匀速趋势，矿车在该时间尺度内不可能产生剧烈真实位移。
  std::vector<Eigen::Vector3d> smoothed = cleaned;
  constexpr std::size_t radius = 10U;
  for (std::size_t index = 0U; index < cleaned.size(); ++index) {
    const std::size_t begin = index > radius ? index - radius : 0U;
    const std::size_t end = std::min(cleaned.size(), index + radius + 1U);
    if (end - begin < 3U) continue;
    double sumT = 0.0, sumTT = 0.0;
    Eigen::Vector3d sumP = Eigen::Vector3d::Zero();
    Eigen::Vector3d sumTP = Eigen::Vector3d::Zero();
    for (std::size_t sample = begin; sample < end; ++sample) {
      const double time = static_cast<double>(
          timestamps[sample] - timestamps[index]) * 1e-9;
      sumT += time;
      sumTT += time * time;
      sumP += cleaned[sample];
      sumTP += time * cleaned[sample];
    }
    const double count = static_cast<double>(end - begin);
    const double denominator = count * sumTT - sumT * sumT;
    if (std::abs(denominator) <= 1e-15) continue;
    const Eigen::Vector3d slope = (count * sumTP - sumT * sumP) / denominator;
    smoothed[index] = (sumP - slope * sumT) / count;
  }
  return smoothed;
}

}  // namespace groundextractor
