#pragma once

#include "groundextractor/core/types.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace groundextractor {

// PCL viewer 按 5 键的强度视图在本项目中统一为红→橙→黄线性色带。
// 使用当前实际显示点的有限最小/最大值，保证两端严格落在纯红和纯黄。
inline std::pair<float, float> intensityMinMaxRange(const std::vector<float>& values) {
  float minimum = std::numeric_limits<float>::infinity();
  float maximum = -std::numeric_limits<float>::infinity();
  for (const float value : values) {
    if (!std::isfinite(value)) continue;
    minimum = std::min(minimum, value);
    maximum = std::max(maximum, value);
  }
  if (!std::isfinite(minimum) || !std::isfinite(maximum)) return {0.0F, 1.0F};
  return maximum > minimum + 1e-6F ? std::pair<float, float>{minimum, maximum}
                                  : std::pair<float, float>{minimum, minimum + 1.0F};
}

inline std::pair<float, float> intensityMinMaxRange(const RawPointCloud& cloud) {
  if (cloud.dimensions <= 3 || cloud.pointCount() == 0U) return {0.0F, 1.0F};
  float minimum = std::numeric_limits<float>::infinity();
  float maximum = -std::numeric_limits<float>::infinity();
  for (std::size_t index = 0U; index < cloud.pointCount(); ++index) {
    const float value = cloud.point(index)[3];
    if (!std::isfinite(value)) continue;
    minimum = std::min(minimum, value);
    maximum = std::max(maximum, value);
  }
  if (!std::isfinite(minimum) || !std::isfinite(maximum)) return {0.0F, 1.0F};
  return maximum > minimum + 1e-6F ? std::pair<float, float>{minimum, maximum}
                                  : std::pair<float, float>{minimum, minimum + 1.0F};
}

inline QRgb intensityRedYellowColor(float intensity, float minimum, float maximum) {
  const float normalized = std::clamp(
      (intensity - minimum) / std::max(maximum - minimum, 1e-6F), 0.0F, 1.0F);
  return qRgb(255, std::clamp(static_cast<int>(std::lround(normalized * 255.0F)), 0, 255), 0);
}

}  // namespace groundextractor
