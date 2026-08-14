#pragma once

#include "groundextractor/core/settings.hpp"
#include "groundextractor/core/types.hpp"

#include <cstdint>

namespace groundextractor {

struct PillarBatch {
  std::vector<float> features;
  std::vector<std::int32_t> numPoints;
  std::vector<std::int64_t> indices;
  int validPillars{0};
  std::size_t boundaryAdjustedPoints{0};
  std::int64_t spatialSize{0};
  int featureChannels{10};
  int maxPoints{20};
  int maxVoxels{50'000};
};

class PillarPreprocessor {
 public:
  explicit PillarPreprocessor(InferenceSettings settings);

  [[nodiscard]] PillarBatch build(const RawPointCloud& cloud) const;
  [[nodiscard]] int gridX() const noexcept { return gridX_; }
  [[nodiscard]] int gridY() const noexcept { return gridY_; }

 private:
  InferenceSettings settings_;
  int gridX_{0};
  int gridY_{0};
  int gridZ_{0};
};

}  // namespace groundextractor
