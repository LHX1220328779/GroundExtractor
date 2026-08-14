#include "groundextractor/inference/pillar_preprocessor.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace groundextractor {
namespace {

struct VoxelKey {
  int x;
  int y;
  int z;
  bool operator==(const VoxelKey& other) const noexcept {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey& key) const noexcept {
    const std::size_t x = static_cast<std::size_t>(static_cast<std::uint32_t>(key.x));
    const std::size_t y = static_cast<std::size_t>(static_cast<std::uint32_t>(key.y));
    const std::size_t z = static_cast<std::size_t>(static_cast<std::uint32_t>(key.z));
    return (x * 73856093U) ^ (y * 19349663U) ^ (z * 83492791U);
  }
};

struct Voxel {
  VoxelKey key{};
  std::array<float, 3> coordinateSum{};
  int pointCount{};
};

}  // namespace

PillarPreprocessor::PillarPreprocessor(InferenceSettings settings) : settings_(std::move(settings)) {
  if (settings_.useDim < 4 || settings_.loadDim < settings_.useDim) {
    throw std::invalid_argument("SANet PointPillars 至少需要 xyz+intensity 四维输入");
  }
  if (settings_.maxPointsPerVoxel <= 0 || settings_.maxVoxels <= 0) {
    throw std::invalid_argument("maxPointsPerVoxel/maxVoxels 必须为正数");
  }
  gridX_ = static_cast<int>(std::llround((settings_.pointCloudRange[3] - settings_.pointCloudRange[0]) /
                                        settings_.voxelSize[0]));
  gridY_ = static_cast<int>(std::llround((settings_.pointCloudRange[4] - settings_.pointCloudRange[1]) /
                                        settings_.voxelSize[1]));
  gridZ_ = static_cast<int>(std::llround((settings_.pointCloudRange[5] - settings_.pointCloudRange[2]) /
                                        settings_.voxelSize[2]));
  if (gridX_ <= 0 || gridY_ <= 0 || gridZ_ <= 0) throw std::invalid_argument("点云范围与体素尺寸不匹配");
}

PillarBatch PillarPreprocessor::build(const RawPointCloud& cloud) const {
  if (cloud.dimensions < settings_.useDim || cloud.dimensions < 4) {
    throw std::invalid_argument("BIN 实际维数小于 useDim: " + cloud.sourcePath.string());
  }

  PillarBatch batch;
  batch.maxPoints = settings_.maxPointsPerVoxel;
  batch.maxVoxels = settings_.maxVoxels;
  batch.spatialSize = static_cast<std::int64_t>(gridX_) * gridY_;
  batch.features.assign(static_cast<std::size_t>(batch.maxVoxels) * batch.featureChannels *
                            batch.maxPoints,
                        0.0F);
  batch.numPoints.assign(static_cast<std::size_t>(batch.maxVoxels), 1);
  batch.indices.assign(static_cast<std::size_t>(batch.maxVoxels), 0);

  const auto featureOffset = [&](int voxel, int channel, int point) {
    return (static_cast<std::size_t>(voxel) * batch.featureChannels +
            static_cast<std::size_t>(channel)) *
               static_cast<std::size_t>(batch.maxPoints) +
           static_cast<std::size_t>(point);
  };

  std::vector<Voxel> voxels;
  voxels.reserve(static_cast<std::size_t>(settings_.maxVoxels));
  std::unordered_map<VoxelKey, std::size_t, VoxelKeyHash> lookup;
  lookup.reserve(static_cast<std::size_t>(settings_.maxVoxels * 1.25));

  for (std::size_t pointIndex = 0; pointIndex < cloud.pointCount(); ++pointIndex) {
    const float* point = cloud.point(pointIndex);
    if (!std::isfinite(point[0]) || !std::isfinite(point[1]) || !std::isfinite(point[2]) ||
        !std::isfinite(point[3])) {
      continue;
    }
    if (point[0] < settings_.pointCloudRange[0] || point[0] >= settings_.pointCloudRange[3] ||
        point[1] < settings_.pointCloudRange[1] || point[1] >= settings_.pointCloudRange[4] ||
        point[2] < settings_.pointCloudRange[2] || point[2] >= settings_.pointCloudRange[5]) {
      continue;
    }
    VoxelKey key{
        static_cast<int>(std::floor((point[0] - settings_.pointCloudRange[0]) / settings_.voxelSize[0])),
        static_cast<int>(std::floor((point[1] - settings_.pointCloudRange[1]) / settings_.voxelSize[1])),
        static_cast<int>(std::floor((point[2] - settings_.pointCloudRange[2]) / settings_.voxelSize[2]))};
    // float32 点恰在最大边界内侧时，减法/除法可能向上舍入到 gridSize。
    // 坐标已经通过半开区间检查，因此把这种数值误差归入最后一个合法体素。
    const VoxelKey bounded{std::clamp(key.x, 0, gridX_ - 1),
                           std::clamp(key.y, 0, gridY_ - 1),
                           std::clamp(key.z, 0, gridZ_ - 1)};
    if (!(bounded == key)) {
      ++batch.boundaryAdjustedPoints;
      key = bounded;
    }
    auto iterator = lookup.find(key);
    if (iterator == lookup.end()) {
      if (static_cast<int>(voxels.size()) >= settings_.maxVoxels) continue;
      const std::size_t index = voxels.size();
      voxels.push_back({key, {}});
      iterator = lookup.emplace(key, index).first;
    }
    Voxel& voxel = voxels[iterator->second];
    if (voxel.pointCount >= settings_.maxPointsPerVoxel) continue;
    const int voxelIndex = static_cast<int>(iterator->second);
    for (int channel = 0; channel < 4; ++channel) {
      batch.features[featureOffset(voxelIndex, channel, voxel.pointCount)] = point[channel];
    }
    voxel.coordinateSum[0] += point[0];
    voxel.coordinateSum[1] += point[1];
    voxel.coordinateSum[2] += point[2];
    ++voxel.pointCount;
  }

  batch.validPillars = static_cast<int>(voxels.size());

  for (int voxelIndex = 0; voxelIndex < batch.validPillars; ++voxelIndex) {
    const Voxel& voxel = voxels[static_cast<std::size_t>(voxelIndex)];
    batch.numPoints[static_cast<std::size_t>(voxelIndex)] = voxel.pointCount;
    batch.indices[static_cast<std::size_t>(voxelIndex)] =
        static_cast<std::int64_t>(voxel.key.y) * gridX_ + voxel.key.x;
    std::array<float, 3> mean{};
    if (voxel.pointCount > 0) {
      const float inverse = 1.0F / static_cast<float>(voxel.pointCount);
      mean[0] = voxel.coordinateSum[0] * inverse;
      mean[1] = voxel.coordinateSum[1] * inverse;
      mean[2] = voxel.coordinateSum[2] * inverse;
    }
    const std::array<float, 3> center{
        static_cast<float>(voxel.key.x) * settings_.voxelSize[0] +
            settings_.pointCloudRange[0] + settings_.voxelSize[0] * 0.5F,
        static_cast<float>(voxel.key.y) * settings_.voxelSize[1] +
            settings_.pointCloudRange[1] + settings_.voxelSize[1] * 0.5F,
        static_cast<float>(voxel.key.z) * settings_.voxelSize[2] +
            settings_.pointCloudRange[2] + settings_.voxelSize[2] * 0.5F};
    for (int pointIndex = 0; pointIndex < voxel.pointCount; ++pointIndex) {
      for (int axis = 0; axis < 3; ++axis) {
        const float coordinate = batch.features[featureOffset(voxelIndex, axis, pointIndex)];
        batch.features[featureOffset(voxelIndex, 4 + axis, pointIndex)] =
            coordinate - mean[static_cast<std::size_t>(axis)];
        batch.features[featureOffset(voxelIndex, 7 + axis, pointIndex)] =
            coordinate - center[static_cast<std::size_t>(axis)];
      }
    }
  }

  // 与 Python 完全一致：固定形状不足时复制第一个真实 pillar。这样重复 scatter
  // 写入的内容相同，不会用全零 padding 覆盖有效 pillar。
  if (batch.validPillars > 0) {
    const std::size_t pillarSize = static_cast<std::size_t>(batch.featureChannels * batch.maxPoints);
    for (int voxelIndex = batch.validPillars; voxelIndex < batch.maxVoxels; ++voxelIndex) {
      std::copy_n(batch.features.begin(), pillarSize,
                  batch.features.begin() + static_cast<std::ptrdiff_t>(voxelIndex) * static_cast<std::ptrdiff_t>(pillarSize));
      batch.numPoints[static_cast<std::size_t>(voxelIndex)] = batch.numPoints.front();
      batch.indices[static_cast<std::size_t>(voxelIndex)] = batch.indices.front();
    }
  }
  return batch;
}

}  // namespace groundextractor
