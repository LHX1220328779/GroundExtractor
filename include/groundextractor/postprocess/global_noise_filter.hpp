#pragma once

#include "groundextractor/core/settings.hpp"
#include "groundextractor/io/point_cloud_io.hpp"

#include <array>
#include <functional>

namespace groundextractor {

struct SelectionRectangle {
  double minimumX{};
  double maximumX{};
  double minimumY{};
  double maximumY{};
};

struct SelectionPolygon {
  std::array<std::array<double, 2>, 4> corners{};
};

struct GlobalNoiseStatistics {
  std::size_t redPoints{};
  std::size_t redClusters{};
  std::size_t redKeptClusters{};
  std::size_t removedRedClusters{};
  std::size_t redRegionCells{};
  std::size_t removedRedPoints{};
  std::size_t removedGreenByRed{};
  std::size_t detectionBoxes{};
  std::size_t detectionBoxesActivated{};
  std::size_t falsePositiveBoxClusters{};
  std::size_t falsePositiveBoxesActivated{};
  std::size_t removedDetectionPoints{};
  std::size_t yellowClusters{};
  std::size_t removedYellowClusters{};
  std::size_t removedYellowPoints{};
  std::size_t greenCells{};
  std::size_t removedGreenPoints{};
};

// 只保存索引计划，不复制整张全局地图；UI 将计划作为一个统一撤销快照应用。
struct GlobalNoisePlan {
  GlobalNoiseStatistics statistics;
  std::vector<std::size_t> removeIndices;
  // detectionBoxes 输入数组中需要从全局检测框账本归档为 delete 的框索引。
  // 点云内部只删除框内目标点；框线本体由 JSON 账本的 keep/delete 状态负责显示。
  std::vector<std::size_t> removedDetectionBoxIndices;
};

struct DetectionBoxInspection {
  bool supported{};
  bool enabled{};
  bool lowConfidence{};
  bool wouldDelete{};
  float scoreThreshold{};
  int minimumPoints{};
  std::size_t upperNonWhitePoints{};
  std::size_t expandedPointCount{};
};

class GlobalNoiseFilter {
 public:
  explicit GlobalNoiseFilter(GlobalRefineSettings settings);
  [[nodiscard]] GlobalNoisePlan analyze(
      const PcdCloud& cloud,
      const std::vector<SelectionRectangle>& protectedRegions = {},
      const std::vector<DetectionBox>& detectionBoxes = {},
      const std::function<void()>& checkpoint = {}) const;
  [[nodiscard]] DetectionBoxInspection inspectDetectionBox(
      const PcdCloud& cloud,
      std::size_t boxIndex,
      const std::vector<DetectionBox>& detectionBoxes,
      const std::vector<SelectionRectangle>& protectedRegions = {}) const;

 private:
  GlobalRefineSettings settings_;
};

}  // namespace groundextractor
