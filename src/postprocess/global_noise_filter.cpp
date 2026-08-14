#include "groundextractor/postprocess/global_noise_filter.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <future>
#include <functional>
#include <limits>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace groundextractor {
namespace {

struct Cell {
  std::int64_t x{};
  std::int64_t y{};

  bool operator==(const Cell& other) const noexcept {
    return x == other.x && y == other.y;
  }
};

struct CellHash {
  std::size_t operator()(const Cell& cell) const noexcept {
    const std::size_t xHash = std::hash<std::int64_t>{}(cell.x);
    const std::size_t yHash = std::hash<std::int64_t>{}(cell.y);
    return xHash ^ (yHash + 0x9e3779b97f4a7c15ULL + (xHash << 6U) + (xHash >> 2U));
  }
};

using CellCounts = std::unordered_map<Cell, std::size_t, CellHash>;
using CellSet = std::unordered_set<Cell, CellHash>;

struct ClusterAnalysis {
  std::vector<std::size_t> candidates;
  std::vector<Cell> candidateCells;
  std::vector<std::size_t> componentOfCandidate;
  std::vector<std::size_t> componentSizes;
  std::size_t clusterCount{};
};

struct PartialProjection {
  std::vector<std::size_t> candidates;
  std::vector<Cell> cells;
  CellCounts counts;
};

struct BoxRule {
  bool supported{};
  bool enabled{};
  float scoreThreshold{};
  int minimumPoints{};
};

struct SupportedDetectionBox {
  DetectionBox box;
  BoxRule rule;
  std::size_t originalIndex{};
};

struct HeightRange {
  float minimum{};
  float maximum{};
};

using HeightCells = std::unordered_map<Cell, HeightRange, CellHash>;

std::vector<SelectionRectangle> normalizedRectangles(
    const std::vector<SelectionRectangle>& rectangles) {
  std::vector<SelectionRectangle> normalized;
  normalized.reserve(rectangles.size());
  for (const SelectionRectangle& rectangle : rectangles) {
    normalized.push_back({std::min(rectangle.minimumX, rectangle.maximumX),
                          std::max(rectangle.minimumX, rectangle.maximumX),
                          std::min(rectangle.minimumY, rectangle.maximumY),
                          std::max(rectangle.minimumY, rectangle.maximumY)});
  }
  return normalized;
}

bool insideProtectedRegion(float x, float y,
                           const std::vector<SelectionRectangle>& rectangles) {
  return std::any_of(rectangles.begin(), rectangles.end(), [x, y](const auto& rectangle) {
    return x >= rectangle.minimumX && x <= rectangle.maximumX &&
           y >= rectangle.minimumY && y <= rectangle.maximumY;
  });
}

void periodicCheckpoint(const std::function<void()>& checkpoint, std::size_t operation) {
  if (checkpoint && (operation & 0x3FFFU) == 0U) checkpoint();
}

Cell pointCell(float x, float y, float cellSize) {
  return {static_cast<std::int64_t>(std::floor(x / cellSize)),
          static_cast<std::int64_t>(std::floor(y / cellSize))};
}

bool pointInsideBox(const float* point, int x, int y, int z, const DetectionBox& box,
                    float zMargin, float xyExpand, float zStartFraction = 0.0F) {
  const float dx = point[x] - box.bottomCenter[0];
  const float dy = point[y] - box.bottomCenter[1];
  const float cosine = std::cos(box.yaw), sine = std::sin(box.yaw);
  const float localX = dx * cosine + dy * sine;
  const float localY = -dx * sine + dy * cosine;
  const float minimumZ = box.bottomCenter[2] + box.size[2] * zStartFraction;
  return std::isfinite(point[x]) && std::isfinite(point[y]) && std::isfinite(point[z]) &&
         std::abs(localX) <= box.size[0] * 0.5F + xyExpand &&
         std::abs(localY) <= box.size[1] * 0.5F + xyExpand &&
         point[z] >= minimumZ - zMargin &&
         point[z] <= box.bottomCenter[2] + box.size[2] + zMargin;
}

bool pointInsideOriginalBox(const float* point, int x, int y, int z,
                            const DetectionBox& box, float zStartFraction = 0.0F) {
  return pointInsideBox(point, x, y, z, box, 0.0F, 0.0F, zStartFraction);
}

bool insideAnyDetectionBox(const float* point, int x, int y, int z,
                           const std::vector<DetectionBox>& boxes,
                           float zMargin, float xyExpand) {
  return std::any_of(boxes.begin(), boxes.end(), [&](const DetectionBox& box) {
    return pointInsideBox(point, x, y, z, box, zMargin, xyExpand);
  });
}

bool isDetectionBoxLinePoint(const PcdCloud& cloud, const float* point) {
  const int label = cloud.fieldIndex("label");
  return label >= 0 && static_cast<int>(point[label]) == 101;
}

bool isWhitePoint(const PcdCloud& cloud, const float* point) {
  if (isDetectionBoxLinePoint(cloud, point)) return true;
  const int r = cloud.fieldIndex("r"), g = cloud.fieldIndex("g"), b = cloud.fieldIndex("b");
  return r >= 0 && g >= 0 && b >= 0 &&
         static_cast<int>(point[r]) >= 250 && static_cast<int>(point[g]) >= 250 &&
         static_cast<int>(point[b]) >= 250;
}

std::size_t workerCount(std::size_t itemCount, bool allowParallel) {
  if (!allowParallel || itemCount < 100'000U) return 1U;
  const unsigned int hardware = std::max(1U, std::thread::hardware_concurrency());
  return std::min<std::size_t>(static_cast<std::size_t>(hardware),
                               std::max<std::size_t>(2U, itemCount / 25'000U));
}

std::size_t boxWorkerCount(std::size_t itemCount) {
  if (itemCount < 2U) return 1U;
  const unsigned int hardware = std::max(1U, std::thread::hardware_concurrency());
  return std::min<std::size_t>(static_cast<std::size_t>(hardware), itemCount);
}

std::vector<Cell> dilationOffsets(int radius) {
  std::vector<Cell> offsets;
  offsets.reserve(static_cast<std::size_t>((radius * 2 + 1) * (radius * 2 + 1)));
  for (int dx = -radius; dx <= radius; ++dx) {
    for (int dy = -radius; dy <= radius; ++dy) {
      if (dx * dx + dy * dy <= radius * radius) offsets.push_back({dx, dy});
    }
  }
  return offsets;
}

PartialProjection collectLabelRange(const PcdCloud& cloud, std::size_t begin,
                                    std::size_t end, int x, int y, int label,
                                    int targetLabel, float cellSize,
                                    const std::vector<SelectionRectangle>& protectedRegions,
                                    const std::vector<DetectionBox>& protectedBoxes,
                                    int z, float boxZMargin, float boxXyExpand,
                                    const std::function<void()>& checkpoint) {
  PartialProjection projection;
  projection.candidates.reserve((end - begin) / 16U);
  projection.cells.reserve((end - begin) / 16U);
  projection.counts.reserve((end - begin) / 32U);
  for (std::size_t index = begin; index < end; ++index) {
    periodicCheckpoint(checkpoint, index - begin);
    const float* point = cloud.point(index);
    if (static_cast<int>(point[label]) != targetLabel || !std::isfinite(point[x]) ||
        !std::isfinite(point[y]) ||
        insideProtectedRegion(point[x], point[y], protectedRegions) ||
        (z >= 0 && !protectedBoxes.empty() &&
         insideAnyDetectionBox(point, x, y, z, protectedBoxes, boxZMargin, boxXyExpand))) {
      continue;
    }
    const Cell cell = pointCell(point[x], point[y], cellSize);
    projection.candidates.push_back(index);
    projection.cells.push_back(cell);
    ++projection.counts[cell];
  }
  return projection;
}

void mergeCounts(CellCounts* destination, CellCounts source) {
  destination->reserve(destination->size() + source.size());
  for (const auto& [cell, count] : source) (*destination)[cell] += count;
}

void mergeHeightCells(HeightCells* destination, HeightCells source) {
  destination->reserve(destination->size() + source.size());
  for (const auto& [cell, range] : source) {
    auto [iterator, inserted] = destination->emplace(cell, range);
    if (!inserted) {
      iterator->second.minimum = std::min(iterator->second.minimum, range.minimum);
      iterator->second.maximum = std::max(iterator->second.maximum, range.maximum);
    }
  }
}

ClusterAnalysis clusterLabel(const PcdCloud& cloud, int x, int y, int label,
                             int targetLabel, float radius,
                             const std::vector<SelectionRectangle>& protectedRegions,
                             const std::function<void()>& checkpoint,
                             const std::vector<DetectionBox>& protectedBoxes = {},
                             int z = -1, float boxZMargin = 0.0F,
                             float boxXyExpand = 0.0F) {
  const std::size_t workers = workerCount(cloud.pointCount(), !checkpoint);
  PartialProjection projection;
  if (workers == 1U) {
    projection = collectLabelRange(cloud, 0U, cloud.pointCount(), x, y, label,
                                   targetLabel, radius, protectedRegions, protectedBoxes,
                                   z, boxZMargin, boxXyExpand, checkpoint);
  } else {
    std::vector<std::future<PartialProjection>> tasks;
    tasks.reserve(workers);
    for (std::size_t worker = 0U; worker < workers; ++worker) {
      const std::size_t begin = cloud.pointCount() * worker / workers;
      const std::size_t end = cloud.pointCount() * (worker + 1U) / workers;
      tasks.push_back(std::async(std::launch::async,
          [&cloud, begin, end, x, y, label, targetLabel, radius, &protectedRegions,
           &protectedBoxes, z, boxZMargin, boxXyExpand] {
            return collectLabelRange(cloud, begin, end, x, y, label, targetLabel,
                                     radius, protectedRegions, protectedBoxes, z,
                                     boxZMargin, boxXyExpand, {});
          }));
    }
    for (auto& task : tasks) {
      PartialProjection partial = task.get();
      projection.candidates.insert(projection.candidates.end(), partial.candidates.begin(), partial.candidates.end());
      projection.cells.insert(projection.cells.end(), partial.cells.begin(), partial.cells.end());
      mergeCounts(&projection.counts, std::move(partial.counts));
    }
  }

  ClusterAnalysis analysis;
  analysis.candidates = std::move(projection.candidates);
  analysis.candidateCells = std::move(projection.cells);
  analysis.componentOfCandidate.resize(analysis.candidates.size(), 0U);
  if (projection.counts.empty()) return analysis;

  CellSet unvisited;
  unvisited.reserve(projection.counts.size());
  for (const auto& [cell, count] : projection.counts) {
    (void)count;
    unvisited.insert(cell);
  }

  std::unordered_map<Cell, std::size_t, CellHash> componentByCell;
  componentByCell.reserve(projection.counts.size());
  constexpr Cell neighbors[]{{-1, -1}, {-1, 0}, {-1, 1}, {0, -1},
                             {0, 1},   {1, -1}, {1, 0},  {1, 1}};
  std::vector<Cell> queue;
  while (!unvisited.empty()) {
    const std::size_t component = analysis.componentSizes.size();
    std::size_t componentSize = 0U;
    queue.clear();
    const Cell seed = *unvisited.begin();
    unvisited.erase(seed);
    queue.push_back(seed);
    for (std::size_t offset = 0U; offset < queue.size(); ++offset) {
      const Cell cell = queue[offset];
      componentByCell[cell] = component;
      componentSize += projection.counts[cell];
      for (const Cell& neighbor : neighbors) {
        const Cell candidate{cell.x + neighbor.x, cell.y + neighbor.y};
        const auto iterator = unvisited.find(candidate);
        if (iterator == unvisited.end()) continue;
        queue.push_back(*iterator);
        unvisited.erase(iterator);
      }
    }
    analysis.componentSizes.push_back(componentSize);
  }
  analysis.clusterCount = analysis.componentSizes.size();
  for (std::size_t index = 0U; index < analysis.candidateCells.size(); ++index) {
    analysis.componentOfCandidate[index] = componentByCell[analysis.candidateCells[index]];
  }
  return analysis;
}


BoxRule ruleForCategory(const GlobalRefineSettings& settings,
                        const std::string& category) {
  if (category == "cone") {
    return {true, settings.filterConeBoxes, settings.coneScoreThreshold,
            settings.coneMinimumPoints};
  }
  if (category == "warning_signs") {
    return {true, settings.filterWarningSignBoxes, settings.warningSignScoreThreshold,
            settings.warningSignMinimumPoints};
  }
  if (category == "stone") {
    return {true, settings.filterStoneBoxes, settings.stoneScoreThreshold,
            settings.stoneMinimumPoints};
  }
  return {};
}

std::vector<SupportedDetectionBox> supportedDetectionBoxes(
    const GlobalRefineSettings& settings,
    const std::vector<DetectionBox>& boxes) {
  std::vector<SupportedDetectionBox> supported;
  supported.reserve(boxes.size());
  for (std::size_t index = 0U; index < boxes.size(); ++index) {
    const BoxRule rule = ruleForCategory(settings, boxes[index].category);
    if (!rule.supported) continue;
    supported.push_back({boxes[index], rule, index});
  }
  return supported;
}

bool finiteBoxCenter(const DetectionBox& box) {
  return std::isfinite(box.bottomCenter[0]) && std::isfinite(box.bottomCenter[1]);
}

std::vector<std::vector<std::size_t>> clusterDetectionBoxCenters(
    const std::vector<SupportedDetectionBox>& boxes,
    const std::vector<std::size_t>& supportedIndices,
    float radius) {
  std::vector<std::vector<std::size_t>> clusters;
  if (supportedIndices.empty()) return clusters;
  const float radiusSquared = radius * radius;
  std::vector<std::uint8_t> visited(supportedIndices.size(), 0U);
  std::vector<std::size_t> queue;
  for (std::size_t seed = 0U; seed < supportedIndices.size(); ++seed) {
    if (visited[seed]) continue;
    visited[seed] = 1U;
    queue.clear();
    queue.push_back(seed);
    std::vector<std::size_t> cluster;
    for (std::size_t offset = 0U; offset < queue.size(); ++offset) {
      const std::size_t localIndex = queue[offset];
      const std::size_t supportedIndex = supportedIndices[localIndex];
      cluster.push_back(supportedIndex);
      const DetectionBox& box = boxes[supportedIndex].box;
      for (std::size_t candidate = 0U; candidate < supportedIndices.size(); ++candidate) {
        if (visited[candidate]) continue;
        const DetectionBox& other = boxes[supportedIndices[candidate]].box;
        const float dx = other.bottomCenter[0] - box.bottomCenter[0];
        const float dy = other.bottomCenter[1] - box.bottomCenter[1];
        if (dx * dx + dy * dy > radiusSquared) continue;
        visited[candidate] = 1U;
        queue.push_back(candidate);
      }
    }
    clusters.push_back(std::move(cluster));
  }
  return clusters;
}

std::array<std::array<float, 2>, 4> boxXyCorners(const DetectionBox& box, float xyExpand) {
  const float cosine = std::cos(box.yaw), sine = std::sin(box.yaw);
  std::array<std::array<float, 2>, 4> result{};
  int cursor = 0;
  for (const auto local : {std::array<float, 2>{box.size[0] * 0.5F + xyExpand,
                                                box.size[1] * 0.5F + xyExpand},
                           std::array<float, 2>{box.size[0] * 0.5F + xyExpand,
                                                -box.size[1] * 0.5F - xyExpand},
                           std::array<float, 2>{-box.size[0] * 0.5F - xyExpand,
                                                -box.size[1] * 0.5F - xyExpand},
                           std::array<float, 2>{-box.size[0] * 0.5F - xyExpand,
                                                box.size[1] * 0.5F + xyExpand}}) {
    result[static_cast<std::size_t>(cursor++)] = {
        local[0] * cosine - local[1] * sine + box.bottomCenter[0],
        local[0] * sine + local[1] * cosine + box.bottomCenter[1]};
  }
  return result;
}

void boxXyBounds(const DetectionBox& box, float xyExpand, float* minimumX,
                 float* maximumX, float* minimumY, float* maximumY) {
  const auto corners = boxXyCorners(box, xyExpand);
  *minimumX = std::numeric_limits<float>::infinity();
  *minimumY = std::numeric_limits<float>::infinity();
  *maximumX = -std::numeric_limits<float>::infinity();
  *maximumY = -std::numeric_limits<float>::infinity();
  for (const auto& corner : corners) {
    *minimumX = std::min(*minimumX, corner[0]);
    *maximumX = std::max(*maximumX, corner[0]);
    *minimumY = std::min(*minimumY, corner[1]);
    *maximumY = std::max(*maximumY, corner[1]);
  }
}

std::size_t countUpperNonWhitePoints(
    const PcdCloud& cloud, int x, int y, int z,
    const std::unordered_map<Cell, std::vector<std::size_t>, CellHash>& cells,
    const std::vector<SupportedDetectionBox>& boxes,
    std::size_t targetIndex) {
  const DetectionBox& box = boxes[targetIndex].box;
  float minimumX, maximumX, minimumY, maximumY;
  boxXyBounds(box, 0.0F, &minimumX, &maximumX, &minimumY, &maximumY);
  const Cell minimumCell = pointCell(minimumX, minimumY, 1.0F);
  const Cell maximumCell = pointCell(maximumX, maximumY, 1.0F);
  std::size_t upperPoints = 0U;
  for (std::int64_t cx = minimumCell.x; cx <= maximumCell.x; ++cx) {
    for (std::int64_t cy = minimumCell.y; cy <= maximumCell.y; ++cy) {
      const auto iterator = cells.find({cx, cy});
      if (iterator == cells.end()) continue;
      for (const std::size_t pointIndex : iterator->second) {
        const float* point = cloud.point(pointIndex);
        if (isWhitePoint(cloud, point) ||
            !pointInsideOriginalBox(point, x, y, z, box, 0.25F)) {
          continue;
        }
        ++upperPoints;
      }
    }
  }
  return upperPoints;
}

std::vector<std::size_t> expandedBoxPointIndices(
    const PcdCloud& cloud, int x, int y, int z,
    const std::unordered_map<Cell, std::vector<std::size_t>, CellHash>& cells,
    const std::vector<SupportedDetectionBox>& boxes,
    std::size_t targetIndex,
    float zMargin, float xyExpand) {
  const DetectionBox& box = boxes[targetIndex].box;
  float minimumX, maximumX, minimumY, maximumY;
  boxXyBounds(box, xyExpand, &minimumX, &maximumX, &minimumY, &maximumY);
  const Cell minimumCell = pointCell(minimumX, minimumY, 1.0F);
  const Cell maximumCell = pointCell(maximumX, maximumY, 1.0F);
  std::vector<std::size_t> inside;
  for (std::int64_t cx = minimumCell.x; cx <= maximumCell.x; ++cx) {
    for (std::int64_t cy = minimumCell.y; cy <= maximumCell.y; ++cy) {
      const auto iterator = cells.find({cx, cy});
      if (iterator == cells.end()) continue;
      for (const std::size_t pointIndex : iterator->second) {
        const float* point = cloud.point(pointIndex);
        if (isDetectionBoxLinePoint(cloud, point)) {
          // 框线本体不再从点云里“擦除”；由全局检测框 JSON 账本的 keep/delete
          // 状态负责显示。这里仍继续删除框体内部的真实目标点云。
          continue;
        }
        if (pointInsideBox(point, x, y, z, box, zMargin, xyExpand)) {
          inside.push_back(pointIndex);
        }
      }
    }
  }
  return inside;
}


std::unordered_map<Cell, std::vector<std::size_t>, CellHash> collectFinitePointCells(
    const PcdCloud& cloud, int x, int y,
    const std::vector<SelectionRectangle>& protectedRegions,
    const std::vector<std::uint8_t>* remove = nullptr) {
  std::unordered_map<Cell, std::vector<std::size_t>, CellHash> cells;
  cells.reserve(std::max<std::size_t>(64U, cloud.pointCount() / 8U));
  for (std::size_t index = 0U; index < cloud.pointCount(); ++index) {
    if (remove != nullptr && (*remove)[index]) continue;
    const float* point = cloud.point(index);
    if (!std::isfinite(point[x]) || !std::isfinite(point[y]) ||
        insideProtectedRegion(point[x], point[y], protectedRegions)) {
      continue;
    }
    cells[pointCell(point[x], point[y], 1.0F)].push_back(index);
  }
  return cells;
}

void applyDetectionBoxes(const PcdCloud& cloud, int x, int y, int z,
                         const GlobalRefineSettings& settings,
                         const std::vector<SelectionRectangle>& protectedRegions,
                         const std::vector<DetectionBox>& boxes,
                         std::vector<std::uint8_t>* remove,
                         GlobalNoiseStatistics* statistics,
                         std::vector<std::size_t>* removedDetectionBoxIndices) {
  if (!settings.boxFilterGroupEnabled || boxes.empty()) return;

  const std::vector<SupportedDetectionBox> supportedBoxes =
      supportedDetectionBoxes(settings, boxes);
  if (supportedBoxes.empty()) return;

  struct ActiveBox {
    std::size_t supportedIndex{};
    float scoreThreshold{};
    int minimumPoints{};
  };
  std::vector<ActiveBox> activeBoxes;
  activeBoxes.reserve(supportedBoxes.size());
  for (std::size_t index = 0U; index < supportedBoxes.size(); ++index) {
    const SupportedDetectionBox& supported = supportedBoxes[index];
    if (!supported.rule.enabled || !std::isfinite(supported.box.score)) continue;
    activeBoxes.push_back({index, supported.rule.scoreThreshold,
                           supported.rule.minimumPoints});
  }
  statistics->detectionBoxes = activeBoxes.size();
  if (activeBoxes.empty()) return;

  const auto cells = collectFinitePointCells(cloud, x, y, protectedRegions, remove);

  const std::size_t workers = boxWorkerCount(activeBoxes.size());
  struct PartialDecision {
    std::vector<std::size_t> activatedSupportedIndices;
  };
  const auto evaluateRange = [&](std::size_t begin, std::size_t end) {
    PartialDecision result;
    for (std::size_t boxIndex = begin; boxIndex < end; ++boxIndex) {
      const ActiveBox& active = activeBoxes[boxIndex];
      const DetectionBox& box = supportedBoxes[active.supportedIndex].box;
      if (box.score >= active.scoreThreshold) continue;
      const std::size_t upperPoints = countUpperNonWhitePoints(
          cloud, x, y, z, cells, supportedBoxes, active.supportedIndex);
      if (upperPoints >= static_cast<std::size_t>(active.minimumPoints)) continue;
      result.activatedSupportedIndices.push_back(active.supportedIndex);
    }
    return result;
  };

  std::vector<std::size_t> activatedSupportedIndices;
  if (workers == 1U) {
    activatedSupportedIndices = evaluateRange(0U, activeBoxes.size()).activatedSupportedIndices;
  } else {
    std::vector<std::future<PartialDecision>> tasks;
    tasks.reserve(workers);
    for (std::size_t worker = 0U; worker < workers; ++worker) {
      const std::size_t begin = activeBoxes.size() * worker / workers;
      const std::size_t end = activeBoxes.size() * (worker + 1U) / workers;
      tasks.push_back(std::async(std::launch::async, evaluateRange, begin, end));
    }
    for (auto& task : tasks) {
      PartialDecision partial = task.get();
      activatedSupportedIndices.insert(activatedSupportedIndices.end(),
                                       partial.activatedSupportedIndices.begin(),
                                       partial.activatedSupportedIndices.end());
    }
  }
  if (activatedSupportedIndices.empty()) return;

  statistics->detectionBoxesActivated += activatedSupportedIndices.size();
  if (removedDetectionBoxIndices != nullptr) {
    for (const std::size_t supportedIndex : activatedSupportedIndices)
      removedDetectionBoxIndices->push_back(supportedBoxes[supportedIndex].originalIndex);
  }

  for (const std::size_t supportedIndex : activatedSupportedIndices) {
    std::vector<std::size_t> inside = expandedBoxPointIndices(
        cloud, x, y, z, cells, supportedBoxes, supportedIndex,
        settings.detectionBoxMargin, settings.detectionBoxXyExpand);
    for (const std::size_t index : inside) {
      if ((*remove)[index]) continue;
      (*remove)[index] = 1U;
      ++statistics->removedDetectionPoints;
    }
  }
}

void applyFalsePositiveDetectionBoxes(
    const PcdCloud& cloud, int x, int y, int z,
    const GlobalRefineSettings& settings,
    const std::vector<SelectionRectangle>& protectedRegions,
    const std::vector<DetectionBox>& boxes,
    std::vector<std::uint8_t>* remove,
    GlobalNoiseStatistics* statistics,
    std::vector<std::size_t>* removedDetectionBoxIndices) {
  if (!settings.boxFilterGroupEnabled || !settings.falsePositiveFilterEnabled ||
      boxes.empty()) {
    return;
  }

  const std::vector<SupportedDetectionBox> supportedBoxes =
      supportedDetectionBoxes(settings, boxes);
  std::vector<std::size_t> clusterCandidates;
  clusterCandidates.reserve(supportedBoxes.size());
  for (std::size_t index = 0U; index < supportedBoxes.size(); ++index) {
    const SupportedDetectionBox& supported = supportedBoxes[index];
    if (!supported.rule.enabled || !finiteBoxCenter(supported.box)) continue;
    clusterCandidates.push_back(index);
  }
  if (clusterCandidates.empty()) return;

  const std::vector<std::vector<std::size_t>> clusters = clusterDetectionBoxCenters(
      supportedBoxes, clusterCandidates, settings.falsePositiveClusterRadius);
  const std::size_t minimumBoxes =
      static_cast<std::size_t>(std::max(1, settings.falsePositiveMinimumBoxes));
  const auto cells = collectFinitePointCells(cloud, x, y, protectedRegions, remove);

  for (const std::vector<std::size_t>& cluster : clusters) {
    if (cluster.size() >= minimumBoxes) continue;
    ++statistics->falsePositiveBoxClusters;
    statistics->falsePositiveBoxesActivated += cluster.size();
    if (removedDetectionBoxIndices != nullptr) {
      for (const std::size_t supportedIndex : cluster)
        removedDetectionBoxIndices->push_back(supportedBoxes[supportedIndex].originalIndex);
    }
    for (const std::size_t supportedIndex : cluster) {
      std::vector<std::size_t> inside = expandedBoxPointIndices(
          cloud, x, y, z, cells, supportedBoxes, supportedIndex,
          settings.detectionBoxMargin, settings.detectionBoxXyExpand);
      for (const std::size_t index : inside) {
        if ((*remove)[index]) continue;
        (*remove)[index] = 1U;
        ++statistics->removedDetectionPoints;
      }
    }
  }
}

void markGreenInKeptCellsRange(const PcdCloud& cloud, std::size_t begin, std::size_t end,
                               int x, int y, int label, float cellSize,
                               const CellSet& keptRegionCells,
                               const std::vector<SelectionRectangle>& protectedRegions,
                               std::vector<std::uint8_t>* remove,
                               std::size_t* removedCount) {
  std::size_t localCount = 0U;
  for (std::size_t index = begin; index < end; ++index) {
    const float* point = cloud.point(index);
    if ((*remove)[index] || static_cast<int>(point[label]) != 1 ||
        !std::isfinite(point[x]) || !std::isfinite(point[y]) ||
        insideProtectedRegion(point[x], point[y], protectedRegions)) {
      continue;
    }
    if (keptRegionCells.find(pointCell(point[x], point[y], cellSize)) ==
        keptRegionCells.end()) {
      continue;
    }
    (*remove)[index] = 1U;
    ++localCount;
  }
  *removedCount = localCount;
}

HeightCells collectGreenHeightRange(const PcdCloud& cloud, std::size_t begin,
                                    std::size_t end, int x, int y, int z,
                                    int label, const GlobalRefineSettings& settings,
                                    const std::vector<SelectionRectangle>& protectedRegions,
                                    const std::vector<std::uint8_t>& remove,
                                    const std::function<void()>& checkpoint) {
  HeightCells cells;
  cells.reserve(std::max<std::size_t>(64U, (end - begin) / 16U));
  for (std::size_t index = begin; index < end; ++index) {
    periodicCheckpoint(checkpoint, index - begin);
    const float* point = cloud.point(index);
    if (remove[index] || static_cast<int>(point[label]) != 1 || !std::isfinite(point[x]) ||
        !std::isfinite(point[y]) || !std::isfinite(point[z]) ||
        insideProtectedRegion(point[x], point[y], protectedRegions)) {
      continue;
    }
    const Cell cell = pointCell(point[x], point[y], settings.greenGridSize);
    auto [iterator, inserted] = cells.emplace(cell, HeightRange{point[z], point[z]});
    if (!inserted) {
      iterator->second.minimum = std::min(iterator->second.minimum, point[z]);
      iterator->second.maximum = std::max(iterator->second.maximum, point[z]);
    }
  }
  return cells;
}

void markFloatingGreenRange(const PcdCloud& cloud, std::size_t begin, std::size_t end,
                            int x, int y, int z, int label,
                            const GlobalRefineSettings& settings,
                            const std::vector<SelectionRectangle>& protectedRegions,
                            const HeightCells& cells,
                            std::vector<std::uint8_t>* remove,
                            std::size_t* removedCount,
                            const std::function<void()>& checkpoint) {
  std::size_t localCount = 0U;
  for (std::size_t index = begin; index < end; ++index) {
    periodicCheckpoint(checkpoint, index - begin);
    const float* point = cloud.point(index);
    if ((*remove)[index] || static_cast<int>(point[label]) != 1 ||
        !std::isfinite(point[x]) || !std::isfinite(point[y]) ||
        !std::isfinite(point[z]) ||
        insideProtectedRegion(point[x], point[y], protectedRegions)) {
      continue;
    }
    const auto iterator = cells.find(pointCell(point[x], point[y], settings.greenGridSize));
    if (iterator == cells.end()) continue;
    const HeightRange& range = iterator->second;
    if (range.maximum - range.minimum > settings.greenZSpanThreshold &&
        point[z] > range.minimum + settings.greenRemoveAboveMinimum) {
      (*remove)[index] = 1U;
      ++localCount;
    }
  }
  *removedCount = localCount;
}

}  // namespace

GlobalNoiseFilter::GlobalNoiseFilter(GlobalRefineSettings settings)
    : settings_(std::move(settings)) {
  if (settings_.redClusterRadius <= 0.0F || settings_.redDeleteBelowPoints < 0 ||
      settings_.redRegionCellSize <= 0.0F || settings_.redRegionDilationCells < 0 ||
      settings_.redRegionDilationCells > 64 || settings_.detectionBoxMargin < 0.0F ||
      settings_.detectionBoxXyExpand < 0.0F || settings_.yellowClusterRadius <= 0.0F ||
      settings_.yellowDeleteBelowPoints < 0 || settings_.greenGridSize <= 0.0F ||
      settings_.greenZSpanThreshold < 0.0F ||
      settings_.greenRemoveAboveMinimum < 0.0F ||
      settings_.falsePositiveClusterRadius <= 0.0F ||
      settings_.falsePositiveMinimumBoxes < 1) {
    throw std::invalid_argument("全局噪点过滤参数非法");
  }
}

DetectionBoxInspection GlobalNoiseFilter::inspectDetectionBox(
    const PcdCloud& cloud, std::size_t boxIndex,
    const std::vector<DetectionBox>& detectionBoxes,
    const std::vector<SelectionRectangle>& protectedRegions) const {
  const int x = cloud.fieldIndex("x");
  const int y = cloud.fieldIndex("y");
  const int z = cloud.fieldIndex("z");
  if (x < 0 || y < 0 || z < 0) {
    throw std::runtime_error("检测框信息打印要求 x/y/z 字段");
  }
  DetectionBoxInspection inspection;
  if (boxIndex >= detectionBoxes.size()) return inspection;
  const std::vector<SupportedDetectionBox> supportedBoxes =
      supportedDetectionBoxes(settings_, detectionBoxes);
  std::size_t supportedIndex = std::numeric_limits<std::size_t>::max();
  for (std::size_t index = 0U; index < supportedBoxes.size(); ++index) {
    if (supportedBoxes[index].originalIndex == boxIndex) {
      supportedIndex = index;
      break;
    }
  }
  if (supportedIndex == std::numeric_limits<std::size_t>::max()) return inspection;
  const SupportedDetectionBox& supported = supportedBoxes[supportedIndex];
  inspection.supported = true;
  inspection.enabled = supported.rule.enabled;
  inspection.scoreThreshold = supported.rule.scoreThreshold;
  inspection.minimumPoints = supported.rule.minimumPoints;
  inspection.lowConfidence = std::isfinite(supported.box.score) &&
                             supported.box.score < supported.rule.scoreThreshold;
  const std::vector<SelectionRectangle> normalizedProtectedRegions =
      normalizedRectangles(protectedRegions);
  const auto cells = collectFinitePointCells(cloud, x, y, normalizedProtectedRegions);
  inspection.upperNonWhitePoints = countUpperNonWhitePoints(
      cloud, x, y, z, cells, supportedBoxes, supportedIndex);
  inspection.expandedPointCount = expandedBoxPointIndices(
      cloud, x, y, z, cells, supportedBoxes, supportedIndex,
      settings_.detectionBoxMargin, settings_.detectionBoxXyExpand).size();
  inspection.wouldDelete = settings_.boxFilterGroupEnabled && inspection.enabled &&
                           inspection.lowConfidence &&
                           inspection.upperNonWhitePoints <
                               static_cast<std::size_t>(inspection.minimumPoints);
  return inspection;
}

GlobalNoisePlan GlobalNoiseFilter::analyze(
    const PcdCloud& cloud, const std::vector<SelectionRectangle>& protectedRegions,
    const std::vector<DetectionBox>& detectionBoxes,
    const std::function<void()>& checkpoint) const {
  GlobalNoisePlan plan;

  const int x = cloud.fieldIndex("x");
  const int y = cloud.fieldIndex("y");
  const int z = cloud.fieldIndex("z");
  const int label = cloud.fieldIndex("label");
  if (x < 0 || y < 0 || z < 0 || label < 0) {
    throw std::runtime_error("全局噪点过滤要求 x/y/z/label 字段");
  }

  const std::vector<SelectionRectangle> normalizedProtectedRegions =
      normalizedRectangles(protectedRegions);
  // 黄点过滤只允许删除保留类别检测框外的黄点。这里仍不受检测框删除组开关、
  // 分数阈值影响，但 unsupported 类别不会继续作为有效保护框。
  std::vector<DetectionBox> yellowProtectedBoxes;
  yellowProtectedBoxes.reserve(detectionBoxes.size());
  for (const DetectionBox& box : detectionBoxes) {
    if (ruleForCategory(settings_, box.category).supported) yellowProtectedBoxes.push_back(box);
  }
  std::vector<std::uint8_t> remove(cloud.pointCount(), 0U);

  if (settings_.redFilterGroupEnabled) {
    const ClusterAnalysis red = clusterLabel(cloud, x, y, label, 6,
                                             settings_.redClusterRadius,
                                             normalizedProtectedRegions, checkpoint);
    plan.statistics.redPoints = red.candidates.size();
    plan.statistics.redClusters = red.clusterCount;
    for (const std::size_t size : red.componentSizes) {
      if (size < static_cast<std::size_t>(settings_.redDeleteBelowPoints))
        ++plan.statistics.removedRedClusters;
      else
        ++plan.statistics.redKeptClusters;
    }

    CellSet keptRegionCells;
    if (settings_.redRemoveGreenInKeptRegions && !red.candidates.empty()) {
      const std::vector<Cell> offsets = dilationOffsets(settings_.redRegionDilationCells);
      keptRegionCells.reserve(red.candidates.size() *
                              std::min<std::size_t>(offsets.size(), 16U));
      for (std::size_t localIndex = 0U; localIndex < red.candidates.size(); ++localIndex) {
        const std::size_t component = red.componentOfCandidate[localIndex];
        if (red.componentSizes[component] <
            static_cast<std::size_t>(settings_.redDeleteBelowPoints)) {
          continue;
        }
        const Cell cell = pointCell(cloud.point(red.candidates[localIndex])[x],
                                    cloud.point(red.candidates[localIndex])[y],
                                    settings_.redRegionCellSize);
        for (const Cell& offset : offsets)
          keptRegionCells.insert({cell.x + offset.x, cell.y + offset.y});
      }
    }
    plan.statistics.redRegionCells = keptRegionCells.size();

    for (std::size_t localIndex = 0U; localIndex < red.candidates.size(); ++localIndex) {
      const std::size_t component = red.componentOfCandidate[localIndex];
      if (red.componentSizes[component] >=
          static_cast<std::size_t>(settings_.redDeleteBelowPoints)) {
        continue;
      }
      const std::size_t index = red.candidates[localIndex];
      if (!remove[index]) {
        remove[index] = 1U;
        ++plan.statistics.removedRedPoints;
      }
    }

    if (!keptRegionCells.empty()) {
      const std::size_t workers = workerCount(cloud.pointCount(), !checkpoint);
      std::vector<std::size_t> counts(workers, 0U);
      if (workers == 1U) {
        markGreenInKeptCellsRange(cloud, 0U, cloud.pointCount(), x, y, label,
                                  settings_.redRegionCellSize, keptRegionCells,
                                  normalizedProtectedRegions, &remove, &counts[0]);
      } else {
        std::vector<std::future<void>> tasks;
        tasks.reserve(workers);
        for (std::size_t worker = 0U; worker < workers; ++worker) {
          const std::size_t begin = cloud.pointCount() * worker / workers;
          const std::size_t end = cloud.pointCount() * (worker + 1U) / workers;
          tasks.push_back(std::async(std::launch::async,
              markGreenInKeptCellsRange, std::cref(cloud), begin, end, x, y, label,
              settings_.redRegionCellSize, std::cref(keptRegionCells),
              std::cref(normalizedProtectedRegions), &remove, &counts[worker]));
        }
        for (auto& task : tasks) task.get();
      }
      for (const std::size_t count : counts) plan.statistics.removedGreenByRed += count;
    }
  }

  if (settings_.yellowFilterGroupEnabled) {
    const ClusterAnalysis yellow = clusterLabel(cloud, x, y, label, 4,
                                                settings_.yellowClusterRadius,
                                                normalizedProtectedRegions, checkpoint,
                                                yellowProtectedBoxes, z,
                                                settings_.detectionBoxMargin,
                                                settings_.detectionBoxXyExpand);
    plan.statistics.yellowClusters = yellow.clusterCount;
    for (const std::size_t size : yellow.componentSizes) {
      if (size > 0U && size < static_cast<std::size_t>(settings_.yellowDeleteBelowPoints))
        ++plan.statistics.removedYellowClusters;
    }
    for (std::size_t localIndex = 0U; localIndex < yellow.candidates.size(); ++localIndex) {
      const std::size_t component = yellow.componentOfCandidate[localIndex];
      if (yellow.componentSizes[component] >=
          static_cast<std::size_t>(settings_.yellowDeleteBelowPoints)) {
        continue;
      }
      const std::size_t index = yellow.candidates[localIndex];
      if (!remove[index]) {
        remove[index] = 1U;
        ++plan.statistics.removedYellowPoints;
      }
    }
  }

  applyDetectionBoxes(cloud, x, y, z, settings_, normalizedProtectedRegions,
                      detectionBoxes, &remove, &plan.statistics,
                      &plan.removedDetectionBoxIndices);
  applyFalsePositiveDetectionBoxes(cloud, x, y, z, settings_,
                                   normalizedProtectedRegions, detectionBoxes,
                                   &remove, &plan.statistics,
                                   &plan.removedDetectionBoxIndices);
  std::sort(plan.removedDetectionBoxIndices.begin(), plan.removedDetectionBoxIndices.end());
  plan.removedDetectionBoxIndices.erase(
      std::unique(plan.removedDetectionBoxIndices.begin(), plan.removedDetectionBoxIndices.end()),
      plan.removedDetectionBoxIndices.end());

  if (settings_.greenFilterGroupEnabled) {
    const std::size_t workers = workerCount(cloud.pointCount(), !checkpoint);
    HeightCells cells;
    if (workers == 1U) {
      cells = collectGreenHeightRange(cloud, 0U, cloud.pointCount(), x, y, z, label,
                                      settings_, normalizedProtectedRegions, remove,
                                      checkpoint);
    } else {
      std::vector<std::future<HeightCells>> tasks;
      tasks.reserve(workers);
      for (std::size_t worker = 0U; worker < workers; ++worker) {
        const std::size_t begin = cloud.pointCount() * worker / workers;
        const std::size_t end = cloud.pointCount() * (worker + 1U) / workers;
        tasks.push_back(std::async(std::launch::async,
            collectGreenHeightRange, std::cref(cloud), begin, end, x, y, z, label,
            std::cref(settings_), std::cref(normalizedProtectedRegions), std::cref(remove),
            std::function<void()>{}));
      }
      for (auto& task : tasks) mergeHeightCells(&cells, task.get());
    }

    plan.statistics.greenCells = cells.size();
    std::vector<std::size_t> counts(workers, 0U);
    if (workers == 1U) {
      markFloatingGreenRange(cloud, 0U, cloud.pointCount(), x, y, z, label,
                             settings_, normalizedProtectedRegions, cells, &remove,
                             &counts[0], checkpoint);
    } else {
      std::vector<std::future<void>> tasks;
      tasks.reserve(workers);
      for (std::size_t worker = 0U; worker < workers; ++worker) {
        const std::size_t begin = cloud.pointCount() * worker / workers;
        const std::size_t end = cloud.pointCount() * (worker + 1U) / workers;
        tasks.push_back(std::async(std::launch::async,
            markFloatingGreenRange, std::cref(cloud), begin, end, x, y, z, label,
            std::cref(settings_), std::cref(normalizedProtectedRegions), std::cref(cells),
            &remove, &counts[worker], std::function<void()>{}));
      }
      for (auto& task : tasks) task.get();
    }
    for (const std::size_t count : counts) plan.statistics.removedGreenPoints += count;
  }

  plan.removeIndices.reserve(static_cast<std::size_t>(std::count(remove.begin(), remove.end(), 1U)));
  for (std::size_t index = 0; index < remove.size(); ++index) {
    if (remove[index]) plan.removeIndices.push_back(index);
  }
  return plan;
}

}  // namespace groundextractor
