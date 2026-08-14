#include "groundextractor/postprocess/ground_refiner.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <numeric>
#include <set>
#include <stdexcept>
#include <unordered_map>

namespace groundextractor {
namespace {

std::uint32_t rgbInteger(int red, int green, int blue) {
  return (static_cast<std::uint32_t>(red) << 16U) | (static_cast<std::uint32_t>(green) << 8U) |
         static_cast<std::uint32_t>(blue);
}

float packedRgb(int red, int green, int blue) {
  const std::uint32_t integer = rgbInteger(red, green, blue);
  float value{};
  std::memcpy(&value, &integer, sizeof(value));
  return value;
}

float percentile(std::vector<float> values, float percentileValue) {
  if (values.empty()) return -std::numeric_limits<float>::infinity();
  std::sort(values.begin(), values.end());
  const float position = percentileValue * 0.01F * static_cast<float>(values.size() - 1U);
  const std::size_t lower = static_cast<std::size_t>(std::floor(position));
  const std::size_t upper = static_cast<std::size_t>(std::ceil(position));
  const float fraction = position - static_cast<float>(lower);
  return values[lower] * (1.0F - fraction) + values[upper] * fraction;
}

float heightStatistic(const std::vector<float>& values, const QString& mode) {
  if (values.empty()) return -std::numeric_limits<float>::infinity();
  if (mode == QStringLiteral("max")) return *std::max_element(values.begin(), values.end());
  if (mode == QStringLiteral("mean")) return std::accumulate(values.begin(), values.end(), 0.0F) / static_cast<float>(values.size());
  if (mode == QStringLiteral("median")) return percentile(values, 50.0F);
  return percentile(values, 95.0F);
}

constexpr std::array<std::array<int, 2>, 12> kBoxEdges{{
    {{0, 1}}, {{1, 2}}, {{2, 3}}, {{3, 0}}, {{4, 5}}, {{5, 6}},
    {{6, 7}}, {{7, 4}}, {{0, 4}}, {{1, 5}}, {{2, 6}}, {{3, 7}}}};

std::array<std::array<float, 3>, 8> detectionBoxCorners(const DetectionBox& box) {
  std::array<std::array<float, 3>, 8> result{};
  const float cosine = std::cos(box.yaw);
  const float sine = std::sin(box.yaw);
  constexpr std::array<std::array<float, 3>, 8> offsets{{
      {{-0.5F,-0.5F,0.0F}},{{-0.5F,-0.5F,1.0F}},{{-0.5F,0.5F,1.0F}},{{-0.5F,0.5F,0.0F}},
      {{0.5F,-0.5F,0.0F}},{{0.5F,-0.5F,1.0F}},{{0.5F,0.5F,1.0F}},{{0.5F,0.5F,0.0F}}}};
  for (std::size_t index = 0; index < offsets.size(); ++index) {
    const float localX = offsets[index][0] * box.size[0];
    const float localY = offsets[index][1] * box.size[1];
    result[index] = {localX * cosine - localY * sine + box.bottomCenter[0],
                     localX * sine + localY * cosine + box.bottomCenter[1],
                     offsets[index][2] * box.size[2] + box.bottomCenter[2]};
  }
  return result;
}

bool pointInCropRectangle(float x, float y, const RefineSettings& settings) {
  if (!settings.outputFilterGroupEnabled || !settings.cropEnabled) return true;
  const float halfWidth = settings.cropWidth * 0.5F;
  return std::isfinite(x) && std::isfinite(y) && x >= -halfWidth && x <= halfWidth &&
         y >= -settings.cropBackward && y <= settings.cropForward;
}

bool boxFullyInsideCropRectangle(const DetectionBox& box, const RefineSettings& settings) {
  for (const auto& corner : detectionBoxCorners(box)) {
    if (!pointInCropRectangle(corner[0], corner[1], settings)) return false;
  }
  return true;
}

bool shouldRetainDetectionCategory(const std::string& category) {
  return category == "cone" || category == "warning_signs" || category == "stone";
}

bool isDetectionBoxLinePoint(const PcdCloud& cloud, const float* point) {
  const int label = cloud.fieldIndex("label");
  return label >= 0 && static_cast<int>(point[label]) == 101;
}

PcdCloud removeDetectionBoxLines(const PcdCloud& cloud, std::size_t* removed) {
  PcdCloud output;
  output.sourcePath = cloud.sourcePath;
  output.fields = cloud.fields;
  output.values.reserve(cloud.values.size());
  std::size_t removedCount = 0U;
  for (std::size_t index = 0; index < cloud.pointCount(); ++index) {
    const float* point = cloud.point(index);
    if (isDetectionBoxLinePoint(cloud, point)) {
      ++removedCount;
      continue;
    }
    output.values.insert(output.values.end(), point, point + cloud.columns());
  }
  output.width = output.pointCount();
  output.height = 1U;
  if (removed) *removed = removedCount;
  return output;
}

fs::path detectionPathForPcd(const fs::path& pcdPath) {
  if (pcdPath.parent_path().filename() == "pcd")
    return pcdPath.parent_path().parent_path() / "det" / (pcdPath.stem().string() + ".json");
  return pcdPath.parent_path() / "det" / (pcdPath.stem().string() + ".json");
}

std::vector<DetectionBox> cropDetectionBoxes(const std::vector<DetectionBox>& boxes,
                                             const RefineSettings& settings) {
  std::vector<DetectionBox> filtered;
  filtered.reserve(boxes.size());
  for (const DetectionBox& box : boxes) {
    if (shouldRetainDetectionCategory(box.category) &&
        boxFullyInsideCropRectangle(box, settings)) filtered.push_back(box);
  }
  return filtered;
}

void appendDetectionBoxLines(PcdCloud* output, const std::vector<DetectionBox>& boxes) {
  if (output->fields.empty() || boxes.empty()) return;
  const int x = output->fieldIndex("x"), y = output->fieldIndex("y"), z = output->fieldIndex("z");
  if (x < 0 || y < 0 || z < 0) return;
  const int rgb = output->fieldIndex("rgb"), r = output->fieldIndex("r"), g = output->fieldIndex("g");
  const int b = output->fieldIndex("b"), intensity = output->fieldIndex("intensity"), label = output->fieldIndex("label");
  std::vector<float> row(output->columns(), 0.0F);
  const auto appendPoint = [&](float px, float py, float pz) {
    std::fill(row.begin(), row.end(), 0.0F);
    row[static_cast<std::size_t>(x)] = px;
    row[static_cast<std::size_t>(y)] = py;
    row[static_cast<std::size_t>(z)] = pz;
    if (rgb >= 0) row[static_cast<std::size_t>(rgb)] = packedRgb(255, 255, 255);
    if (r >= 0) row[static_cast<std::size_t>(r)] = 255.0F;
    if (g >= 0) row[static_cast<std::size_t>(g)] = 255.0F;
    if (b >= 0) row[static_cast<std::size_t>(b)] = 255.0F;
    if (intensity >= 0) row[static_cast<std::size_t>(intensity)] = 0.0F;
    if (label >= 0) row[static_cast<std::size_t>(label)] = 101.0F;
    output->values.insert(output->values.end(), row.begin(), row.end());
  };
  for (const DetectionBox& box : boxes) {
    const auto corners = detectionBoxCorners(box);
    for (const auto edge : kBoxEdges) {
      const auto& start = corners[static_cast<std::size_t>(edge[0])];
      const auto& end = corners[static_cast<std::size_t>(edge[1])];
      const float dx = end[0] - start[0], dy = end[1] - start[1], dz = end[2] - start[2];
      const float length = std::sqrt(dx * dx + dy * dy + dz * dz);
      const int steps = std::max(1, static_cast<int>(std::ceil(length / 0.04F)));
      for (int step = 0; step <= steps; ++step) {
        const float ratio = static_cast<float>(step) / static_cast<float>(steps);
        appendPoint(start[0] + ratio * dx, start[1] + ratio * dy, start[2] + ratio * dz);
      }
    }
  }
  output->width = output->pointCount();
  output->height = 1U;
}

}  // namespace

struct GroundRefiner::GridResult {
  PcdCloud refined;
  RefineStatistics statistics;
  QImage mask;
  std::vector<std::size_t> correctedIndices;
};

std::size_t GroundRefiner::CellKeyHash::operator()(const CellKey& key) const noexcept {
  return static_cast<std::size_t>(key.x * 73856093LL) ^ static_cast<std::size_t>(key.y * 19349663LL);
}

GroundRefiner::GroundRefiner(RefineSettings settings) : settings_(std::move(settings)) {
  if (settings_.gridSize <= 0.0F || settings_.dilateCells < 0 || settings_.areaThresholdCells < 0) {
    throw std::invalid_argument("精修网格、膨胀或面积阈值非法");
  }
  if (settings_.connectivity != 4 && settings_.connectivity != 8) throw std::invalid_argument("connectivity 只能为 4 或 8");
}

std::vector<bool> GroundRefiner::findUnfree(const PcdCloud& cloud) const {
  std::vector<bool> mask(cloud.pointCount(), false);
  const int labelIndex = cloud.fieldIndex("label");
  const int redIndex = cloud.fieldIndex("r"), greenIndex = cloud.fieldIndex("g"), blueIndex = cloud.fieldIndex("b");
  for (std::size_t index = 0; index < cloud.pointCount(); ++index) {
    const float* point = cloud.point(index);
    if (labelIndex >= 0) {
      const int label = static_cast<int>(point[labelIndex]);
      mask[index] = std::find(settings_.unfreeLabels.begin(), settings_.unfreeLabels.end(), label) != settings_.unfreeLabels.end();
    }
    if (settings_.useRedColorAsUnfree && redIndex >= 0 && greenIndex >= 0 && blueIndex >= 0) {
      mask[index] = mask[index] || (static_cast<int>(point[redIndex]) == 255 &&
                                    static_cast<int>(point[greenIndex]) == 0 &&
                                    static_cast<int>(point[blueIndex]) == 0);
    }
  }
  return mask;
}

GroundRefiner::GridResult GroundRefiner::refineLabels(const PcdCloud& cloud) const {
  const int xIndex = cloud.fieldIndex("x"), yIndex = cloud.fieldIndex("y"), zIndex = cloud.fieldIndex("z");
  if (xIndex < 0 || yIndex < 0 || zIndex < 0) throw std::runtime_error("PCD 缺少 x/y/z 字段");
  GridResult result;
  result.refined = cloud;
  const std::vector<bool> unfree = findUnfree(cloud);
  std::vector<std::size_t> indices;
  for (std::size_t index = 0; index < cloud.pointCount(); ++index) {
    const float* point = cloud.point(index);
    if (unfree[index] && std::isfinite(point[xIndex]) && std::isfinite(point[yIndex]) && std::isfinite(point[zIndex])) indices.push_back(index);
  }
  result.statistics.redPoints = indices.size();
  if (indices.empty()) { result.mask = QImage(1, 1, QImage::Format_RGB888); result.mask.fill(Qt::black); return result; }

  float minimumX = std::numeric_limits<float>::infinity(), minimumY = minimumX;
  float maximumX = -minimumX, maximumY = -minimumX;
  for (const std::size_t index : indices) {
    const float* point = cloud.point(index);
    minimumX = std::min(minimumX, point[xIndex]); maximumX = std::max(maximumX, point[xIndex]);
    minimumY = std::min(minimumY, point[yIndex]); maximumY = std::max(maximumY, point[yIndex]);
  }
  minimumX = std::floor(minimumX / settings_.gridSize) * settings_.gridSize;
  minimumY = std::floor(minimumY / settings_.gridSize) * settings_.gridSize;
  maximumX = std::ceil(maximumX / settings_.gridSize) * settings_.gridSize;
  maximumY = std::ceil(maximumY / settings_.gridSize) * settings_.gridSize;
  const float margin = static_cast<float>(settings_.dilateCells + 2) * settings_.gridSize;
  minimumX -= margin; minimumY -= margin; maximumX += margin; maximumY += margin;
  const int rows = std::max(1, static_cast<int>(std::ceil((maximumX - minimumX) / settings_.gridSize)) + 1);
  const int columns = std::max(1, static_cast<int>(std::ceil((maximumY - minimumY) / settings_.gridSize)) + 1);
  cv::Mat raw(rows, columns, CV_8U, cv::Scalar(0));
  std::vector<cv::Point> cells(indices.size());
  for (std::size_t local = 0; local < indices.size(); ++local) {
    const float* point = cloud.point(indices[local]);
    const int row = static_cast<int>(std::floor((point[xIndex] - minimumX) / settings_.gridSize));
    const int column = static_cast<int>(std::floor((point[yIndex] - minimumY) / settings_.gridSize));
    cells[local] = cv::Point(column, row);
    if (row >= 0 && row < rows && column >= 0 && column < columns) raw.at<std::uint8_t>(row, column) = 1U;
  }
  cv::Mat kernel(settings_.dilateCells * 2 + 1, settings_.dilateCells * 2 + 1, CV_8U, cv::Scalar(0));
  for (int row = 0; row < kernel.rows; ++row) for (int column = 0; column < kernel.cols; ++column) {
    const int dx = column - settings_.dilateCells, dy = row - settings_.dilateCells;
    if (dx * dx + dy * dy <= settings_.dilateCells * settings_.dilateCells) kernel.at<std::uint8_t>(row, column) = 1U;
  }
  cv::Mat dilated;
  cv::dilate(raw, dilated, kernel);
  cv::Mat labels, componentStats, centroids;
  const int labelCount = cv::connectedComponentsWithStats(dilated, labels, componentStats, centroids,
                                                           settings_.connectivity, CV_32S);
  result.statistics.components = std::max(0, labelCount - 1);
  std::set<int> selectedComponents;
  std::vector<float> selectedHeights;
  for (int component = 1; component < labelCount; ++component) {
    const int area = componentStats.at<int>(component, cv::CC_STAT_AREA);
    result.statistics.maximumComponentArea = std::max(result.statistics.maximumComponentArea, area);
    if (area >= settings_.areaThresholdCells) continue;
    std::vector<std::size_t> componentPointIndices;
    std::vector<float> heights;
    for (std::size_t local = 0; local < cells.size(); ++local) {
      if (labels.at<int>(cells[local].y, cells[local].x) == component) {
        componentPointIndices.push_back(indices[local]);
        heights.push_back(cloud.point(indices[local])[zIndex]);
      }
    }
    const float statistic = heightStatistic(heights, settings_.heightStatistic);
    if (settings_.mode == QStringLiteral("region")) {
      if (statistic < settings_.heightThreshold) {
        selectedComponents.insert(component);
        result.correctedIndices.insert(result.correctedIndices.end(), componentPointIndices.begin(), componentPointIndices.end());
        selectedHeights.push_back(statistic);
      }
    } else {
      for (const std::size_t pointIndex : componentPointIndices) {
        const float z = cloud.point(pointIndex)[zIndex];
        if (z < settings_.heightThreshold) {
          selectedComponents.insert(component);
          result.correctedIndices.push_back(pointIndex);
          selectedHeights.push_back(z);
        }
      }
    }
  }
  const int labelIndex = cloud.fieldIndex("label"), redIndex = cloud.fieldIndex("r");
  const int greenIndex = cloud.fieldIndex("g"), blueIndex = cloud.fieldIndex("b"), rgbIndex = cloud.fieldIndex("rgb");
  for (const std::size_t index : result.correctedIndices) {
    float* point = result.refined.point(index);
    if (labelIndex >= 0) point[labelIndex] = static_cast<float>(settings_.correctedLabel);
    if (redIndex >= 0 && greenIndex >= 0 && blueIndex >= 0) {
      point[redIndex] = settings_.correctedRgb[0]; point[greenIndex] = settings_.correctedRgb[1]; point[blueIndex] = settings_.correctedRgb[2];
    }
    if (rgbIndex >= 0) point[rgbIndex] = packedRgb(settings_.correctedRgb[0], settings_.correctedRgb[1], settings_.correctedRgb[2]);
  }
  result.statistics.correctedPoints = result.correctedIndices.size();
  result.statistics.selectedComponents = static_cast<int>(selectedComponents.size());
  if (!selectedHeights.empty()) {
    result.statistics.minimumSelectedHeight = *std::min_element(selectedHeights.begin(), selectedHeights.end());
    result.statistics.maximumSelectedHeight = *std::max_element(selectedHeights.begin(), selectedHeights.end());
  }

  result.mask = QImage(columns, rows, QImage::Format_RGB888);
  result.mask.fill(Qt::black);
  for (int row = 0; row < rows; ++row) for (int column = 0; column < columns; ++column) {
    if (raw.at<std::uint8_t>(row, column)) result.mask.setPixelColor(column, row, QColor(255, 80, 80));
    else if (dilated.at<std::uint8_t>(row, column)) result.mask.setPixelColor(column, row, QColor(85, 110, 150));
    const int component = labels.at<int>(row, column);
    if (selectedComponents.count(component) > 0U) result.mask.setPixelColor(column, row, QColor(80, 220, 80));
  }
  return result;
}

void GroundRefiner::restoreSlopedCells(const PcdCloud& original, PcdCloud* refined,
                                       const std::vector<std::size_t>& corrected,
                                       RefineStatistics* statistics) const {
  if (corrected.empty()) return;
  const int x = original.fieldIndex("x"), y = original.fieldIndex("y"), z = original.fieldIndex("z");
  std::unordered_map<CellKey, std::array<float, 2>, CellKeyHash> ranges;
  for (std::size_t index = 0; index < original.pointCount(); ++index) {
    const float* point = original.point(index);
    if (!std::isfinite(point[x]) || !std::isfinite(point[y]) || !std::isfinite(point[z])) continue;
    const CellKey key{static_cast<std::int64_t>(std::floor(point[x] / settings_.restoreCellSize)),
                      static_cast<std::int64_t>(std::floor(point[y] / settings_.restoreCellSize))};
    auto [iterator, inserted] = ranges.emplace(key, std::array<float, 2>{point[z], point[z]});
    if (!inserted) { iterator->second[0] = std::min(iterator->second[0], point[z]); iterator->second[1] = std::max(iterator->second[1], point[z]); }
  }
  std::set<CellKey, bool(*)(const CellKey&, const CellKey&)> restoredCells(
      [](const CellKey& left, const CellKey& right) { return left.x != right.x ? left.x < right.x : left.y < right.y; });
  const std::vector<std::string> fields{"rgb", "r", "g", "b", "label"};
  for (const std::size_t index : corrected) {
    const float* source = original.point(index);
    const CellKey key{static_cast<std::int64_t>(std::floor(source[x] / settings_.restoreCellSize)),
                      static_cast<std::int64_t>(std::floor(source[y] / settings_.restoreCellSize))};
    const auto iterator = ranges.find(key);
    if (iterator == ranges.end() || iterator->second[1] - iterator->second[0] <= settings_.restoreZRange) continue;
    float* destination = refined->point(index);
    for (const std::string& field : fields) {
      const int fieldIndex = original.fieldIndex(field);
      if (fieldIndex >= 0) destination[fieldIndex] = source[fieldIndex];
    }
    ++statistics->restoredUnfreePoints;
    restoredCells.insert(key);
  }
  statistics->restoredUnfreeCells = restoredCells.size();
  statistics->correctedPoints -= std::min(statistics->correctedPoints, statistics->restoredUnfreePoints);
}

bool GroundRefiner::isGreen(const PcdCloud& cloud, const float* point) const {
  const int r = cloud.fieldIndex("r"), g = cloud.fieldIndex("g"), b = cloud.fieldIndex("b");
  if (r >= 0 && g >= 0 && b >= 0) return static_cast<int>(point[r]) == settings_.correctedRgb[0] &&
      static_cast<int>(point[g]) == settings_.correctedRgb[1] && static_cast<int>(point[b]) == settings_.correctedRgb[2];
  const int label = cloud.fieldIndex("label");
  return label >= 0 && static_cast<int>(point[label]) == settings_.correctedLabel;
}

bool GroundRefiner::isStationary(const PcdCloud& cloud, const float* point) const {
  const int label = cloud.fieldIndex("label");
  if (label >= 0 && static_cast<int>(point[label]) == 4) return true;
  const int r = cloud.fieldIndex("r"), g = cloud.fieldIndex("g"), b = cloud.fieldIndex("b");
  return r >= 0 && g >= 0 && b >= 0 && static_cast<int>(point[r]) == 255 &&
         static_cast<int>(point[g]) == 210 && static_cast<int>(point[b]) == 0;
}

PcdCloud GroundRefiner::prepareForSave(const PcdCloud& refined,
                                       RefineStatistics* statistics) const {
  PcdCloud output = refined;
  const int x = refined.fieldIndex("x"), y = refined.fieldIndex("y");
  auto filter = [&](const std::vector<bool>& remove) {
    PcdCloud filtered;
    filtered.sourcePath = output.sourcePath;
    filtered.fields = output.fields;
    filtered.values.reserve(output.values.size());
    for (std::size_t index = 0; index < output.pointCount(); ++index) if (!remove[index]) {
      const float* point = output.point(index); filtered.values.insert(filtered.values.end(), point, point + output.columns());
    }
    output = std::move(filtered);
  };

  if (settings_.outputFilterGroupEnabled && settings_.keepByOccupancyAndBoxes) {
    const int label = output.fieldIndex("label"), r = output.fieldIndex("r"), g = output.fieldIndex("g"), b = output.fieldIndex("b");
    std::vector<bool> remove(output.pointCount(), true);
    for (std::size_t index = 0; index < output.pointCount(); ++index) {
      const float* point = output.point(index);
      bool keep = false;
      if (label >= 0) { const int value = static_cast<int>(point[label]); keep = value == 1 || value == 4 || value == 6; }
      if (r >= 0 && g >= 0 && b >= 0) keep = keep || isGreen(output, point) ||
          (static_cast<int>(point[r]) == 255 && static_cast<int>(point[g]) == 0 && static_cast<int>(point[b]) == 0);
      remove[index] = !keep;
    }
    filter(remove);
  }

  if (settings_.outputFilterGroupEnabled && settings_.cropEnabled) {
    std::vector<bool> remove(output.pointCount(), false);
    const float halfWidth = settings_.cropWidth * 0.5F;
    for (std::size_t index = 0; index < output.pointCount(); ++index) {
      const float* point = output.point(index);
      remove[index] = !std::isfinite(point[x]) || !std::isfinite(point[y]) || point[x] < -halfWidth ||
                      point[x] > halfWidth || point[y] < -settings_.cropBackward || point[y] > settings_.cropForward;
    }
    filter(remove);
  }
  statistics->cropPoints = output.pointCount();

  statistics->savedPoints = output.pointCount();
  output.width = output.pointCount(); output.height = 1;
  return output;
}

RefineResult GroundRefiner::process(const fs::path& pcdPath) const {
  PcdCloud loaded = PointCloudIO::readPcd(pcdPath);
  std::size_t removedBoxLinePoints = 0U;
  PcdCloud original = removeDetectionBoxLines(loaded, &removedBoxLinePoints);
  const fs::path detectionPath = detectionPathForPcd(pcdPath);
  const bool hasDetectionMetadata = fs::is_regular_file(detectionPath);
  const std::vector<DetectionBox> sourceDetections = hasDetectionMetadata
      ? PointCloudIO::readDetections(detectionPath)
      : std::vector<DetectionBox>{};
  std::vector<DetectionBox> detectionBoxes = cropDetectionBoxes(sourceDetections, settings_);
  GridResult grid;
  if (settings_.lowRegionGroupEnabled) {
    grid = refineLabels(original);
  } else {
    grid.refined = original;
    grid.mask = QImage(1, 1, QImage::Format_RGB888);
    grid.mask.fill(Qt::black);
  }
  if (settings_.slopeRestoreGroupEnabled)
    restoreSlopedCells(original, &grid.refined, grid.correctedIndices, &grid.statistics);
  grid.statistics.detectionBoxLinesRemoved = removedBoxLinePoints;
  grid.statistics.detectionBoxesLoaded = sourceDetections.size();
  grid.statistics.detectionBoxesSaved = detectionBoxes.size();
  RefineResult result{original, std::move(grid.refined), {}, std::move(detectionBoxes),
                      hasDetectionMetadata, grid.statistics, std::move(grid.mask)};
  result.saveCloud = prepareForSave(result.refined, &result.statistics);
  appendDetectionBoxLines(&result.saveCloud, result.detectionBoxes);
  result.statistics.savedPoints = result.saveCloud.pointCount();
  return result;
}

bool GroundRefiner::save(const RefineResult& result, const fs::path& outputPath, QString* error) const {
  if (!PointCloudIO::writePcdAscii(outputPath, result.saveCloud, error)) return false;
  if (result.hasDetectionMetadata) {
    const fs::path detPath = outputPath.parent_path() / "det" / (outputPath.stem().string() + ".json");
    if (!PointCloudIO::writeDetections(detPath, result.detectionBoxes,
                                       QString::fromStdString(outputPath.stem().string()), error)) {
      return false;
    }
  }
  return true;
}

FramePreview GroundRefiner::makePreview(const RefineResult& result, std::size_t maximumPoints) const {
  FramePreview preview;
  preview.kind = PreviewKind::Refine;
  preview.title = QString::fromStdString(result.original.sourcePath.filename().string());
  preview.beforePath = result.original.sourcePath;
  preview.bevMask = result.bevMask;
  const auto append = [&](const PcdCloud& cloud, std::vector<PreviewPoint>* points) {
    const int x = cloud.fieldIndex("x"), y = cloud.fieldIndex("y"), z = cloud.fieldIndex("z");
    const int r = cloud.fieldIndex("r"), g = cloud.fieldIndex("g"), b = cloud.fieldIndex("b");
    const std::size_t stride = std::max<std::size_t>(1U, cloud.pointCount() / std::max<std::size_t>(maximumPoints, 1U));
    for (std::size_t index = 0; index < cloud.pointCount(); index += stride) {
      const float* point = cloud.point(index);
      points->push_back({QVector3D(point[x], point[y], point[z]),
                         qRgb(r >= 0 ? static_cast<int>(point[r]) : 180,
                              g >= 0 ? static_cast<int>(point[g]) : 180,
                              b >= 0 ? static_cast<int>(point[b]) : 180)});
    }
  };
  append(result.original, &preview.before);
  append(result.saveCloud, &preview.after);
  return preview;
}

}  // namespace groundextractor
