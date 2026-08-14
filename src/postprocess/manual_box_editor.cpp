#include "groundextractor/postprocess/manual_box_editor.hpp"

#include <Eigen/QR>

#include <algorithm>
#include <cmath>
#include <cstring>

#include <stdexcept>

namespace groundextractor {
namespace {

SelectionPolygon polygonFromRectangle(const SelectionRectangle& rectangle) {
  SelectionPolygon polygon;
  polygon.corners = {{{{rectangle.minimumX, rectangle.minimumY}},
                      {{rectangle.maximumX, rectangle.minimumY}},
                      {{rectangle.maximumX, rectangle.maximumY}},
                      {{rectangle.minimumX, rectangle.maximumY}}}};
  return polygon;
}

std::vector<SelectionPolygon> polygonsFromRectangles(
    const std::vector<SelectionRectangle>& rectangles) {
  std::vector<SelectionPolygon> polygons;
  polygons.reserve(rectangles.size());
  for (const SelectionRectangle& rectangle : rectangles)
    polygons.push_back(polygonFromRectangle(rectangle));
  return polygons;
}

double polygonArea(const SelectionPolygon& polygon) {
  double area = 0.0;
  for (std::size_t index = 0U; index < polygon.corners.size(); ++index) {
    const auto& a = polygon.corners[index];
    const auto& b = polygon.corners[(index + 1U) % polygon.corners.size()];
    area += a[0] * b[1] - b[0] * a[1];
  }
  return std::abs(area) * 0.5;
}

bool inside(const float* point, int x, int y, const SelectionPolygon& polygon) {
  if (!std::isfinite(point[x]) || !std::isfinite(point[y])) return false;
  bool positive = false;
  bool negative = false;
  const double px = point[x];
  const double py = point[y];
  for (std::size_t index = 0U; index < polygon.corners.size(); ++index) {
    const auto& a = polygon.corners[index];
    const auto& b = polygon.corners[(index + 1U) % polygon.corners.size()];
    const double cross = (b[0] - a[0]) * (py - a[1]) -
                         (b[1] - a[1]) * (px - a[0]);
    if (cross > 1e-9) positive = true;
    if (cross < -1e-9) negative = true;
    if (positive && negative) return false;
  }
  return true;
}

float packedRgb(const std::array<int, 3>& color) {
  const std::uint32_t integer = (static_cast<std::uint32_t>(color[0]) << 16U) |
                                (static_cast<std::uint32_t>(color[1]) << 8U) |
                                static_cast<std::uint32_t>(color[2]);
  float packed{};
  std::memcpy(&packed, &integer, sizeof(packed));
  return packed;
}

std::size_t stripDetectionBoxLinePoints(
    PcdCloud* cloud, std::vector<std::array<double, 3>>* preciseCoordinates) {
  if (cloud == nullptr || preciseCoordinates == nullptr) return 0U;
  const int label = cloud->fieldIndex("label");
  if (label < 0) return 0U;
  PcdCloud filtered;
  filtered.sourcePath = cloud->sourcePath;
  filtered.fields = cloud->fields;
  filtered.values.reserve(cloud->values.size());
  std::vector<std::array<double, 3>> filteredCoordinates;
  filteredCoordinates.reserve(preciseCoordinates->size());
  std::size_t removed = 0U;
  for (std::size_t index = 0U; index < cloud->pointCount(); ++index) {
    const float* point = cloud->point(index);
    if (static_cast<int>(point[label]) == 101) {
      ++removed;
      continue;
    }
    filtered.values.insert(filtered.values.end(), point, point + cloud->columns());
    if (index < preciseCoordinates->size()) filteredCoordinates.push_back((*preciseCoordinates)[index]);
  }
  filtered.width = filtered.pointCount();
  filtered.height = 1U;
  *cloud = std::move(filtered);
  *preciseCoordinates = std::move(filteredCoordinates);
  return removed;
}

std::array<std::array<double, 3>, 8> detectionBoxCorners(const DetectionBox& box) {
  std::array<std::array<double, 3>, 8> corners{};
  const double cosine = std::cos(box.yaw);
  const double sine = std::sin(box.yaw);
  constexpr std::array<std::array<double, 3>, 8> offsets{{
      {{-0.5, -0.5, 0.0}}, {{-0.5, -0.5, 1.0}},
      {{-0.5, 0.5, 1.0}}, {{-0.5, 0.5, 0.0}},
      {{0.5, -0.5, 0.0}}, {{0.5, -0.5, 1.0}},
      {{0.5, 0.5, 1.0}}, {{0.5, 0.5, 0.0}}}};
  for (std::size_t index = 0U; index < offsets.size(); ++index) {
    const double localX = offsets[index][0] * box.size[0];
    const double localY = offsets[index][1] * box.size[1];
    corners[index] = {{box.bottomCenter[0] + cosine * localX - sine * localY,
                       box.bottomCenter[1] + sine * localX + cosine * localY,
                       box.bottomCenter[2] + offsets[index][2] * box.size[2]}};
  }
  return corners;
}

void appendDetectionBoxLinePoints(
    PcdCloud* cloud, std::vector<std::array<double, 3>>* coordinates,
    const std::vector<DetectionBox>& boxes) {
  if (cloud == nullptr || coordinates == nullptr || boxes.empty()) return;
  const int x = cloud->fieldIndex("x"), y = cloud->fieldIndex("y"), z = cloud->fieldIndex("z");
  if (x < 0 || y < 0 || z < 0) return;
  const int r = cloud->fieldIndex("r"), g = cloud->fieldIndex("g"), b = cloud->fieldIndex("b");
  const int rgb = cloud->fieldIndex("rgb"), label = cloud->fieldIndex("label");
  constexpr std::array<std::array<int, 2>, 12> edges{{
      {{0, 1}}, {{1, 2}}, {{2, 3}}, {{3, 0}}, {{4, 5}}, {{5, 6}},
      {{6, 7}}, {{7, 4}}, {{0, 4}}, {{1, 5}}, {{2, 6}}, {{3, 7}}}};
  const float white = packedRgb({255, 255, 255});
  for (const DetectionBox& box : boxes) {
    const auto corners = detectionBoxCorners(box);
    for (const auto& edge : edges) {
      const auto& start = corners[static_cast<std::size_t>(edge[0])];
      const auto& end = corners[static_cast<std::size_t>(edge[1])];
      const double dx = end[0] - start[0], dy = end[1] - start[1], dz = end[2] - start[2];
      const double length = std::sqrt(dx * dx + dy * dy + dz * dz);
      const int steps = std::max(1, static_cast<int>(std::ceil(length / 0.04)));
      for (int step = 0; step <= steps; ++step) {
        const double ratio = static_cast<double>(step) / static_cast<double>(steps);
        const std::array<double, 3> point{{start[0] + ratio * dx,
                                           start[1] + ratio * dy,
                                           start[2] + ratio * dz}};
        std::vector<float> row(cloud->columns(), 0.0F);
        row[static_cast<std::size_t>(x)] = static_cast<float>(point[0]);
        row[static_cast<std::size_t>(y)] = static_cast<float>(point[1]);
        row[static_cast<std::size_t>(z)] = static_cast<float>(point[2]);
        if (r >= 0) row[static_cast<std::size_t>(r)] = 255.0F;
        if (g >= 0) row[static_cast<std::size_t>(g)] = 255.0F;
        if (b >= 0) row[static_cast<std::size_t>(b)] = 255.0F;
        if (rgb >= 0) row[static_cast<std::size_t>(rgb)] = white;
        if (label >= 0) row[static_cast<std::size_t>(label)] = 101.0F;
        cloud->values.insert(cloud->values.end(), row.begin(), row.end());
        coordinates->push_back(point);
      }
    }
  }
  cloud->width = cloud->pointCount();
  cloud->height = 1U;
}



}  // namespace

ManualBoxEditor::ManualBoxEditor(RefineSettings settings) : settings_(std::move(settings)) {}

void ManualBoxEditor::load(const fs::path& pcdPath) {
  cloud_ = PointCloudIO::readPcd(pcdPath, &preciseCoordinates_);
  path_ = pcdPath;
  undo_.clear();
  redo_.clear();
  dirty_ = false;
  strippedDetectionBoxLinePoints_ = 0U;
  if (cloud_.fieldIndex("x") < 0 || cloud_.fieldIndex("y") < 0 ||
      cloud_.fieldIndex("z") < 0 || cloud_.fieldIndex("label") < 0) {
    throw std::runtime_error("框除要求 PCD 包含 x/y/z/label 字段");
  }
  strippedDetectionBoxLinePoints_ = stripDetectionBoxLinePoints(&cloud_, &preciseCoordinates_);
  dirty_ = strippedDetectionBoxLinePoints_ > 0U;

}

ManualFlattenResult ManualBoxEditor::apply(const std::vector<SelectionRectangle>& rectangles) {
  return apply(polygonsFromRectangles(rectangles));
}

ManualFlattenResult ManualBoxEditor::apply(const std::vector<SelectionPolygon>& polygons) {
  if (!loaded()) throw std::runtime_error("尚未加载可框除的 PCD");
  ManualFlattenResult result;
  result.rectangleCount = polygons.size();
  if (polygons.empty()) return result;
  const int x = cloud_.fieldIndex("x"), y = cloud_.fieldIndex("y"), z = cloud_.fieldIndex("z");
  const int label = cloud_.fieldIndex("label"), red = cloud_.fieldIndex("r");
  const int green = cloud_.fieldIndex("g"), blue = cloud_.fieldIndex("b"), rgb = cloud_.fieldIndex("rgb");
  const std::size_t columns = cloud_.columns();
  // 先生成变更行，最后统一写回；同一批多框始终读取确认前的地图，无需复制整张点云。
  const PcdCloud& source = cloud_;
  std::vector<bool> changed(cloud_.pointCount(), false);
  Edit edit;

  for (const SelectionPolygon& polygon : polygons) {
    if (polygonArea(polygon) <= 1e-8) {
      ++result.failedRectangles;
      continue;
    }
    std::vector<std::array<double, 3>> groundPoints;
    for (std::size_t index = 0; index < source.pointCount(); ++index) {
      const float* point = source.point(index);
      if (static_cast<int>(point[label]) == settings_.correctedLabel && inside(point, x, y, polygon) &&
          std::isfinite(point[z])) groundPoints.push_back({point[x], point[y], point[z]});
    }
    if (groundPoints.size() < 3U) {
      ++result.failedRectangles;
      continue;
    }
    Eigen::MatrixXd design(static_cast<Eigen::Index>(groundPoints.size()), 3);
    Eigen::VectorXd heights(static_cast<Eigen::Index>(groundPoints.size()));
    double centerX = 0.0, centerY = 0.0;
    for (const auto& point : groundPoints) { centerX += point[0]; centerY += point[1]; }
    centerX /= static_cast<double>(groundPoints.size());
    centerY /= static_cast<double>(groundPoints.size());
    for (std::size_t index = 0; index < groundPoints.size(); ++index) {
      // 全局地图坐标可能很大，先中心化可显著改善平面拟合的数值条件。
      design(static_cast<Eigen::Index>(index), 0) = groundPoints[index][0] - centerX;
      design(static_cast<Eigen::Index>(index), 1) = groundPoints[index][1] - centerY;
      design(static_cast<Eigen::Index>(index), 2) = 1.0;
      heights(static_cast<Eigen::Index>(index)) = groundPoints[index][2];
    }
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> decomposition(design);
    if (decomposition.rank() < 3) {
      ++result.failedRectangles;
      continue;
    }
    const Eigen::Vector3d plane = decomposition.solve(heights);
    if (!plane.allFinite()) {
      ++result.failedRectangles;
      continue;
    }
    std::size_t rectangleChanges = 0;
    for (std::size_t index = 0; index < source.pointCount(); ++index) {
      const float* original = source.point(index);
      if (changed[index] || static_cast<int>(original[label]) == settings_.correctedLabel ||
          !inside(original, x, y, polygon) || !std::isfinite(original[z])) continue;
      edit.indices.push_back(index);
      edit.beforeRows.insert(edit.beforeRows.end(), original, original + columns);
      const std::size_t rowOffset = edit.afterRows.size();
      edit.afterRows.insert(edit.afterRows.end(), original, original + columns);
      float* point = edit.afterRows.data() + rowOffset;
      point[z] = static_cast<float>(plane[0] * (point[x] - centerX) +
                                    plane[1] * (point[y] - centerY) + plane[2]);
      point[label] = static_cast<float>(settings_.correctedLabel);
      if (red >= 0 && green >= 0 && blue >= 0) {
        point[red] = static_cast<float>(settings_.correctedRgb[0]);
        point[green] = static_cast<float>(settings_.correctedRgb[1]);
        point[blue] = static_cast<float>(settings_.correctedRgb[2]);
      }
      if (rgb >= 0) point[rgb] = packedRgb(settings_.correctedRgb);
      changed[index] = true;
      ++rectangleChanges;
    }
    if (rectangleChanges > 0U) {
      ++result.successfulRectangles;
      result.groundPointsUsed += groundPoints.size();
      result.flattenedPoints += rectangleChanges;
    } else {
      ++result.failedRectangles;
    }
  }
  if (!edit.indices.empty()) {
    applyRows(edit, edit.afterRows);
    undo_.push_back(std::move(edit));
    redo_.clear();
    dirty_ = true;
  }
  return result;
}

void ManualBoxEditor::applyNoisePlan(const GlobalNoisePlan& plan) {
  if (!loaded()) throw std::runtime_error("尚未加载全局地图");
  Edit edit;
  const std::size_t columns = cloud_.columns();
  edit.removedIndices = plan.removeIndices;
  std::sort(edit.removedIndices.begin(), edit.removedIndices.end());
  edit.removedIndices.erase(std::unique(edit.removedIndices.begin(), edit.removedIndices.end()),
                            edit.removedIndices.end());
  for (const std::size_t index : edit.removedIndices) {
    if (index >= cloud_.pointCount()) throw std::runtime_error("噪点过滤删除索引越界");
    const float* point = cloud_.point(index);
    edit.removedRows.insert(edit.removedRows.end(), point, point + columns);
    edit.removedCoordinates.push_back(preciseCoordinates_[index]);
  }
  if (edit.indices.empty() && edit.removedIndices.empty()) return;
  removeRows(edit);
  undo_.push_back(std::move(edit));
  redo_.clear();
  dirty_ = true;
}

std::size_t ManualBoxEditor::selectedPointCount(
    const std::vector<SelectionRectangle>& rectangles) const {
  return selectedPointCount(polygonsFromRectangles(rectangles));
}

std::size_t ManualBoxEditor::selectedPointCount(
    const std::vector<SelectionPolygon>& polygons) const {
  if (!loaded() || polygons.empty()) return 0U;
  const int x = cloud_.fieldIndex("x"), y = cloud_.fieldIndex("y"), label = cloud_.fieldIndex("label");
  std::size_t count = 0U;
  for (std::size_t index = 0; index < cloud_.pointCount(); ++index) {
    const float* point = cloud_.point(index);
    if (static_cast<int>(point[label]) == settings_.correctedLabel) continue;
    if (std::any_of(polygons.begin(), polygons.end(),
                    [&](const SelectionPolygon& polygon) { return inside(point, x, y, polygon); })) ++count;
  }
  return count;
}

void ManualBoxEditor::applyRows(const Edit& edit, const std::vector<float>& rows) {
  const std::size_t columns = cloud_.columns();
  if (rows.size() != edit.indices.size() * columns) throw std::runtime_error("框除撤销记录损坏");
  for (std::size_t index = 0; index < edit.indices.size(); ++index) {
    std::copy_n(rows.data() + index * columns, columns, cloud_.point(edit.indices[index]));
  }
}

void ManualBoxEditor::removeRows(const Edit& edit) {
  if (edit.removedIndices.empty()) return;
  std::vector<bool> remove(cloud_.pointCount(), false);
  for (const std::size_t index : edit.removedIndices) remove[index] = true;
  PcdCloud filtered;
  filtered.sourcePath = cloud_.sourcePath;
  filtered.fields = cloud_.fields;
  filtered.values.reserve(cloud_.values.size() - edit.removedIndices.size() * cloud_.columns());
  std::vector<std::array<double, 3>> coordinates;
  coordinates.reserve(preciseCoordinates_.size() - edit.removedIndices.size());
  for (std::size_t index = 0; index < cloud_.pointCount(); ++index) {
    if (remove[index]) continue;
    const float* point = cloud_.point(index);
    filtered.values.insert(filtered.values.end(), point, point + cloud_.columns());
    coordinates.push_back(preciseCoordinates_[index]);
  }
  filtered.width = filtered.pointCount(); filtered.height = 1U;
  cloud_ = std::move(filtered);
  preciseCoordinates_ = std::move(coordinates);
}

void ManualBoxEditor::restoreRows(const Edit& edit) {
  if (edit.removedIndices.empty()) return;
  const std::size_t columns = cloud_.columns();
  const std::size_t restoredCount = cloud_.pointCount() + edit.removedIndices.size();
  PcdCloud restored;
  restored.sourcePath = cloud_.sourcePath;
  restored.fields = cloud_.fields;
  restored.values.reserve(restoredCount * columns);
  std::vector<std::array<double, 3>> coordinates;
  coordinates.reserve(restoredCount);
  std::size_t kept = 0U, removed = 0U;
  for (std::size_t index = 0; index < restoredCount; ++index) {
    if (removed < edit.removedIndices.size() && edit.removedIndices[removed] == index) {
      const float* row = edit.removedRows.data() + removed * columns;
      restored.values.insert(restored.values.end(), row, row + columns);
      coordinates.push_back(edit.removedCoordinates[removed++]);
    } else {
      const float* row = cloud_.point(kept);
      restored.values.insert(restored.values.end(), row, row + columns);
      coordinates.push_back(preciseCoordinates_[kept++]);
    }
  }
  restored.width = restored.pointCount(); restored.height = 1U;
  cloud_ = std::move(restored);
  preciseCoordinates_ = std::move(coordinates);
}

bool ManualBoxEditor::undo() {
  if (undo_.empty()) return false;
  Edit edit = std::move(undo_.back());
  undo_.pop_back();
  restoreRows(edit);
  applyRows(edit, edit.beforeRows);
  redo_.push_back(std::move(edit));
  dirty_ = true;
  return true;
}

bool ManualBoxEditor::redo() {
  if (redo_.empty()) return false;
  Edit edit = std::move(redo_.back());
  redo_.pop_back();
  applyRows(edit, edit.afterRows);
  removeRows(edit);
  undo_.push_back(std::move(edit));
  dirty_ = true;
  return true;
}

bool ManualBoxEditor::save(QString* error) {
  return save({}, false, GlobalPointCloudSaveMode::Rgb, error);
}

bool ManualBoxEditor::save(const std::vector<DetectionBox>& detectionBoxes,
                           bool includeDetectionBoxes,
                           GlobalPointCloudSaveMode saveMode,
                           QString* error) {
  if (!loaded()) {
    if (error) *error = QStringLiteral("尚未加载可保存的框除 PCD");
    return false;
  }
  PcdCloud output = cloud_;
  std::vector<std::array<double, 3>> coordinates = preciseCoordinates_;
  const int z = cloud_.fieldIndex("z");
  for (std::size_t index = 0; index < coordinates.size(); ++index)
    coordinates[index][2] = cloud_.point(index)[z];
  if (includeDetectionBoxes) appendDetectionBoxLinePoints(&output, &coordinates, detectionBoxes);
  if (saveMode == GlobalPointCloudSaveMode::Intensity) {
    const int label = output.fieldIndex("label");
    const int intensity = output.fieldIndex("intensity");
    if (label < 0 || intensity < 0) {
      if (error)
        *error = QStringLiteral(
            "按点云强度保存要求全局 PCD 同时包含 label 和 intensity 字段");
      return false;
    }
    // 包含在保存结果中的检测框线点也属于“其他 label”，因此必须在白框
    // 追加完成后统一重编码强度。
    for (std::size_t index = 0U; index < output.pointCount(); ++index) {
      float* point = output.point(index);
      const int semantic = static_cast<int>(std::lround(point[label]));
      point[intensity] = semantic == 1 ? 0.0F : 255.0F;
    }
  }
  if (!PointCloudIO::writePcdBinaryCompressed(path_, output, error, &coordinates)) return false;
  dirty_ = false;
  return true;
}

}  // namespace groundextractor
