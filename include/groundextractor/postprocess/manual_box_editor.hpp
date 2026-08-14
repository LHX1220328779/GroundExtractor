#pragma once

#include "groundextractor/core/settings.hpp"
#include "groundextractor/postprocess/global_noise_filter.hpp"
#include "groundextractor/io/point_cloud_io.hpp"

#include <array>
#include <initializer_list>

namespace groundextractor {

struct ManualFlattenResult {
  std::size_t rectangleCount{};
  std::size_t successfulRectangles{};
  std::size_t failedRectangles{};
  std::size_t flattenedPoints{};
  std::size_t groundPointsUsed{};
};

enum class GlobalPointCloudSaveMode {
  Rgb,
  Intensity
};

// 将框内所有非 label=1 点投影到框内 label=1 地面拟合平面，并改为可通行颜色。
// 编辑历史仅保存发生变化的行，避免大点云每次撤销都复制整帧。
class ManualBoxEditor {
 public:
  explicit ManualBoxEditor(RefineSettings settings = SettingsCodec::defaults().refine);

  void load(const fs::path& pcdPath);
  [[nodiscard]] bool loaded() const noexcept { return !path_.empty(); }
  [[nodiscard]] const fs::path& path() const noexcept { return path_; }
  [[nodiscard]] const PcdCloud& cloud() const noexcept { return cloud_; }
  [[nodiscard]] bool dirty() const noexcept { return dirty_; }
  [[nodiscard]] std::size_t strippedDetectionBoxLinePoints() const noexcept {
    return strippedDetectionBoxLinePoints_;
  }

  [[nodiscard]] ManualFlattenResult apply(const std::vector<SelectionRectangle>& rectangles);
  [[nodiscard]] ManualFlattenResult apply(std::initializer_list<SelectionRectangle> rectangles) {
    return apply(std::vector<SelectionRectangle>(rectangles));
  }
  [[nodiscard]] ManualFlattenResult apply(const std::vector<SelectionPolygon>& polygons);
  void applyNoisePlan(const GlobalNoisePlan& plan);
  [[nodiscard]] std::size_t selectedPointCount(const std::vector<SelectionRectangle>& rectangles) const;
  [[nodiscard]] std::size_t selectedPointCount(std::initializer_list<SelectionRectangle> rectangles) const {
    return selectedPointCount(std::vector<SelectionRectangle>(rectangles));
  }
  [[nodiscard]] std::size_t selectedPointCount(const std::vector<SelectionPolygon>& polygons) const;
  [[nodiscard]] bool canUndo() const noexcept { return !undo_.empty(); }
  [[nodiscard]] bool canRedo() const noexcept { return !redo_.empty(); }
  bool undo();
  bool redo();
  bool save(QString* error = nullptr);
  bool save(const std::vector<DetectionBox>& detectionBoxes,
            bool includeDetectionBoxes, QString* error = nullptr) {
    return save(detectionBoxes, includeDetectionBoxes,
                GlobalPointCloudSaveMode::Rgb, error);
  }
  bool save(const std::vector<DetectionBox>& detectionBoxes,
            bool includeDetectionBoxes, GlobalPointCloudSaveMode saveMode,
            QString* error = nullptr);

 private:
  struct Edit {
    std::vector<std::size_t> indices;
    std::vector<float> beforeRows;
    std::vector<float> afterRows;
    std::vector<std::size_t> removedIndices;
    std::vector<float> removedRows;
    std::vector<std::array<double, 3>> removedCoordinates;
  };

  void applyRows(const Edit& edit, const std::vector<float>& rows);
  void removeRows(const Edit& edit);
  void restoreRows(const Edit& edit);

  RefineSettings settings_;
  fs::path path_;
  PcdCloud cloud_;
  std::vector<std::array<double, 3>> preciseCoordinates_;
  std::vector<Edit> undo_;
  std::vector<Edit> redo_;
  std::size_t strippedDetectionBoxLinePoints_{0U};
  bool dirty_{false};
};

}  // namespace groundextractor
