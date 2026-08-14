#pragma once

#include <QColor>
#include <QImage>
#include <QString>
#include <QVector3D>

#include <array>
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace groundextractor {

namespace fs = std::filesystem;

enum class InputMode { Folder, Files };
enum class DeviceBackend { Cpu, Gpu };
enum class PipelineStage { RtfToClip, Dataset, Inference, Refine, Merge };
enum class PipelineRunTarget { All, RtfToClip, Dataset, Inference, Refine, Merge };
enum class PreviewKind { Dataset, Inference, Refine, GlobalMap };

struct InputItem {
  fs::path sourcePath;
  fs::path relativePath;
  bool isDirectory{false};
};

struct RawPointCloud {
  fs::path sourcePath;
  int dimensions{0};
  std::vector<float> values;

  [[nodiscard]] std::size_t pointCount() const noexcept {
    return dimensions > 0 ? values.size() / static_cast<std::size_t>(dimensions) : 0U;
  }
  [[nodiscard]] const float* point(std::size_t index) const noexcept {
    return values.data() + index * static_cast<std::size_t>(dimensions);
  }
};

struct PcdField {
  std::string name;
  int size{4};
  char type{'F'};
  int count{1};
};

struct PcdCloud {
  fs::path sourcePath;
  std::vector<PcdField> fields;
  std::vector<float> values;
  std::size_t width{0};
  std::size_t height{1};

  [[nodiscard]] std::size_t columns() const noexcept { return fields.size(); }
  [[nodiscard]] std::size_t pointCount() const noexcept {
    return fields.empty() ? 0U : values.size() / fields.size();
  }
  [[nodiscard]] int fieldIndex(const std::string& name) const noexcept;
  [[nodiscard]] const float* point(std::size_t index) const noexcept {
    return values.data() + index * fields.size();
  }
  [[nodiscard]] float* point(std::size_t index) noexcept {
    return values.data() + index * fields.size();
  }
};

struct DetectionBox {
  std::array<float, 3> bottomCenter{};
  std::array<float, 3> size{};
  float yaw{0.0F};
  std::array<float, 2> velocity{};
  float score{0.0F};
  int label{0};
  std::string category;
};

struct OccupancyGrid {
  std::array<int, 3> shape{};
  std::vector<std::uint8_t> semantics;
  std::vector<float> confidence;
  std::vector<std::uint8_t> lidarMask;
};

struct PreviewPoint {
  QVector3D position;
  QRgb color{qRgb(180, 180, 180)};
};

struct FramePreview {
  PreviewKind kind{PreviewKind::Dataset};
  QString title;
  fs::path beforePath;
  fs::path afterPath;
  std::vector<PreviewPoint> before;
  std::vector<PreviewPoint> after;
  std::vector<DetectionBox> boxes;
  QImage bevMask;
};

struct StageProgress {
  PipelineStage stage{PipelineStage::Dataset};
  std::size_t current{0};
  std::size_t total{0};
  QString item;
  double elapsedSeconds{0.0};
  double averageSeconds{0.0};
  QString phase;

  StageProgress() = default;
  StageProgress(PipelineStage stageValue, std::size_t currentValue,
                std::size_t totalValue, QString itemValue,
                double elapsedValue = 0.0, double averageValue = 0.0,
                QString phaseValue = {})
      : stage(stageValue), current(currentValue), total(totalValue),
        item(std::move(itemValue)), elapsedSeconds(elapsedValue),
        averageSeconds(averageValue), phase(std::move(phaseValue)) {}
};

struct CancellationToken {
  std::atomic_bool cancelled{false};
  [[nodiscard]] bool isCancelled() const noexcept {
    return cancelled.load(std::memory_order_relaxed);
  }
};

}  // namespace groundextractor
