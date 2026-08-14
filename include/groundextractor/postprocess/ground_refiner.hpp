#pragma once

#include "groundextractor/core/settings.hpp"
#include "groundextractor/core/types.hpp"
#include "groundextractor/io/point_cloud_io.hpp"

#include <QImage>

#include <limits>

namespace groundextractor {

struct RefineStatistics {
  std::size_t redPoints{0};
  std::size_t correctedPoints{0};
  std::size_t restoredUnfreePoints{0};
  std::size_t restoredUnfreeCells{0};
  int components{0};
  int selectedComponents{0};
  float minimumSelectedHeight{std::numeric_limits<float>::quiet_NaN()};
  float maximumSelectedHeight{std::numeric_limits<float>::quiet_NaN()};
  int maximumComponentArea{0};
  std::size_t cropPoints{0};
  std::size_t savedPoints{0};
  std::size_t detectionBoxLinesRemoved{0};
  std::size_t detectionBoxesLoaded{0};
  std::size_t detectionBoxesSaved{0};
};

struct RefineResult {
  PcdCloud original;
  PcdCloud refined;
  PcdCloud saveCloud;
  std::vector<DetectionBox> detectionBoxes;
  bool hasDetectionMetadata{false};
  RefineStatistics statistics;
  QImage bevMask;
};

class GroundRefiner {
 public:
  explicit GroundRefiner(RefineSettings settings);

  [[nodiscard]] RefineResult process(const fs::path& pcdPath) const;
  bool save(const RefineResult& result, const fs::path& outputPath,
            QString* error = nullptr) const;
  [[nodiscard]] FramePreview makePreview(const RefineResult& result,
                                         std::size_t maximumPoints = 500'000) const;

 private:
  struct GridResult;
  struct CellKey {
    std::int64_t x;
    std::int64_t y;
    bool operator==(const CellKey& other) const noexcept { return x == other.x && y == other.y; }
  };
  struct CellKeyHash { std::size_t operator()(const CellKey& key) const noexcept; };

  [[nodiscard]] std::vector<bool> findUnfree(const PcdCloud& cloud) const;
  [[nodiscard]] GridResult refineLabels(const PcdCloud& cloud) const;
  void restoreSlopedCells(const PcdCloud& original, PcdCloud* refined,
                          const std::vector<std::size_t>& corrected,
                          RefineStatistics* statistics) const;
  [[nodiscard]] PcdCloud prepareForSave(const PcdCloud& refined,
                                        RefineStatistics* statistics) const;
  [[nodiscard]] bool isGreen(const PcdCloud& cloud, const float* point) const;
  [[nodiscard]] bool isStationary(const PcdCloud& cloud, const float* point) const;

  RefineSettings settings_;
};

}  // namespace groundextractor
