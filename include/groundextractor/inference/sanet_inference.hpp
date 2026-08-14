#pragma once

#include "groundextractor/inference/centerpoint_decoder.hpp"
#include "groundextractor/inference/onnx_session.hpp"
#include "groundextractor/inference/pillar_preprocessor.hpp"
#include "groundextractor/io/point_cloud_io.hpp"

#include <QImage>

namespace groundextractor {

struct InferenceResult {
  RawPointCloud pointsInRange;
  std::size_t boundaryAdjustedPoints{0};
  std::vector<DetectionBox> detections;
  OccupancyGrid occupancy;
  PcdCloud semanticCloud;
};

class SanetInference {
 public:
  SanetInference(const fs::path& modelPath, InferenceSettings settings);

  [[nodiscard]] InferenceResult infer(const fs::path& pointCloudPath) const;
  void save(const InferenceResult& result, const fs::path& frameOutputDirectory,
            const std::string& token) const;
  [[nodiscard]] FramePreview makePreview(const InferenceResult& result,
                                         std::size_t maximumPoints = 500'000) const;

  [[nodiscard]] const OnnxSession& session() const noexcept { return session_; }

 private:
  [[nodiscard]] RawPointCloud filterToModelRange(const RawPointCloud& cloud) const;
  [[nodiscard]] OccupancyGrid maskOccupancy(const RawPointCloud& cloud,
                                            OccupancyGrid occupancy) const;
  [[nodiscard]] PcdCloud makeSemanticPcd(const RawPointCloud& cloud,
                                         const OccupancyGrid& occupancy,
                                         const std::vector<DetectionBox>& boxes) const;
  [[nodiscard]] PcdCloud makeOverlayPcd(const RawPointCloud& cloud,
                                        const OccupancyGrid& occupancy,
                                        const std::vector<DetectionBox>& boxes) const;
  [[nodiscard]] QImage makeBevImage(const InferenceResult& result) const;

  InferenceSettings settings_;
  PillarPreprocessor preprocessor_;
  CenterPointDecoder decoder_;
  OnnxSession session_;
};

}  // namespace groundextractor
