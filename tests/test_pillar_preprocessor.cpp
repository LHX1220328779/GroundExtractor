#include "groundextractor/inference/centerpoint_decoder.hpp"
#include "groundextractor/inference/pillar_preprocessor.hpp"

#include <cmath>
#include <stdexcept>

namespace {
void require(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }
}

void testPillarPreprocessor() {
  groundextractor::InferenceSettings settings = groundextractor::SettingsCodec::defaults().inference;
  settings.maxVoxels = 4;
  settings.maxPointsPerVoxel = 3;
  groundextractor::RawPointCloud cloud;
  cloud.dimensions = 6;
  cloud.values = {-23.95F, -31.95F, -1.9F, 0.5F, 0.F, 0.F,
                  -23.85F, -31.85F, -1.8F, 0.7F, 0.F, 0.F,
                  100.F, 100.F, 100.F, 1.F, 0.F, 0.F};
  groundextractor::PillarPreprocessor preprocessor(settings);
  const groundextractor::PillarBatch batch = preprocessor.build(cloud);
  require(batch.validPillars == 1, "pillar count");
  require(batch.indices[0] == 0, "pillar index");
  require(batch.numPoints[0] == 2, "pillar point count");
  require(batch.features.size() == 4U * 10U * 3U, "feature shape");
  require(std::abs(batch.features[0] - (-23.95F)) < 1e-5F, "raw feature");
  require(std::abs(batch.features[4U * 3U] - (-0.05F)) < 1e-4F, "cluster feature");
  require(batch.indices[3] == batch.indices[0], "padding index");

  groundextractor::RawPointCloud boundary;
  boundary.dimensions = 6;
  boundary.values = {19.2043F, std::nextafter(48.0F, -INFINITY), -1.22968F,
                     0.5F, 0.F, 0.F};
  const groundextractor::PillarBatch boundaryBatch = preprocessor.build(boundary);
  require(boundaryBatch.validPillars == 1, "boundary pillar count");
  require(boundaryBatch.boundaryAdjustedPoints == 1, "boundary rounding adjustment");
  require(boundaryBatch.indices[0] >= 0 &&
          boundaryBatch.indices[0] < boundaryBatch.spatialSize, "boundary index range");

  groundextractor::DetectionBox left, right;
  left.size = {2.F, 2.F, 2.F}; right.size = left.size;
  right.bottomCenter = {1.F, 0.F, 0.F};
  require(std::abs(groundextractor::CenterPointDecoder::rotatedIou(left, right) - 1.F / 3.F) < 1e-4F,
          "rotated IoU");
}
