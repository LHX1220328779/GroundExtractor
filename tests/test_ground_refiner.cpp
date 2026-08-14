#include "groundextractor/io/point_cloud_io.hpp"
#include "groundextractor/postprocess/ground_refiner.hpp"

#include <QTemporaryDir>

#include <filesystem>
#include <stdexcept>

void testGroundRefiner() {
  QTemporaryDir directory;
  if (!directory.isValid()) throw std::runtime_error("temporary directory");
  groundextractor::PcdCloud cloud;
  cloud.fields = {{"x",4,'F',1},{"y",4,'F',1},{"z",4,'F',1},{"r",1,'U',1},
                  {"g",1,'U',1},{"b",1,'U',1},{"label",4,'I',1}};
  cloud.values = {0.F,0.F,0.F,255.F,0.F,0.F,6.F,
                  3.F,3.F,0.F,80.F,220.F,80.F,1.F};
  cloud.width = 2;
  const std::filesystem::path input = directory.path().toStdString() + "/frame.pcd";
  QString error;
  if (!groundextractor::PointCloudIO::writePcdAscii(input, cloud, &error)) throw std::runtime_error(error.toStdString());
  groundextractor::DetectionBox box;
  box.bottomCenter = {1.5F, 1.5F, -1.0F};
  box.size = {10.0F, 10.0F, 3.0F};
  box.score = 1.0F;
  box.category = "cone";
  if (!groundextractor::PointCloudIO::writeDetections(
          directory.path().toStdString() + "/det/frame.json", {box},
          QStringLiteral("frame"), &error))
    throw std::runtime_error(error.toStdString());
  groundextractor::RefineSettings settings = groundextractor::SettingsCodec::defaults().refine;
  settings.dilateCells = 0;
  settings.areaThresholdCells = 10;
  settings.heightThreshold = 0.1F;
  settings.restoreZRange = 100.F;
  settings.greenSamplingGroupEnabled = true;
  settings.greenVoxelSize = 100.0;
  settings.greenVoxelScope = QStringLiteral("local");
  settings.removeDetectionBoxPoints = true;
  settings.filterConeBoxes = true;
  settings.coneScoreThreshold = 0.0F;
  settings.keepByOccupancyAndBoxes = false;
  settings.cropEnabled = false;
  groundextractor::GroundRefiner refiner(settings);
  const groundextractor::RefineResult result = refiner.process(input);
  const groundextractor::FramePreview preview = refiner.makePreview(result);
  const int label = result.refined.fieldIndex("label");
  if (label < 0 || static_cast<int>(result.refined.point(0)[label]) != 1 ||
      result.statistics.correctedPoints != 1U ||
      result.statistics.detectionBoxesLoaded != 1U || result.statistics.detectionBoxesSaved != 1U ||
      result.saveCloud.pointCount() <= cloud.pointCount() ||
      preview.before.empty() || preview.after.empty()) {
    throw std::runtime_error("ground refinement");
  }

  groundextractor::PcdCloud cropCloud = cloud;
  cropCloud.values.insert(cropCloud.values.end(), {0.F,0.F,0.5F,255.F,255.F,255.F,101.F});
  cropCloud.width = cropCloud.pointCount();
  const std::filesystem::path cropInput = directory.path().toStdString() + "/pcd/crop_frame.pcd";
  if (!groundextractor::PointCloudIO::writePcdAscii(cropInput, cropCloud, &error))
    throw std::runtime_error(error.toStdString());
  groundextractor::DetectionBox insideBox;
  insideBox.bottomCenter = {0.0F, 1.0F, 0.0F};
  insideBox.size = {1.0F, 1.0F, 1.0F};
  insideBox.score = 0.4F;
  insideBox.category = "cone";
  groundextractor::DetectionBox clippedBox = insideBox;
  clippedBox.bottomCenter = {1.9F, 1.0F, 0.0F};
  clippedBox.category = "stone";
  groundextractor::DetectionBox unsupportedBox = insideBox;
  unsupportedBox.category = "car";
  if (!groundextractor::PointCloudIO::writeDetections(
          directory.path().toStdString() + "/det/crop_frame.json", {insideBox, clippedBox, unsupportedBox},
          QStringLiteral("crop_frame"), &error))
    throw std::runtime_error(error.toStdString());

  settings.cropEnabled = true;
  settings.cropWidth = 4.0F;
  settings.cropBackward = 1.0F;
  settings.cropForward = 3.0F;
  groundextractor::GroundRefiner cropRefiner(settings);
  const groundextractor::RefineResult cropResult = cropRefiner.process(cropInput);
  if (cropResult.statistics.detectionBoxLinesRemoved != 1U ||
      cropResult.statistics.detectionBoxesLoaded != 3U ||
      cropResult.statistics.detectionBoxesSaved != 1U ||
      cropResult.detectionBoxes.size() != 1U || cropResult.detectionBoxes.front().category != "cone")
    throw std::runtime_error("refine must keep only boxes fully inside crop rectangle");
  const std::filesystem::path cropOutput = directory.path().toStdString() + "/refined/crop_frame.pcd";
  if (!cropRefiner.save(cropResult, cropOutput, &error)) throw std::runtime_error(error.toStdString());
  const std::vector<groundextractor::DetectionBox> savedBoxes =
      groundextractor::PointCloudIO::readDetections(directory.path().toStdString() + "/refined/det/crop_frame.json");
  if (savedBoxes.size() != 1U || savedBoxes.front().category != "cone")
    throw std::runtime_error("refine must save filtered detection metadata");

}
