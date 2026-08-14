#pragma once

#include "groundextractor/core/types.hpp"

#include <QJsonObject>

#include <array>
#include <thread>
#include <vector>

namespace groundextractor {

struct AxisAlignedBox {
  QString name;
  std::array<double, 3> minimum{};
  std::array<double, 3> maximum{};
};

struct DatasetSettings {
  int maxWorkers{};  // 默认值只从根目录 config.yaml 读取。
  int maxSweeps{};  // 雷达抽帧步长；保留旧字段名以兼容已有配置和调用代码。
  int imageSamplingStride{1};
  std::int64_t lidarSyncToleranceNs{};
  std::int64_t cameraSyncToleranceNs{};
  std::int64_t imuSyncToleranceNs{};
  bool mergeLidars{};
  bool copyCameras{};
  bool saveRos2Mcap{};
  bool smoothNavigationTrajectory{};
  bool destructiveSourceCleanup{};
  bool skipCompleted{};
  std::vector<AxisAlignedBox> truckRemovalBoxes;
};

struct InferenceSettings {
  DeviceBackend backend{};
  int cpuThreads{};
  int interOpThreads{};
  bool parallelExecution{};
  int loadDim{};
  int useDim{};
  int maxPointsPerVoxel{};
  int maxVoxels{};
  std::array<float, 6> pointCloudRange{};
  std::array<float, 6> postCenterRange{};
  std::array<float, 3> voxelSize{};
  int outputSizeFactor{};
  float scoreThreshold{};
  float nmsIouThreshold{};
  int nmsPreMax{};
  int nmsPostMax{};
  bool saveDetections{};
  bool saveOccupancy{};
  bool saveSemanticPcd{};
  bool savePng{};
  bool pcdOverlayMode{};
  std::array<float, 6> occupancyRange{};
  std::array<float, 3> occupancyVoxelSize{};
};

struct RefineSettings {
  bool lowRegionGroupEnabled{};
  bool slopeRestoreGroupEnabled{};
  bool greenSamplingGroupEnabled{};
  bool redSamplingGroupEnabled{};
  bool boxFilterGroupEnabled{};
  bool outputFilterGroupEnabled{};
  QString mode;
  float gridSize{};
  int dilateCells{};
  int areaThresholdCells{};
  float heightThreshold{};
  QString heightStatistic;
  int connectivity{};
  std::vector<int> unfreeLabels;
  bool useRedColorAsUnfree{};
  int correctedLabel{};
  std::array<int, 3> correctedRgb{};
  float restoreCellSize{};
  float restoreZRange{};
  double greenVoxelSize{};
  QString greenVoxelScope;
  double redVoxelSize{};
  bool removeDetectionBoxPoints{};
  float detectionBoxMargin{};
  float detectionBoxXyExpand{};
  bool filterConeBoxes{};
  int coneUpperPointThreshold{};
  float coneScoreThreshold{};
  bool keepByOccupancyAndBoxes{};
  bool cropEnabled{};
  float cropForward{};
  float cropBackward{};
  float cropWidth{};
  bool skipExisting{};
};

struct GlobalRefineSettings {
  bool manualBoxGroupEnabled{};
  bool redFilterGroupEnabled{};
  bool yellowFilterGroupEnabled{};
  bool greenFilterGroupEnabled{};
  bool redRemoveGreenInKeptRegions{};
  float redClusterRadius{};
  int redDeleteBelowPoints{};
  float redRegionCellSize{};
  int redRegionDilationCells{};
  bool boxFilterGroupEnabled{};
  float detectionBoxMargin{};
  float detectionBoxXyExpand{};
  bool filterConeBoxes{};
  float coneScoreThreshold{};
  int coneMinimumPoints{};
  bool filterWarningSignBoxes{};
  float warningSignScoreThreshold{};
  int warningSignMinimumPoints{};
  bool filterStoneBoxes{};
  float stoneScoreThreshold{};
  int stoneMinimumPoints{};
  bool falsePositiveFilterEnabled{};
  float falsePositiveClusterRadius{};
  int falsePositiveMinimumBoxes{};
  float yellowClusterRadius{};
  int yellowDeleteBelowPoints{};
  float greenGridSize{};
  float greenZSpanThreshold{};
  float greenRemoveAboveMinimum{};
  float displayPointSize{};
};

struct MergeSettings {
  bool enabled{};
  QString quaternionOrder;
  QString poseDirection;
  bool relativeToFirst{};
  std::int64_t maxPoseDifferenceNs{};
};

struct PipelineSettings {
  DatasetSettings dataset;
  InferenceSettings inference;
  RefineSettings refine;
  MergeSettings merge;
  GlobalRefineSettings globalRefine;
  bool runDatasetStage{};
  bool runInferenceStage{};
  bool runRefineStage{};
};

class SettingsCodec {
 public:
  static fs::path defaultConfigPath();
  static PipelineSettings defaults();
  static PipelineSettings fromJson(const QJsonObject& object, QString* error = nullptr);
  static QJsonObject toJson(const PipelineSettings& settings);
  static bool loadFile(const fs::path& path, PipelineSettings* settings, QString* error = nullptr);
  static bool saveFile(const fs::path& path, const PipelineSettings& settings, QString* error = nullptr);
};

}  // namespace groundextractor
