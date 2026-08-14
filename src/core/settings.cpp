#include "groundextractor/core/settings.hpp"

#include <QFile>
#include <QCoreApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSaveFile>
#include <QRegularExpression>

#include <yaml-cpp/yaml.h>

#include <cstdlib>
#include <stdexcept>

namespace groundextractor {
namespace {

QJsonValue yamlToJson(const YAML::Node& node) {
  if (!node) return {};
  if (node.IsMap()) {
    QJsonObject object;
    for (const auto& entry : node)
      object.insert(QString::fromStdString(entry.first.as<std::string>()), yamlToJson(entry.second));
    return object;
  }
  if (node.IsSequence()) {
    QJsonArray array;
    for (const YAML::Node& value : node) array.append(yamlToJson(value));
    return array;
  }
  const std::string scalar = node.Scalar();
  if (scalar == "true") return true;
  if (scalar == "false") return false;
  char* integerEnd = nullptr;
  const long long integer = std::strtoll(scalar.c_str(), &integerEnd, 10);
  if (integerEnd != scalar.c_str() && *integerEnd == '\0') return static_cast<double>(integer);
  char* numberEnd = nullptr;
  const double number = std::strtod(scalar.c_str(), &numberEnd);
  if (numberEnd != scalar.c_str() && *numberEnd == '\0') return number;
  return QString::fromStdString(scalar);
}

QString jsonScalar(const QJsonValue& value) {
  if (value.isBool()) return value.toBool() ? QStringLiteral("true") : QStringLiteral("false");
  if (value.isDouble()) return QString::number(value.toDouble(), 'g', 15);
  if (value.isString()) {
    QString escaped = value.toString();
    escaped.replace('\\', QStringLiteral("\\\\"));
    escaped.replace('"', QStringLiteral("\\\""));
    return QStringLiteral("\"%1\"").arg(escaped);
  }
  if (value.isArray()) return QString::fromUtf8(QJsonDocument(value.toArray()).toJson(QJsonDocument::Compact));
  return QStringLiteral("null");
}

template <typename Values>
QJsonArray floatArray(const Values& values) {
  QJsonArray output;
  for (const auto value : values) output.append(static_cast<double>(value));
  return output;
}

template <typename T, std::size_t N>
void readArray(const QJsonObject& object, const QString& key, std::array<T, N>* destination) {
  const QJsonArray values = object.value(key).toArray();
  if (values.size() != static_cast<int>(N)) return;
  for (std::size_t index = 0; index < N; ++index) {
    (*destination)[index] = static_cast<T>(values.at(static_cast<int>(index)).toDouble());
  }
}

}  // namespace

fs::path SettingsCodec::defaultConfigPath() {
  fs::path executableDirectory;
  if (QCoreApplication::instance() != nullptr) {
    executableDirectory = QCoreApplication::applicationDirPath().toStdString();
  } else {
    std::error_code error;
    const fs::path executable = fs::read_symlink("/proc/self/exe", error);
    if (!error) executableDirectory = executable.parent_path();
  }
  if (executableDirectory.empty()) executableDirectory = fs::current_path() / "bin";
  // 生产程序位于 <项目>/bin，测试程序位于 <项目>/build/tests。两者都只读
  // 项目根目录的唯一 config.yaml，不再向 build 复制第二份配置。
  const fs::path projectRoot = executableDirectory.filename() == "tests"
      ? executableDirectory.parent_path().parent_path()
      : executableDirectory.parent_path();
  const fs::path projectConfig = projectRoot / "config.yaml";
  std::error_code error;
  if (fs::is_regular_file(projectConfig, error)) return fs::weakly_canonical(projectConfig, error);
  return projectConfig.lexically_normal();
}

PipelineSettings SettingsCodec::defaults() {
  PipelineSettings settings;
  QString error;
  if (!loadFile(defaultConfigPath(), &settings, &error))
    throw std::runtime_error("无法加载默认配置: " + error.toStdString());
  // 安全约束：无论配置保存了什么，程序首次构造始终回到 CPU；GPU 必须在本次 UI 会话手选。
  settings.inference.backend = DeviceBackend::Cpu;
  return settings;
}

QJsonObject SettingsCodec::toJson(const PipelineSettings& settings) {
  QJsonObject root;
  root.insert(QStringLiteral("schema_version"), 9);
  root.insert(QStringLiteral("run_dataset_stage"), settings.runDatasetStage);
  root.insert(QStringLiteral("run_inference_stage"), settings.runInferenceStage);
  root.insert(QStringLiteral("run_refine_stage"), settings.runRefineStage);

  QJsonObject dataset;
  dataset.insert(QStringLiteral("max_workers"), settings.dataset.maxWorkers);
  dataset.insert(QStringLiteral("max_sweeps"), settings.dataset.maxSweeps);
  dataset.insert(QStringLiteral("image_sampling_stride"), settings.dataset.imageSamplingStride);
  dataset.insert(QStringLiteral("lidar_sync_tolerance_ns"), static_cast<double>(settings.dataset.lidarSyncToleranceNs));
  dataset.insert(QStringLiteral("camera_sync_tolerance_ns"), static_cast<double>(settings.dataset.cameraSyncToleranceNs));
  dataset.insert(QStringLiteral("imu_sync_tolerance_ns"), static_cast<double>(settings.dataset.imuSyncToleranceNs));
  dataset.insert(QStringLiteral("merge_lidars"), settings.dataset.mergeLidars);
  dataset.insert(QStringLiteral("copy_cameras"), settings.dataset.copyCameras);
  dataset.insert(QStringLiteral("save_ros2_mcap"), settings.dataset.saveRos2Mcap);
  dataset.insert(QStringLiteral("smooth_navigation_trajectory"), settings.dataset.smoothNavigationTrajectory);
  dataset.insert(QStringLiteral("destructive_source_cleanup"), settings.dataset.destructiveSourceCleanup);
  dataset.insert(QStringLiteral("skip_completed"), settings.dataset.skipCompleted);
  QJsonArray boxes;
  for (const AxisAlignedBox& box : settings.dataset.truckRemovalBoxes) {
    boxes.append(QJsonObject{{QStringLiteral("name"), box.name},
                             {QStringLiteral("minimum"), floatArray(box.minimum)},
                             {QStringLiteral("maximum"), floatArray(box.maximum)}});
  }
  dataset.insert(QStringLiteral("truck_removal_boxes"), boxes);
  root.insert(QStringLiteral("dataset"), dataset);

  QJsonObject inference;
  inference.insert(QStringLiteral("backend"), settings.inference.backend == DeviceBackend::Gpu ? "gpu" : "cpu");
  inference.insert(QStringLiteral("cpu_threads"), settings.inference.cpuThreads);
  inference.insert(QStringLiteral("inter_op_threads"), settings.inference.interOpThreads);
  inference.insert(QStringLiteral("parallel_execution"), settings.inference.parallelExecution);
  inference.insert(QStringLiteral("load_dim"), settings.inference.loadDim);
  inference.insert(QStringLiteral("use_dim"), settings.inference.useDim);
  inference.insert(QStringLiteral("max_points_per_voxel"), settings.inference.maxPointsPerVoxel);
  inference.insert(QStringLiteral("max_voxels"), settings.inference.maxVoxels);
  inference.insert(QStringLiteral("point_cloud_range"), floatArray(settings.inference.pointCloudRange));
  inference.insert(QStringLiteral("post_center_range"), floatArray(settings.inference.postCenterRange));
  inference.insert(QStringLiteral("voxel_size"), floatArray(settings.inference.voxelSize));
  inference.insert(QStringLiteral("output_size_factor"), settings.inference.outputSizeFactor);
  inference.insert(QStringLiteral("score_threshold"), settings.inference.scoreThreshold);
  inference.insert(QStringLiteral("nms_iou_threshold"), settings.inference.nmsIouThreshold);
  inference.insert(QStringLiteral("nms_pre_max"), settings.inference.nmsPreMax);
  inference.insert(QStringLiteral("nms_post_max"), settings.inference.nmsPostMax);
  inference.insert(QStringLiteral("save_detections"), settings.inference.saveDetections);
  inference.insert(QStringLiteral("save_occupancy"), settings.inference.saveOccupancy);
  inference.insert(QStringLiteral("save_semantic_pcd"), settings.inference.saveSemanticPcd);
  inference.insert(QStringLiteral("save_png"), settings.inference.savePng);
  inference.insert(QStringLiteral("pcd_overlay_mode"), settings.inference.pcdOverlayMode);
  inference.insert(QStringLiteral("occupancy_range"), floatArray(settings.inference.occupancyRange));
  inference.insert(QStringLiteral("occupancy_voxel_size"), floatArray(settings.inference.occupancyVoxelSize));
  root.insert(QStringLiteral("inference"), inference);

  QJsonObject refine;
  refine.insert(QStringLiteral("low_region_group_enabled"), settings.refine.lowRegionGroupEnabled);
  refine.insert(QStringLiteral("slope_restore_group_enabled"), settings.refine.slopeRestoreGroupEnabled);
  refine.insert(QStringLiteral("green_sampling_group_enabled"), settings.refine.greenSamplingGroupEnabled);
  refine.insert(QStringLiteral("red_sampling_group_enabled"), settings.refine.redSamplingGroupEnabled);
  refine.insert(QStringLiteral("box_filter_group_enabled"), settings.refine.boxFilterGroupEnabled);
  refine.insert(QStringLiteral("output_filter_group_enabled"), settings.refine.outputFilterGroupEnabled);
  refine.insert(QStringLiteral("mode"), settings.refine.mode);
  refine.insert(QStringLiteral("grid_size"), settings.refine.gridSize);
  refine.insert(QStringLiteral("dilate_cells"), settings.refine.dilateCells);
  refine.insert(QStringLiteral("area_threshold_cells"), settings.refine.areaThresholdCells);
  refine.insert(QStringLiteral("height_threshold"), settings.refine.heightThreshold);
  refine.insert(QStringLiteral("height_statistic"), settings.refine.heightStatistic);
  refine.insert(QStringLiteral("connectivity"), settings.refine.connectivity);
  QJsonArray unfreeLabels;
  for (const int label : settings.refine.unfreeLabels) unfreeLabels.append(label);
  refine.insert(QStringLiteral("unfree_labels"), unfreeLabels);
  refine.insert(QStringLiteral("use_red_color_as_unfree"), settings.refine.useRedColorAsUnfree);
  refine.insert(QStringLiteral("corrected_label"), settings.refine.correctedLabel);
  refine.insert(QStringLiteral("corrected_rgb"), floatArray(settings.refine.correctedRgb));
  refine.insert(QStringLiteral("restore_cell_size"), settings.refine.restoreCellSize);
  refine.insert(QStringLiteral("restore_z_range"), settings.refine.restoreZRange);
  refine.insert(QStringLiteral("green_voxel_size"), settings.refine.greenVoxelSize);
  refine.insert(QStringLiteral("green_voxel_scope"), settings.refine.greenVoxelScope);
  refine.insert(QStringLiteral("red_voxel_size"), settings.refine.redVoxelSize);
  refine.insert(QStringLiteral("remove_detection_box_points"), settings.refine.removeDetectionBoxPoints);
  refine.insert(QStringLiteral("detection_box_margin"), settings.refine.detectionBoxMargin);
  refine.insert(QStringLiteral("detection_box_xy_expand"), settings.refine.detectionBoxXyExpand);
  refine.insert(QStringLiteral("filter_cone_boxes"), settings.refine.filterConeBoxes);
  refine.insert(QStringLiteral("cone_upper_point_threshold"), settings.refine.coneUpperPointThreshold);
  refine.insert(QStringLiteral("cone_score_threshold"), settings.refine.coneScoreThreshold);
  refine.insert(QStringLiteral("keep_by_occupancy_and_boxes"), settings.refine.keepByOccupancyAndBoxes);
  refine.insert(QStringLiteral("crop_enabled"), settings.refine.cropEnabled);
  refine.insert(QStringLiteral("crop_forward"), settings.refine.cropForward);
  refine.insert(QStringLiteral("crop_backward"), settings.refine.cropBackward);
  refine.insert(QStringLiteral("crop_width"), settings.refine.cropWidth);
  refine.insert(QStringLiteral("skip_existing"), settings.refine.skipExisting);
  root.insert(QStringLiteral("refine"), refine);

  QJsonObject merge;
  merge.insert(QStringLiteral("enabled"), settings.merge.enabled);
  merge.insert(QStringLiteral("quaternion_order"), settings.merge.quaternionOrder);
  merge.insert(QStringLiteral("pose_direction"), settings.merge.poseDirection);
  merge.insert(QStringLiteral("relative_to_first"), settings.merge.relativeToFirst);
  merge.insert(QStringLiteral("max_pose_difference_ns"), static_cast<double>(settings.merge.maxPoseDifferenceNs));
  root.insert(QStringLiteral("merge"), merge);

  QJsonObject globalRefine;
  globalRefine.insert(QStringLiteral("manual_box_group_enabled"), settings.globalRefine.manualBoxGroupEnabled);
  globalRefine.insert(QStringLiteral("red_filter_group_enabled"), settings.globalRefine.redFilterGroupEnabled);
  globalRefine.insert(QStringLiteral("yellow_filter_group_enabled"), settings.globalRefine.yellowFilterGroupEnabled);
  globalRefine.insert(QStringLiteral("green_filter_group_enabled"), settings.globalRefine.greenFilterGroupEnabled);
  globalRefine.insert(QStringLiteral("red_remove_green_in_kept_regions"), settings.globalRefine.redRemoveGreenInKeptRegions);
  globalRefine.insert(QStringLiteral("red_cluster_radius"), settings.globalRefine.redClusterRadius);
  globalRefine.insert(QStringLiteral("red_delete_below_points"), settings.globalRefine.redDeleteBelowPoints);
  globalRefine.insert(QStringLiteral("red_region_cell_size"), settings.globalRefine.redRegionCellSize);
  globalRefine.insert(QStringLiteral("red_region_dilation_cells"), settings.globalRefine.redRegionDilationCells);
  globalRefine.insert(QStringLiteral("box_filter_group_enabled"), settings.globalRefine.boxFilterGroupEnabled);
  globalRefine.insert(QStringLiteral("detection_box_margin"), settings.globalRefine.detectionBoxMargin);
  globalRefine.insert(QStringLiteral("detection_box_xy_expand"), settings.globalRefine.detectionBoxXyExpand);
  globalRefine.insert(QStringLiteral("filter_cone_boxes"), settings.globalRefine.filterConeBoxes);
  globalRefine.insert(QStringLiteral("cone_score_threshold"), settings.globalRefine.coneScoreThreshold);
  globalRefine.insert(QStringLiteral("cone_minimum_points"), settings.globalRefine.coneMinimumPoints);
  globalRefine.insert(QStringLiteral("filter_warning_sign_boxes"), settings.globalRefine.filterWarningSignBoxes);
  globalRefine.insert(QStringLiteral("warning_sign_score_threshold"), settings.globalRefine.warningSignScoreThreshold);
  globalRefine.insert(QStringLiteral("warning_sign_minimum_points"), settings.globalRefine.warningSignMinimumPoints);
  globalRefine.insert(QStringLiteral("filter_stone_boxes"), settings.globalRefine.filterStoneBoxes);
  globalRefine.insert(QStringLiteral("stone_score_threshold"), settings.globalRefine.stoneScoreThreshold);
  globalRefine.insert(QStringLiteral("stone_minimum_points"), settings.globalRefine.stoneMinimumPoints);
  globalRefine.insert(QStringLiteral("false_positive_filter_enabled"), settings.globalRefine.falsePositiveFilterEnabled);
  globalRefine.insert(QStringLiteral("false_positive_cluster_radius"), settings.globalRefine.falsePositiveClusterRadius);
  globalRefine.insert(QStringLiteral("false_positive_minimum_boxes"), settings.globalRefine.falsePositiveMinimumBoxes);
  globalRefine.insert(QStringLiteral("yellow_cluster_radius"), settings.globalRefine.yellowClusterRadius);
  globalRefine.insert(QStringLiteral("yellow_delete_below_points"), settings.globalRefine.yellowDeleteBelowPoints);
  globalRefine.insert(QStringLiteral("green_grid_size"), settings.globalRefine.greenGridSize);
  globalRefine.insert(QStringLiteral("green_z_span_threshold"), settings.globalRefine.greenZSpanThreshold);
  globalRefine.insert(QStringLiteral("green_remove_above_minimum"), settings.globalRefine.greenRemoveAboveMinimum);
  globalRefine.insert(QStringLiteral("display_point_size"), settings.globalRefine.displayPointSize);
  root.insert(QStringLiteral("global_refine"), globalRefine);
  return root;
}

PipelineSettings SettingsCodec::fromJson(const QJsonObject& root, QString* error) {
  PipelineSettings settings;
  settings.runDatasetStage = root.value(QStringLiteral("run_dataset_stage")).toBool(settings.runDatasetStage);
  settings.runInferenceStage = root.value(QStringLiteral("run_inference_stage")).toBool(settings.runInferenceStage);
  settings.runRefineStage = root.value(QStringLiteral("run_refine_stage")).toBool(settings.runRefineStage);
  const QJsonObject dataset = root.value(QStringLiteral("dataset")).toObject();
  settings.dataset.maxWorkers = dataset.value(QStringLiteral("max_workers")).toInt(settings.dataset.maxWorkers);
  settings.dataset.maxSweeps = dataset.value(QStringLiteral("max_sweeps")).toInt(settings.dataset.maxSweeps);
  settings.dataset.imageSamplingStride = dataset.value(QStringLiteral("image_sampling_stride"))
                                             .toInt(settings.dataset.imageSamplingStride);
  settings.dataset.lidarSyncToleranceNs = static_cast<std::int64_t>(dataset.value(QStringLiteral("lidar_sync_tolerance_ns")).toDouble(settings.dataset.lidarSyncToleranceNs));
  settings.dataset.cameraSyncToleranceNs = static_cast<std::int64_t>(dataset.value(QStringLiteral("camera_sync_tolerance_ns")).toDouble(settings.dataset.cameraSyncToleranceNs));
  settings.dataset.imuSyncToleranceNs = static_cast<std::int64_t>(dataset.value(QStringLiteral("imu_sync_tolerance_ns")).toDouble(settings.dataset.imuSyncToleranceNs));
  settings.dataset.mergeLidars = dataset.value(QStringLiteral("merge_lidars")).toBool(settings.dataset.mergeLidars);
  settings.dataset.copyCameras = dataset.value(QStringLiteral("copy_cameras")).toBool(settings.dataset.copyCameras);
  settings.dataset.saveRos2Mcap = dataset.value(QStringLiteral("save_ros2_mcap"))
                                      .toBool(settings.dataset.saveRos2Mcap);
  settings.dataset.smoothNavigationTrajectory =
      dataset.value(QStringLiteral("smooth_navigation_trajectory"))
          .toBool(settings.dataset.smoothNavigationTrajectory);
  settings.dataset.destructiveSourceCleanup = dataset.value(QStringLiteral("destructive_source_cleanup")).toBool(settings.dataset.destructiveSourceCleanup);
  settings.dataset.skipCompleted = dataset.value(QStringLiteral("skip_completed")).toBool(settings.dataset.skipCompleted);
  const QJsonArray configuredBoxes = dataset.value(QStringLiteral("truck_removal_boxes")).toArray();
  if (!configuredBoxes.isEmpty()) {
    std::vector<AxisAlignedBox> boxes;
    for (const QJsonValue& value : configuredBoxes) {
      const QJsonObject object = value.toObject();
      AxisAlignedBox box;
      box.name = object.value(QStringLiteral("name")).toString(QStringLiteral("未命名区域"));
      readArray(object, QStringLiteral("minimum"), &box.minimum);
      readArray(object, QStringLiteral("maximum"), &box.maximum);
      if (box.minimum[0] > box.maximum[0] || box.minimum[1] > box.maximum[1] ||
          box.minimum[2] > box.maximum[2]) {
        if (error) *error = QStringLiteral("去车身包围盒 minimum 不能大于 maximum：%1").arg(box.name);
        return settings;
      }
      boxes.push_back(std::move(box));
    }
    settings.dataset.truckRemovalBoxes = std::move(boxes);
  }

  const QJsonObject inference = root.value(QStringLiteral("inference")).toObject();
  settings.inference.backend = inference.value(QStringLiteral("backend")).toString() == QStringLiteral("gpu")
                                   ? DeviceBackend::Gpu : DeviceBackend::Cpu;
  settings.inference.cpuThreads = inference.value(QStringLiteral("cpu_threads")).toInt(settings.inference.cpuThreads);
  settings.inference.interOpThreads = inference.value(QStringLiteral("inter_op_threads")).toInt(settings.inference.interOpThreads);
  settings.inference.parallelExecution = inference.value(QStringLiteral("parallel_execution")).toBool(settings.inference.parallelExecution);
  settings.inference.loadDim = inference.value(QStringLiteral("load_dim")).toInt(settings.inference.loadDim);
  settings.inference.useDim = inference.value(QStringLiteral("use_dim")).toInt(settings.inference.useDim);
  settings.inference.maxPointsPerVoxel = inference.value(QStringLiteral("max_points_per_voxel")).toInt(settings.inference.maxPointsPerVoxel);
  settings.inference.maxVoxels = inference.value(QStringLiteral("max_voxels")).toInt(settings.inference.maxVoxels);
  readArray(inference, QStringLiteral("point_cloud_range"), &settings.inference.pointCloudRange);
  readArray(inference, QStringLiteral("post_center_range"), &settings.inference.postCenterRange);
  readArray(inference, QStringLiteral("voxel_size"), &settings.inference.voxelSize);
  settings.inference.outputSizeFactor = inference.value(QStringLiteral("output_size_factor")).toInt(settings.inference.outputSizeFactor);
  settings.inference.scoreThreshold = static_cast<float>(inference.value(QStringLiteral("score_threshold")).toDouble(settings.inference.scoreThreshold));
  settings.inference.nmsIouThreshold = static_cast<float>(inference.value(QStringLiteral("nms_iou_threshold")).toDouble(settings.inference.nmsIouThreshold));
  settings.inference.nmsPreMax = inference.value(QStringLiteral("nms_pre_max")).toInt(settings.inference.nmsPreMax);
  settings.inference.nmsPostMax = inference.value(QStringLiteral("nms_post_max")).toInt(settings.inference.nmsPostMax);
  settings.inference.saveDetections = inference.value(QStringLiteral("save_detections")).toBool(settings.inference.saveDetections);
  settings.inference.saveOccupancy = inference.value(QStringLiteral("save_occupancy")).toBool(settings.inference.saveOccupancy);
  settings.inference.saveSemanticPcd = inference.value(QStringLiteral("save_semantic_pcd")).toBool(settings.inference.saveSemanticPcd);
  settings.inference.savePng = inference.value(QStringLiteral("save_png")).toBool(settings.inference.savePng);
  settings.inference.pcdOverlayMode = inference.value(QStringLiteral("pcd_overlay_mode")).toBool(settings.inference.pcdOverlayMode);
  readArray(inference, QStringLiteral("occupancy_range"), &settings.inference.occupancyRange);
  readArray(inference, QStringLiteral("occupancy_voxel_size"), &settings.inference.occupancyVoxelSize);

  const QJsonObject refine = root.value(QStringLiteral("refine")).toObject();
#define READ_FLOAT(member, key) settings.refine.member = static_cast<float>(refine.value(QStringLiteral(key)).toDouble(settings.refine.member))
#define READ_INT(member, key) settings.refine.member = refine.value(QStringLiteral(key)).toInt(settings.refine.member)
#define READ_BOOL(member, key) settings.refine.member = refine.value(QStringLiteral(key)).toBool(settings.refine.member)
  READ_BOOL(lowRegionGroupEnabled, "low_region_group_enabled");
  READ_BOOL(slopeRestoreGroupEnabled, "slope_restore_group_enabled");
  READ_BOOL(greenSamplingGroupEnabled, "green_sampling_group_enabled");
  settings.refine.redSamplingGroupEnabled = refine.contains(QStringLiteral("red_sampling_group_enabled"))
      ? refine.value(QStringLiteral("red_sampling_group_enabled")).toBool()
      : true;
  READ_BOOL(boxFilterGroupEnabled, "box_filter_group_enabled");
  READ_BOOL(outputFilterGroupEnabled, "output_filter_group_enabled");
  settings.refine.mode = refine.value(QStringLiteral("mode")).toString(settings.refine.mode);
  READ_FLOAT(gridSize, "grid_size"); READ_INT(dilateCells, "dilate_cells");
  READ_INT(areaThresholdCells, "area_threshold_cells"); READ_FLOAT(heightThreshold, "height_threshold");
  settings.refine.heightStatistic = refine.value(QStringLiteral("height_statistic")).toString(settings.refine.heightStatistic);
  READ_INT(connectivity, "connectivity"); READ_BOOL(useRedColorAsUnfree, "use_red_color_as_unfree");
  const QJsonArray unfreeLabels = refine.value(QStringLiteral("unfree_labels")).toArray();
  if (!unfreeLabels.isEmpty()) {
    settings.refine.unfreeLabels.clear();
    for (const QJsonValue& label : unfreeLabels) settings.refine.unfreeLabels.push_back(label.toInt());
  }
  READ_INT(correctedLabel, "corrected_label"); readArray(refine, QStringLiteral("corrected_rgb"), &settings.refine.correctedRgb);
  READ_FLOAT(restoreCellSize, "restore_cell_size"); READ_FLOAT(restoreZRange, "restore_z_range");
  settings.refine.greenVoxelSize = refine.value(QStringLiteral("green_voxel_size")).toDouble(settings.refine.greenVoxelSize);
  settings.refine.greenVoxelScope = refine.value(QStringLiteral("green_voxel_scope")).toString(settings.refine.greenVoxelScope);
  settings.refine.greenVoxelScope = settings.refine.greenVoxelScope.compare(QStringLiteral("off"), Qt::CaseInsensitive) == 0
      ? QStringLiteral("off")
      : QStringLiteral("local");
  settings.refine.redVoxelSize = refine.value(QStringLiteral("red_voxel_size")).toDouble(0.2);
  READ_BOOL(removeDetectionBoxPoints, "remove_detection_box_points"); READ_FLOAT(detectionBoxMargin, "detection_box_margin");
  READ_FLOAT(detectionBoxXyExpand, "detection_box_xy_expand"); READ_BOOL(filterConeBoxes, "filter_cone_boxes");
  READ_INT(coneUpperPointThreshold, "cone_upper_point_threshold"); READ_FLOAT(coneScoreThreshold, "cone_score_threshold");
  READ_BOOL(keepByOccupancyAndBoxes, "keep_by_occupancy_and_boxes"); READ_BOOL(cropEnabled, "crop_enabled");
  READ_FLOAT(cropForward, "crop_forward"); READ_FLOAT(cropBackward, "crop_backward"); READ_FLOAT(cropWidth, "crop_width");
  READ_BOOL(skipExisting, "skip_existing");
#undef READ_FLOAT
#undef READ_INT
#undef READ_BOOL

  const QJsonObject merge = root.value(QStringLiteral("merge")).toObject();
  settings.merge.enabled = merge.value(QStringLiteral("enabled")).toBool(settings.merge.enabled);
  settings.merge.quaternionOrder = merge.value(QStringLiteral("quaternion_order")).toString(settings.merge.quaternionOrder);
  settings.merge.poseDirection = merge.value(QStringLiteral("pose_direction")).toString(settings.merge.poseDirection);
  settings.merge.relativeToFirst = merge.value(QStringLiteral("relative_to_first")).toBool(settings.merge.relativeToFirst);
  settings.merge.maxPoseDifferenceNs = static_cast<std::int64_t>(merge.value(QStringLiteral("max_pose_difference_ns")).toDouble(settings.merge.maxPoseDifferenceNs));

  const QJsonObject globalRefine = root.value(QStringLiteral("global_refine")).toObject();
  settings.globalRefine.manualBoxGroupEnabled = globalRefine.value(QStringLiteral("manual_box_group_enabled")).toBool(settings.globalRefine.manualBoxGroupEnabled);
  settings.globalRefine.redFilterGroupEnabled = globalRefine.value(QStringLiteral("red_filter_group_enabled")).toBool(settings.globalRefine.redFilterGroupEnabled);
  settings.globalRefine.yellowFilterGroupEnabled = globalRefine.value(QStringLiteral("yellow_filter_group_enabled")).toBool(settings.globalRefine.yellowFilterGroupEnabled);
  settings.globalRefine.greenFilterGroupEnabled = globalRefine.value(QStringLiteral("green_filter_group_enabled")).toBool(settings.globalRefine.greenFilterGroupEnabled);
#define READ_GLOBAL_FLOAT(member, key) settings.globalRefine.member = static_cast<float>(globalRefine.value(QStringLiteral(key)).toDouble(settings.globalRefine.member))
#define READ_GLOBAL_INT(member, key) settings.globalRefine.member = globalRefine.value(QStringLiteral(key)).toInt(settings.globalRefine.member)
#define READ_GLOBAL_BOOL(member, key) settings.globalRefine.member = globalRefine.value(QStringLiteral(key)).toBool(settings.globalRefine.member)
  READ_GLOBAL_BOOL(redRemoveGreenInKeptRegions, "red_remove_green_in_kept_regions");
  READ_GLOBAL_FLOAT(redClusterRadius, "red_cluster_radius");
  READ_GLOBAL_INT(redDeleteBelowPoints, "red_delete_below_points");
  READ_GLOBAL_FLOAT(redRegionCellSize, "red_region_cell_size");
  READ_GLOBAL_INT(redRegionDilationCells, "red_region_dilation_cells");
  READ_GLOBAL_BOOL(boxFilterGroupEnabled, "box_filter_group_enabled");
  READ_GLOBAL_FLOAT(detectionBoxMargin, "detection_box_margin");
  READ_GLOBAL_FLOAT(detectionBoxXyExpand, "detection_box_xy_expand");
  READ_GLOBAL_BOOL(filterConeBoxes, "filter_cone_boxes");
  READ_GLOBAL_FLOAT(coneScoreThreshold, "cone_score_threshold");
  READ_GLOBAL_INT(coneMinimumPoints, "cone_minimum_points");
  READ_GLOBAL_BOOL(filterWarningSignBoxes, "filter_warning_sign_boxes");
  READ_GLOBAL_FLOAT(warningSignScoreThreshold, "warning_sign_score_threshold");
  READ_GLOBAL_INT(warningSignMinimumPoints, "warning_sign_minimum_points");
  READ_GLOBAL_BOOL(filterStoneBoxes, "filter_stone_boxes");
  READ_GLOBAL_FLOAT(stoneScoreThreshold, "stone_score_threshold");
  READ_GLOBAL_INT(stoneMinimumPoints, "stone_minimum_points");
  settings.globalRefine.falsePositiveFilterEnabled = false;
  READ_GLOBAL_BOOL(falsePositiveFilterEnabled, "false_positive_filter_enabled");
  READ_GLOBAL_FLOAT(falsePositiveClusterRadius, "false_positive_cluster_radius");
  READ_GLOBAL_INT(falsePositiveMinimumBoxes, "false_positive_minimum_boxes");
  if (settings.globalRefine.falsePositiveClusterRadius <= 0.0F) settings.globalRefine.falsePositiveClusterRadius = 1.0F;
  if (settings.globalRefine.falsePositiveMinimumBoxes <= 0) settings.globalRefine.falsePositiveMinimumBoxes = 3;
  READ_GLOBAL_FLOAT(yellowClusterRadius, "yellow_cluster_radius");
  READ_GLOBAL_INT(yellowDeleteBelowPoints, "yellow_delete_below_points");
  READ_GLOBAL_FLOAT(greenGridSize, "green_grid_size");
  READ_GLOBAL_FLOAT(greenZSpanThreshold, "green_z_span_threshold");
  READ_GLOBAL_FLOAT(greenRemoveAboveMinimum, "green_remove_above_minimum");
  READ_GLOBAL_FLOAT(displayPointSize, "display_point_size");
#undef READ_GLOBAL_FLOAT
#undef READ_GLOBAL_INT
#undef READ_GLOBAL_BOOL

  if (settings.inference.backend == DeviceBackend::Gpu) {
    // 配置文件可以记住用户的显式选择，但默认构造永远是 CPU。
  }
  if (settings.dataset.maxWorkers <= 0 || settings.dataset.maxSweeps <= 0 ||
      settings.dataset.imageSamplingStride <= 0 ||
      settings.inference.loadDim < settings.inference.useDim || settings.refine.gridSize <= 0.0F ||
      settings.refine.greenVoxelSize < 0.0 || settings.refine.redVoxelSize < 0.0 ||
      settings.globalRefine.redClusterRadius <= 0.0F ||
      settings.globalRefine.redDeleteBelowPoints < 0 || settings.globalRefine.redRegionCellSize <= 0.0F ||
      settings.globalRefine.redRegionDilationCells < 0 || settings.globalRefine.redRegionDilationCells > 64 ||
      settings.globalRefine.detectionBoxMargin < 0.0F || settings.globalRefine.detectionBoxXyExpand < 0.0F ||
      settings.globalRefine.coneScoreThreshold < 0.0F || settings.globalRefine.coneScoreThreshold > 1.0F ||
      settings.globalRefine.warningSignScoreThreshold < 0.0F || settings.globalRefine.warningSignScoreThreshold > 1.0F ||
      settings.globalRefine.stoneScoreThreshold < 0.0F || settings.globalRefine.stoneScoreThreshold > 1.0F ||
      settings.globalRefine.coneMinimumPoints < 0 || settings.globalRefine.warningSignMinimumPoints < 0 ||
      settings.globalRefine.stoneMinimumPoints < 0 ||
      settings.globalRefine.falsePositiveClusterRadius <= 0.0F ||
      settings.globalRefine.falsePositiveMinimumBoxes < 1 ||
      settings.globalRefine.yellowClusterRadius <= 0.0F || settings.globalRefine.yellowDeleteBelowPoints < 0 ||
      settings.globalRefine.greenGridSize <= 0.0F || settings.globalRefine.greenZSpanThreshold < 0.0F ||
      settings.globalRefine.greenRemoveAboveMinimum < 0.0F) {
    if (error) *error = QStringLiteral("配置参数越界：请检查线程数、抽帧步长、点维数和网格尺寸。");
    return settings;
  }
  return settings;
}

bool SettingsCodec::loadFile(const fs::path& path, PipelineSettings* settings, QString* error) {
  try {
    const YAML::Node root = YAML::LoadFile(path.string());
    QJsonValue converted = yamlToJson(root);
    if (!converted.isObject()) throw std::runtime_error("配置根节点必须是对象");
    QJsonObject object = converted.toObject();
    const QJsonObject pipeline = object.value(QStringLiteral("pipeline")).toObject();
    for (const QString& key : {QStringLiteral("run_dataset_stage"),
                               QStringLiteral("run_inference_stage"),
                               QStringLiteral("run_refine_stage")})
      if (pipeline.contains(key)) object.insert(key, pipeline.value(key));
    if (error) error->clear();
    *settings = fromJson(object, error);
    return error == nullptr || error->isEmpty();
  } catch (const std::exception& exception) {
    if (error) *error = QString::fromUtf8(exception.what());
    return false;
  }
}

bool SettingsCodec::saveFile(const fs::path& path, const PipelineSettings& settings, QString* error) {
  QFile source(QString::fromStdString(path.string()));
  if (!source.open(QIODevice::ReadOnly | QIODevice::Text)) {
    if (error) *error = source.errorString();
    return false;
  }
  QStringList lines = QString::fromUtf8(source.readAll()).split('\n');
  source.close();
  const QJsonObject values = toJson(settings);
  QString section;
  const QRegularExpression sectionPattern(QStringLiteral("^([A-Za-z_][A-Za-z0-9_]*)\\s*:\\s*(?:#.*)?$"));
  const QRegularExpression valuePattern(QStringLiteral("^(  )([A-Za-z_][A-Za-z0-9_]*)\\s*:.*$"));
  for (QString& line : lines) {
    const auto sectionMatch = sectionPattern.match(line);
    if (sectionMatch.hasMatch()) {
      section = sectionMatch.captured(1);
      continue;
    }
    const auto valueMatch = valuePattern.match(line);
    if (!valueMatch.hasMatch()) continue;
    const QString key = valueMatch.captured(2);
    QJsonValue value;
    if (section == QStringLiteral("pipeline")) value = values.value(key);
    else value = values.value(section).toObject().value(key);
    if (!value.isUndefined()) line = QStringLiteral("  %1: %2").arg(key, jsonScalar(value));
  }
  const auto ensureSectionKeys = [&](const QString& targetSection, const QStringList& keys) {
    int sectionStart = -1;
    int sectionEnd = lines.size();
    QString activeSection;
    for (int index = 0; index < lines.size(); ++index) {
      const auto sectionMatch = sectionPattern.match(lines.at(index));
      if (!sectionMatch.hasMatch()) continue;
      if (sectionStart >= 0 && activeSection == targetSection) {
        sectionEnd = index;
        break;
      }
      activeSection = sectionMatch.captured(1);
      if (activeSection == targetSection) {
        sectionStart = index;
        sectionEnd = lines.size();
      }
    }
    if (sectionStart < 0) return;
    QStringList presentKeys;
    for (int index = sectionStart + 1; index < sectionEnd; ++index) {
      const auto valueMatch = valuePattern.match(lines.at(index));
      if (valueMatch.hasMatch()) presentKeys.append(valueMatch.captured(2));
    }
    const QJsonObject sectionValues = values.value(targetSection).toObject();
    QStringList additions;
    for (const QString& key : keys) {
      if (presentKeys.contains(key)) continue;
      const QJsonValue value = sectionValues.value(key);
      if (!value.isUndefined()) additions.append(QStringLiteral("  %1: %2").arg(key, jsonScalar(value)));
    }
    if (additions.isEmpty()) return;
    int insertAt = sectionEnd;
    while (insertAt > sectionStart + 1 && lines.at(insertAt - 1).trimmed().isEmpty()) --insertAt;
    for (int index = additions.size() - 1; index >= 0; --index) lines.insert(insertAt, additions.at(index));
  };
  ensureSectionKeys(QStringLiteral("global_refine"), QStringList{
      QStringLiteral("false_positive_filter_enabled"),
      QStringLiteral("false_positive_cluster_radius"),
      QStringLiteral("false_positive_minimum_boxes")});
  ensureSectionKeys(QStringLiteral("refine"), QStringList{
      QStringLiteral("red_sampling_group_enabled"),
      QStringLiteral("red_voxel_size")});
  ensureSectionKeys(QStringLiteral("dataset"), QStringList{
      QStringLiteral("image_sampling_stride"),
      QStringLiteral("save_ros2_mcap"),
      QStringLiteral("smooth_navigation_trajectory")});

  QSaveFile file(QString::fromStdString(path.string()));
  if (!file.open(QIODevice::WriteOnly)) {
    if (error) *error = file.errorString();
    return false;
  }
  file.write(lines.join('\n').toUtf8());
  if (!file.commit()) {
    if (error) *error = file.errorString();
    return false;
  }
  return true;
}

}  // namespace groundextractor
