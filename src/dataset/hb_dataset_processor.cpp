#include "groundextractor/dataset/hb_dataset_processor.hpp"

#include "groundextractor/calibration/lidar_imu_calibration.hpp"
#include "groundextractor/core/navigation_trajectory_smoother.hpp"

#include "groundextractor/io/input_catalog.hpp"
#include "groundextractor/io/point_cloud_io.hpp"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>

#include <Eigen/Core>

#include <algorithm>
#include <charconv>
#include <fstream>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>

namespace groundextractor {
namespace {

const std::map<std::string, std::string> kCameraNames{
    {"71", "CAMERA_FRONT_MIDDLE"}, {"72", "CAMERA_FRONT_EYE"},
    {"74", "CAMERA_LEFT_FRONT"}, {"73", "CAMERA_LEFT_BACK"},
    {"75", "CAMERA_RIGHT_BACK"}, {"76", "CAMERA_RIGHT_FRONT"},
    {"77", "CAMERA_BACK_EYE"}};
const std::vector<std::string> kStandardCameras{
    "CAMERA_BACK_EYE", "CAMERA_FRONT_EYE", "CAMERA_FRONT_MIDDLE", "CAMERA_LEFT_BACK",
    "CAMERA_LEFT_FRONT", "CAMERA_RIGHT_BACK", "CAMERA_RIGHT_FRONT"};

std::vector<std::string> split(const std::string& text, char separator) {
  std::vector<std::string> parts;
  std::stringstream stream(text);
  for (std::string part; std::getline(stream, part, separator);) parts.push_back(part);
  return parts;
}

std::int64_t integer(const std::string& text) {
  std::int64_t value{};
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
  if (error != std::errc{} || end != text.data() + text.size()) throw std::runtime_error("时间戳格式错误: " + text);
  return value;
}

void log(const DatasetCallbacks& callbacks, const QString& message) {
  if (callbacks.log) callbacks.log(message);
}

template <typename T, typename Timestamp>
const T* nearest(const std::vector<T>& values, std::int64_t target, std::int64_t tolerance,
                 Timestamp timestamp) {
  if (values.empty()) return nullptr;
  const auto position = std::lower_bound(values.begin(), values.end(), target,
                                         [&](const T& value, std::int64_t time) { return timestamp(value) < time; });
  const T* best = nullptr;
  if (position == values.begin()) best = &*position;
  else if (position == values.end()) best = &values.back();
  else {
    const T& previous = *(position - 1);
    best = target - timestamp(previous) <= timestamp(*position) - target ? &previous : &*position;
  }
  return std::llabs(timestamp(*best) - target) <= tolerance ? best : nullptr;
}

QJsonArray jsonArray(const std::array<double, 3>& values) {
  return {values[0], values[1], values[2]};
}

QJsonArray jsonArray(const std::array<double, 4>& values) {
  return {values[0], values[1], values[2], values[3]};
}

void writeJson(const fs::path& path, const QJsonObject& object) {
  fs::create_directories(path.parent_path());
  QSaveFile output(QString::fromStdString(path.string()));
  if (!output.open(QIODevice::WriteOnly)) throw std::runtime_error(output.errorString().toStdString());
  output.write(QJsonDocument(object).toJson(QJsonDocument::Indented));
  if (!output.commit()) throw std::runtime_error(output.errorString().toStdString());
}

std::string normalizedCameraFileName(const fs::path& source, const std::string& camera) {
  const std::string original = source.filename().string();
  const std::size_t underscore = original.find('_');
  if (underscore != std::string::npos) {
    const std::string prefix = original.substr(0, underscore);
    if (kCameraNames.count(prefix) > 0U) return camera + original.substr(underscore);
  }
  return original;
}

std::vector<fs::path> cameraSourceRoots(const BagDescriptor& bag) {
  std::vector<fs::path> roots{bag.path};
  const std::vector<std::string> perceptionParts = split(bag.path.stem().string(), '_');
  if (perceptionParts.empty() || !fs::is_directory(bag.path.parent_path())) return roots;
  const std::string sequence = perceptionParts.back();
  std::vector<fs::path> exact;
  std::vector<fs::path> fallback;
  for (const fs::directory_entry& entry : fs::directory_iterator(bag.path.parent_path())) {
    if (!entry.is_directory() || entry.path() == bag.path) continue;
    const std::vector<std::string> parts = split(entry.path().stem().string(), '_');
    if (parts.size() < 4U || parts.front() != "Camera" ||
        parts[1] != bag.location || parts[2] != bag.truck) continue;
    fallback.push_back(entry.path());
    if (parts.back() == sequence) exact.push_back(entry.path());
  }
  const std::vector<fs::path>& selected = exact.empty() ? fallback : exact;
  roots.insert(roots.end(), selected.begin(), selected.end());
  return roots;
}

}  // namespace

std::vector<BagDescriptor> HbDatasetProcessor::discoverBags(const std::vector<InputItem>& inputs) {
  std::set<fs::path> paths;
  for (const InputItem& input : inputs) {
    if (InputCatalog::isBagDirectory(input.sourcePath)) {
      paths.insert(input.sourcePath);
      continue;
    }
    if (!input.isDirectory) continue;
    std::error_code error;
    for (fs::recursive_directory_iterator iterator(input.sourcePath, fs::directory_options::skip_permission_denied,
                                                   error), end;
         iterator != end; iterator.increment(error)) {
      if (error) { error.clear(); continue; }
      if (InputCatalog::isBagDirectory(iterator->path())) {
        paths.insert(iterator->path());
        iterator.disable_recursion_pending();
      }
    }
  }
  std::vector<BagDescriptor> bags;
  for (const fs::path& path : paths) {
    const std::vector<std::string> parts = split(path.stem().string(), '_');
    if (parts.size() < 4U) throw std::runtime_error("bag 名称无法提取项目点/车号/场景时间: " + path.string());
    // Camera_*.bag 是 Perception_*.bag 的图像伴随包，不具备四雷达和后轴轨迹，
    // 不能作为独立数据集场景处理；buildStandardDataset 会按车辆和录制序号关联它。
    if (parts.front() == "Camera") continue;
    bags.push_back({path, parts[1], parts[2], parts[parts.size() - 2U]});
  }
  return bags;
}

std::size_t HbDatasetProcessor::sourceFrameCount(const BagDescriptor& bag) {
  std::error_code error;
  for (fs::recursive_directory_iterator iterator(
           bag.path, fs::directory_options::skip_permission_denied, error), end;
       iterator != end; iterator.increment(error)) {
    if (error) { error.clear(); continue; }
    if (!iterator->is_directory() ||
        iterator->path().filename() != "front_lidar") continue;
    std::size_t count = 0U;
    for (const fs::directory_entry& entry : fs::directory_iterator(iterator->path(), error))
      if (!error && entry.is_regular_file() && entry.path().extension() == ".bin") ++count;
    return count;
  }
  return listTimedFiles(bag.path / "bin", ".bin").size();
}

fs::path HbDatasetProcessor::findCalibration(const BagDescriptor& bag, const fs::path& calibrationRoot) {
  // Use the same strict resolver as manual calibration.  In particular, never
  // let a sibling generated sensor-imu calibration masquerade as
  // the immutable four-lidar source calibration.
  return LidarImuCalibration::findSourceFile(bag.path, calibrationRoot);
}

std::vector<HbDatasetProcessor::TimedFile> HbDatasetProcessor::listTimedFiles(
    const fs::path& directory, const std::string& extension) {
  std::vector<TimedFile> files;
  if (!fs::is_directory(directory)) return files;
  for (const fs::directory_entry& entry : fs::directory_iterator(directory)) {
    if (!entry.is_regular_file() || entry.path().extension() != extension) continue;
    std::string timestamp = entry.path().stem().string();
    const std::size_t underscore = timestamp.rfind('_');
    if (underscore != std::string::npos) timestamp = timestamp.substr(underscore + 1U);
    try { files.push_back({integer(timestamp), entry.path()}); } catch (const std::exception&) {}
  }
  std::sort(files.begin(), files.end(), [](const TimedFile& left, const TimedFile& right) {
    return left.timestamp < right.timestamp;
  });
  return files;
}

std::vector<HbDatasetProcessor::ImuPose> HbDatasetProcessor::readImu(
    const fs::path& imuDirectory, bool smoothNavigationTrajectory) {
  fs::path csvPath;
  if (fs::is_directory(imuDirectory)) {
    for (fs::recursive_directory_iterator iterator(imuDirectory), end; iterator != end; ++iterator) {
      if (iterator->is_regular_file() && iterator->path().extension() == ".csv") { csvPath = iterator->path(); break; }
    }
  }
  if (csvPath.empty()) throw std::runtime_error("后轴轨迹目录中没有 CSV: " + imuDirectory.string());
  std::ifstream input(csvPath);
  if (!input) throw std::runtime_error("无法读取后轴轨迹 CSV: " + csvPath.string());
  std::vector<ImuPose> poses;
  // clip_converter 输出列：
  // 0 timestamp_ns；1..4 qx,qy,qz,qw；5..7 tx,ty,tz。
  // 此阶段只解析上游已经融合好的位姿，不读取角速度、加速度、经纬度或轮速，
  // 也不对轨迹做积分、插值或坐标原点转换。
  for (std::string line; std::getline(input, line);) {
    const std::vector<std::string> columns = split(line, ',');
    if (columns.size() < 8U) continue;
    try {
      ImuPose pose;
      pose.timestamp = integer(columns[0]);
      for (int index = 0; index < 4; ++index) pose.rotation[index] = std::stod(columns[static_cast<std::size_t>(index + 1)]);
      for (int index = 0; index < 3; ++index) pose.translation[index] = std::stod(columns[static_cast<std::size_t>(index + 5)]);
      poses.push_back(pose);
    } catch (const std::exception&) {}
  }
  std::sort(poses.begin(), poses.end(), [](const ImuPose& left, const ImuPose& right) {
    return left.timestamp < right.timestamp;
  });
  if (poses.empty()) throw std::runtime_error("后轴轨迹 CSV 没有有效数据: " + csvPath.string());
  if (smoothNavigationTrajectory) {
    std::vector<std::int64_t> timestamps;
    std::vector<Eigen::Vector3d> translations;
    timestamps.reserve(poses.size());
    translations.reserve(poses.size());
    for (const ImuPose& pose : poses) {
      timestamps.push_back(pose.timestamp);
      translations.emplace_back(pose.translation[0], pose.translation[1], pose.translation[2]);
    }
    const auto smoothed = smoothNavigationTranslations(timestamps, translations);
    for (std::size_t index = 0U; index < poses.size(); ++index) {
      poses[index].translation = {smoothed[index].x(), smoothed[index].y(), smoothed[index].z()};
    }
  }
  return poses;
}

fs::path HbDatasetProcessor::mergeLidars(const BagDescriptor& bag, const fs::path& calibrationRoot,
                                         const fs::path& lidarImuCalibrationRoot,
                                         const fs::path& outputDirectory,
                                         const DatasetSettings& settings,
                                         const CancellationToken& cancellation,
                                         const DatasetCallbacks& callbacks) const {
  const std::vector<std::string> lidarNames{
      "front_left_lidar", "front_right_lidar", "back_lidar", "front_lidar"};
  std::map<std::string, std::vector<TimedFile>> lidarFiles;
  for (const std::string& name : lidarNames) lidarFiles.emplace(name, std::vector<TimedFile>{});
  for (fs::recursive_directory_iterator iterator(bag.path), end; iterator != end; ++iterator) {
    if (!iterator->is_directory()) continue;
    const std::string name = iterator->path().filename().string();
    if (std::find(lidarNames.begin(), lidarNames.end(), name) != lidarNames.end()) {
      lidarFiles[name] = listTimedFiles(iterator->path(), ".bin");
      iterator.disable_recursion_pending();
    }
  }
  const bool missing = std::any_of(lidarNames.begin(), lidarNames.end(),
      [&lidarFiles](const std::string& name) { return lidarFiles.at(name).empty(); });
  if (missing) {
    const std::vector<TimedFile> existing = listTimedFiles(bag.path / "bin", ".bin");
    if (existing.empty())
      throw std::runtime_error("四雷达合并要求 front/front_left/front_right/back 全部存在，且没有可回退的已有 bin: " +
                               bag.path.string());
    fs::create_directories(outputDirectory);
    log(callbacks, QStringLiteral("原始雷达不完整，将从已有合并 BIN 二次去车身：%1").arg(QString::fromStdString(bag.path.filename().string())));
    for (const TimedFile& file : existing) {
      RawPointCloud cloud = PointCloudIO::readBin(file.path, 6);
      RawPointCloud filtered{file.path, cloud.dimensions, {}};
      filtered.values.reserve(cloud.values.size());
      for (std::size_t pointIndex = 0; pointIndex < cloud.pointCount(); ++pointIndex) {
        const float* point = cloud.point(pointIndex);
        bool inTruck = false;
        for (const AxisAlignedBox& box : settings.truckRemovalBoxes) {
          inTruck = inTruck || (point[0] >= box.minimum[0] && point[0] <= box.maximum[0] &&
                                point[1] >= box.minimum[1] && point[1] <= box.maximum[1] &&
                                point[2] >= box.minimum[2] && point[2] <= box.maximum[2]);
        }
        if (!inTruck) filtered.values.insert(filtered.values.end(), point, point + cloud.dimensions);
      }
      QString error;
      if (!PointCloudIO::writeBin(outputDirectory / file.path.filename(), filtered, &error))
        throw std::runtime_error(error.toStdString());
    }
    return outputDirectory;
  }

  const fs::path sourceCalibration = findCalibration(bag, calibrationRoot);
  const fs::path generatedCandidate = LidarImuCalibration::generatedPath(
      sourceCalibration, lidarImuCalibrationRoot);
  const bool useManualRearAxleCalibration =
      LidarImuCalibration::containsLidarToRearAxleTransforms(generatedCandidate);
  const fs::path activeCalibration = useManualRearAxleCalibration
      ? generatedCandidate : sourceCalibration;
  QFile calibrationFile(QString::fromStdString(activeCalibration.string()));
  if (!calibrationFile.open(QIODevice::ReadOnly)) throw std::runtime_error(calibrationFile.errorString().toStdString());
  const QJsonObject calibration = QJsonDocument::fromJson(calibrationFile.readAll()).object();
  const QJsonObject lidar = calibration.value(QStringLiteral("lidar")).toArray().at(0).toObject();
  const std::map<std::string, QString> matrixNames{
      {"front_right_lidar", QStringLiteral("transform_matrix_lidar_1")},
      {"back_lidar", QStringLiteral("transform_matrix_lidar_2")},
      {"front_left_lidar", QStringLiteral("transform_matrix_lidar_3")},
      {"front_lidar", QStringLiteral("transform_matrix_lidar_6")}};
  std::map<std::string, Eigen::Matrix4d> transforms;
  for (const auto& [name, key] : matrixNames) {
    const QJsonArray array = lidar.value(key).toArray();
    if (array.size() != 16) throw std::runtime_error("标定矩阵不是 4x4: " + key.toStdString());
    Eigen::Matrix4d matrix;
    for (int index = 0; index < 16; ++index) {
      // Python 先转 float32 再转 float64；这里显式保留相同舍入路径。
      matrix(index / 4, index % 4) = static_cast<double>(static_cast<float>(array.at(index).toDouble()));
    }
    transforms.emplace(name, matrix);
  }

  fs::create_directories(outputDirectory);
  const std::vector<std::string>& activeNames = lidarNames;
  const std::string referenceName = "front_lidar";
  const auto& references = lidarFiles.at(referenceName);
  std::size_t saved = 0;
  for (std::size_t frameIndex = 0; frameIndex < references.size(); ++frameIndex) {
    if (cancellation.isCancelled()) throw std::runtime_error("任务已取消");
    const TimedFile& reference = references[frameIndex];
    std::map<std::string, const TimedFile*> matched{{referenceName, &reference}};
    bool valid = true;
    for (const std::string& name : activeNames) {
      if (name == referenceName) continue;
      matched[name] = nearest(lidarFiles.at(name), reference.timestamp,
                              settings.lidarSyncToleranceNs,
                              [](const TimedFile& file) { return file.timestamp; });
      valid = valid && matched[name] != nullptr;
    }
    if (!valid) continue;
    RawPointCloud merged;
    merged.sourcePath = outputDirectory / ("LIDAR_" + std::to_string(reference.timestamp) + ".bin");
    merged.dimensions = 6;
    for (const std::string& name : activeNames) {
      RawPointCloud cloud = PointCloudIO::readBin(matched.at(name)->path, 6);
      const Eigen::Matrix4d& transform = transforms.at(name);
      for (std::size_t pointIndex = 0; pointIndex < cloud.pointCount(); ++pointIndex) {
        const float* point = cloud.point(pointIndex);
        if (!std::isfinite(point[0]) || !std::isfinite(point[1]) || !std::isfinite(point[2])) continue;
        const Eigen::Vector4d source(point[0], point[1], point[2], 1.0);
        const Eigen::Vector4d destination = transform * source;
        bool inTruck = false;
        for (const AxisAlignedBox& box : settings.truckRemovalBoxes) {
          inTruck = inTruck || (destination.x() >= box.minimum[0] && destination.x() <= box.maximum[0] &&
                                destination.y() >= box.minimum[1] && destination.y() <= box.maximum[1] &&
                                destination.z() >= box.minimum[2] && destination.z() <= box.maximum[2]);
        }
        if (inTruck || !destination.allFinite()) continue;
        merged.values.insert(merged.values.end(), {static_cast<float>(destination.x()),
                                                   static_cast<float>(destination.y()),
                                                   static_cast<float>(destination.z()),
                                                   point[3], point[4], point[5]});
      }
    }
    QString error;
    if (!PointCloudIO::writeBin(merged.sourcePath, merged, &error)) throw std::runtime_error(error.toStdString());
    ++saved;
    if (callbacks.progress) callbacks.progress(
        {PipelineStage::Dataset, frameIndex + 1U, references.size(),
         QString::fromStdString(merged.sourcePath.filename().string()), 0.0, 0.0,
         QStringLiteral("merge")});
  }
  log(callbacks, QStringLiteral("四雷达同步/后轴坐标合并完成：%1 帧（每帧包含 front/front_left/front_right/back）")
                     .arg(saved));
  return outputDirectory;
}

void HbDatasetProcessor::buildStandardDataset(
    const BagDescriptor& bag, const fs::path& mergedBinDirectory, const fs::path& destinationRoot,
    const fs::path& calibrationRoot, const fs::path& lidarImuCalibrationRoot,
    const DatasetSettings& settings,
    const CancellationToken& cancellation, const DatasetCallbacks& callbacks) const {
  const fs::path destination = destinationRoot / bag.sceneTimestamp;
  const auto writeSmoothedSidecars = [&] {
    const std::vector<TimedFile> outputLidars = listTimedFiles(
        destination / "lidars" / "LIDAR_CAR", ".bin");
    const std::vector<TimedFile> calibrationLidars = [&] {
      const std::vector<TimedFile> front = listTimedFiles(
          bag.path / "front_lidar", ".bin");
      return front.empty() ? outputLidars : front;
    }();
    const std::vector<ImuPose> smoothed = readImu(bag.path / "imu", true);
    std::vector<std::int64_t> lidarTimestamps;
    std::vector<std::int64_t> navigationTimestamps;
    lidarTimestamps.reserve(calibrationLidars.size());
    navigationTimestamps.reserve(smoothed.size());
    for (const TimedFile& lidar : calibrationLidars)
      lidarTimestamps.push_back(lidar.timestamp);
    for (const ImuPose& pose : smoothed)
      navigationTimestamps.push_back(pose.timestamp);
    const auto matches = matchLidarToNavigationOneToOne(
        lidarTimestamps, navigationTimestamps, settings.imuSyncToleranceNs);
    std::vector<std::size_t> matchedLidarIndices;
    std::vector<std::size_t> matchedNavigationIndices;
    std::vector<std::int64_t> motionTimestamps;
    std::vector<Eigen::Vector3d> motionTranslations;
    std::vector<Eigen::Quaterniond> motionRotations;
    for (std::size_t lidarIndex = 0U; lidarIndex < calibrationLidars.size(); ++lidarIndex) {
      const std::size_t navigationIndex = matches[lidarIndex];
      if (navigationIndex == kUnmatchedNavigationIndex) continue;
      const ImuPose& pose = smoothed[navigationIndex];
      Eigen::Quaterniond rotation(
          pose.rotation[3], pose.rotation[0], pose.rotation[1], pose.rotation[2]);
      if (rotation.norm() <= 1e-12) continue;
      rotation.normalize();
      matchedLidarIndices.push_back(lidarIndex);
      matchedNavigationIndices.push_back(navigationIndex);
      motionTimestamps.push_back(pose.timestamp);
      motionTranslations.emplace_back(
          pose.translation[0], pose.translation[1], pose.translation[2]);
      motionRotations.push_back(rotation);
    }
    const auto motionKeyframes = selectNavigationMotionKeyframes(
        motionTimestamps, motionTranslations, motionRotations);
    std::map<std::int64_t, std::size_t> acceptedNavigationByLidarTimestamp;
    for (const std::size_t matchedPosition : motionKeyframes) {
      acceptedNavigationByLidarTimestamp.emplace(
          calibrationLidars[matchedLidarIndices[matchedPosition]].timestamp,
          matchedNavigationIndices[matchedPosition]);
    }
    QJsonArray lidarNames;
    QJsonObject poses;
    std::size_t matchedFrames = 0U;
    for (const TimedFile& lidar : outputLidars) {
      const auto accepted = acceptedNavigationByLidarTimestamp.find(lidar.timestamp);
      if (accepted == acceptedNavigationByLidarTimestamp.end()) continue;
      const std::size_t navigationIndex = accepted->second;
      const ImuPose& pose = smoothed[navigationIndex];
      lidarNames.append(QString::fromStdString(lidar.path.filename().string()));
      poses.insert(
          QString::number(lidar.timestamp),
          QJsonObject{{QStringLiteral("rotation"), jsonArray(pose.rotation)},
                      {QStringLiteral("translation"), jsonArray(pose.translation)},
                      {QStringLiteral("sensor"), QStringLiteral("LIDAR_TOP")},
                      {QStringLiteral("sensor_timestamp_ns"),
                       QString::number(lidar.timestamp)},
                      {QStringLiteral("imu_timestamp_ns"),
                       QString::number(pose.timestamp)},
                      {QStringLiteral("time_difference_ns"),
                       static_cast<double>(std::llabs(
                           pose.timestamp - lidar.timestamp))}});
      ++matchedFrames;
    }
    poses.insert(
        QStringLiteral("globe_pose"),
        QJsonObject{{QStringLiteral("translation"), QJsonArray{0, 0, 0}},
                    {QStringLiteral("rotation"), QJsonArray{1, 0, 0, 0}}});
    writeJson(destination / "pose_smoothed.json", poses);
    writeJson(
        destination / "meta_smoothed.json",
        QJsonObject{{QStringLiteral("navigation_trajectory_smoothed"), true},
                    {QStringLiteral("source_meta"), QStringLiteral("meta.json")},
                    {QStringLiteral("source_pose"), QStringLiteral("pose.json")},
                    {QStringLiteral("lidar_imu_tolerance_ns"),
                     static_cast<double>(settings.imuSyncToleranceNs)},
                    {QStringLiteral("sampled_lidar_frames"),
                     static_cast<int>(matchedFrames)},
                    {QStringLiteral("key_frame"),
                     QJsonObject{{QStringLiteral("LIDAR_TOP"), lidarNames}}}});
    log(callbacks, QStringLiteral(
        "组合导航平滑旁路已生成：%1；自动匹配并经运动筛选保留 %2 帧，原 pose.json/meta.json 未改动")
        .arg(QString::fromStdString(destination.string())).arg(matchedFrames));
  };
  const std::vector<fs::path> baseRequired{
      destination / "meta.json", destination / "pose.json",
      destination / "calib.json", destination / "cameras", destination / "lidars"};
  bool sidecarBaseCurrent = false;
  const fs::path sidecarSourceCalibration = findCalibration(bag, calibrationRoot);
  const fs::path sidecarGeneratedCalibration = LidarImuCalibration::generatedPath(
      sidecarSourceCalibration, lidarImuCalibrationRoot);
  QFile sidecarBaseMeta(QString::fromStdString((destination / "meta.json").string()));
  if (sidecarBaseMeta.open(QIODevice::ReadOnly)) {
    const QJsonObject meta = QJsonDocument::fromJson(sidecarBaseMeta.readAll()).object();
    const QString desiredFusion = settings.mergeLidars
        ? QStringLiteral("four_lidar_rear_axle_v4")
        : QStringLiteral("premerged_lidar_car_v2");
    sidecarBaseCurrent =
        meta.value(QStringLiteral("lidar_fusion_schema")).toString() == desiredFusion &&
        meta.value(QStringLiteral("sampling_stride")).toInt(-1) == settings.maxSweeps &&
        meta.value(QStringLiteral("image_sampling_stride")).toInt(-1) ==
            settings.imageSamplingStride;
    if (sidecarBaseCurrent && fs::is_regular_file(sidecarGeneratedCalibration)) {
      std::error_code generatedError, outputError;
      sidecarBaseCurrent = fs::last_write_time(destination / "calib.json", outputError) >=
          fs::last_write_time(sidecarGeneratedCalibration, generatedError) &&
          !generatedError && !outputError;
    }
  }
  if (settings.smoothNavigationTrajectory &&
      sidecarBaseCurrent &&
      std::all_of(baseRequired.begin(), baseRequired.end(),
                  [](const fs::path& path) { return fs::exists(path); })) {
    writeSmoothedSidecars();
    return;
  }
  std::vector<fs::path> required{destination / "meta.json", destination / "pose.json",
                                 destination / "calib.json", destination / "cameras", destination / "lidars"};
  if (settings.smoothNavigationTrajectory) {
    required.push_back(destination / "meta_smoothed.json");
    required.push_back(destination / "pose_smoothed.json");
  }
  // v3 guarantees that all four sensor clouds came only from the immutable
  // source calibration.  v2 outputs may have selected the sibling manual file
  // as their source and must be rebuilt instead of accepted by skipCompleted.
  const QString expectedFusion = settings.mergeLidars
      ? QStringLiteral("four_lidar_rear_axle_v4") : QStringLiteral("premerged_lidar_car_v2");
  bool currentFusion = false;
  bool currentSampling = false;
  bool currentImageSampling = false;
  bool currentTimeSync = false;
  QFile existingMeta(QString::fromStdString((destination / "meta.json").string()));
  if (existingMeta.open(QIODevice::ReadOnly)) {
    const QJsonObject meta = QJsonDocument::fromJson(existingMeta.readAll()).object();
    currentFusion = meta.value(QStringLiteral("lidar_fusion_schema")).toString() == expectedFusion;
    currentSampling = meta.value(QStringLiteral("sampling_stride")).toInt(-1) ==
                      settings.maxSweeps;
    currentImageSampling = meta.value(QStringLiteral("image_sampling_stride")).toInt(-1) ==
                           settings.imageSamplingStride;
    currentTimeSync = meta.value(QStringLiteral("time_sync_schema")).toString() ==
                      QStringLiteral("sensor_to_nearest_imu_v1");
  }
  bool currentCalibration = false;
  try {
    const fs::path source = findCalibration(bag, calibrationRoot);
    const fs::path generated = LidarImuCalibration::generatedPath(
        source, lidarImuCalibrationRoot);
    if (fs::is_regular_file(generated) && fs::is_regular_file(destination / "calib.json")) {
      // 时间新并不代表坐标语义正确。旧版本曾把前雷达外参误当作后轴的
      // 下游变换，必须先验证两端矩阵；历史 JSON 字段名仍只做兼容读取。
      (void)LidarImuCalibration::readBodyToImu(generated, source);
      (void)LidarImuCalibration::readSceneBodyToImu(destination / "calib.json");
      std::error_code generatedError, outputError;
      currentCalibration = fs::last_write_time(destination / "calib.json", outputError) >=
                           fs::last_write_time(generated, generatedError) &&
                           !generatedError && !outputError;
    }
  } catch (const std::exception&) {
    currentCalibration = false;
  }
  if (settings.skipCompleted && currentFusion && currentSampling && currentImageSampling &&
      currentTimeSync && currentCalibration &&
      std::all_of(required.begin(), required.end(), [](const fs::path& path) { return fs::exists(path); })) {
    log(callbacks, QStringLiteral("输出已完整，跳过：%1").arg(QString::fromStdString(destination.string())));
    return;
  }
  if (fs::exists(destination)) fs::remove_all(destination);
  fs::create_directories(destination / "cameras");
  fs::create_directories(destination / "lidars" / "LIDAR_CAR");
  fs::create_directories(destination / "anno");

  const std::vector<TimedFile> lidars = listTimedFiles(mergedBinDirectory, ".bin");
  const std::vector<ImuPose> imu = readImu(bag.path / "imu", false);
  std::vector<ImuPose> cameraImu = imu;
  if (settings.copyCameras && fs::is_directory(bag.path.parent_path())) {
    for (const fs::directory_entry& sibling : fs::directory_iterator(bag.path.parent_path())) {
      if (!sibling.is_directory() || sibling.path() == bag.path) continue;
      const std::vector<std::string> parts = split(sibling.path().stem().string(), '_');
      if (parts.size() < 4U || parts.front() == "Camera" ||
          parts[1] != bag.location || parts[2] != bag.truck ||
          !fs::is_directory(sibling.path() / "imu")) continue;
      try {
        std::vector<ImuPose> adjacent = readImu(sibling.path() / "imu", false);
        cameraImu.insert(cameraImu.end(), adjacent.begin(), adjacent.end());
      } catch (const std::exception&) {
      }
    }
    std::sort(cameraImu.begin(), cameraImu.end(),
              [](const ImuPose& left, const ImuPose& right) {
                return left.timestamp < right.timestamp;
              });
    cameraImu.erase(
        std::unique(cameraImu.begin(), cameraImu.end(),
                    [](const ImuPose& left, const ImuPose& right) {
                      return left.timestamp == right.timestamp;
                    }),
        cameraImu.end());
  }
  std::map<std::string, std::vector<TimedFile>> cameras;
  if (settings.copyCameras) {
    const std::int64_t scenePadding = std::max<std::int64_t>(
        settings.cameraSyncToleranceNs, 1'000'000'000LL);
    const std::int64_t sceneStart = imu.front().timestamp - scenePadding;
    const std::int64_t sceneEnd = imu.back().timestamp + scenePadding;
    std::set<fs::path> visitedCameraDirectories;
    for (const fs::path& sourceRoot : cameraSourceRoots(bag)) {
      if (!fs::is_directory(sourceRoot)) continue;
      for (const fs::directory_entry& entry : fs::directory_iterator(sourceRoot)) {
        if (!entry.is_directory() || !visitedCameraDirectories.insert(entry.path()).second)
          continue;
        std::string cameraName;
        const std::string sourceName = entry.path().filename().string();
        if (const auto mapped = kCameraNames.find(sourceName);
            mapped != kCameraNames.end()) cameraName = mapped->second;
        else if (std::find(kStandardCameras.begin(), kStandardCameras.end(), sourceName) !=
                 kStandardCameras.end()) cameraName = sourceName;
        if (cameraName.empty()) continue;
        for (const std::string extension : {".jpeg", ".jpg", ".png"}) {
          for (TimedFile image : listTimedFiles(entry.path(), extension)) {
            if (image.timestamp >= sceneStart && image.timestamp <= sceneEnd)
              cameras[cameraName].push_back(std::move(image));
          }
        }
      }
    }
    for (auto& [cameraName, images] : cameras) {
      (void)cameraName;
      std::sort(images.begin(), images.end(),
                [](const TimedFile& left, const TimedFile& right) {
                  return left.timestamp < right.timestamp;
                });
      images.erase(std::unique(images.begin(), images.end(),
                               [](const TimedFile& left, const TimedFile& right) {
                                 return left.path == right.path;
                               }),
                   images.end());
    }
  }

  std::vector<SynchronizedFile> synchronizedLidars;
  for (const TimedFile& lidar : lidars) {
    const ImuPose* lidarPose = nearest(imu, lidar.timestamp, settings.imuSyncToleranceNs,
                                       [](const ImuPose& pose) { return pose.timestamp; });
    if (lidarPose) synchronizedLidars.push_back({lidar, *lidarPose});
  }

  std::map<std::string, std::vector<SynchronizedFile>> synchronizedCameras;
  for (const auto& [cameraName, images] : cameras) {
    auto& output = synchronizedCameras[cameraName];
    for (const TimedFile& image : images) {
      // 相机独立按自己的时间戳匹配最近 INS 位姿，不先绑定到低频雷达帧。
      const ImuPose* cameraPose = nearest(
          cameraImu, image.timestamp, settings.cameraSyncToleranceNs,
          [](const ImuPose& pose) { return pose.timestamp; });
      if (cameraPose) output.push_back({image, *cameraPose});
    }
  }

  const auto sample = [](const std::vector<SynchronizedFile>& input, int stride) {
    std::vector<SynchronizedFile> output;
    for (std::size_t index = 0; index < input.size();
         index += static_cast<std::size_t>(stride)) output.push_back(input[index]);
    return output;
  };
  const std::vector<SynchronizedFile> sampledLidars = sample(
      synchronizedLidars, settings.maxSweeps);
  std::map<std::string, std::vector<SynchronizedFile>> sampledCameras;
  for (const auto& [cameraName, files] : synchronizedCameras)
    sampledCameras[cameraName] = sample(files, settings.imageSamplingStride);

  const auto poseJson = [](const ImuPose& pose, std::int64_t sensorTimestamp,
                           const QString& sensor) {
    // pose.json 用传感器时间戳作键，但 rotation/translation 来自匹配到的
    // 后轴组合导航；历史字段 imu_timestamp_ns 和 time_difference_ns 保留
    // 用来兼容既有数据并审计同步误差。
    return QJsonObject{
        {QStringLiteral("rotation"), jsonArray(pose.rotation)},
        {QStringLiteral("translation"), jsonArray(pose.translation)},
        {QStringLiteral("sensor"), sensor},
        {QStringLiteral("sensor_timestamp_ns"), QString::number(sensorTimestamp)},
        {QStringLiteral("imu_timestamp_ns"), QString::number(pose.timestamp)},
        {QStringLiteral("time_difference_ns"),
         static_cast<double>(std::llabs(pose.timestamp - sensorTimestamp))}};
  };

  QJsonObject keyFrames;
  keyFrames.insert(QStringLiteral("LIDAR_TOP"), QJsonArray{});
  for (const std::string& name : kStandardCameras) keyFrames.insert(QString::fromStdString(name), QJsonArray{});
  QJsonObject poses;
  for (std::size_t index = 0; index < sampledLidars.size(); ++index) {
    if (cancellation.isCancelled()) throw std::runtime_error("任务已取消");
    const SynchronizedFile& frame = sampledLidars[index];
    const fs::path lidarDestination = destination / "lidars" / "LIDAR_CAR" / frame.file.path.filename();
    fs::copy_file(frame.file.path, lidarDestination, fs::copy_options::overwrite_existing);
    QJsonArray lidarNames = keyFrames.value(QStringLiteral("LIDAR_TOP")).toArray();
    lidarNames.append(QString::fromStdString(frame.file.path.filename().string()));
    keyFrames.insert(QStringLiteral("LIDAR_TOP"), lidarNames);
    poses.insert(QString::number(frame.file.timestamp),
                 poseJson(frame.pose, frame.file.timestamp, QStringLiteral("LIDAR_TOP")));
    if (callbacks.progress) callbacks.progress(
        {PipelineStage::Dataset, index + 1U, sampledLidars.size(),
         QString::fromStdString(frame.file.path.filename().string()), 0.0, 0.0,
         QStringLiteral("standard")});
  }
  std::size_t sampledCameraCount = 0U;
  for (const auto& [cameraName, images] : sampledCameras) {
    sampledCameraCount += images.size();
    for (const SynchronizedFile& image : images) {
      if (cancellation.isCancelled()) throw std::runtime_error("任务已取消");
      const std::string fileName = normalizedCameraFileName(image.file.path, cameraName);
      const fs::path cameraDestination = destination / "cameras" / cameraName / fileName;
      fs::create_directories(cameraDestination.parent_path());
      fs::copy_file(image.file.path, cameraDestination, fs::copy_options::overwrite_existing);
      QJsonArray names = keyFrames.value(QString::fromStdString(cameraName)).toArray();
      names.append(QString::fromStdString(fileName));
      keyFrames.insert(QString::fromStdString(cameraName), names);
      poses.insert(QString::number(image.file.timestamp),
                   poseJson(image.pose, image.file.timestamp,
                            QString::fromStdString(cameraName)));
    }
  }
  std::size_t synchronizedCameraCount = 0U;
  for (const auto& [cameraName, images] : synchronizedCameras) {
    (void)cameraName;
    synchronizedCameraCount += images.size();
  }
  writeJson(destination / "meta.json",
            QJsonObject{{QStringLiteral("vehicle"), QString::fromStdString(bag.truck)},
                        {QStringLiteral("lidar_fusion_schema"), expectedFusion},
                        {QStringLiteral("lidar_coordinate_frame"), QStringLiteral("body_rear_axle")},
                        {QStringLiteral("sampling_stride"), settings.maxSweeps},
                        {QStringLiteral("lidar_sampling_stride"), settings.maxSweeps},
                        {QStringLiteral("image_sampling_stride"), settings.imageSamplingStride},
                        {QStringLiteral("time_sync_schema"), QStringLiteral("sensor_to_nearest_imu_v1")},
                        {QStringLiteral("lidar_imu_tolerance_ns"),
                         static_cast<double>(settings.imuSyncToleranceNs)},
                        {QStringLiteral("camera_imu_tolerance_ns"),
                         static_cast<double>(settings.cameraSyncToleranceNs)},
                        {QStringLiteral("synchronized_lidar_frames"),
                         static_cast<int>(synchronizedLidars.size())},
                        {QStringLiteral("sampled_lidar_frames"),
                         static_cast<int>(sampledLidars.size())},
                        {QStringLiteral("synchronized_camera_frames"),
                         static_cast<int>(synchronizedCameraCount)},
                        {QStringLiteral("sampled_camera_frames"),
                         static_cast<int>(sampledCameraCount)},
                        {QStringLiteral("camera_source_frame_rate"), 30},
                        {QStringLiteral("camera_sampled_frame_rate"),
                         30.0 / static_cast<double>(settings.imageSamplingStride)},
                        {QStringLiteral("lidar_source_frame_rate"), 10},
                        {QStringLiteral("lidar_sampled_frame_rate"),
                         10.0 / static_cast<double>(settings.maxSweeps)},
                        {QStringLiteral("duration"), static_cast<int>(sampledLidars.size())},
                        {QStringLiteral("frame_rate"), 30}, {QStringLiteral("Key_frame_rate"), 1},
                        {QStringLiteral("key_frame"), keyFrames}});
  poses.insert(QStringLiteral("globe_pose"),
               QJsonObject{{QStringLiteral("translation"), QJsonArray{0, 0, 0}},
                           {QStringLiteral("rotation"), QJsonArray{1, 0, 0, 0}}});
  // globe_pose 目前只是兼容旧数据格式的占位元数据；SceneMerger 明确跳过它。
  // 它不会把真实 INS 轨迹重新锚定到 (0,0,0)。
  writeJson(destination / "pose.json", poses);
  if (settings.smoothNavigationTrajectory) writeSmoothedSidecars();

  QFile calibrationFile(QString::fromStdString(findCalibration(bag, calibrationRoot).string()));
  if (!calibrationFile.open(QIODevice::ReadOnly)) throw std::runtime_error(calibrationFile.errorString().toStdString());
  const QJsonObject sourceCalibration = QJsonDocument::fromJson(calibrationFile.readAll()).object();
  const std::map<std::string, std::string> sourceKeys{
      {"CAMERA_FRONT_EYE", "camera_front_eye"}, {"CAMERA_FRONT_MIDDLE", "camera_front_middle"},
      {"CAMERA_LEFT_FRONT", "camera_left_front"}, {"CAMERA_LEFT_BACK", "camera_left_back"},
      {"CAMERA_RIGHT_FRONT", "camera_right_front"}, {"CAMERA_RIGHT_BACK", "camera_right_back"},
      {"CAMERA_BACK_EYE", "camera_back_eye"}};
  QJsonObject outputCalibration;
  outputCalibration.insert(QStringLiteral("LIDAR_CAR"),
                           QJsonObject{{QStringLiteral("frame_id"), QStringLiteral("lidar_car")},
                                       {QStringLiteral("parent_frame_id"), QStringLiteral("body")},
                                       {QStringLiteral("translation"), QJsonArray{0, 0, 0}},
                                       {QStringLiteral("rotation"), QJsonArray{1, 0, 0, 0}}});
  const fs::path sourceCalibrationPath = findCalibration(bag, calibrationRoot);
  const fs::path generatedCandidate =
      LidarImuCalibration::generatedPath(sourceCalibrationPath, lidarImuCalibrationRoot);
  const fs::path generatedCalibrationPath = fs::is_regular_file(generatedCandidate)
      ? generatedCandidate : fs::path{};
  const bool generatedRearAxleCalibration =
      LidarImuCalibration::containsLidarToRearAxleTransforms(
          generatedCalibrationPath);
  const Eigen::Matrix4d bodyToImu = Eigen::Matrix4d::Identity();
  QJsonArray bodyToImuMatrix;
  for (int row = 0; row < 4; ++row)
    for (int column = 0; column < 4; ++column) bodyToImuMatrix.append(bodyToImu(row, column));
  QJsonObject lidarImu{{QStringLiteral("frame_id"), QStringLiteral("lidar_car")},
                       {QStringLiteral("parent_frame_id"), QStringLiteral("body_rear_axle")},
                       {QStringLiteral("source_frame"), QStringLiteral("body_rear_axle")},
                       {QStringLiteral("target_frame"), QStringLiteral("body_rear_axle")},
                       {QStringLiteral("transform_matrix"), bodyToImuMatrix}};
  lidarImu.insert(QStringLiteral("transform_semantics"),
                  QStringLiteral("lidar_car_to_body_rear_axle"));
  if (!generatedCalibrationPath.empty()) {
    lidarImu.insert(QStringLiteral("calibration_source"),
                    QString::fromStdString(generatedCalibrationPath.string()));
  }
  outputCalibration.insert(QStringLiteral("LIDAR_REAR_AXLE"), lidarImu);
  for (const auto& [standardName, sourceKey] : sourceKeys) {
    const bool middle = standardName == "CAMERA_FRONT_MIDDLE";
    QJsonObject source = sourceCalibration.value(QString::fromStdString(sourceKey)).toObject();
    if (middle && source.isEmpty()) {
      const QJsonArray midrange = sourceCalibration.value(QStringLiteral("midrange_camera")).toArray();
      if (!midrange.isEmpty()) source = midrange.first().toObject();
    }
    QJsonObject camera{{QStringLiteral("frame_id"), QString::fromStdString(sourceKey)},
                       {QStringLiteral("parent_frame_id"), QStringLiteral("lidar_car")},
                       {QStringLiteral("camera_model"), middle ? QStringLiteral("middle") : QStringLiteral("fish_eye")},
                       {QStringLiteral("fov"), middle ? QJsonArray{60, 32} : QJsonArray{196, 112}}};
    if (middle) {
      for (auto iterator = source.begin(); iterator != source.end(); ++iterator)
        camera.insert(iterator.key(), iterator.value());
      if (!generatedCalibrationPath.empty()) {
        try {
          const Eigen::Matrix4d cameraToImu =
              LidarImuCalibration::readMidrangeCameraToImu(generatedCalibrationPath);
          QJsonArray cameraToImuMatrix;
          for (int row = 0; row < 4; ++row)
            for (int column = 0; column < 4; ++column)
              cameraToImuMatrix.append(cameraToImu(row, column));
          camera.insert(QStringLiteral("parent_frame_id"), QStringLiteral("body_rear_axle"));
          camera.insert(QStringLiteral("source_frame"), QStringLiteral("midrange_camera"));
          camera.insert(QStringLiteral("target_frame"), QStringLiteral("body_rear_axle"));
          camera.insert(QStringLiteral("transform_semantics"),
                        generatedRearAxleCalibration
                            ? QStringLiteral("midrange_camera_to_rear_axle")
                            : QStringLiteral("midrange_camera_to_rear_axle_legacy"));
          camera.insert(QStringLiteral("transform_matrix"), cameraToImuMatrix);
          camera.insert(QStringLiteral("calibration_source"),
                        QString::fromStdString(generatedCalibrationPath.string()));
        } catch (const std::exception&) {
        }
      }
    } else {
      for (const QString& key : {QStringLiteral("translation"), QStringLiteral("rotation"),
                                 QStringLiteral("distortion_parameter"), QStringLiteral("camera_intrinsic"),
                                 QStringLiteral("size")}) {
        if (source.contains(key)) camera.insert(key, source.value(key));
      }
    }
    outputCalibration.insert(QString::fromStdString(standardName), camera);
  }
  writeJson(destination / "calib.json", outputCalibration);
  log(callbacks,
      QStringLiteral("标准数据集完成：%1；雷达-后轴轨迹同步 %2 帧/抽样 %3 帧；"
                     "图像-后轴轨迹同步 %4 帧/抽样 %5 帧")
          .arg(QString::fromStdString(destination.string()))
          .arg(synchronizedLidars.size()).arg(sampledLidars.size())
          .arg(synchronizedCameraCount).arg(sampledCameraCount));
}

void HbDatasetProcessor::process(const BagDescriptor& bag, const fs::path& destinationRoot,
                                 const fs::path& calibrationRoot, const fs::path& lidarImuCalibrationRoot,
                                 const DatasetSettings& settings,
                                 const CancellationToken& cancellation,
                                 const DatasetCallbacks& callbacks) const {
  log(callbacks, QStringLiteral("开始处理 bag：%1").arg(QString::fromStdString(bag.path.string())));
  const fs::path cacheDirectory = settings.destructiveSourceCleanup
                                      ? bag.path / "bin"
                                      : destinationRoot / ".groundextractor_cache" / bag.sceneTimestamp / "bin";
  const fs::path binDirectory = settings.mergeLidars
                                    ? mergeLidars(bag, calibrationRoot, lidarImuCalibrationRoot, cacheDirectory, settings, cancellation, callbacks)
                                    : bag.path / "bin";
  if (!fs::is_directory(binDirectory)) throw std::runtime_error("未找到合并 BIN 目录: " + binDirectory.string());
  buildStandardDataset(bag, binDirectory, destinationRoot, calibrationRoot, lidarImuCalibrationRoot, settings,
                       cancellation, callbacks);
  if (!settings.destructiveSourceCleanup && settings.mergeLidars) {
    std::error_code error;
    fs::remove_all(cacheDirectory.parent_path(), error);
  }
  if (settings.destructiveSourceCleanup) {
    const std::set<std::string> retained{
        "CAMERA_FRONT_MIDDLE", "CAMERA_FRONT_EYE", "CAMERA_LEFT_FRONT", "CAMERA_LEFT_BACK",
        "CAMERA_RIGHT_FRONT", "CAMERA_RIGHT_BACK", "CAMERA_BACK_EYE", "bin", "imu", "bin_remove"};
    for (const fs::directory_entry& entry : fs::directory_iterator(bag.path)) {
      if (entry.is_directory() && retained.count(entry.path().filename().string()) == 0U) fs::remove_all(entry.path());
    }
    log(callbacks, QStringLiteral("已按显式授权清理源 bag 的非交付目录：%1")
                       .arg(QString::fromStdString(bag.path.string())));
  }
}

}  // namespace groundextractor
