#include "groundextractor/postprocess/scene_merger.hpp"
#include "groundextractor/calibration/lidar_imu_calibration.hpp"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <Eigen/Geometry>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <map>
#include <future>
#include <thread>
#include <stdexcept>
#include <unordered_set>

namespace groundextractor {
namespace {

std::string timestampFromName(const fs::path& path) {
  const std::string stem = path.stem().string();
  return stem.rfind("LIDAR_", 0) == 0U ? stem.substr(6U) : stem;
}

std::int64_t timestampValue(const fs::path& path) {
  const std::string text = timestampFromName(path);
  std::int64_t value{};
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
  return error == std::errc{} && end == text.data() + text.size() ? value : 0;
}

bool isGreen(const PcdCloud& cloud, const float* point, const RefineSettings& settings) {
  const int r = cloud.fieldIndex("r"), g = cloud.fieldIndex("g"), b = cloud.fieldIndex("b");
  bool green = r >= 0 && g >= 0 && b >= 0 && static_cast<int>(point[r]) == settings.correctedRgb[0] &&
      static_cast<int>(point[g]) == settings.correctedRgb[1] && static_cast<int>(point[b]) == settings.correctedRgb[2];
  const int label = cloud.fieldIndex("label");
  return green || (label >= 0 && static_cast<int>(point[label]) == settings.correctedLabel);
}

bool isRed(const PcdCloud& cloud, const float* point, const RefineSettings& settings) {
  const int r = cloud.fieldIndex("r"), g = cloud.fieldIndex("g"), b = cloud.fieldIndex("b");
  const bool red = r >= 0 && g >= 0 && b >= 0 && static_cast<int>(point[r]) == 255 &&
      static_cast<int>(point[g]) == 0 && static_cast<int>(point[b]) == 0;
  const int label = cloud.fieldIndex("label");
  return red || (label >= 0 &&
      std::find(settings.unfreeLabels.begin(), settings.unfreeLabels.end(),
                static_cast<int>(point[label])) != settings.unfreeLabels.end());
}

bool isDetectionBoxLinePoint(const PcdCloud& cloud, const float* point) {
  const int label = cloud.fieldIndex("label");
  return label >= 0 && static_cast<int>(point[label]) == 101;
}

std::size_t stripDetectionBoxLinePoints(
    PcdCloud* cloud, std::vector<std::array<double, 3>>* preciseCoordinates) {
  if (cloud == nullptr || preciseCoordinates == nullptr || cloud->fieldIndex("label") < 0)
    return 0U;
  PcdCloud filtered;
  filtered.sourcePath = cloud->sourcePath;
  filtered.fields = cloud->fields;
  filtered.values.reserve(cloud->values.size());
  std::vector<std::array<double, 3>> filteredCoordinates;
  filteredCoordinates.reserve(preciseCoordinates->size());
  std::size_t removed = 0U;
  for (std::size_t index = 0U; index < cloud->pointCount(); ++index) {
    const float* point = cloud->point(index);
    if (isDetectionBoxLinePoint(*cloud, point)) {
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

struct Pose { std::int64_t timestamp; Eigen::Matrix4d matrix; };

Eigen::Matrix4d bodyToImuFromPoseJson(const fs::path& poseJson,
                                      const fs::path& overrideFile = {}) {
  if (!overrideFile.empty() && fs::is_regular_file(overrideFile)) {
    // 已明确选择的手调文件读取失败必须中止，不能静默换用另一种坐标语义。
    return LidarImuCalibration::readBodyToImu(overrideFile);
  }
  const fs::path calibPath = poseJson.parent_path() / "calib.json";
  if (!fs::is_regular_file(calibPath))
    throw std::runtime_error("合图缺少 lidar-后轴中心 外参；未选择手调文件且场景无 calib.json: " +
                             poseJson.parent_path().string());
  return LidarImuCalibration::readSceneBodyToImu(calibPath);
}

struct SparseVoxelKey {
  std::int64_t x{};
  std::int64_t y{};
  std::int64_t z{};
  bool operator==(const SparseVoxelKey& other) const noexcept {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct SparseVoxelKeyHash {
  std::size_t operator()(const SparseVoxelKey& key) const noexcept {
    const std::size_t xHash = std::hash<std::int64_t>{}(key.x);
    const std::size_t yHash = std::hash<std::int64_t>{}(key.y);
    const std::size_t zHash = std::hash<std::int64_t>{}(key.z);
    const std::size_t xy = xHash ^ (yHash + 0x9e3779b97f4a7c15ULL +
                                    (xHash << 6U) + (xHash >> 2U));
    return xy ^ (zHash + 0x9e3779b97f4a7c15ULL + (xy << 6U) + (xy >> 2U));
  }
};

std::vector<Pose> readPoses(const fs::path& path, const MergeSettings& settings) {
  QFile file(QString::fromStdString(path.string()));
  if (!file.open(QIODevice::ReadOnly)) throw std::runtime_error(file.errorString().toStdString());
  const QJsonObject root = QJsonDocument::fromJson(file.readAll()).object();
  std::vector<Pose> poses;
  for (auto iterator = root.begin(); iterator != root.end(); ++iterator) {
    if (iterator.key() == QStringLiteral("globe_pose")) continue;
    bool ok = false;
    const std::int64_t timestamp = iterator.key().toLongLong(&ok);
    const QJsonObject object = iterator.value().toObject();
    const QJsonArray rotation = object.value(QStringLiteral("rotation")).toArray();
    const QJsonArray translation = object.value(QStringLiteral("translation")).toArray();
    if (!ok || rotation.size() != 4 || translation.size() != 3) continue;
    double x, y, z, w;
    // 本项目 clip_converter/pose.json 的原生顺序是 xyzw；wxyz 仅用于兼容
    // 外部数据。选错顺序会把 INS 姿态解释成完全不同的旋转。
    if (settings.quaternionOrder == QStringLiteral("wxyz")) {
      w = rotation[0].toDouble(); x = rotation[1].toDouble(); y = rotation[2].toDouble(); z = rotation[3].toDouble();
    } else {
      x = rotation[0].toDouble(); y = rotation[1].toDouble(); z = rotation[2].toDouble(); w = rotation[3].toDouble();
    }
    const double norm = std::sqrt(w * w + x * x + y * y + z * z);
    if (norm <= 0.0) throw std::runtime_error("pose.json 包含零四元数");
    w /= norm; x /= norm; y /= norm; z /= norm;
    Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
    // 显式沿用 Python quat_to_rotmat 的运算顺序，减少体素边界上的末位差异。
    matrix(0, 0) = 1.0 - 2.0 * (y * y + z * z);
    matrix(0, 1) = 2.0 * (x * y - z * w);
    matrix(0, 2) = 2.0 * (x * z + y * w);
    matrix(1, 0) = 2.0 * (x * y + z * w);
    matrix(1, 1) = 1.0 - 2.0 * (x * x + z * z);
    matrix(1, 2) = 2.0 * (y * z - x * w);
    matrix(2, 0) = 2.0 * (x * z - y * w);
    matrix(2, 1) = 2.0 * (y * z + x * w);
    matrix(2, 2) = 1.0 - 2.0 * (x * x + y * y);
    // translation 原样继承上游 INS 的局部导航坐标。这里没有读取经纬度，
    // 也没有查找或创建“矿山原点”。
    matrix(0, 3) = translation[0].toDouble(); matrix(1, 3) = translation[1].toDouble(); matrix(2, 3) = translation[2].toDouble();
    // 默认 pose_to_world 表示 T_world_imu；只有导入方向相反的外部数据时才取逆。
    if (settings.poseDirection == QStringLiteral("world_to_pose")) matrix = matrix.inverse();
    poses.push_back({timestamp, matrix});
  }
  std::sort(poses.begin(), poses.end(), [](const Pose& left, const Pose& right) { return left.timestamp < right.timestamp; });
  if (poses.empty()) throw std::runtime_error("pose.json 中没有有效位姿: " + path.string());
  return poses;
}

const Pose& nearestPose(const std::vector<Pose>& poses, std::int64_t timestamp, std::int64_t tolerance) {
  const auto position = std::lower_bound(poses.begin(), poses.end(), timestamp,
                                         [](const Pose& pose, std::int64_t value) { return pose.timestamp < value; });
  const Pose* best;
  if (position == poses.begin()) best = &*position;
  else if (position == poses.end()) best = &poses.back();
  else best = timestamp - (position - 1)->timestamp <= position->timestamp - timestamp ? &*(position - 1) : &*position;
  const std::int64_t difference = std::llabs(best->timestamp - timestamp);
  if (difference > tolerance) {
    throw std::runtime_error("PCD 时间戳找不到容差内位姿: " + std::to_string(timestamp) +
                             "；最近位姿=" + std::to_string(best->timestamp) +
                             "，差值=" + std::to_string(difference) +
                             " ns，容差=" + std::to_string(tolerance) + " ns");
  }
  return *best;
}

std::vector<fs::path> filesInCurrentManifest(const std::vector<fs::path>& files,
                                             const fs::path& metaJson,
                                             std::size_t* skipped) {
  if (skipped != nullptr) *skipped = 0U;
  if (metaJson.empty() || !fs::is_regular_file(metaJson)) return files;
  QFile input(QString::fromStdString(metaJson.string()));
  if (!input.open(QIODevice::ReadOnly))
    throw std::runtime_error("无法读取当前数据集 meta.json: " + metaJson.string());
  QJsonParseError parseError;
  const QJsonDocument document = QJsonDocument::fromJson(input.readAll(), &parseError);
  if (parseError.error != QJsonParseError::NoError || !document.isObject())
    throw std::runtime_error("当前数据集 meta.json 格式错误: " + metaJson.string());
  const QJsonArray names = document.object().value(QStringLiteral("key_frame")).toObject()
                               .value(QStringLiteral("LIDAR_TOP")).toArray();
  if (names.isEmpty()) return files;
  std::unordered_set<std::string> allowedStems;
  allowedStems.reserve(static_cast<std::size_t>(names.size()));
  for (const QJsonValue& value : names) {
    if (!value.isString()) continue;
    allowedStems.insert(fs::path(value.toString().toStdString()).stem().string());
  }
  if (allowedStems.empty())
    throw std::runtime_error("当前数据集 meta.json 的 LIDAR_TOP 帧清单无效: " + metaJson.string());
  std::vector<fs::path> current;
  current.reserve(std::min(files.size(), allowedStems.size()));
  for (const fs::path& file : files) {
    if (allowedStems.count(file.stem().string()) > 0U) current.push_back(file);
    else if (skipped != nullptr) ++*skipped;
  }
  if (current.empty() && !files.empty()) {
    throw std::runtime_error("refined_frames 与当前数据集帧清单没有交集；请重新运行 OCC 推理和逐帧精修: " +
                             metaJson.string());
  }
  return current;
}


std::size_t transformWorkerCount(std::size_t pointCount) {
  if (pointCount < 100'000U) return 1U;
  const unsigned int hardware = std::max(1U, std::thread::hardware_concurrency());
  return std::min<std::size_t>(static_cast<std::size_t>(hardware),
                               std::max<std::size_t>(2U, pointCount / 50'000U));
}

template <typename Function>
void parallelPointRanges(std::size_t pointCount, Function&& function) {
  const std::size_t workers = transformWorkerCount(pointCount);
  if (workers == 1U) {
    function(0U, pointCount);
    return;
  }
  std::vector<std::future<void>> tasks;
  tasks.reserve(workers);
  for (std::size_t worker = 0U; worker < workers; ++worker) {
    const std::size_t begin = pointCount * worker / workers;
    const std::size_t end = pointCount * (worker + 1U) / workers;
    tasks.push_back(std::async(std::launch::async, [&, begin, end] { function(begin, end); }));
  }
  for (auto& task : tasks) task.get();
}

void sparseMergedGlobalCloud(PcdCloud* cloud,
                             std::vector<std::array<double, 3>>* coordinates,
                             const RefineSettings& settings,
                             MergeResult* result) {
  const bool sparseGreen = settings.greenSamplingGroupEnabled &&
      settings.greenVoxelSize > 0.0 && settings.greenVoxelScope != QStringLiteral("off");
  const bool sparseRed = settings.redSamplingGroupEnabled && settings.redVoxelSize > 0.0;
  if (!sparseGreen && !sparseRed) return;
  std::unordered_set<SparseVoxelKey, SparseVoxelKeyHash> occupiedGreen;
  std::unordered_set<SparseVoxelKey, SparseVoxelKeyHash> occupiedRed;
  PcdCloud sparse;
  sparse.sourcePath = cloud->sourcePath;
  sparse.fields = cloud->fields;
  sparse.values.reserve(cloud->values.size());
  std::vector<std::array<double, 3>> sparseCoordinates;
  sparseCoordinates.reserve(coordinates->size());
  for (std::size_t index = 0U; index < cloud->pointCount(); ++index) {
    const float* point = cloud->point(index);
    const auto& coordinate = coordinates->at(index);
    const bool finite = std::isfinite(coordinate[0]) && std::isfinite(coordinate[1]) &&
                        std::isfinite(coordinate[2]);
    bool keep = true;
    if (sparseRed && isRed(*cloud, point, settings) && finite) {
      ++result->redBeforeSparse;
      const auto voxel = [&](double value) {
        return static_cast<std::int64_t>(std::floor(value / settings.redVoxelSize));
      };
      keep = occupiedRed.insert({voxel(coordinate[0]), voxel(coordinate[1]),
                                 voxel(coordinate[2])}).second;
      if (keep) ++result->redAfterSparse;
    } else if (sparseGreen && isGreen(*cloud, point, settings) && finite) {
      ++result->greenBeforeSparse;
      const auto voxel = [&](double value) {
        return static_cast<std::int64_t>(std::floor(value / settings.greenVoxelSize));
      };
      keep = occupiedGreen.insert({voxel(coordinate[0]), voxel(coordinate[1]),
                                   voxel(coordinate[2])}).second;
      if (keep) ++result->greenAfterSparse;
    }
    if (!keep) continue;
    sparse.values.insert(sparse.values.end(), point, point + cloud->columns());
    sparseCoordinates.push_back(coordinate);
  }
  *cloud = std::move(sparse);
  *coordinates = std::move(sparseCoordinates);
  result->pointCount = cloud->pointCount();
}


}  // namespace

SceneMerger::SceneMerger(MergeSettings mergeSettings, RefineSettings refineSettings)
    : mergeSettings_(std::move(mergeSettings)), refineSettings_(std::move(refineSettings)) {}

std::vector<fs::path> SceneMerger::orderedPcdFiles(const fs::path& directory,
                                                   const fs::path& metaJson) {
  std::vector<fs::path> files;
  if (!metaJson.empty() && fs::is_regular_file(metaJson)) {
    QFile file(QString::fromStdString(metaJson.string()));
    if (file.open(QIODevice::ReadOnly)) {
      const QJsonArray names = QJsonDocument::fromJson(file.readAll()).object()
                                   .value(QStringLiteral("key_frame")).toObject()
                                   .value(QStringLiteral("LIDAR_TOP")).toArray();
      for (const QJsonValue& value : names) {
        fs::path path = directory / fs::path(value.toString().toStdString()).replace_extension(".pcd");
        if (fs::is_regular_file(path)) files.push_back(std::move(path));
      }
    }
    if (!files.empty()) return files;
  }
  if (!fs::is_directory(directory)) return files;
  for (const fs::directory_entry& entry : fs::directory_iterator(directory)) {
    if (entry.is_regular_file() && entry.path().extension() == ".pcd") files.push_back(entry.path());
  }
  std::sort(files.begin(), files.end(), [](const fs::path& left, const fs::path& right) {
    return timestampValue(left) < timestampValue(right);
  });
  return files;
}

MergeResult SceneMerger::merge(const std::vector<fs::path>& pcdFiles,
                               const fs::path& poseJson, const fs::path& outputPath,
                               const CancellationToken& cancellation,
                               const std::function<void(const StageProgress&)>& progress,
                               const fs::path& lidarImuCalibrationFile) const {
  if (pcdFiles.empty()) throw std::invalid_argument("没有可合并的 PCD 帧");
  const std::vector<Pose> poses = readPoses(poseJson, mergeSettings_);
  // 输入 PCD 来自四雷达先合成的后轴坐标 LIDAR_CAR；组合导航轨迹原点也
  // 是后轴，因此直接用后轴→世界轨迹，兼容矩阵只允许是单位阵。
  const Eigen::Matrix4d bodyToImu = bodyToImuFromPoseJson(
      poseJson, lidarImuCalibrationFile);
  Eigen::Matrix4d firstInverse = Eigen::Matrix4d::Identity();
  if (mergeSettings_.relativeToFirst) {
    // 可选局部查看模式：左乘首帧后轴世界位姿的逆，把首帧后轴设为原点。
    // 开启后输出不再保留上游 INS（也可能是矿山）坐标原点。
    firstInverse = nearestPose(poses, timestampValue(pcdFiles.front()), mergeSettings_.maxPoseDifferenceNs).matrix.inverse();
  }
  PcdCloud merged;
  std::vector<std::array<double, 3>> preciseCoordinates;
  for (std::size_t fileIndex = 0; fileIndex < pcdFiles.size(); ++fileIndex) {
    if (cancellation.isCancelled()) throw std::runtime_error("任务已取消");
    std::vector<std::array<double, 3>> sourceCoordinates;
    PcdCloud cloud = PointCloudIO::readPcd(pcdFiles[fileIndex], &sourceCoordinates);
    stripDetectionBoxLinePoints(&cloud, &sourceCoordinates);
    if (merged.fields.empty()) { merged.fields = cloud.fields; merged.sourcePath = outputPath; }
    else if (cloud.fields.size() != merged.fields.size() ||
             !std::equal(cloud.fields.begin(), cloud.fields.end(), merged.fields.begin(),
                         [](const PcdField& left, const PcdField& right) { return left.name == right.name; })) {
      throw std::runtime_error("合并 PCD 字段与首帧不一致: " + pcdFiles[fileIndex].string());
    }
    const int x = cloud.fieldIndex("x"), y = cloud.fieldIndex("y"), z = cloud.fieldIndex("z");
    if (x < 0 || y < 0 || z < 0) throw std::runtime_error("合并 PCD 缺少 x/y/z");
    // 坐标链：
    // p_output = T_first^-1 * T_world_rear_axle(t) * p_rear_axle
    // 其中输入 PCD 已在四雷达融合后的 body_rear_axle/LIDAR_CAR 坐标系，
    // bodyToImu 是为兼容旧接口保留的严格单位阵。
    // relative_to_first=false 时 T_first^-1 为单位阵，输出原点完全沿用 INS；
    // true 时输出原点是第一帧后轴。
    const Eigen::Matrix4d transform = firstInverse * nearestPose(
        poses, timestampValue(pcdFiles[fileIndex]), mergeSettings_.maxPoseDifferenceNs).matrix * bodyToImu;
    const std::size_t oldValueSize = merged.values.size();
    const std::size_t oldCoordinateSize = preciseCoordinates.size();
    merged.values.insert(merged.values.end(), cloud.values.begin(), cloud.values.end());
    preciseCoordinates.resize(oldCoordinateSize + cloud.pointCount());
    parallelPointRanges(cloud.pointCount(), [&](std::size_t begin, std::size_t end) {
      for (std::size_t pointIndex = begin; pointIndex < end; ++pointIndex) {
        float* destination = merged.values.data() + oldValueSize + pointIndex * merged.fields.size();
        const auto& coordinate = sourceCoordinates[pointIndex];
        // 显式按 NumPy `xyz @ R.T + t` 的逐行顺序累加；Eigen 的向量化/FMA
        // 会让恰落在 0.3m 体素边界的极少数点发生末位翻转。
        const double transformedX = coordinate[0] * transform(0, 0) +
                                    coordinate[1] * transform(0, 1) +
                                    coordinate[2] * transform(0, 2) + transform(0, 3);
        const double transformedY = coordinate[0] * transform(1, 0) +
                                    coordinate[1] * transform(1, 1) +
                                    coordinate[2] * transform(1, 2) + transform(1, 3);
        const double transformedZ = coordinate[0] * transform(2, 0) +
                                    coordinate[1] * transform(2, 1) +
                                    coordinate[2] * transform(2, 2) + transform(2, 3);
        destination[x] = static_cast<float>(transformedX);
        destination[y] = static_cast<float>(transformedY);
        destination[z] = static_cast<float>(transformedZ);
        preciseCoordinates[oldCoordinateSize + pointIndex] = {transformedX, transformedY, transformedZ};
      }
    });
    if (progress) progress({PipelineStage::Merge, fileIndex + 1U, pcdFiles.size(),
                            QString::fromStdString(pcdFiles[fileIndex].filename().string())});
  }

  MergeResult result{outputPath, pcdFiles.size(), merged.pointCount(), 0, 0, 0, 0, 0};
  sparseMergedGlobalCloud(&merged, &preciseCoordinates, refineSettings_, &result);
  merged.width = merged.pointCount(); merged.height = 1;
  QString error;
  if (!PointCloudIO::writePcdBinaryCompressed(
          outputPath, merged, &error, &preciseCoordinates))
    throw std::runtime_error(error.toStdString());
  return result;
}

MergeResult SceneMerger::mergeScenesToGlobal(
    const std::vector<SceneMergeSource>& scenes, const fs::path& outputPath,
    const CancellationToken& cancellation,
    const std::function<void(const StageProgress&)>& progress) const {
  if (scenes.empty()) throw std::invalid_argument("没有可合并的 refined_frames 场景");
  PcdCloud merged;
  merged.sourcePath = outputPath;
  std::vector<std::array<double, 3>> preciseCoordinates;
  MergeResult result{outputPath, 0U, 0U, 0U, 0U, 0U, 0U, 0U};

  for (std::size_t sceneIndex = 0U; sceneIndex < scenes.size(); ++sceneIndex) {
    if (cancellation.isCancelled()) throw std::runtime_error("任务已取消");
    const SceneMergeSource& scene = scenes[sceneIndex];
    if (scene.pcdFiles.empty()) continue;
    std::size_t staleFrames = 0U;
    const std::vector<fs::path> currentPcdFiles = filesInCurrentManifest(
        scene.pcdFiles, scene.frameManifestJson, &staleFrames);
    result.staleFramesSkipped += staleFrames;
    const std::vector<Pose> poses = readPoses(scene.poseJson, mergeSettings_);
    const Eigen::Matrix4d bodyToImu = bodyToImuFromPoseJson(
        scene.poseJson, scene.lidarImuCalibrationFile);
    // 最终 global_map.pcd 必须让所有场景落在同一个上游 INS 导航坐标系，
    // 因此这里有意不应用单场景 merge() 的 relativeToFirst/firstInverse。
    // 坐标链固定为 p_global = T_world_imu(t) * T_imu_body * p_body。
    // 这会保留 INS 原点；只有采集端把该原点配置为矿山原点时，它才等同于
    // “矿山原点”。本项目不会用经纬度另建矿山坐标系。
    for (const fs::path& pcdFile : currentPcdFiles) {
      if (cancellation.isCancelled()) throw std::runtime_error("任务已取消");
      std::vector<std::array<double, 3>> coordinates;
      PcdCloud cloud = PointCloudIO::readPcd(pcdFile, &coordinates);
      stripDetectionBoxLinePoints(&cloud, &coordinates);
      if (merged.fields.empty()) merged.fields = cloud.fields;
      else if (cloud.fields.size() != merged.fields.size() ||
               !std::equal(cloud.fields.begin(), cloud.fields.end(), merged.fields.begin(),
                           [](const PcdField& left, const PcdField& right) {
                             return left.name == right.name;
                           })) {
        throw std::runtime_error("场景 PCD 字段不一致: " + pcdFile.string());
      }
      const int x = cloud.fieldIndex("x"), y = cloud.fieldIndex("y"), z = cloud.fieldIndex("z");
      if (x < 0 || y < 0 || z < 0) throw std::runtime_error("合并 PCD 缺少 x/y/z");
      const Eigen::Matrix4d transform = nearestPose(
          poses, timestampValue(pcdFile), mergeSettings_.maxPoseDifferenceNs).matrix * bodyToImu;
      parallelPointRanges(cloud.pointCount(), [&](std::size_t begin, std::size_t end) {
        for (std::size_t pointIndex = begin; pointIndex < end; ++pointIndex) {
          float* point = cloud.values.data() + pointIndex * cloud.columns();
          const auto source = coordinates[pointIndex];
          const double transformedX = source[0] * transform(0, 0) +
              source[1] * transform(0, 1) + source[2] * transform(0, 2) + transform(0, 3);
          const double transformedY = source[0] * transform(1, 0) +
              source[1] * transform(1, 1) + source[2] * transform(1, 2) + transform(1, 3);
          const double transformedZ = source[0] * transform(2, 0) +
              source[1] * transform(2, 1) + source[2] * transform(2, 2) + transform(2, 3);
          point[x] = static_cast<float>(transformedX);
          point[y] = static_cast<float>(transformedY);
          point[z] = static_cast<float>(transformedZ);
          coordinates[pointIndex] = {transformedX, transformedY, transformedZ};
        }
      });
      for (std::size_t pointIndex = 0U; pointIndex < cloud.pointCount(); ++pointIndex) {
        const float* point = cloud.point(pointIndex);
        const auto& coordinate = coordinates[pointIndex];
        merged.values.insert(merged.values.end(), point, point + cloud.columns());
        preciseCoordinates.push_back(coordinate);
      }
      ++result.frameCount;
    }
    if (progress) progress({PipelineStage::Merge, sceneIndex + 1U, scenes.size(),
                            QString::fromStdString(scene.scene)});
  }
  // 所有场景和全部帧完成世界坐标变换、汇总后，再建立唯一的全局体素占用表。
  // 这样跨帧、跨场景落入同一体素的同类点也只保留一个。
  result.pointCount = merged.pointCount();
  sparseMergedGlobalCloud(&merged, &preciseCoordinates, refineSettings_, &result);
  merged.width = merged.pointCount();
  merged.height = 1U;
  result.pointCount = merged.pointCount();
  QString error;
  if (!PointCloudIO::writePcdBinaryCompressed(
          outputPath, merged, &error, &preciseCoordinates))
    throw std::runtime_error(error.toStdString());
  return result;
}

}  // namespace groundextractor
