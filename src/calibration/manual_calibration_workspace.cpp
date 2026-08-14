#include "groundextractor/calibration/manual_calibration_workspace.hpp"

#include "groundextractor/core/preview_colors.hpp"
#include "groundextractor/core/navigation_trajectory_smoother.hpp"
#include "groundextractor/io/point_cloud_io.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <cctype>

namespace groundextractor {
namespace {

struct TimedLidar {
  std::int64_t timestamp{};
  fs::path path;
};

std::vector<std::string> splitCsv(const std::string& line) {
  std::vector<std::string> columns;
  std::size_t begin = 0U;
  for (std::size_t end = 0U; end <= line.size(); ++end) {
    if (end == line.size() || line[end] == ',') {
      columns.push_back(line.substr(begin, end - begin));
      begin = end + 1U;
    }
  }
  return columns;
}

std::int64_t lidarTimestamp(const fs::path& path) {
  std::string text = path.stem().string();
  const std::size_t underscore = text.rfind('_');
  if (underscore != std::string::npos) text = text.substr(underscore + 1U);
  std::int64_t timestamp{};
  const auto [end, error] = std::from_chars(
      text.data(), text.data() + text.size(), timestamp);
  return error == std::errc{} && end == text.data() + text.size() ? timestamp : 0;
}

std::vector<TimedLidar> lidarFiles(const fs::path& bag,
                                   const std::string& lidarDirectory) {
  std::vector<TimedLidar> files;
  const fs::path directory = bag / lidarDirectory;
  if (!fs::is_directory(directory)) return files;
  for (const fs::directory_entry& entry : fs::directory_iterator(directory)) {
    if (!entry.is_regular_file() || entry.path().extension() != ".bin") continue;
    const std::int64_t timestamp = lidarTimestamp(entry.path());
    if (timestamp > 0) files.push_back({timestamp, entry.path()});
  }
  std::sort(files.begin(), files.end(), [](const TimedLidar& left, const TimedLidar& right) {
    return left.timestamp < right.timestamp;
  });
  return files;
}

fs::path imuCsv(const fs::path& bag) {
  const fs::path directory = bag / "imu";
  if (!fs::is_directory(directory)) return {};
  std::vector<fs::path> files;
  for (const fs::directory_entry& entry : fs::directory_iterator(directory))
    if (entry.is_regular_file() && entry.path().extension() == ".csv")
      files.push_back(entry.path());
  std::sort(files.begin(), files.end());
  return files.empty() ? fs::path{} : files.front();
}

bool pointInPolygon(double x, double y, const std::array<QPointF, 4>& polygon) {
  bool inside = false;
  for (std::size_t i = 0U, j = polygon.size() - 1U; i < polygon.size(); j = i++) {
    const QPointF& a = polygon[i];
    const QPointF& b = polygon[j];
    const bool crosses = (a.y() > y) != (b.y() > y);
    if (crosses && x < (b.x() - a.x()) * (y - a.y()) /
                           (b.y() - a.y() + std::numeric_limits<double>::epsilon()) + a.x())
      inside = !inside;
  }
  return inside;
}

bool isBagFile(const fs::path& path) {
  std::string extension = path.extension().string();
  std::transform(extension.begin(), extension.end(), extension.begin(),
                 [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
  return extension == ".bag";
}

}  // namespace

std::vector<fs::path> ManualCalibrationWorkspace::convertedBagDirectories(
    const std::vector<InputItem>& rtfInputs, const fs::path& dataClipRoot) {
  std::set<std::string> selectedBagNames;
  for (const InputItem& input : rtfInputs) {
    std::error_code error;
    if (fs::is_regular_file(input.sourcePath, error)) {
      if (isBagFile(input.sourcePath))
        selectedBagNames.insert(input.sourcePath.filename().string());
      continue;
    }
    error.clear();
    if (!fs::is_directory(input.sourcePath, error)) continue;
    for (fs::recursive_directory_iterator iterator(
             input.sourcePath, fs::directory_options::skip_permission_denied, error), end;
         iterator != end; iterator.increment(error)) {
      if (error) {
        error.clear();
        continue;
      }
      if (iterator->is_regular_file() && isBagFile(iterator->path()))
        selectedBagNames.insert(iterator->path().filename().string());
    }
  }

  std::vector<fs::path> directories;
  directories.reserve(selectedBagNames.size());
  for (const std::string& name : selectedBagNames) {
    const fs::path converted = dataClipRoot / name;
    std::error_code error;
    if (fs::is_directory(converted, error)) directories.push_back(converted);
  }
  return directories;
}

void ManualCalibrationWorkspace::load(const std::vector<fs::path>& bagDirectories,
                                      std::int64_t lidarToleranceNs,
                                      bool smoothNavigationTrajectory,
                                      const std::string& lidarDirectory) {
  trajectory_.clear();
  rawTrajectory_.clear();
  for (const fs::path& bag : bagDirectories) {
    const std::vector<TimedLidar> lidars = lidarFiles(bag, lidarDirectory);
    const fs::path csv = imuCsv(bag);
    if (csv.empty()) continue;
    std::ifstream input(csv);
    if (!input) throw std::runtime_error("无法读取后轴轨迹: " + csv.string());
    std::vector<CalibrationTrajectoryPoint> bagTrajectory;
    for (std::string line; std::getline(input, line);) {
      const std::vector<std::string> columns = splitCsv(line);
      if (columns.size() < 8U) continue;
      try {
        CalibrationTrajectoryPoint point;
        point.timestamp = std::stoll(columns[0]);
        // 后轴轨迹文件 data_clip/imu/IMU.csv（路径名为历史兼容）的列为
        // timestamp_ns,qx,qy,qz,qw,tx,ty,tz，与 pose.json 保持 xyzw 顺序。
        // 这些是上游组合导航已融合的后轴姿态/局部位置，不是本工具积分得到的。
        point.imuRotation = Eigen::Quaterniond(
            std::stod(columns[4]), std::stod(columns[1]),
            std::stod(columns[2]), std::stod(columns[3]));
        if (point.imuRotation.norm() <= 1e-12) continue;
        point.imuRotation.normalize();
        point.imuTranslation = Eigen::Vector3d(
            std::stod(columns[5]), std::stod(columns[6]), std::stod(columns[7]));
        if (!point.imuTranslation.allFinite()) continue;
        bagTrajectory.push_back(std::move(point));
      } catch (const std::exception&) {
      }
    }
    std::sort(bagTrajectory.begin(), bagTrajectory.end(),
              [](const CalibrationTrajectoryPoint& left,
                 const CalibrationTrajectoryPoint& right) {
                return left.timestamp < right.timestamp;
              });

    // 保留完整高频后轴轨迹供左侧显示，但只允许与雷达帧匹配的后轴点
    // 参与框选。旧实现从每个 100 Hz 轨迹点反查最近的 10 Hz 雷达帧，
    // 同一雷达帧会被约十个轨迹点重复占用。
    std::vector<std::int64_t> lidarTimestamps;
    std::vector<std::int64_t> navigationTimestamps;
    lidarTimestamps.reserve(lidars.size());
    navigationTimestamps.reserve(bagTrajectory.size());
    for (const TimedLidar& lidar : lidars)
      lidarTimestamps.push_back(lidar.timestamp);
    for (const CalibrationTrajectoryPoint& point : bagTrajectory)
      navigationTimestamps.push_back(point.timestamp);
    const auto matches = matchLidarToNavigationOneToOne(
        lidarTimestamps, navigationTimestamps, lidarToleranceNs);
    for (std::size_t lidarIndex = 0U; lidarIndex < matches.size(); ++lidarIndex) {
      if (matches[lidarIndex] == kUnmatchedNavigationIndex) continue;
      bagTrajectory[matches[lidarIndex]].lidarFile = lidars[lidarIndex].path;
    }
    const std::vector<CalibrationTrajectoryPoint> rawBagTrajectory = bagTrajectory;
    if (smoothNavigationTrajectory && bagTrajectory.size() >= 3U) {
      std::vector<std::int64_t> timestamps;
      std::vector<Eigen::Vector3d> translations;
      timestamps.reserve(bagTrajectory.size());
      translations.reserve(bagTrajectory.size());
      for (const CalibrationTrajectoryPoint& point : bagTrajectory) {
        timestamps.push_back(point.timestamp);
        translations.push_back(point.imuTranslation);
      }
      const auto smoothed = smoothNavigationTranslations(timestamps, translations);
      for (std::size_t index = 0U; index < bagTrajectory.size(); ++index)
        bagTrajectory[index].imuTranslation = smoothed[index];
    }
    trajectory_.insert(trajectory_.end(),
                       std::make_move_iterator(bagTrajectory.begin()),
                       std::make_move_iterator(bagTrajectory.end()));
    rawTrajectory_.insert(rawTrajectory_.end(), rawBagTrajectory.begin(),
                          rawBagTrajectory.end());
  }
  std::sort(trajectory_.begin(), trajectory_.end(),
            [](const CalibrationTrajectoryPoint& left,
               const CalibrationTrajectoryPoint& right) {
              return left.timestamp < right.timestamp;
            });
  std::sort(rawTrajectory_.begin(), rawTrajectory_.end(),
            [](const CalibrationTrajectoryPoint& left,
               const CalibrationTrajectoryPoint& right) {
              return left.timestamp < right.timestamp;
            });
  if (trajectory_.empty())
    throw std::runtime_error("所选 data_clip 中没有有效后轴轨迹");
  // rawTrajectory_ 始终保留 CSV 原值；trajectory_ 是可平滑的内存副本。
  // 这里只为标定 UI 的数值稳定性和显示范围减去首个轨迹点。origin_ 不会
  // 写回原始后轴轨迹文件/pose.json，也不会改变最终地图的坐标原点。
  origin_ = trajectory_.front().imuTranslation;
}

void ManualCalibrationWorkspace::setSmoothNavigationTrajectory(bool enabled) {
  if (rawTrajectory_.empty()) return;
  trajectory_ = rawTrajectory_;
  if (enabled) {
    std::vector<std::int64_t> timestamps;
    std::vector<Eigen::Vector3d> translations;
    timestamps.reserve(trajectory_.size());
    translations.reserve(trajectory_.size());
    for (const CalibrationTrajectoryPoint& point : trajectory_) {
      timestamps.push_back(point.timestamp);
      translations.push_back(point.imuTranslation);
    }
    const auto smoothed = smoothNavigationTranslations(timestamps, translations);
    for (std::size_t index = 0U; index < trajectory_.size(); ++index)
      trajectory_[index].imuTranslation = smoothed[index];
  }
  origin_ = trajectory_.front().imuTranslation;
}

std::vector<PreviewPoint> ManualCalibrationWorkspace::trajectoryPreview(
    const std::vector<std::size_t>& selected) const {
  std::vector<bool> selectedFlags(trajectory_.size(), false);
  for (const std::size_t index : selected)
    if (index < selectedFlags.size()) selectedFlags[index] = true;
  std::vector<PreviewPoint> preview;
  preview.reserve(trajectory_.size());
  for (std::size_t index = 0U; index < trajectory_.size(); ++index) {
    const Eigen::Vector3d local = trajectory_[index].imuTranslation - origin_;
    const bool active = selectedFlags[index];
    preview.push_back({QVector3D(local.x(), local.y(), local.z()),
                       active ? qRgb(255, 45, 45)
                              : (trajectory_[index].lidarFile.empty()
                                     ? qRgb(115, 125, 140) : qRgb(245, 245, 255))});
  }
  return preview;
}

std::vector<std::size_t> ManualCalibrationWorkspace::selectTrajectory(
    const std::vector<std::array<QPointF, 4>>& polygons) const {
  std::vector<std::size_t> selected;
  if (polygons.empty()) return selected;
  for (std::size_t index = 0U; index < trajectory_.size(); ++index) {
    if (trajectory_[index].lidarFile.empty()) continue;
    const Eigen::Vector3d local = trajectory_[index].imuTranslation - origin_;
    for (const auto& polygon : polygons) {
      if (pointInPolygon(local.x(), local.y(), polygon)) {
        selected.push_back(index);
        break;
      }
    }
  }
  return selected;
}

CalibrationCloudPreview ManualCalibrationWorkspace::buildCloudPreview(
    const std::vector<std::size_t>& selected,
    const Eigen::Matrix4d& lidarToImu,
    std::size_t maximumPoints,
    std::size_t maximumFrames) const {
  CalibrationCloudPreview result;
  result.selectedTrajectoryPoints = selected.size();

  // load() 已保证一对一匹配；这里仍按文件去重，防御重复输入 bag/path。
  std::map<fs::path, std::size_t> matched;
  for (const std::size_t index : selected) {
    if (index >= trajectory_.size() || trajectory_[index].lidarFile.empty()) continue;
    const fs::path& file = trajectory_[index].lidarFile;
    const auto existing = matched.find(file);
    if (existing == matched.end() ||
        std::llabs(trajectory_[index].timestamp - lidarTimestamp(file)) <
            std::llabs(trajectory_[existing->second].timestamp - lidarTimestamp(file)))
      matched[file] = index;
  }
  result.matchedLidarFrames = matched.size();

  std::vector<std::size_t> matchedIndices;
  matchedIndices.reserve(matched.size());
  for (const auto& [file, index] : matched) {
    (void)file;
    matchedIndices.push_back(index);
  }
  std::sort(matchedIndices.begin(), matchedIndices.end(), [this](std::size_t left,
                                                                 std::size_t right) {
    return trajectory_[left].timestamp < trajectory_[right].timestamp;
  });

  std::vector<std::int64_t> motionTimestamps;
  std::vector<Eigen::Vector3d> motionTranslations;
  std::vector<Eigen::Quaterniond> motionRotations;
  for (const std::size_t index : matchedIndices) {
    motionTimestamps.push_back(trajectory_[index].timestamp);
    motionTranslations.push_back(trajectory_[index].imuTranslation);
    motionRotations.push_back(trajectory_[index].imuRotation);
  }
  const auto acceptedPositions = selectNavigationMotionKeyframes(
      motionTimestamps, motionTranslations, motionRotations);
  std::vector<std::size_t> accepted;
  accepted.reserve(acceptedPositions.size());
  for (const std::size_t position : acceptedPositions)
    accepted.push_back(matchedIndices[position]);

  if (maximumFrames > 0U && accepted.size() > maximumFrames) {
    std::vector<std::size_t> sampled;
    sampled.reserve(maximumFrames);
    if (maximumFrames == 1U) {
      sampled.push_back(accepted.front());
    } else {
      for (std::size_t i = 0U; i < maximumFrames; ++i)
        sampled.push_back(accepted[i * (accepted.size() - 1U) / (maximumFrames - 1U)]);
    }
    accepted = std::move(sampled);
    result.frameLimitApplied = true;
  }
  result.loadedLidarFrames = accepted.size();
  if (accepted.empty()) return result;

  std::size_t estimatedPoints = 0U;
  for (const std::size_t index : accepted) {
    std::error_code error;
    estimatedPoints += fs::file_size(trajectory_[index].lidarFile, error) /
                       (sizeof(float) * 6U);
  }
  const std::size_t stride = maximumPoints == 0U ? 1U :
      std::max<std::size_t>(1U, (estimatedPoints + maximumPoints - 1U) / maximumPoints);
  result.points.reserve(std::min(estimatedPoints, maximumPoints));
  std::vector<float> intensities;
  intensities.reserve(std::min(estimatedPoints, maximumPoints));

  for (const std::size_t index : accepted) {
    const CalibrationTrajectoryPoint& pose = trajectory_[index];
    const RawPointCloud cloud = PointCloudIO::readBin(pose.lidarFile, 6);
    const Eigen::Matrix3d worldRotation = pose.imuRotation.toRotationMatrix();
    for (std::size_t pointIndex = 0U; pointIndex < cloud.pointCount(); pointIndex += stride) {
      const float* point = cloud.point(pointIndex);
      const double radius = std::sqrt(static_cast<double>(point[0]) * point[0] +
                                      static_cast<double>(point[1]) * point[1] +
                                      static_cast<double>(point[2]) * point[2]);
      if (radius <= 3.0 || radius >= 30.0) continue;
      const Eigen::Vector4d lidar(point[0], point[1], point[2], 1.0);
      const Eigen::Vector3d imu = (lidarToImu * lidar).head<3>();
      // 标定预览链：当前雷达点先经手调外参变换到后轴，再用该时刻的
      // 组合导航姿态和平移放进轨迹坐标；最后仅为 UI 显示减去首点 origin_。
      const Eigen::Vector3d world =
          worldRotation * imu + pose.imuTranslation - origin_;
      if (!world.allFinite()) continue;
      result.points.push_back({QVector3D(world.x(), world.y(), world.z()),
                               qRgb(255, 0, 0)});
      intensities.push_back(point[3]);
    }
  }
  const auto [minimumIntensity, maximumIntensity] = intensityMinMaxRange(intensities);
  for (std::size_t index = 0U; index < result.points.size(); ++index)
    result.points[index].color = intensityRedYellowColor(
        intensities[index], minimumIntensity, maximumIntensity);
  return result;
}

}  // namespace groundextractor
