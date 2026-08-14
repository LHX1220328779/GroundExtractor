#include "groundextractor/calibration/manual_calibration_workspace.hpp"
#include "groundextractor/core/preview_colors.hpp"
#include "groundextractor/io/point_cloud_io.hpp"
#include "groundextractor/core/navigation_trajectory_smoother.hpp"

#include <QFile>
#include <QTemporaryDir>

#include <cmath>
#include <stdexcept>

void testManualCalibrationWorkspace() {
  std::vector<std::int64_t> smoothingTimes;
  std::vector<Eigen::Vector3d> smoothingPositions;
  for (int index = 0; index < 31; ++index) {
    smoothingTimes.push_back(static_cast<std::int64_t>(index) * 100'000'000LL);
    Eigen::Vector3d position(index * 0.2, index * 0.05, index * 0.01);
    if (index == 10 || index == 20) position += Eigen::Vector3d(8.0, -6.0, 3.0);
    smoothingPositions.push_back(position);
  }
  const auto smoothed = groundextractor::smoothNavigationTranslations(
      smoothingTimes, smoothingPositions);
  if ((smoothed[10] - Eigen::Vector3d(2.0, 0.5, 0.1)).norm() > 0.05 ||
      (smoothed[20] - Eigen::Vector3d(4.0, 1.0, 0.2)).norm() > 0.05 ||
      (smoothed[15] - Eigen::Vector3d(3.0, 0.75, 0.15)).norm() > 0.05)
    throw std::runtime_error("20 km/h constrained XYZ trajectory smoothing");
  if (groundextractor::intensityRedYellowColor(0.0F, 0.0F, 10.0F) != qRgb(255, 0, 0) ||
      groundextractor::intensityRedYellowColor(5.0F, 0.0F, 10.0F) != qRgb(255, 128, 0) ||
      groundextractor::intensityRedYellowColor(10.0F, 0.0F, 10.0F) != qRgb(255, 255, 0))
    throw std::runtime_error("red-orange-yellow linear intensity palette");
  QTemporaryDir directory;
  if (!directory.isValid()) throw std::runtime_error("manual calibration temporary directory");
  const std::filesystem::path bag =
      std::filesystem::path(directory.path().toStdString()) / "Perception_test_01_x.bag";
  std::filesystem::create_directories(bag / "imu");
  std::filesystem::create_directories(bag / "front_lidar");

  QFile imu(QString::fromStdString((bag / "imu" / "IMU.csv").string()));
  if (!imu.open(QIODevice::WriteOnly)) throw std::runtime_error("manual calibration imu fixture");
  imu.write("1000000000,0,0,0,1,10,20,0\n"
            "1100000000,0,0,0,1,11,20,0\n"
            "1200000000,0,0,0,1,12,20,0\n");
  imu.close();

  groundextractor::RawPointCloud cloud;
  cloud.dimensions = 6;
  cloud.values = {5.F, 0.F, 0.F, 16.F, 0.F, 0.F};
  QString error;
  int intensity = 0;
  for (const std::int64_t timestamp : {1'000'000'000LL, 1'100'000'000LL, 1'200'000'000LL}) {
    cloud.values[3] = static_cast<float>(intensity);
    intensity += 10;
    const std::filesystem::path file =
        bag / "front_lidar" / (std::to_string(timestamp) + ".bin");
    if (!groundextractor::PointCloudIO::writeBin(file, cloud, &error))
      throw std::runtime_error(error.toStdString());
  }

  groundextractor::ManualCalibrationWorkspace workspace;
  workspace.load({bag});
  if (workspace.trajectory().size() != 3U)
    throw std::runtime_error("manual calibration trajectory load");
  const std::array<QPointF, 4> polygon{{QPointF(0.5, -1), QPointF(2.5, -1),
                                       QPointF(2.5, 1), QPointF(0.5, 1)}};
  const std::vector<std::size_t> selected = workspace.selectTrajectory({polygon});
  if (selected.size() != 2U || selected.front() != 1U || selected.back() != 2U)
    throw std::runtime_error("manual calibration trajectory area selection");
  const groundextractor::CalibrationCloudPreview preview =
      workspace.buildCloudPreview(selected, Eigen::Matrix4d::Identity(), 100U, 10U);
  if (preview.matchedLidarFrames != 2U || preview.loadedLidarFrames != 2U ||
      preview.points.size() != 2U || std::abs(preview.points.front().position.x() - 6.F) > 1e-5F)
    throw std::runtime_error("manual calibration selected cloud transform");
  if (preview.points.front().color != qRgb(255, 0, 0) ||
      preview.points.back().color != qRgb(255, 255, 0))
    throw std::runtime_error("manual calibration red-yellow intensity endpoints");

  const std::filesystem::path rtfRoot =
      std::filesystem::path(directory.path().toStdString()) / "rtfbag";
  std::filesystem::create_directories(rtfRoot);
  QFile selectedRtf(QString::fromStdString((rtfRoot / bag.filename()).string()));
  if (!selectedRtf.open(QIODevice::WriteOnly))
    throw std::runtime_error("selected rtf fixture");
  selectedRtf.write("rtf");
  selectedRtf.close();
  const std::filesystem::path staleBag =
      std::filesystem::path(directory.path().toStdString()) /
      "Perception_oldmine_01_x.bag";
  std::filesystem::create_directories(staleBag / "imu");
  std::filesystem::create_directories(staleBag / "front_lidar");
  QFile staleImu(QString::fromStdString((staleBag / "imu" / "IMU.csv").string()));
  if (!staleImu.open(QIODevice::WriteOnly)) throw std::runtime_error("stale imu fixture");
  staleImu.write("9000000000,0,0,0,1,900,900,0\n");
  staleImu.close();
  const std::vector<groundextractor::InputItem> selectedRtfInputs{{
      rtfRoot / bag.filename(), bag.filename(), false}};
  const auto resolvedBags =
      groundextractor::ManualCalibrationWorkspace::convertedBagDirectories(
          selectedRtfInputs, std::filesystem::path(directory.path().toStdString()));
  workspace.load({staleBag});
  workspace.load(resolvedBags);
  if (resolvedBags.size() != 1U || resolvedBags.front() != bag ||
      workspace.trajectory().size() != 3U ||
      workspace.trajectory().front().timestamp != 1'000'000'000LL)
    throw std::runtime_error(
        "current rtf selection must exclude stale mine calibration trajectory");

  const std::filesystem::path denseBag =
      std::filesystem::path(directory.path().toStdString()) /
      "Perception_test_01_dense.bag";
  std::filesystem::create_directories(denseBag / "imu");
  std::filesystem::create_directories(denseBag / "front_lidar");
  QFile denseImu(QString::fromStdString((denseBag / "imu" / "IMU.csv").string()));
  if (!denseImu.open(QIODevice::WriteOnly))
    throw std::runtime_error("dense IMU fixture");
  denseImu.write(
      "1000000000,0,0,0,1,0.00,0,0\n"
      "1010000000,0,0,0,1,0.01,0,0\n"
      "1020000000,0,0,0,1,0.02,0,0\n"
      "1030000000,0,0,0,1,0.03,0,0\n"
      "1040000000,0,0,0,1,0.04,0,0\n"
      "1050000000,0,0,0,1,0.05,0,0\n"
      "1060000000,0,0,0,1,0.06,0,0\n"
      "1070000000,0,0,0,1,0.07,0,0\n"
      "1080000000,0,0,0,1,0.08,0,0\n"
      "1090000000,0,0,0,1,0.09,0,0\n"
      "1100000000,0,0,0,1,0.10,0,0\n");
  denseImu.close();
  cloud.values[3] = 5.F;
  const std::filesystem::path denseLidar =
      denseBag / "front_lidar" / "1050000000.bin";
  if (!groundextractor::PointCloudIO::writeBin(denseLidar, cloud, &error))
    throw std::runtime_error(error.toStdString());

  groundextractor::ManualCalibrationWorkspace denseWorkspace;
  denseWorkspace.load({denseBag});
  std::size_t matchedTrajectoryPoints = 0U;
  for (const auto& point : denseWorkspace.trajectory())
    if (!point.lidarFile.empty()) ++matchedTrajectoryPoints;
  const std::array<QPointF, 4> densePolygon{{QPointF(-1, -1), QPointF(1, -1),
                                             QPointF(1, 1), QPointF(-1, 1)}};
  const std::vector<std::size_t> denseSelected =
      denseWorkspace.selectTrajectory({densePolygon});
  const auto densePreview = denseWorkspace.buildCloudPreview(
      denseSelected, Eigen::Matrix4d::Identity(), 100U, 10U);
  if (denseWorkspace.trajectory().size() != 11U || matchedTrajectoryPoints != 1U ||
      denseWorkspace.trajectoryPreview().size() != 11U ||
      denseSelected.size() != 1U || densePreview.selectedTrajectoryPoints != 1U ||
      densePreview.matchedLidarFrames != 1U || densePreview.loadedLidarFrames != 1U)
    throw std::runtime_error(
        "100 Hz IMU selection must map one-to-one to the 10 Hz lidar frame");

  std::vector<std::int64_t> motionTimes;
  std::vector<Eigen::Vector3d> motionPositions;
  std::vector<Eigen::Quaterniond> motionRotations;
  for (int index = 0; index < 8; ++index) {
    motionTimes.push_back(static_cast<std::int64_t>(index) * 100'000'000LL);
    motionPositions.emplace_back(index * 0.1, 0.0, 0.0);
    motionRotations.push_back(Eigen::Quaterniond::Identity());
  }
  const auto motionKeyframes = groundextractor::selectNavigationMotionKeyframes(
      motionTimes, motionPositions, motionRotations);
  if (motionKeyframes != std::vector<std::size_t>({0U, 3U, 6U}))
    throw std::runtime_error("shared calibration/merge motion keyframe selection");
}
