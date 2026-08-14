#include "groundextractor/core/settings.hpp"
#include "groundextractor/calibration/lidar_imu_calibration.hpp"
#include "groundextractor/dataset/hb_dataset_processor.hpp"
#include "groundextractor/io/point_cloud_io.hpp"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>

#include <array>
#include <cmath>
#include <set>
#include <stdexcept>

namespace {

QByteArray transformMatrix(double x) {
  return QByteArray("[1,0,0,") + QByteArray::number(x) +
         ",0,1,0,0,0,0,1,0,0,0,0,1]";
}

}  // namespace

void testHbDatasetProcessor() {
  QTemporaryDir directory;
  if (!directory.isValid()) throw std::runtime_error("four-lidar temporary directory");
  const std::filesystem::path root = directory.path().toStdString();
  const std::filesystem::path bag =
      root / "Perception_quad_02_Test_2020-02-01_1.bag";
  const std::array<const char*, 4> lidarNames{
      "front_left_lidar", "front_right_lidar", "back_lidar", "front_lidar"};
  QString error;
  for (std::size_t index = 0U; index < lidarNames.size(); ++index) {
    for (const int timestamp : {100, 200, 300}) {
      const std::filesystem::path file = bag / lidarNames[index] /
          (std::to_string(timestamp) + ".bin");
      groundextractor::RawPointCloud cloud;
      cloud.sourcePath = file;
      cloud.dimensions = 6;
      cloud.values = {10.0F, 0.0F, 0.0F, static_cast<float>(index + 1U), 0.0F, 0.0F};
      if (!groundextractor::PointCloudIO::writeBin(file, cloud, &error))
        throw std::runtime_error(error.toStdString());
    }
  }
  std::filesystem::create_directories(bag / "imu");
  QFile imu(QString::fromStdString((bag / "imu" / "IMU.csv").string()));
  if (!imu.open(QIODevice::WriteOnly)) throw std::runtime_error("four-lidar imu fixture");
  imu.write("100,0,0,0,1,0,0,0\n"
            "200,0,0,0,1,1,0,0\n"
            "300,0,0,0,1,2,0,0\n");
  imu.close();

  const std::filesystem::path cameraBag =
      root / "Camera_quad_02_Test_2020-02-01_1.bag";
  std::filesystem::create_directories(cameraBag / "71");
  for (const int timestamp : {110, 160, 210, 260, 310}) {
    QFile image(QString::fromStdString(
        (cameraBag / "71" / (std::to_string(timestamp) + ".jpeg")).string()));
    if (!image.open(QIODevice::WriteOnly))
      throw std::runtime_error("camera sibling fixture");
    image.write("jpeg-fixture");
  }
  const std::vector<groundextractor::BagDescriptor> discovered =
      groundextractor::HbDatasetProcessor::discoverBags(
          {{root, "root", true}});
  if (discovered.size() != 1U || discovered.front().path != bag)
    throw std::runtime_error("camera companion bag must not become a dataset scene");

  const std::filesystem::path calibration =
      root / "calibration_quad" / "calibration" / "perception_truck02.json";
  std::filesystem::create_directories(calibration.parent_path());
  QFile calibrationFile(QString::fromStdString(calibration.string()));
  if (!calibrationFile.open(QIODevice::WriteOnly))
    throw std::runtime_error("four-lidar calibration fixture");
  calibrationFile.write(
      QByteArray("{\"lidar\":[{") +
      "\"transform_matrix_lidar_1\":" + transformMatrix(1.0) + "," +
      "\"transform_matrix_lidar_2\":" + transformMatrix(2.0) + "," +
      "\"transform_matrix_lidar_3\":" + transformMatrix(3.0) + "," +
      "\"transform_matrix_lidar_6\":" + transformMatrix(4.0) + "}]}" );
  calibrationFile.close();
  Eigen::Matrix4d frontToImu = Eigen::Matrix4d::Identity();
  const std::filesystem::path generated =
      root / "calibration_quad" / "sensor-imu_calibration" /
      calibration.filename();
  if (!groundextractor::LidarImuCalibration::writeTransform(
          calibration, generated, frontToImu, &error))
    throw std::runtime_error(error.toStdString());

  groundextractor::DatasetSettings settings =
      groundextractor::SettingsCodec::defaults().dataset;
  settings.mergeLidars = true;
  settings.smoothNavigationTrajectory = false;
  settings.copyCameras = false;
  settings.maxSweeps = 1;
  settings.skipCompleted = false;
  groundextractor::CancellationToken cancellation;
  const groundextractor::BagDescriptor descriptor{
      bag, "quad", "02", "2020-02-01"};
  groundextractor::HbDatasetProcessor processor;
  const std::filesystem::path output = root / "dataset";
  processor.process(descriptor, output, root, root, settings, cancellation);

  const groundextractor::RawPointCloud merged = groundextractor::PointCloudIO::readBin(
      output / "2020-02-01" / "lidars" / "LIDAR_CAR" / "LIDAR_100.bin", 6);
  if (merged.pointCount() != 4U)
    throw std::runtime_error("LIDAR_CAR must contain all four lidar clouds");
  std::set<int> intensityIds;
  std::set<int> transformedX;
  for (std::size_t index = 0U; index < merged.pointCount(); ++index) {
    const float* point = merged.point(index);
    intensityIds.insert(static_cast<int>(std::lround(point[3])));
    transformedX.insert(static_cast<int>(std::lround(point[0])));
  }
  if (intensityIds != std::set<int>({1, 2, 3, 4}) ||
      transformedX != std::set<int>({7, 8, 9, 10}))
    throw std::runtime_error(
        "four lidar transforms from manual rear-axle calibration must all contribute");

  QFile outputCalibration(QString::fromStdString(
      (output / "2020-02-01" / "calib.json").string()));
  if (!outputCalibration.open(QIODevice::ReadOnly))
    throw std::runtime_error("dataset lidar-后轴中心 calibration read");
  const QJsonArray lidarCarToRearAxle = QJsonDocument::fromJson(outputCalibration.readAll())
      .object().value(QStringLiteral("LIDAR_REAR_AXLE")).toObject()
      .value(QStringLiteral("transform_matrix")).toArray();
  if (lidarCarToRearAxle.size() != 16 ||
      std::abs(lidarCarToRearAxle.at(3).toDouble()) > 1e-9)
    throw std::runtime_error(
        "four-lidar output already in rear-axle coordinates must use identity downstream transform");

  settings.skipCompleted = true;
  settings.maxSweeps = 2;
  settings.copyCameras = true;
  settings.imageSamplingStride = 2;
  processor.process(descriptor, output, root, root, settings, cancellation);
  const std::filesystem::path lidarOutput =
      output / "2020-02-01" / "lidars" / "LIDAR_CAR";
  std::size_t outputFrames = 0U;
  for (const std::filesystem::directory_entry& entry :
       std::filesystem::directory_iterator(lidarOutput))
    if (entry.is_regular_file() && entry.path().extension() == ".bin") ++outputFrames;
  QFile metaFile(QString::fromStdString((output / "2020-02-01" / "meta.json").string()));
  if (!metaFile.open(QIODevice::ReadOnly)) throw std::runtime_error("sampling meta read");
  const QJsonObject meta = QJsonDocument::fromJson(metaFile.readAll()).object();
  QFile poseFile(QString::fromStdString((output / "2020-02-01" / "pose.json").string()));
  if (!poseFile.open(QIODevice::ReadOnly)) throw std::runtime_error("sampling pose read");
  const QJsonObject poses = QJsonDocument::fromJson(poseFile.readAll()).object();
  QFile originalMetaBytes(QString::fromStdString(
      (output / "2020-02-01" / "meta.json").string()));
  QFile originalPoseBytes(QString::fromStdString(
      (output / "2020-02-01" / "pose.json").string()));
  if (!originalMetaBytes.open(QIODevice::ReadOnly) ||
      !originalPoseBytes.open(QIODevice::ReadOnly))
    throw std::runtime_error("original sidecar preservation fixture");
  const QByteArray metaBeforeSmoothing = originalMetaBytes.readAll();
  const QByteArray poseBeforeSmoothing = originalPoseBytes.readAll();
  const QJsonArray cameraFrames = meta.value(QStringLiteral("key_frame")).toObject()
      .value(QStringLiteral("CAMERA_FRONT_MIDDLE")).toArray();
  const QJsonObject imagePose = poses.value(QStringLiteral("110")).toObject();
  if (outputFrames != 2U ||
      std::filesystem::exists(lidarOutput / "LIDAR_200.bin") ||
      meta.value(QStringLiteral("sampling_stride")).toInt() != 2 ||
      meta.value(QStringLiteral("lidar_sampling_stride")).toInt() != 2 ||
      meta.value(QStringLiteral("image_sampling_stride")).toInt() != 2 ||
      std::abs(meta.value(QStringLiteral("camera_sampled_frame_rate")).toDouble() -
               15.0) > 1e-9 ||
      meta.value(QStringLiteral("time_sync_schema")).toString() !=
          QStringLiteral("sensor_to_nearest_imu_v1") ||
      meta.value(QStringLiteral("duration")).toInt() != 2 ||
      cameraFrames.size() != 3 ||
      !std::filesystem::is_regular_file(
          output / "2020-02-01" / "cameras" / "CAMERA_FRONT_MIDDLE" / "110.jpeg") ||
      imagePose.value(QStringLiteral("imu_timestamp_ns")).toString() !=
          QStringLiteral("100") ||
      imagePose.value(QStringLiteral("time_difference_ns")).toInt() != 10 ||
      !poses.contains(QStringLiteral("100")) || poses.contains(QStringLiteral("200")) ||
      !poses.contains(QStringLiteral("300")))
    throw std::runtime_error(
        "independent lidar/image sampling must regenerate synchronized manifests: frames=" +
        std::to_string(outputFrames) + " stride=" +
        std::to_string(meta.value(QStringLiteral("sampling_stride")).toInt()) +
        " cameras=" + std::to_string(cameraFrames.size()) +
        " pose100=" + std::to_string(poses.contains(QStringLiteral("100"))) +
        " pose200=" + std::to_string(poses.contains(QStringLiteral("200"))) +
        " pose300=" + std::to_string(poses.contains(QStringLiteral("300"))));

  settings.smoothNavigationTrajectory = true;
  processor.process(descriptor, output, root, root, settings, cancellation);
  QFile preservedMeta(QString::fromStdString(
      (output / "2020-02-01" / "meta.json").string()));
  QFile preservedPose(QString::fromStdString(
      (output / "2020-02-01" / "pose.json").string()));
  QFile sidecarMeta(QString::fromStdString(
      (output / "2020-02-01" / "meta_smoothed.json").string()));
  QFile sidecarPose(QString::fromStdString(
      (output / "2020-02-01" / "pose_smoothed.json").string()));
  if (!preservedMeta.open(QIODevice::ReadOnly) ||
      !preservedPose.open(QIODevice::ReadOnly) ||
      !sidecarMeta.open(QIODevice::ReadOnly) ||
      !sidecarPose.open(QIODevice::ReadOnly) ||
      preservedMeta.readAll() != metaBeforeSmoothing ||
      preservedPose.readAll() != poseBeforeSmoothing ||
      !QJsonDocument::fromJson(sidecarMeta.readAll()).object()
           .value(QStringLiteral("navigation_trajectory_smoothed")).toBool() ||
      QJsonDocument::fromJson(sidecarPose.readAll()).object().isEmpty())
    throw std::runtime_error(
        "smoothing must create sidecar JSON without changing original JSON");
}
