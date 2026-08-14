#include "groundextractor/calibration/lidar_imu_calibration.hpp"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>

#include <array>
#include <cmath>
#include <filesystem>
#include <stdexcept>

#include <Eigen/LU>

void testLidarImuCalibration() {
  QTemporaryDir directory;
  if (!directory.isValid()) throw std::runtime_error("lidar-后轴中心 temporary directory");

  const std::filesystem::path root = directory.path().toStdString();
  const std::filesystem::path package = root / "calibration_wuhu_2026.01.22_v5.0.6";
  const std::filesystem::path source = package / "calibration" / "perception_truck28.json";
  const std::filesystem::path staleLocation =
      root / "chongqing" / "lidar_imu_calibration";
  std::filesystem::create_directories(source.parent_path());
  QFile sourceFixture(QString::fromStdString(source.string()));
  if (!sourceFixture.open(QIODevice::WriteOnly))
    throw std::runtime_error("lidar-后轴中心 source fixture");
  sourceFixture.write(
      "{\"update_time\":\"fixture\",\"truck_num\":28,\"lidar\":[{"
      "\"transform_matrix_lidar_1\":[0,-1,0,0,1,0,0,2,0,0,1,0,0,0,0,1],"
      "\"transform_matrix_lidar_2\":[1,0,0,-2,0,1,0,0,0,0,1,1,0,0,0,1],"
      "\"transform_matrix_lidar_3\":[1,0,0,0,0,1,0,3,0,0,1,2,0,0,0,1],"
      "\"transform_matrix_lidar_6\":[1,0,0,1,0,1,0,0,0,0,1,0,0,0,0,1]}],"
      "\"midrange_camera\":[{\"tf_lidar_to_camera\":[1,0,0,10,0,1,0,0,0,0,1,0,0,0,0,1]}]}");
  sourceFixture.close();

  const std::filesystem::path generated =
      groundextractor::LidarImuCalibration::generatedPath(source, staleLocation);
  const std::filesystem::path expected =
      package / "sensor-imu_calibration" / source.filename();
  if (generated != expected)
    throw std::runtime_error("lidar-后轴中心 output must be sibling of source calibration directory");

  Eigen::Matrix4d frontToImu = Eigen::Matrix4d::Identity();
  frontToImu(0, 3) = 3.0;
  QString error;
  if (!groundextractor::LidarImuCalibration::writeTransform(
          source, expected, frontToImu, &error))
    throw std::runtime_error(error.toStdString());

  QFile generatedFile(QString::fromStdString(expected.string()));
  if (!generatedFile.open(QIODevice::ReadOnly))
    throw std::runtime_error("generated lidar-后轴中心 read");
  const QJsonObject generatedObject =
      QJsonDocument::fromJson(generatedFile.readAll()).object();
  const QJsonObject transforms =
      generatedObject.value(QStringLiteral("transforms")).toObject();
  const QJsonObject generatedLidar =
      generatedObject.value(QStringLiteral("lidar")).toArray().at(0).toObject();
  if (generatedObject.value(QStringLiteral("schema_version")).toInt() != 4 ||
      generatedObject.value(QStringLiteral("update_time")).toString() !=
          QStringLiteral("fixture") ||
      generatedObject.value(QStringLiteral("truck_num")).toInt() != 28 ||
      generatedObject.value(QStringLiteral("lidar_transform_semantics")).toString() !=
          QStringLiteral("lidar_to_body_rear_axle") ||
      generatedObject.value(QStringLiteral("rear_axle_coordinate_correction"))
              .toArray().size() != 16 ||
      transforms.size() != 3 || generatedLidar.size() != 4 ||
      transforms.value(QStringLiteral("front_lidar_to_rear_axle")).toObject()
              .value(QStringLiteral("transform_matrix")).toArray().size() != 16 ||
      transforms.value(QStringLiteral("back_lidar_to_rear_axle")).toObject()
              .value(QStringLiteral("transform_matrix")).toArray().size() != 16 ||
      transforms.value(QStringLiteral("midrange_camera_to_rear_axle")).toObject()
              .value(QStringLiteral("transform_matrix")).toArray().size() != 16)
    throw std::runtime_error(
        "generated file must preserve source calibration and contain four refined lidar transforms");

  const auto matrixFromJson = [](const QJsonArray& values) {
    if (values.size() != 16) throw std::runtime_error("test calibration matrix size");
    Eigen::Matrix4d matrix;
    for (int index = 0; index < 16; ++index)
      matrix(index / 4, index % 4) = values.at(index).toDouble();
    return matrix;
  };
  const std::array<QString, 4> lidarKeys{
      QStringLiteral("transform_matrix_lidar_1"),
      QStringLiteral("transform_matrix_lidar_2"),
      QStringLiteral("transform_matrix_lidar_3"),
      QStringLiteral("transform_matrix_lidar_6")};
  QFile originalFile(QString::fromStdString(source.string()));
  if (!originalFile.open(QIODevice::ReadOnly))
    throw std::runtime_error("original four-lidar fixture read");
  const QJsonObject sourceLidar =
      QJsonDocument::fromJson(originalFile.readAll()).object()
          .value(QStringLiteral("lidar")).toArray().at(0).toObject();
  const Eigen::Matrix4d correction = frontToImu *
      matrixFromJson(sourceLidar.value(QStringLiteral("transform_matrix_lidar_6"))
                         .toArray()).inverse();
  for (const QString& key : lidarKeys) {
    const Eigen::Matrix4d original = matrixFromJson(sourceLidar.value(key).toArray());
    const Eigen::Matrix4d refined = matrixFromJson(generatedLidar.value(key).toArray());
    if (!refined.isApprox(correction * original, 1e-10))
      throw std::runtime_error("all lidar matrices must receive the same rear-axle correction");
  }
  const QJsonArray savedFrontValues =
      generatedLidar.value(QStringLiteral("transform_matrix_lidar_6")).toArray();
  const QJsonArray manualFrontValues =
      transforms.value(QStringLiteral("front_lidar_to_rear_axle")).toObject()
          .value(QStringLiteral("transform_matrix")).toArray();
  if (savedFrontValues != manualFrontValues)
    throw std::runtime_error(
        "front lidar matrix must be saved verbatim without inverse/multiply drift");
  const Eigen::Matrix4d originalRelative =
      matrixFromJson(sourceLidar.value(lidarKeys[0]).toArray()).inverse() *
      matrixFromJson(sourceLidar.value(lidarKeys[2]).toArray());
  const Eigen::Matrix4d refinedRelative =
      matrixFromJson(generatedLidar.value(lidarKeys[0]).toArray()).inverse() *
      matrixFromJson(generatedLidar.value(lidarKeys[2]).toArray());
  if (!refinedRelative.isApprox(originalRelative, 1e-10))
    throw std::runtime_error("four-lidar relative extrinsics must remain unchanged");

  Eigen::Matrix4d preciseFront;
  preciseFront <<
      -0.0027913370671459603, -0.9997368648819889,
       0.022768606310221123, -0.033,
       0.9995713588659305, -0.0034529758783883313,
      -0.029071902113564328, 7.793,
       0.029142871723544572, 0.0226776972710091,
       0.9993179749580158, 0.051,
       0.0, 0.0, 0.0, 1.0;
  const std::filesystem::path preciseOutput =
      expected.parent_path() / "perception_truck28_precise.json";
  if (!groundextractor::LidarImuCalibration::writeTransform(
          source, preciseOutput, preciseFront, &error))
    throw std::runtime_error(error.toStdString());
  QFile preciseFile(QString::fromStdString(preciseOutput.string()));
  if (!preciseFile.open(QIODevice::ReadOnly))
    throw std::runtime_error("precise front calibration read");
  const QJsonObject preciseObject =
      QJsonDocument::fromJson(preciseFile.readAll()).object();
  const QJsonArray preciseSaved = preciseObject.value(QStringLiteral("lidar"))
      .toArray().at(0).toObject()
      .value(QStringLiteral("transform_matrix_lidar_6")).toArray();
  QJsonArray preciseExpected;
  for (int row = 0; row < 4; ++row)
    for (int column = 0; column < 4; ++column)
      preciseExpected.append(preciseFront(row, column));
  if (preciseSaved != preciseExpected)
    throw std::runtime_error(
        "transform_matrix_lidar_6 must exactly equal the manually calibrated front matrix");

  const Eigen::Matrix4d cameraToImu =
      groundextractor::LidarImuCalibration::readMidrangeCameraToImu(expected);
  if (std::abs(cameraToImu(0, 3) + 7.0) > 1e-9)
    throw std::runtime_error(
        "camera-to-imu must be front-to-imu * inverse(front-to-camera)");

  const Eigen::Matrix4d bodyToImu =
      groundextractor::LidarImuCalibration::readBodyToImu(expected);
  if (!bodyToImu.isApprox(Eigen::Matrix4d::Identity(), 1e-12))
    throw std::runtime_error("rear-axle output must not receive a second transform during merge");

  Eigen::Matrix4d backToRearAxle = Eigen::Matrix4d::Identity();
  backToRearAxle(0, 3) = -1.25;
  backToRearAxle(2, 3) = 0.8;
  const std::filesystem::path backOutput =
      expected.parent_path() / "perception_truck28_back.json";
  if (!groundextractor::LidarImuCalibration::writeTransform(
          source, backOutput, backToRearAxle, &error,
          QStringLiteral("transform_matrix_lidar_2")))
    throw std::runtime_error(error.toStdString());
  QFile backFile(QString::fromStdString(backOutput.string()));
  if (!backFile.open(QIODevice::ReadOnly))
    throw std::runtime_error("back lidar calibration read");
  const QJsonObject backObject = QJsonDocument::fromJson(backFile.readAll()).object();
  const QJsonObject backLidar = backObject.value(QStringLiteral("lidar"))
      .toArray().at(0).toObject();
  const Eigen::Matrix4d backCorrection = backToRearAxle *
      matrixFromJson(sourceLidar.value(QStringLiteral("transform_matrix_lidar_2"))
                         .toArray()).inverse();
  for (const QString& key : lidarKeys) {
    const Eigen::Matrix4d expectedMatrix = backCorrection *
        matrixFromJson(sourceLidar.value(key).toArray());
    const Eigen::Matrix4d actualMatrix =
        matrixFromJson(backLidar.value(key).toArray());
    if (!actualMatrix.isApprox(expectedMatrix, 1e-10))
      throw std::runtime_error(
          "back-lidar reference must update every lidar with one rear-axle correction");
  }
  if (!groundextractor::LidarImuCalibration::readTransform(
           backOutput, QStringLiteral("transform_matrix_lidar_2"))
           .isApprox(backToRearAxle, 1e-12))
    throw std::runtime_error("front/back calibration switching must read selected lidar matrix");

  const std::filesystem::path bag = root / "Perception_wuhu_28_Test_1.bag";
  if (groundextractor::LidarImuCalibration::findSourceFile(bag, root) != source)
    throw std::runtime_error(
        "source lookup must never select sibling lidar-后轴中心 calibration");
  if (groundextractor::LidarImuCalibration::findGeneratedFile(bag, root) != expected)
    throw std::runtime_error("lidar-后轴中心 lookup must only use lidar-后轴中心_calibration directories");
  if (groundextractor::LidarImuCalibration::findGeneratedFileForTruck(
          "28", package / "sensor-imu_calibration") != expected)
    throw std::runtime_error("lidar-后轴中心 lookup from exact generated directory");
  if (!groundextractor::LidarImuCalibration::findGeneratedFileForTruck(
           "99", root).empty())
    throw std::runtime_error("lidar-后轴中心 lookup must not borrow another truck calibration");

  const std::filesystem::path legacyScene = root / "legacy_scene_calib.json";
  QFile legacyFixture(QString::fromStdString(legacyScene.string()));
  if (!legacyFixture.open(QIODevice::WriteOnly))
    throw std::runtime_error("legacy scene calibration fixture");
  legacyFixture.write(
      "{\"LIDAR_IMU\":{\"transform_matrix\":[1,0,0,2.5,0,1,0,0,0,0,1,0,0,0,0,1]}}");
  legacyFixture.close();
  bool rejectedLegacySemantics = false;
  try {
    (void)groundextractor::LidarImuCalibration::readSceneBodyToImu(legacyScene);
  } catch (const std::exception&) {
    rejectedLegacySemantics = true;
  }
  if (!rejectedLegacySemantics)
    throw std::runtime_error("scene calibration without body semantics must be rejected");

  const std::filesystem::path strictScene = root / "strict_scene_calib.json";
  QFile strictFixture(QString::fromStdString(strictScene.string()));
  if (!strictFixture.open(QIODevice::WriteOnly))
    throw std::runtime_error("strict scene calibration fixture");
  strictFixture.write(
      "{\"LIDAR_IMU\":{\"transform_semantics\":\"body_rear_axle_to_imu\","
      "\"transform_matrix\":[1,0,0,2.5,0,1,0,0,0,0,1,0,0,0,0,1]}}");
  strictFixture.close();
  if (std::abs(groundextractor::LidarImuCalibration::readSceneBodyToImu(
                   strictScene)(0, 3) - 2.5) > 1e-9)
    throw std::runtime_error("strict body-to-imu scene calibration read");

  const std::filesystem::path placeholderScene =
      root / "placeholder_scene_calib.json";
  QFile placeholderFixture(QString::fromStdString(placeholderScene.string()));
  if (!placeholderFixture.open(QIODevice::WriteOnly))
    throw std::runtime_error("placeholder scene calibration fixture");
  placeholderFixture.write(
      "{\"LIDAR_IMU\":{"
      "\"transform_semantics\":\"unavailable_identity_placeholder\","
      "\"source_frame\":\"body_rear_axle\",\"target_frame\":\"imu\","
      "\"transform_matrix\":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]}}");
  placeholderFixture.close();
  if (!groundextractor::LidarImuCalibration::readSceneBodyToImu(
           placeholderScene).isApprox(Eigen::Matrix4d::Identity(), 1e-12))
    throw std::runtime_error(
        "explicit body-to-imu identity placeholder must remain mergeable");

  const std::filesystem::path invalidPlaceholderScene =
      root / "invalid_placeholder_scene_calib.json";
  QFile invalidPlaceholderFixture(
      QString::fromStdString(invalidPlaceholderScene.string()));
  if (!invalidPlaceholderFixture.open(QIODevice::WriteOnly))
    throw std::runtime_error("invalid placeholder scene calibration fixture");
  invalidPlaceholderFixture.write(
      "{\"LIDAR_IMU\":{"
      "\"transform_semantics\":\"unavailable_identity_placeholder\","
      "\"source_frame\":\"body_rear_axle\",\"target_frame\":\"imu\","
      "\"transform_matrix\":[1,0,0,2.5,0,1,0,0,0,0,1,0,0,0,0,1]}}");
  invalidPlaceholderFixture.close();
  bool rejectedNonIdentityPlaceholder = false;
  try {
    (void)groundextractor::LidarImuCalibration::readSceneBodyToImu(
        invalidPlaceholderScene);
  } catch (const std::exception&) {
    rejectedNonIdentityPlaceholder = true;
  }
  if (!rejectedNonIdentityPlaceholder)
    throw std::runtime_error(
        "identity placeholder semantics must reject a non-identity matrix");

  const std::filesystem::path second =
      root / "calibration_wuhu_backup" / "sensor-imu_calibration" /
      expected.filename();
  std::filesystem::create_directories(second.parent_path());
  std::filesystem::copy_file(expected, second);
  bool rejectedAmbiguousTruck = false;
  try {
    (void)groundextractor::LidarImuCalibration::findGeneratedFileForTruck("28", root);
  } catch (const std::exception&) {
    rejectedAmbiguousTruck = true;
  }
  if (!rejectedAmbiguousTruck)
    throw std::runtime_error("ambiguous lidar-后轴中心 packages must not be guessed");
}
