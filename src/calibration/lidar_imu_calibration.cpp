#include "groundextractor/calibration/lidar_imu_calibration.hpp"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>

#include <Eigen/Geometry>
#include <Eigen/LU>

namespace groundextractor {
namespace {

QJsonObject readObject(const fs::path& path) {
  QFile file(QString::fromStdString(path.string()));
  if (!file.open(QIODevice::ReadOnly)) throw std::runtime_error(file.errorString().toStdString());
  const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
  if (!document.isObject()) throw std::runtime_error("标定文件不是 JSON 对象: " + path.string());
  return document.object();
}

Eigen::Matrix4d matrixFromArray(const QJsonArray& values, const std::string& name) {
  if (values.size() != 16)
    throw std::runtime_error("标定矩阵 " + name + " 不是 4x4");
  Eigen::Matrix4d result;
  for (int i = 0; i < 16; ++i) result(i / 4, i % 4) = values.at(i).toDouble();
  if (!result.allFinite())
    throw std::runtime_error("标定矩阵 " + name + " 包含非有限值");
  return result;
}

Eigen::Matrix4d sourceMatrixFrom(
    const QJsonObject& root,
    const QString& lidarKey = QStringLiteral("transform_matrix_lidar_6")) {
  const QJsonArray lidar = root.value(QStringLiteral("lidar")).toArray();
  if (lidar.isEmpty()) throw std::runtime_error("标定文件缺少 lidar 数组");
  const QJsonArray values = lidar.at(0).toObject()
      .value(lidarKey).toArray();
  return matrixFromArray(values, lidarKey.toStdString());
}

std::optional<Eigen::Matrix4d> frontToMidrangeCameraFrom(
    const QJsonObject& root) {
  const QJsonArray cameras = root.value(QStringLiteral("midrange_camera")).toArray();
  if (cameras.isEmpty()) return std::nullopt;
  const QJsonArray values = cameras.at(0).toObject()
      .value(QStringLiteral("tf_lidar_to_camera")).toArray();
  if (values.isEmpty()) return std::nullopt;
  return matrixFromArray(values, "midrange_camera[0].tf_lidar_to_camera");
}

QJsonArray matrixArray(const Eigen::Matrix4d& matrix);

QJsonObject transformObject(const QString& semantics,
                            const QString& sourceFrame,
                            const Eigen::Matrix4d& matrix) {
  return QJsonObject{
      {QStringLiteral("transform_semantics"), semantics},
      {QStringLiteral("source_frame"), sourceFrame},
      {QStringLiteral("target_frame"), QStringLiteral("body_rear_axle")},
      {QStringLiteral("transform_matrix"), matrixArray(matrix)}};
}

Eigen::Matrix4d namedManualMatrixFrom(const QJsonObject& root,
                                      const QString& name,
                                      const QString& semantics) {
  const QJsonObject object = root.value(QStringLiteral("transforms"))
                                 .toObject().value(name).toObject();
  if (object.isEmpty() ||
      object.value(QStringLiteral("transform_semantics")).toString() != semantics)
    throw std::runtime_error(
        (QStringLiteral("传感器标定文件缺少明确的 %1").arg(semantics)).toStdString());
  return matrixFromArray(object.value(QStringLiteral("transform_matrix")).toArray(),
                         name.toStdString() + ".transform_matrix");
}

Eigen::Matrix4d manualMatrixFrom(const QJsonObject& root) {
  if (root.contains(QStringLiteral("transforms")))
    return namedManualMatrixFrom(
        root, QStringLiteral("front_lidar_to_imu"),
        QStringLiteral("front_lidar_to_imu"));
  const QString semantics = root.value(QStringLiteral("transform_semantics")).toString();
  if (semantics != QStringLiteral("front_lidar_to_imu"))
    throw std::runtime_error("手动标定文件未声明 front_lidar_to_imu，禁止猜测矩阵坐标语义");
  const QJsonArray values = root.value(QStringLiteral("transform_matrix")).toArray();
  if (!values.isEmpty()) return matrixFromArray(values, "transform_matrix");

  // Read files emitted by the previous release so users can open and re-save
  // them.  New writes never copy the source lidar/camera calibration anymore.
  if (root.value(QStringLiteral("calibration_type")).toString() ==
      QStringLiteral("lidar_to_imu_manual"))
    return sourceMatrixFrom(root);
  throw std::runtime_error("手动标定文件缺少唯一的 transform_matrix");
}

QJsonArray matrixArray(const Eigen::Matrix4d& matrix) {
  QJsonArray values;
  for (int row = 0; row < 4; ++row)
    for (int column = 0; column < 4; ++column) values.append(matrix(row, column));
  return values;
}

bool isGeneratedDirectoryName(const fs::path& path) {
  return path.filename() == "sensor-imu_calibration" ||
         path.filename() == "lidar-后轴中心_calibration";
}

}  // namespace

fs::path LidarImuCalibration::findSourceFile(const fs::path& bag, const fs::path& calibrationRoot) {
  std::string location;
  const std::string stem = bag.stem().string();
  const std::vector<std::string> parts = [&] {
    std::vector<std::string> result;
    std::size_t begin = 0;
    for (std::size_t end = 0; end <= stem.size(); ++end) {
      if (end == stem.size() || stem[end] == '_') {
        result.push_back(stem.substr(begin, end - begin)); begin = end + 1;
      }
    }
    return result;
  }();
  if (parts.size() >= 4) location = parts[1];
  const std::string truck = parts.size() >= 3 ? parts[2] : "";
  const std::string expected = "perception_truck" + truck + ".json";
  const fs::path direct = calibrationRoot / expected;
  if (fs::is_regular_file(direct) &&
      !isGeneratedDirectoryName(calibrationRoot)) return direct;
  const fs::path directPackage = calibrationRoot / "calibration" / expected;
  if (fs::is_regular_file(directPackage)) return directPackage;

  std::vector<fs::path> roots;
  if (fs::is_directory(calibrationRoot)) {
    for (const fs::directory_entry& entry : fs::directory_iterator(calibrationRoot))
      if (entry.is_directory() && entry.path().filename().string().find(location) != std::string::npos)
        roots.push_back(entry.path());
  }
  std::sort(roots.begin(), roots.end());
  for (const fs::path& root : roots) {
    // Production packages always keep immutable sensor-to-body matrices below
    // <package>/calibration.  Prefer this exact path and never recurse into the
    // sibling lidar-后轴中心_calibration output directory.
    const fs::path packaged = root / "calibration" / expected;
    if (fs::is_regular_file(packaged)) return packaged;

    // Compatibility for compact fixtures/legacy packages with files directly
    // below the package directory.
    const fs::path packageDirect = root / expected;
    if (fs::is_regular_file(packageDirect) &&
        !isGeneratedDirectoryName(root)) return packageDirect;

    std::error_code error;
    for (fs::recursive_directory_iterator it(root, fs::directory_options::skip_permission_denied, error), end;
         it != end; it.increment(error)) {
      if (!error && it->is_regular_file() && it->path().filename() == expected &&
          it->path().parent_path().filename() == "calibration") return it->path();
      error.clear();
    }
  }
  throw std::runtime_error("未找到车辆标定文件: " + expected);
}

fs::path LidarImuCalibration::generatedPath(const fs::path& sourceFile, const fs::path& generatedRoot) {
  // 标准标定文件位于 <标定包>/calibration。输出只由实际命中的源文件决定，
  // 与 rtfbag 所在地点及 UI 曾经填写的目录无关。
  if (sourceFile.parent_path().filename() == "calibration")
    return sourceFile.parent_path().parent_path() /
           "sensor-imu_calibration" / sourceFile.filename();

  // 兼容直接把 perception_truckXX.json 放在标定根目录下的最小夹具。
  return generatedRoot / sourceFile.filename();
}

fs::path LidarImuCalibration::findGeneratedFile(const fs::path& bag, const fs::path& generatedRoot) {
  if (generatedRoot.empty()) return {};
  const std::string stem = bag.stem().string();
  std::string truck;
  std::size_t first = stem.find('_'), second = first == std::string::npos ? std::string::npos : stem.find('_', first + 1);
  std::size_t third = second == std::string::npos ? std::string::npos : stem.find('_', second + 1);
  if (second != std::string::npos && third != std::string::npos) truck = stem.substr(second + 1, third - second - 1);
  return findGeneratedFileForTruck(truck, generatedRoot);
}

fs::path LidarImuCalibration::findGeneratedFileForTruck(
    const std::string& truck, const fs::path& generatedRoot) {
  if (generatedRoot.empty()) return {};
  const std::string filename = truck.empty() ? std::string{} :
      "perception_truck" + truck + ".json";
  if (fs::is_regular_file(generatedRoot)) {
    if ((filename.empty() || generatedRoot.filename() == filename) &&
        isGeneratedDirectoryName(generatedRoot.parent_path()))
      return generatedRoot;
    return {};
  }
  const fs::path exact = generatedRoot / filename;
  if (!filename.empty() && fs::is_regular_file(exact) &&
      isGeneratedDirectoryName(exact.parent_path())) return exact;
  fs::path calibrationPackages = generatedRoot;
  if (isGeneratedDirectoryName(generatedRoot))
    calibrationPackages = generatedRoot.parent_path();
  std::vector<fs::path> currentCandidates;
  std::vector<fs::path> legacyCandidates;
  std::error_code error;
  for (fs::recursive_directory_iterator it(calibrationPackages,
                                            fs::directory_options::skip_permission_denied, error), end;
       it != end; it.increment(error)) {
    if (error) { error.clear(); continue; }
    if (!it->is_regular_file() || it->path().extension() != ".json" ||
        !isGeneratedDirectoryName(it->path().parent_path())) continue;
    const std::string candidateName = it->path().filename().string();
    if ((!filename.empty() && candidateName == filename) ||
        (filename.empty() && candidateName.rfind("perception_truck", 0U) == 0U)) {
      if (it->path().parent_path().filename() == "sensor-imu_calibration")
        currentCandidates.push_back(it->path());
      else
        legacyCandidates.push_back(it->path());
    }
  }
  std::vector<fs::path>& candidates = currentCandidates.empty()
      ? legacyCandidates : currentCandidates;
  std::sort(candidates.begin(), candidates.end());
  candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());
  if (candidates.size() > 1U) {
    throw std::runtime_error(
        "lidar-后轴中心 标定不唯一，禁止自动猜测车辆/标定包: " +
        (filename.empty() ? generatedRoot.string() : filename));
  }
  return candidates.empty() ? fs::path{} : candidates.front();
}

Eigen::Matrix4d LidarImuCalibration::readTransform(
    const fs::path& file, const QString& lidarKey) {
  const QJsonObject root = readObject(file);
  if (root.value(QStringLiteral("lidar_transform_semantics")).toString() ==
      QStringLiteral("lidar_to_body_rear_axle"))
    return sourceMatrixFrom(root, lidarKey);
  if (root.contains(QStringLiteral("transforms")))
    return manualMatrixFrom(root);
  if (root.value(QStringLiteral("transform_semantics")).toString() ==
      QStringLiteral("front_lidar_to_imu"))
    return manualMatrixFrom(root);
  return sourceMatrixFrom(root, lidarKey);
}

Eigen::Matrix4d LidarImuCalibration::readMidrangeCameraToImu(
    const fs::path& file) {
  const QJsonObject root = readObject(file);
  if (root.value(QStringLiteral("lidar_transform_semantics")).toString() ==
      QStringLiteral("lidar_to_body_rear_axle"))
    return namedManualMatrixFrom(
        root, QStringLiteral("midrange_camera_to_rear_axle"),
        QStringLiteral("midrange_camera_to_rear_axle"));
  return namedManualMatrixFrom(root, QStringLiteral("midrange_camera_to_imu"),
                               QStringLiteral("midrange_camera_to_imu"));
}

Eigen::Matrix4d LidarImuCalibration::readSourceTransform(
    const fs::path& file, const QString& lidarKey) {
  return sourceMatrixFrom(readObject(file), lidarKey);
}

bool LidarImuCalibration::containsLidarToRearAxleTransforms(
    const fs::path& generatedFile) {
  if (!fs::is_regular_file(generatedFile)) return false;
  return readObject(generatedFile)
             .value(QStringLiteral("lidar_transform_semantics")).toString() ==
         QStringLiteral("lidar_to_body_rear_axle");
}

Eigen::Matrix4d LidarImuCalibration::readBodyToImu(
  const fs::path& generatedFile, const fs::path& sourceFile) {
  // 本项目的组合导航原点就是车辆后轴中心；LIDAR_CAR 也定义在后轴中心。
  // 因此后续合图不得再施加第二个后轴变换。仍解析文件以尽早发现
  // 损坏或语义不明的旧标定，但返回严格单位阵。
  const QJsonObject generated = readObject(generatedFile);
  if (generated.value(QStringLiteral("lidar_transform_semantics")).toString() ==
      QStringLiteral("lidar_to_body_rear_axle"))
    return Eigen::Matrix4d::Identity();
  const Eigen::Matrix4d frontToImu = manualMatrixFrom(generated);

  fs::path source = sourceFile;
  if (source.empty())
    source = fs::path(generated.value(QStringLiteral("source_calibration"))
                          .toString().toStdString());
  if (!fs::is_regular_file(source)) {
    const fs::path sibling = generatedFile.parent_path().parent_path() /
                             "calibration" / generatedFile.filename();
    if (fs::is_regular_file(sibling)) source = sibling;
  }
  if (!fs::is_regular_file(source))
    throw std::runtime_error("无法校验手调外参：找不到原始标定 " + source.string());
  const Eigen::Matrix4d frontToBody = readSourceTransform(source);
  (void)frontToImu;
  (void)frontToBody;
  return Eigen::Matrix4d::Identity();
}

Eigen::Matrix4d LidarImuCalibration::readSceneBodyToImu(
    const fs::path& sceneCalibrationFile) {
  const QJsonObject root = readObject(sceneCalibrationFile);
  QJsonObject object = root.value(QStringLiteral("LIDAR_REAR_AXLE")).toObject();
  if (object.isEmpty()) object = root.value(QStringLiteral("LIDAR_IMU")).toObject();
  const QString semantics = object.value(QStringLiteral("transform_semantics")).toString();
  const bool calibrated =
      semantics == QStringLiteral("lidar_car_to_body_rear_axle") ||
      semantics == QStringLiteral("body_rear_axle_to_imu");
  const bool defaultIdentity =
      semantics == QStringLiteral("unavailable_identity_placeholder");
  if (!calibrated && !defaultIdentity) {
    throw std::runtime_error(
        "场景 calib.json 未声明 LIDAR_CAR→后轴中心，禁止猜测坐标语义: " +
        sceneCalibrationFile.string());
  }
  const QJsonArray values = object.value(QStringLiteral("transform_matrix")).toArray();
  if (values.size() != 16)
    throw std::runtime_error("场景 calib.json 的后轴矩阵不是 4x4: " +
                             sceneCalibrationFile.string());
  Eigen::Matrix4d matrix;
  for (int index = 0; index < 16; ++index)
    matrix(index / 4, index % 4) = values.at(index).toDouble();
  if (!matrix.allFinite())
    throw std::runtime_error("场景 calib.json 的后轴矩阵包含非有限值: " +
                             sceneCalibrationFile.string());
  if (defaultIdentity) {
    // 数据集阶段在尚未保存手调外参时只会写入这个明确命名的单位阵占位。
    // LIDAR_CAR 已经由四路原始外参合并到 body/rear-axle 坐标系，因此该
    // 占位表示组合导航轨迹原点就是后轴原点。它不是雷达到后轴的外参，
    // 允许读取不会破坏四雷达相对外参。
    const QString sourceFrame =
        object.value(QStringLiteral("source_frame")).toString();
    const QString targetFrame =
        object.value(QStringLiteral("target_frame")).toString();
    if (sourceFrame != QStringLiteral("body_rear_axle") ||
        targetFrame != QStringLiteral("imu") ||
        !matrix.isApprox(Eigen::Matrix4d::Identity(), 1e-12)) {
      throw std::runtime_error(
          "场景 calib.json 的未标定占位只允许是严格的 "
          "LIDAR_CAR→后轴单位阵: " + sceneCalibrationFile.string());
    }
  }
  return matrix;
}

bool LidarImuCalibration::writeTransform(const fs::path& sourceFile, const fs::path& destination,
                                         const Eigen::Matrix4d& transform, QString* error,
                                         const QString& lidarKey) {
  try {
    // Validate the immutable source now.  This prevents a generated one-matrix
    // file from ever being accepted as the source four-lidar calibration.
    (void)readSourceTransform(sourceFile);
    if (!transform.allFinite())
      throw std::runtime_error("lidar→后轴中心标定矩阵包含非有限值");
    QJsonObject root = readObject(sourceFile);

    // 原始四路矩阵均把各自 lidar 变换到同一个后轴坐标系，但可能存在共同
    // 偏差。由当前参考雷达的手调结果求出统一修正，再左乘到每一路。禁止把
    // 参考雷达矩阵直接复制给其他雷达：那样
    // 会丢失四雷达之间已经标定准确的相对位姿。
    QJsonArray lidarArray = root.value(QStringLiteral("lidar")).toArray();
    if (lidarArray.isEmpty())
      throw std::runtime_error("原始标定文件缺少 lidar 数组");
    QJsonObject lidar = lidarArray.at(0).toObject();
    const std::array<QString, 4> lidarKeys{
        QStringLiteral("transform_matrix_lidar_1"),
        QStringLiteral("transform_matrix_lidar_2"),
        QStringLiteral("transform_matrix_lidar_3"),
        QStringLiteral("transform_matrix_lidar_6")};
    if (std::find(lidarKeys.begin(), lidarKeys.end(), lidarKey) == lidarKeys.end())
      throw std::runtime_error("不支持的手动标定雷达矩阵: " + lidarKey.toStdString());
    const Eigen::Matrix4d originalReference = matrixFromArray(
        lidar.value(lidarKey).toArray(), lidarKey.toStdString());
    if (!originalReference.fullPivLu().isInvertible())
      throw std::runtime_error("原始参考 lidar→body 矩阵不可逆");
    const Eigen::Matrix4d rearAxleCorrection = transform * originalReference.inverse();
    if (!rearAxleCorrection.allFinite())
      throw std::runtime_error("由参考 lidar 手调结果计算后轴坐标修正失败");

    // 1=右、2=后、3=左。它们继续使用统一后轴修正。6=前雷达就是本次
    // 手调基准，必须直接保存 transform，不能再经 correction * originalFront
    // 回算，否则矩阵求逆和相乘会给用户输入引入约 1e-15 的浮点漂移。
    for (const QString& key : lidarKeys) {
      const Eigen::Matrix4d original = matrixFromArray(
          lidar.value(key).toArray(), key.toStdString());
      const Eigen::Matrix4d refined = key == lidarKey
          ? transform : rearAxleCorrection * original;
      if (!refined.allFinite())
        throw std::runtime_error(
            (QStringLiteral("同步更新 %1 失败").arg(key)).toStdString());
      lidar.insert(key, matrixArray(refined));
    }
    const Eigen::Matrix4d savedReference = matrixFromArray(
        lidar.value(lidarKey).toArray(), lidarKey.toStdString());
    if (!savedReference.isApprox(transform, 1e-10))
      throw std::runtime_error("四雷达同步后参考 lidar 矩阵未闭合到手调结果");
    lidarArray[0] = lidar;
    root.insert(QStringLiteral("lidar"), lidarArray);

    QJsonObject transforms;
    const Eigen::Matrix4d frontToRearAxle = matrixFromArray(
        lidar.value(QStringLiteral("transform_matrix_lidar_6")).toArray(),
        "transform_matrix_lidar_6");
    const Eigen::Matrix4d backToRearAxle = matrixFromArray(
        lidar.value(QStringLiteral("transform_matrix_lidar_2")).toArray(),
        "transform_matrix_lidar_2");
    transforms.insert(
        QStringLiteral("front_lidar_to_rear_axle"),
        transformObject(QStringLiteral("front_lidar_to_rear_axle"),
                        QStringLiteral("front_lidar"), frontToRearAxle));
    transforms.insert(
        QStringLiteral("back_lidar_to_rear_axle"),
        transformObject(QStringLiteral("back_lidar_to_rear_axle"),
                        QStringLiteral("back_lidar"), backToRearAxle));
    if (const std::optional<Eigen::Matrix4d> frontToCamera =
            frontToMidrangeCameraFrom(root)) {
      // tf_lidar_to_camera 将前雷达坐标变换到相机坐标；相机到后轴由
      // 前雷达到后轴乘以前雷达到相机的逆矩阵得到。
      QJsonObject camera = transformObject(
          QStringLiteral("midrange_camera_to_rear_axle"),
          QStringLiteral("midrange_camera"), frontToRearAxle * frontToCamera->inverse());
      camera.insert(QStringLiteral("derived_from"),
                    QStringLiteral("front_lidar_to_rear_axle * inverse(midrange_camera[0].tf_lidar_to_camera)"));
      transforms.insert(QStringLiteral("midrange_camera_to_rear_axle"), camera);
    }
    root.insert(QStringLiteral("schema_version"), 4);
    root.insert(QStringLiteral("calibration_type"),
                QStringLiteral("multi_lidar_to_rear_axle_manual"));
    root.insert(QStringLiteral("source_calibration"),
                QString::fromStdString(sourceFile.string()));
    root.insert(QStringLiteral("lidar_transform_semantics"),
                QStringLiteral("lidar_to_body_rear_axle"));
    root.insert(QStringLiteral("calibration_reference_lidar"), lidarKey);
    root.insert(QStringLiteral("rear_axle_coordinate_correction"),
                matrixArray(rearAxleCorrection));
    root.insert(QStringLiteral("transforms"), transforms);
    fs::create_directories(destination.parent_path());
    QSaveFile output(QString::fromStdString(destination.string()));
    if (!output.open(QIODevice::WriteOnly)) throw std::runtime_error(output.errorString().toStdString());
    output.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    if (!output.commit()) throw std::runtime_error(output.errorString().toStdString());
    return true;
  } catch (const std::exception& exception) {
    if (error) *error = QString::fromUtf8(exception.what());
    return false;
  }
}

Eigen::Vector3d LidarImuCalibration::rpyFromTransform(const Eigen::Matrix4d& transform) {
  const Eigen::Vector3d zyx = transform.block<3, 3>(0, 0).eulerAngles(2, 1, 0);
  return Eigen::Vector3d(zyx.z(), zyx.y(), zyx.x());
}

}  // namespace groundextractor
