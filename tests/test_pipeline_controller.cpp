#include "groundextractor/calibration/lidar_imu_calibration.hpp"
#include "groundextractor/io/point_cloud_io.hpp"
#include "groundextractor/io/input_catalog.hpp"
#include "groundextractor/postprocess/scene_merger.hpp"
#include "groundextractor/ui/pipeline_controller.hpp"

#include <QFile>
#include <QStringList>
#include <QTemporaryDir>

#include <chrono>
#include <algorithm>
#include <future>
#include <mutex>
#include <stdexcept>
#include <thread>

void testPipelineController() {
  using namespace std::chrono_literals;
  QTemporaryDir directory;
  if (!directory.isValid()) throw std::runtime_error("pipeline temporary directory");
  const std::filesystem::path root = directory.path().toStdString();
  const auto writeBodyToImuCalibration = [](const std::filesystem::path& path) {
    std::filesystem::create_directories(path.parent_path());
    QFile file(QString::fromStdString(path.string()));
    if (!file.open(QIODevice::WriteOnly))
      throw std::runtime_error("body-to-imu calibration fixture");
    file.write(
        "{\"LIDAR_IMU\":{"
        "\"transform_semantics\":\"body_rear_axle_to_imu\","
        "\"source_frame\":\"body_rear_axle\",\"target_frame\":\"imu\","
        "\"transform_matrix\":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]}}");
    file.close();
  };
  const std::filesystem::path fakeRtfScript = root / "fake_rtf.sh";
  const std::filesystem::path fakeRtfArguments = root / "fake_rtf_arguments.txt";
  QFile fakeRtf(QString::fromStdString(fakeRtfScript.string()));
  if (!fakeRtf.open(QIODevice::WriteOnly)) throw std::runtime_error("fake rtf script fixture");
  fakeRtf.write(
      QStringLiteral(
          "#!/usr/bin/env bash\n"
          "printf '%s\\n' \"$@\" > \"%1\"\n"
          "printf 'RTF2ROS_PROGRESS 1 1 fake.bag\\n'\n"
          "exit 0\n")
          .arg(QString::fromStdString(fakeRtfArguments.string()))
          .toUtf8());
  fakeRtf.close();
  const std::filesystem::path fakeBag = root / "fake.bag";
  QFile fakeBagFile(QString::fromStdString(fakeBag.string()));
  if (!fakeBagFile.open(QIODevice::WriteOnly)) throw std::runtime_error("fake rtf bag fixture");
  fakeBagFile.write("fixture");
  fakeBagFile.close();
  groundextractor::PipelineRequest conversion;
  conversion.target = groundextractor::PipelineRunTarget::RtfToClip;
  conversion.rtfInputs = {{fakeBag, fakeBag.filename(), false}};
  conversion.rtfScript = fakeRtfScript;
  conversion.dataClipOutput = root / "data_clip";
  conversion.ros2BagOutput = root / "ros2bag";
  conversion.settings.dataset.saveRos2Mcap = true;
  const std::filesystem::path convertedBag = conversion.dataClipOutput /
      "Perception_loc_01_Test_2020-01-01_1.bag";
  std::filesystem::create_directories(convertedBag / "imu");
  std::filesystem::create_directories(convertedBag / "front_lidar");
  const std::filesystem::path clipCalibration = root / "clip_calibration" /
      "calibration" / "perception_truck01.json";
  std::filesystem::create_directories(clipCalibration.parent_path());
  QFile clipCalibrationFile(QString::fromStdString(clipCalibration.string()));
  if (!clipCalibrationFile.open(QIODevice::WriteOnly))
    throw std::runtime_error("clip calibration fixture");
  clipCalibrationFile.write(
      "{\"lidar\":[{\"transform_matrix_lidar_6\":[1,0,0,1,0,1,0,0,0,0,1,0,0,0,0,1]}]}");
  clipCalibrationFile.close();
  conversion.calibrationRoot = root / "clip_calibration";
  conversion.lidarImuCalibrationRoot = root / "clip_calibration" /
      "sensor-imu_calibration";
  bool conversionSuccess = false;
  int conversionProgress = 0;
  groundextractor::PipelineController conversionController;
  QObject::connect(&conversionController, &groundextractor::PipelineController::completed,
                   [&](bool success, const QString&) { conversionSuccess = success; });
  QObject::connect(&conversionController, &groundextractor::PipelineController::progressChanged,
                   [&](const groundextractor::StageProgress& progress) {
                     if (progress.stage == groundextractor::PipelineStage::RtfToClip &&
                         progress.current == 1U && progress.total == 1U) ++conversionProgress;
                   });
  conversionController.start(conversion);
  if (!conversionSuccess || conversionProgress != 1)
    throw std::runtime_error("independent rtf-to-clip stage");
  QFile rtfArguments(QString::fromStdString(fakeRtfArguments.string()));
  if (!rtfArguments.open(QIODevice::ReadOnly) ||
      !QString::fromUtf8(rtfArguments.readAll())
           .contains(QStringLiteral("--mcap-output\n%1")
                         .arg(QString::fromStdString(
                             conversion.ros2BagOutput.string()))))
    throw std::runtime_error("rtf-to-clip must forward ROS2 MCAP output");
  if (std::filesystem::exists(
          conversion.lidarImuCalibrationRoot / clipCalibration.filename()))
    throw std::runtime_error(
        "rtf-to-clip must not create manual calibration before save extrinsics");

  const std::filesystem::path input = root / "inference" / "scene" / "pcd" / "LIDAR_100.pcd";
  groundextractor::PcdCloud cloud;
  cloud.fields = {{"x",4,'F',1},{"y",4,'F',1},{"z",4,'F',1},{"r",1,'U',1},
                  {"g",1,'U',1},{"b",1,'U',1},{"label",4,'I',1}};
  cloud.values = {0.F,0.F,0.F,80.F,220.F,80.F,1.F};
  cloud.width = 1;
  QString error;
  if (!groundextractor::PointCloudIO::writePcdAscii(input, cloud, &error))
    throw std::runtime_error(error.toStdString());

  const std::filesystem::path posePath = root / "poses" / "scene" / "pose.json";
  std::filesystem::create_directories(posePath.parent_path());
  QFile pose(QString::fromStdString(posePath.string()));
  if (!pose.open(QIODevice::WriteOnly)) throw std::runtime_error("pose fixture");
  pose.write("{\"100\":{\"rotation\":[0,0,0,1],\"translation\":[0,0,0]},"
             "\"globe_pose\":{\"rotation\":[1,0,0,0],\"translation\":[0,0,0]}}");
  pose.close();
  writeBodyToImuCalibration(posePath.parent_path() / "calib.json");

  // 独立数据集阶段：只提供已合并 BIN、IMU 和最小标定，验证不依赖后续阶段。
  const std::filesystem::path bag = root / "Perception_loc_01_Test_2020-01-01_1.bag";
  std::filesystem::create_directories(bag / "bin");
  std::filesystem::create_directories(bag / "imu");
  groundextractor::RawPointCloud raw;
  raw.sourcePath = bag / "bin" / "LIDAR_100.bin";
  raw.dimensions = 6;
  raw.values = {0.F,0.F,0.F,1.F,0.F,0.F};
  if (!groundextractor::PointCloudIO::writeBin(raw.sourcePath, raw, &error))
    throw std::runtime_error(error.toStdString());
  QFile imu(QString::fromStdString((bag / "imu" / "IMU.csv").string()));
  if (!imu.open(QIODevice::WriteOnly)) throw std::runtime_error("imu fixture");
  imu.write("100,0,0,0,1,0,0,0\n");
  imu.close();
  const std::filesystem::path calibration = root / "calibration_loc" / "perception_truck01.json";
  std::filesystem::create_directories(calibration.parent_path());
  QFile calibrationFile(QString::fromStdString(calibration.string()));
  if (!calibrationFile.open(QIODevice::WriteOnly)) throw std::runtime_error("calibration fixture");
  calibrationFile.write("{}");
  calibrationFile.close();
  groundextractor::PipelineRequest dataset;
  dataset.target = groundextractor::PipelineRunTarget::Dataset;
  dataset.inputs = {{bag, bag.filename(), true}};
  dataset.datasetOutput = root / "dataset";
  dataset.calibrationRoot = root;
  dataset.settings.dataset.mergeLidars = false;
  dataset.settings.dataset.copyCameras = false;
  dataset.settings.dataset.maxSweeps = 1;
  bool datasetSuccess = false;
  QStringList datasetLogs;
  groundextractor::PipelineController datasetController;
  QObject::connect(&datasetController, &groundextractor::PipelineController::completed,
                   [&](bool success, const QString&) { datasetSuccess = success; });
  QObject::connect(&datasetController, &groundextractor::PipelineController::logMessage,
                   [&](const QString& message) { datasetLogs.push_back(message); });
  datasetController.start(dataset);
  if (!datasetSuccess || !std::filesystem::is_regular_file(
          root / "dataset" / "2020-01-01" / "lidars" / "LIDAR_CAR" / "LIDAR_100.bin"))
    throw std::runtime_error("independent dataset stage");
  if (!datasetLogs.join('\n').contains(QStringLiteral("总帧数 1")) ||
      !datasetLogs.join('\n').contains(QStringLiteral("平均帧耗时")))
    throw std::runtime_error("dataset performance summary");

  const std::filesystem::path bagSecond =
      root / "Perception_loc_01_Test_2020-01-02_2.bag";
  std::filesystem::create_directories(bagSecond / "bin");
  std::filesystem::create_directories(bagSecond / "imu");
  std::filesystem::copy_file(bag / "bin" / "LIDAR_100.bin",
                             bagSecond / "bin" / "LIDAR_200.bin");
  QFile imuSecond(QString::fromStdString((bagSecond / "imu" / "IMU.csv").string()));
  if (!imuSecond.open(QIODevice::WriteOnly)) throw std::runtime_error("second imu fixture");
  imuSecond.write("200,0,0,0,1,0,0,0\n");
  imuSecond.close();
  groundextractor::PipelineRequest globalDataset = dataset;
  globalDataset.inputs.push_back({bagSecond, bagSecond.filename(), true});
  globalDataset.datasetOutput = root / "dataset_global";
  globalDataset.settings.dataset.maxWorkers = 2;
  std::vector<groundextractor::StageProgress> globalDatasetProgress;
  std::mutex globalProgressMutex;
  bool globalDatasetSuccess = false;
  groundextractor::PipelineController globalDatasetController;
  QObject::connect(&globalDatasetController, &groundextractor::PipelineController::completed,
                   [&](bool success, const QString&) { globalDatasetSuccess = success; });
  QObject::connect(&globalDatasetController, &groundextractor::PipelineController::progressChanged,
                   [&](const groundextractor::StageProgress& progress) {
    if (progress.stage != groundextractor::PipelineStage::Dataset) return;
    std::lock_guard lock(globalProgressMutex);
    globalDatasetProgress.push_back(progress);
  });
  globalDatasetController.start(globalDataset);
  std::size_t maximumGlobalFrame = 0U;
  for (const auto& progress : globalDatasetProgress) {
    if (progress.total != 2U) throw std::runtime_error("dataset total must span all bags");
    maximumGlobalFrame = std::max(maximumGlobalFrame, progress.current);
  }
  if (!globalDatasetSuccess || globalDatasetProgress.empty() || maximumGlobalFrame != 2U)
    throw std::runtime_error("global multi-bag dataset progress");
  groundextractor::PipelineRequest datasetAll = dataset;
  datasetAll.target = groundextractor::PipelineRunTarget::All;
  datasetAll.datasetOutput = root / "dataset_all";
  datasetAll.settings.runDatasetStage = true;
  datasetAll.settings.runInferenceStage = false;
  datasetAll.settings.runRefineStage = false;
  datasetAll.settings.merge.enabled = false;
  bool datasetAllSuccess = false;
  groundextractor::PipelineController datasetAllController;
  QObject::connect(&datasetAllController, &groundextractor::PipelineController::completed,
                   [&](bool success, const QString&) { datasetAllSuccess = success; });
  datasetAllController.start(datasetAll);
  const auto independentDatasetBin = groundextractor::PointCloudIO::readBin(
      root / "dataset" / "2020-01-01" / "lidars" / "LIDAR_CAR" / "LIDAR_100.bin", 6);
  const auto oneClickDatasetBin = groundextractor::PointCloudIO::readBin(
      root / "dataset_all" / "2020-01-01" / "lidars" / "LIDAR_CAR" / "LIDAR_100.bin", 6);
  if (!datasetAllSuccess || independentDatasetBin.values != oneClickDatasetBin.values)
    throw std::runtime_error("dataset independent/one-click parity");
  const std::filesystem::path rawBack = root / "dataset" / "2020-01-01" / "back_lidar" / "raw.bin";
  raw.sourcePath = rawBack;
  if (!groundextractor::PointCloudIO::writeBin(rawBack, raw, &error))
    throw std::runtime_error(error.toStdString());
  const auto strictBins = groundextractor::InputCatalog::standardLidarBins(root / "dataset");
  if (strictBins.size() != 1U || strictBins.front().parent_path().filename() != "LIDAR_CAR")
    throw std::runtime_error("strict LIDAR_CAR discovery");

  {
    groundextractor::PcdCloud mergeCloud;
    mergeCloud.fields = {{"x",4,'F',1},{"y",4,'F',1},{"z",4,'F',1},{"r",1,'U',1},
                         {"g",1,'U',1},{"b",1,'U',1},{"label",4,'I',1}};
    mergeCloud.values = {0.0F,0.0F,0.0F,80.0F,220.0F,80.0F,1.0F,
                         0.1F,0.1F,0.0F,80.0F,220.0F,80.0F,1.0F,
                         0.02F,0.02F,0.0F,255.0F,0.0F,0.0F,6.0F,
                         0.12F,0.12F,0.0F,255.0F,0.0F,0.0F,6.0F,
                         20.0F,20.0F,0.0F,255.0F,210.0F,0.0F,4.0F};
    mergeCloud.width = mergeCloud.pointCount();
    const std::filesystem::path mergeFixture = root / "merge_once";
    const std::filesystem::path frameA = mergeFixture / "frames" / "LIDAR_100.pcd";
    const std::filesystem::path frameB = mergeFixture / "frames" / "LIDAR_200.pcd";
    const std::filesystem::path staleFrame = mergeFixture / "frames" / "LIDAR_150.pcd";
    if (!groundextractor::PointCloudIO::writePcdAscii(frameA, mergeCloud, &error) ||
        !groundextractor::PointCloudIO::writePcdAscii(frameB, mergeCloud, &error) ||
        !groundextractor::PointCloudIO::writePcdAscii(staleFrame, mergeCloud, &error))
      throw std::runtime_error(error.toStdString());
    const std::filesystem::path mergePose = mergeFixture / "pose.json";
    QFile mergePoseFile(QString::fromStdString(mergePose.string()));
    if (!mergePoseFile.open(QIODevice::WriteOnly)) throw std::runtime_error("merge-once pose fixture");
    mergePoseFile.write("{\"100\":{\"rotation\":[0,0,0,1],\"translation\":[0,0,0]},"
                        "\"200\":{\"rotation\":[0,0,0,1],\"translation\":[0,0,0]}} ");
    mergePoseFile.close();
    const std::filesystem::path mergeMeta = mergeFixture / "meta.json";
    QFile mergeMetaFile(QString::fromStdString(mergeMeta.string()));
    if (!mergeMetaFile.open(QIODevice::WriteOnly)) throw std::runtime_error("merge manifest fixture");
    mergeMetaFile.write(
        "{\"key_frame\":{\"LIDAR_TOP\":[\"LIDAR_100.bin\",\"LIDAR_200.bin\"]}}");
    mergeMetaFile.close();
    writeBodyToImuCalibration(mergePose.parent_path() / "calib.json");
    groundextractor::RefineSettings samplingSettings = groundextractor::SettingsCodec::defaults().refine;
    samplingSettings.greenSamplingGroupEnabled = true;
    samplingSettings.greenVoxelSize = 10.0;
    samplingSettings.greenVoxelScope = QStringLiteral("local");
    samplingSettings.redSamplingGroupEnabled = true;
    samplingSettings.redVoxelSize = 10.0;
    groundextractor::MergeSettings mergeSettings = groundextractor::SettingsCodec::defaults().merge;
    mergeSettings.maxPoseDifferenceNs = 1000000000;
    groundextractor::CancellationToken cancellation;
    groundextractor::SceneMerger sceneMerger(mergeSettings, samplingSettings);
    const std::filesystem::path globalOutput = mergeFixture / "global.pcd";
    const groundextractor::SceneMergeSource source{
        "scene", {frameA, staleFrame, frameB}, mergePose, {}, mergeMeta};
    const auto globalResult = sceneMerger.mergeScenesToGlobal(
        {source}, globalOutput, cancellation);
    if (globalResult.greenBeforeSparse != 4U || globalResult.greenAfterSparse != 1U ||
        globalResult.redBeforeSparse != 4U || globalResult.redAfterSparse != 1U ||
        globalResult.staleFramesSkipped != 1U ||
        groundextractor::PointCloudIO::readPcd(globalOutput).pointCount() != 4U)
      throw std::runtime_error("direct merge must skip stale frames and independently sample green/red points");
    const std::filesystem::path crossSceneOutput = mergeFixture / "cross_scene_global.pcd";
    const auto crossSceneResult = sceneMerger.mergeScenesToGlobal(
        {source, source}, crossSceneOutput, cancellation);
    QFile compressedGlobal(QString::fromStdString(crossSceneOutput.string()));
    if (!compressedGlobal.open(QIODevice::ReadOnly))
      throw std::runtime_error("binary-compressed global map read");
    const QByteArray compressedHeader = compressedGlobal.read(1024);
    if (crossSceneResult.greenBeforeSparse != 8U ||
        crossSceneResult.greenAfterSparse != 1U ||
        crossSceneResult.redBeforeSparse != 8U ||
        crossSceneResult.redAfterSparse != 1U ||
        groundextractor::PointCloudIO::readPcd(crossSceneOutput).pointCount() != 6U ||
        !compressedHeader.contains("DATA binary_compressed\n"))
      throw std::runtime_error(
          "voxel filtering must run once after all scenes and final PCD must be binary_compressed");
    const std::filesystem::path sceneOutput = mergeFixture / "single_scene.pcd";
    const auto sceneResult = sceneMerger.merge(
        {frameA, frameB}, mergePose, sceneOutput, cancellation);
    if (sceneResult.greenBeforeSparse != 4U || sceneResult.greenAfterSparse != 1U ||
        sceneResult.redBeforeSparse != 4U || sceneResult.redAfterSparse != 1U ||
        groundextractor::PointCloudIO::readPcd(sceneOutput).pointCount() != 4U)
      throw std::runtime_error("single-scene merge must independently sample green/red points once");
  }

  groundextractor::PipelineRequest refine;
  refine.target = groundextractor::PipelineRunTarget::Refine;
  refine.inferenceOutput = root / "inference";
  refine.refineOutput = root / "refined";
  refine.settings.runRefineStage = false;  // 独立运行必须忽略阶段组合复选框。
  refine.settings.merge.enabled = false;
  refine.settings.refine.removeDetectionBoxPoints = false;
  refine.settings.refine.filterConeBoxes = false;
  refine.settings.refine.cropEnabled = false;
  refine.settings.refine.keepByOccupancyAndBoxes = false;
  refine.visualizeRefine = true;
  const std::filesystem::path irrelevant = root / "unrelated" / "pcd" / "BAD_999.pcd";
  if (!groundextractor::PointCloudIO::writePcdAscii(irrelevant, cloud, &error))
    throw std::runtime_error(error.toStdString());
  refine.inputs = {{irrelevant, irrelevant.filename(), false}};

  groundextractor::PipelineController controller;
  bool refineSuccess = false;
  int refinePreviews = 0;
  QStringList pipelineLogs;
  QObject::connect(&controller, &groundextractor::PipelineController::completed,
                   [&](bool success, const QString&) { refineSuccess = success; });
  QObject::connect(&controller, &groundextractor::PipelineController::previewReady,
                   [&](const groundextractor::FramePreview& preview) {
                     if (!preview.before.empty() && !preview.after.empty() && !preview.afterPath.empty()) ++refinePreviews;
                   });
  QObject::connect(&controller, &groundextractor::PipelineController::logMessage,
                   [&](const QString& message) { pipelineLogs.push_back(message); });
  controller.start(refine);
  const std::filesystem::path refined = root / "refined" / "scene" / "LIDAR_100.pcd";
  if (!refineSuccess || refinePreviews < 1 || !std::filesystem::is_regular_file(refined))
    throw std::runtime_error("independent refine stage");
  if (std::filesystem::exists(root / "refined" / "unrelated" / "BAD_999.pcd"))
    throw std::runtime_error("independent refine consumed unrelated selected PCD");

  groundextractor::PipelineRequest refineAll = refine;
  refineAll.target = groundextractor::PipelineRunTarget::All;
  refineAll.refineOutput = root / "refined_all";
  refineAll.settings.runDatasetStage = false;
  refineAll.settings.runInferenceStage = false;
  refineAll.settings.runRefineStage = true;
  refineAll.settings.merge.enabled = false;
  refineAll.visualizeRefine = false;
  bool refineAllSuccess = false;
  groundextractor::PipelineController refineAllController;
  QObject::connect(&refineAllController, &groundextractor::PipelineController::completed,
                   [&](bool success, const QString&) { refineAllSuccess = success; });
  refineAllController.start(refineAll);
  const auto independentRefine = groundextractor::PointCloudIO::readPcd(refined);
  const auto oneClickRefine = groundextractor::PointCloudIO::readPcd(
      root / "refined_all" / "scene" / "LIDAR_100.pcd");
  if (!refineAllSuccess || independentRefine.fields.size() != oneClickRefine.fields.size() ||
      independentRefine.values != oneClickRefine.values)
    throw std::runtime_error("refine independent/one-click parity");

  const std::filesystem::path refinedSecond = root / "refined" / "scene2" / "LIDAR_200.pcd";
  cloud.values = {1.F,0.F,0.F,80.F,220.F,80.F,1.F};
  if (!groundextractor::PointCloudIO::writePcdAscii(refinedSecond, cloud, &error))
    throw std::runtime_error(error.toStdString());
  const std::filesystem::path posePathSecond = root / "poses" / "scene2" / "pose.json";
  std::filesystem::create_directories(posePathSecond.parent_path());
  QFile poseSecond(QString::fromStdString(posePathSecond.string()));
  if (!poseSecond.open(QIODevice::WriteOnly)) throw std::runtime_error("pose fixture 2");
  poseSecond.write("{\"200\":{\"rotation\":[0,0,0,1],\"translation\":[10,0,0]}}");
  poseSecond.close();
  writeBodyToImuCalibration(posePathSecond.parent_path() / "calib.json");

  // 当前明确打开/保存的手调文件用于数据集阶段修正四雷达到后轴的外参；
  // LIDAR_CAR 已在后轴坐标系，合图阶段不得再次施加该雷达外参。
  const std::filesystem::path manualPackage = root / "calibration_loc_manual";
  const std::filesystem::path manualGeneratedDirectory =
      manualPackage / "sensor-imu_calibration";
  const std::filesystem::path manualSource =
      manualPackage / "calibration" / "perception_truck01.json";
  std::filesystem::create_directories(manualSource.parent_path());
  QFile manualSourceFile(QString::fromStdString(manualSource.string()));
  if (!manualSourceFile.open(QIODevice::WriteOnly))
    throw std::runtime_error("selected truck01 source fixture");
  manualSourceFile.write(
      "{\"lidar\":[{"
      "\"transform_matrix_lidar_1\":[1,0,0,1,0,1,0,0,0,0,1,0,0,0,0,1],"
      "\"transform_matrix_lidar_2\":[1,0,0,2,0,1,0,0,0,0,1,0,0,0,0,1],"
      "\"transform_matrix_lidar_3\":[1,0,0,3,0,1,0,0,0,0,1,0,0,0,0,1],"
      "\"transform_matrix_lidar_6\":[1,0,0,3,0,1,0,0,0,0,1,0,0,0,0,1]}]}");
  manualSourceFile.close();
  const std::filesystem::path selectedTruck01 =
      manualGeneratedDirectory / "perception_truck01.json";
  Eigen::Matrix4d selectedFrontToImu = Eigen::Matrix4d::Identity();
  selectedFrontToImu(0, 3) = 5.0;
  if (!groundextractor::LidarImuCalibration::writeTransform(
          manualSource, selectedTruck01, selectedFrontToImu, &error))
    throw std::runtime_error(error.toStdString());
  for (const std::filesystem::path& sceneDirectory :
       {posePath.parent_path(), posePathSecond.parent_path()}) {
    QFile meta(QString::fromStdString((sceneDirectory / "meta.json").string()));
    if (!meta.open(QIODevice::WriteOnly))
      throw std::runtime_error("manual calibration scene meta fixture");
    meta.write("{\"vehicle\":\"01\"}");
    meta.close();
    QFile legacy(QString::fromStdString((sceneDirectory / "calib.json").string()));
    if (!legacy.open(QIODevice::WriteOnly | QIODevice::Truncate))
      throw std::runtime_error("legacy scene calibration fixture");
    legacy.write(
        "{\"LIDAR_IMU\":{\"transform_matrix\":[1,0,0,7,0,1,0,0,0,0,1,0,0,0,0,1]}}");
    legacy.close();
    QFile smoothedPose(QString::fromStdString(
        (sceneDirectory / "pose_smoothed.json").string()));
    if (!smoothedPose.open(QIODevice::WriteOnly))
      throw std::runtime_error("disabled smoothing sidecar pose fixture");
    smoothedPose.write(
        "{\"100\":{\"rotation\":[0,0,0,1],\"translation\":[999,0,0]},"
        "\"200\":{\"rotation\":[0,0,0,1],\"translation\":[999,0,0]}}");
    smoothedPose.close();
    QFile smoothedMeta(QString::fromStdString(
        (sceneDirectory / "meta_smoothed.json").string()));
    if (!smoothedMeta.open(QIODevice::WriteOnly))
      throw std::runtime_error("disabled smoothing sidecar meta fixture");
    smoothedMeta.write(
        "{\"navigation_trajectory_smoothed\":true,"
        "\"key_frame\":{\"LIDAR_TOP\":[\"LIDAR_100.bin\",\"LIDAR_200.bin\"]}}");
    smoothedMeta.close();
  }

  groundextractor::PipelineRequest merge;
  merge.target = groundextractor::PipelineRunTarget::Merge;
  merge.refineOutput = root / "refined";
  merge.globalMapOutput = root / "global_map";
  merge.poseRoot = root / "poses";
  merge.lidarImuCalibrationRoot = selectedTruck01;
  merge.settings.merge.enabled = false;
  merge.settings.refine.greenVoxelScope = QStringLiteral("off");
  bool mergeSuccess = false;
  std::vector<groundextractor::StageProgress> mergeProgress;
  QObject::connect(&controller, &groundextractor::PipelineController::progressChanged,
                   [&](const groundextractor::StageProgress& progress) {
                     if (progress.stage == groundextractor::PipelineStage::Merge)
                       mergeProgress.push_back(progress);
                   });
  QObject::connect(&controller, &groundextractor::PipelineController::completed,
                   [&](bool success, const QString&) { mergeSuccess = success; });
  controller.start(merge);
  const std::filesystem::path globalMap = root / "global_map" / "global_map.pcd";
  const groundextractor::PcdCloud mergedGlobalCloud =
      groundextractor::PointCloudIO::readPcd(globalMap);
  const int mergedX = mergedGlobalCloud.fieldIndex("x");
  if (!mergeSuccess ||
      std::filesystem::exists(root / "local_maps") ||
      !std::filesystem::is_regular_file(globalMap) ||
      mergedGlobalCloud.pointCount() != 2U || mergedX < 0 ||
      std::abs(mergedGlobalCloud.point(0)[mergedX] - 0.0F) > 1e-5F ||
      std::abs(mergedGlobalCloud.point(1)[mergedX] - 11.0F) > 1e-5F)
    throw std::runtime_error("independent merge must read refined frames directly without local maps");
  // 即使旁路文件存在，开关关闭时仍必须只读 pose.json/meta.json；若误读
  // 上面写入的 999m 平滑位姿，这里的坐标断言会立即失败。
  if (mergeProgress.size() != 2U ||
      mergeProgress[0].current != 1U || mergeProgress[0].total != 2U ||
      mergeProgress[0].item != QStringLiteral("scene") ||
      mergeProgress[1].current != 2U || mergeProgress[1].total != 2U ||
      mergeProgress[1].item != QStringLiteral("scene2"))
    throw std::runtime_error("merge progress must report package index and package name");
  if (!pipelineLogs.join('\n').contains(QStringLiteral("逐帧精修完成：总帧数 1")) ||
      !pipelineLogs.join('\n').contains(QStringLiteral("合并地图完成：总帧数 2")) ||
      !pipelineLogs.join('\n').contains(QStringLiteral("当前明确打开/保存")))
    throw std::runtime_error("stage performance summaries");
  if (!groundextractor::LidarImuCalibration::readBodyToImu(selectedTruck01)
           .isApprox(Eigen::Matrix4d::Identity(), 1e-12))
    throw std::runtime_error(
        "rear-axle point clouds must not receive a second calibration transform during merge");

  groundextractor::PipelineRequest mergeAll = merge;
  mergeAll.target = groundextractor::PipelineRunTarget::All;
  mergeAll.globalMapOutput = root / "global_map_all";
  mergeAll.settings.runDatasetStage = false;
  mergeAll.settings.runInferenceStage = false;
  mergeAll.settings.runRefineStage = false;
  mergeAll.settings.merge.enabled = true;
  bool mergeAllSuccess = false;
  groundextractor::PipelineController mergeAllController;
  QObject::connect(&mergeAllController, &groundextractor::PipelineController::completed,
                   [&](bool success, const QString&) { mergeAllSuccess = success; });
  mergeAllController.start(mergeAll);
  const auto independentGlobal = groundextractor::PointCloudIO::readPcd(globalMap);
  const auto oneClickGlobal = groundextractor::PointCloudIO::readPcd(
      root / "global_map_all" / "global_map.pcd");
  if (!mergeAllSuccess || std::filesystem::exists(root / "local_maps_all") ||
      independentGlobal.values != oneClickGlobal.values)
    throw std::runtime_error("merge independent/one-click parity");

  int refreshedPreviews = 0;
  QObject::connect(&controller, &groundextractor::PipelineController::previewReady,
                   [&](const groundextractor::FramePreview& preview) {
                     if (preview.kind == groundextractor::PreviewKind::Refine && preview.afterPath.empty())
                       ++refreshedPreviews;
                   });
  groundextractor::PreviewRefreshRequest refresh;
  refresh.kind = groundextractor::PreviewKind::Refine;
  refresh.inputPath = input;
  refresh.settings = refine.settings;
  controller.setVisualizationOptions(false, true, false);
  controller.refreshPreview(refresh);
  if (refreshedPreviews != 1) throw std::runtime_error("live refine preview refresh");
  const std::filesystem::path refreshedOutput = root / "refresh_saved.pcd";
  bool refreshSaved = false;
  QObject::connect(&controller, &groundextractor::PipelineController::previewReady,
                   [&](const groundextractor::FramePreview& preview) {
                     refreshSaved = refreshSaved || preview.afterPath == refreshedOutput;
                   });
  refresh.outputPath = refreshedOutput;
  refresh.saveResult = true;
  controller.refreshPreview(refresh);
  if (!refreshSaved || !std::filesystem::is_regular_file(refreshedOutput))
    throw std::runtime_error("frame-navigation recompute overwrite save");
  controller.setVisualizationOptions(false, false, false);
  controller.refreshPreview(refresh);
  if (refreshedPreviews != 1) throw std::runtime_error("disabled preview refresh gate");

  if (qEnvironmentVariableIsSet("GROUNDEXTRACTOR_REAL_DATA") &&
      qEnvironmentVariableIsSet("GROUNDEXTRACTOR_REAL_MODEL")) {
    const std::filesystem::path realData = QString::fromLocal8Bit(
        qgetenv("GROUNDEXTRACTOR_REAL_DATA")).toStdString();
    const std::filesystem::path realModel = QString::fromLocal8Bit(
        qgetenv("GROUNDEXTRACTOR_REAL_MODEL")).toStdString();
    groundextractor::PipelineRequest independentInference;
    independentInference.target = groundextractor::PipelineRunTarget::Inference;
    independentInference.datasetOutput = realData;
    independentInference.modelPath = realModel;
    independentInference.inferenceOutput = root / "real_independent_inference";
    independentInference.settings.inference.savePng = false;
    independentInference.settings.merge.enabled = false;
    bool independentInferenceSuccess = false;
    groundextractor::PipelineController independentInferenceController;
    QObject::connect(&independentInferenceController, &groundextractor::PipelineController::completed,
                     [&](bool success, const QString&) { independentInferenceSuccess = success; });
    independentInferenceController.start(independentInference);

    groundextractor::PipelineRequest oneClickInference = independentInference;
    oneClickInference.target = groundextractor::PipelineRunTarget::All;
    oneClickInference.inferenceOutput = root / "real_one_click_inference";
    oneClickInference.settings.runDatasetStage = false;
    oneClickInference.settings.runInferenceStage = true;
    oneClickInference.settings.runRefineStage = false;
    oneClickInference.settings.merge.enabled = false;
    bool oneClickInferenceSuccess = false;
    groundextractor::PipelineController oneClickInferenceController;
    QObject::connect(&oneClickInferenceController, &groundextractor::PipelineController::completed,
                     [&](bool success, const QString&) { oneClickInferenceSuccess = success; });
    oneClickInferenceController.start(oneClickInference);

    const auto semanticFiles = [](const std::filesystem::path& output) {
      std::vector<std::filesystem::path> files;
      for (const auto& entry : std::filesystem::recursive_directory_iterator(output))
        if (entry.is_regular_file() && entry.path().extension() == ".pcd" &&
            entry.path().parent_path().filename() == "pcd") files.push_back(entry.path());
      std::sort(files.begin(), files.end());
      return files;
    };
    const auto independentFiles = semanticFiles(independentInference.inferenceOutput);
    const auto oneClickFiles = semanticFiles(oneClickInference.inferenceOutput);
    if (!independentInferenceSuccess || !oneClickInferenceSuccess || independentFiles.empty() ||
        independentFiles.size() != oneClickFiles.size())
      throw std::runtime_error("real inference independent/one-click file parity");
    for (std::size_t index = 0; index < independentFiles.size(); ++index) {
      const auto left = groundextractor::PointCloudIO::readPcd(independentFiles[index]);
      const auto right = groundextractor::PointCloudIO::readPcd(oneClickFiles[index]);
      if (left.values != right.values ||
          independentFiles[index].string().find("back_lidar") != std::string::npos)
        throw std::runtime_error("real inference independent/one-click content parity");
    }
  }

  // start() 阻塞工作线程时，setPaused/cancel 仍必须从 GUI 线程立即生效。
  groundextractor::PipelineController controlled;
  controlled.setPaused(true);
  auto pausedRun = std::async(std::launch::async, [&] { controlled.start(refine); });
  if (pausedRun.wait_for(80ms) == std::future_status::ready)
    throw std::runtime_error("pause did not block pipeline");
  controlled.setPaused(false);
  if (pausedRun.wait_for(2s) != std::future_status::ready)
    throw std::runtime_error("continue did not resume pipeline");
  pausedRun.get();

  controlled.setPaused(true);
  bool cancelled = false;
  QObject::connect(&controlled, &groundextractor::PipelineController::completed,
                   [&](bool success, const QString& message) {
                     if (!success && message == QStringLiteral("任务已取消。")) cancelled = true;
                   });
  auto cancelledRun = std::async(std::launch::async, [&] { controlled.start(refine); });
  std::this_thread::sleep_for(30ms);
  controlled.cancel();
  if (cancelledRun.wait_for(2s) != std::future_status::ready)
    throw std::runtime_error("cancel did not stop pipeline");
  cancelledRun.get();
  if (!cancelled) throw std::runtime_error("cancel completion state");
}
