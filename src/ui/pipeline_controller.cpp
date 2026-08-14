#include "groundextractor/ui/pipeline_controller.hpp"
#include "groundextractor/calibration/lidar_imu_calibration.hpp"

#include "groundextractor/dataset/hb_dataset_processor.hpp"
#include "groundextractor/inference/sanet_inference.hpp"
#include "groundextractor/io/input_catalog.hpp"
#include "groundextractor/postprocess/ground_refiner.hpp"
#include "groundextractor/postprocess/scene_merger.hpp"

#include <QDateTime>
#include <QFile>
#include <QJsonDocument>
#include <QProcess>
#include <QRegularExpression>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <exception>
#include <future>
#include <thread>
#include <map>
#include <numeric>
#include <stdexcept>

namespace groundextractor {
namespace {

std::vector<fs::path> recursiveFiles(const fs::path& root, const std::string& extension) {
  std::vector<fs::path> files;
  if (fs::is_regular_file(root) && root.extension() == extension) return {root};
  if (!fs::is_directory(root)) return files;
  std::error_code error;
  for (fs::recursive_directory_iterator iterator(root, fs::directory_options::skip_permission_denied, error), end;
       iterator != end; iterator.increment(error)) {
    if (error) { error.clear(); continue; }
    if (iterator->is_regular_file() && iterator->path().extension() == extension) files.push_back(iterator->path());
  }
  std::sort(files.begin(), files.end());
  return files;
}

bool pathIsWithin(const fs::path& path, const fs::path& root) {
  if (root.empty()) return false;
  std::error_code error;
  const fs::path normalizedPath = fs::weakly_canonical(path, error);
  if (error) return false;
  error.clear();
  const fs::path normalizedRoot = fs::weakly_canonical(root, error);
  if (error) return false;
  auto pathIterator = normalizedPath.begin();
  for (auto rootIterator = normalizedRoot.begin(); rootIterator != normalizedRoot.end();
       ++rootIterator, ++pathIterator) {
    if (pathIterator == normalizedPath.end() || *pathIterator != *rootIterator) return false;
  }
  return true;
}

std::vector<fs::path> filterByExplicitSelection(const std::vector<fs::path>& candidates,
                                                const std::vector<InputItem>& inputs,
                                                const fs::path& stageRoot) {
  std::vector<fs::path> selected;
  bool hasStageSelection = false;
  for (const InputItem& item : inputs) {
    if (pathIsWithin(item.sourcePath, stageRoot) || pathIsWithin(stageRoot, item.sourcePath)) {
      hasStageSelection = true;
      for (const fs::path& candidate : candidates) {
        if ((!item.isDirectory && fs::equivalent(candidate, item.sourcePath)) ||
            (item.isDirectory && pathIsWithin(candidate, item.sourcePath))) selected.push_back(candidate);
      }
    }
  }
  if (!hasStageSelection || selected.empty()) return candidates;
  std::sort(selected.begin(), selected.end());
  selected.erase(std::unique(selected.begin(), selected.end()), selected.end());
  return selected;
}

std::vector<fs::path> semanticPcdFiles(const fs::path& root) {
  std::vector<fs::path> files = recursiveFiles(root, ".pcd");
  files.erase(std::remove_if(files.begin(), files.end(), [](const fs::path& path) {
    return path.parent_path().filename() != "pcd";
  }), files.end());
  return files;
}

std::vector<fs::path> refinedPcdFiles(const fs::path& root) {
  std::vector<fs::path> files = recursiveFiles(root, ".pcd");
  files.erase(std::remove_if(files.begin(), files.end(), [](const fs::path& path) {
    const std::string name = path.filename().string();
    return name == "global_map.pcd" || name.find("_merged_processed") != std::string::npos;
  }), files.end());
  return files;
}

FramePreview cloudPreview(const fs::path& path, PreviewKind kind,
                          std::size_t maximumPoints = 0U) {
  const PcdCloud cloud = PointCloudIO::readPcd(path, nullptr, maximumPoints);
  FramePreview preview;
  preview.title = QString::fromStdString(path.filename().string());
  preview.afterPath = path;
  preview.kind = kind;
  const int x = cloud.fieldIndex("x"), y = cloud.fieldIndex("y"), z = cloud.fieldIndex("z");
  const int r = cloud.fieldIndex("r"), g = cloud.fieldIndex("g"), b = cloud.fieldIndex("b");
  if (x < 0 || y < 0 || z < 0) throw std::runtime_error("预览 PCD 缺少 x/y/z: " + path.string());
  const std::size_t limit = maximumPoints == 0U ? cloud.pointCount() : std::max<std::size_t>(maximumPoints, 1U);
  const std::size_t stride =
      maximumPoints == 0U ? 1U : std::max<std::size_t>(1U, (cloud.pointCount() + limit - 1U) / limit);
  preview.after.reserve(std::min(cloud.pointCount(), limit));
  for (std::size_t index = 0; index < cloud.pointCount(); index += stride) {
    const float* point = cloud.point(index);
    if (!std::isfinite(point[x]) || !std::isfinite(point[y]) || !std::isfinite(point[z])) continue;
    preview.after.push_back({QVector3D(point[x], point[y], point[z]),
                             qRgb(r >= 0 ? std::clamp(static_cast<int>(point[r]), 0, 255) : 185,
                                  g >= 0 ? std::clamp(static_cast<int>(point[g]), 0, 255) : 185,
                                  b >= 0 ? std::clamp(static_cast<int>(point[b]), 0, 255) : 185)});
  }
  return preview;
}

std::string sceneFor(const fs::path& path) {
  if (path.parent_path().filename() == "LIDAR_CAR") return path.parent_path().parent_path().parent_path().filename().string();
  if (path.parent_path().filename() == "pcd") return path.parent_path().parent_path().filename().string();
  return path.parent_path().filename().string().empty() ? std::string("selected_files") : path.parent_path().filename().string();
}

fs::path detectionPathForPcd(const fs::path& pcdPath) {
  if (pcdPath.parent_path().filename() == "pcd")
    return pcdPath.parent_path().parent_path() / "det" / (pcdPath.stem().string() + ".json");
  return pcdPath.parent_path() / "det" / (pcdPath.stem().string() + ".json");
}

fs::path refinedDetectionPathForOutput(const fs::path& outputPath) {
  return outputPath.parent_path() / "det" / (outputPath.stem().string() + ".json");
}

fs::path poseForScene(const PipelineRequest& request, const std::string& scene) {
  const fs::path root = request.poseRoot.empty() ? request.datasetOutput : request.poseRoot;
  const fs::path poseName = request.settings.dataset.smoothNavigationTrajectory
      ? fs::path("pose_smoothed.json") : fs::path("pose.json");
  const fs::path exact = root / scene / poseName;
  if (fs::is_regular_file(exact)) return exact;
  if (root.filename() == scene && fs::is_regular_file(root / poseName)) return root / poseName;
  if (fs::is_directory(root)) {
    std::vector<fs::path> candidates;
    for (const fs::directory_entry& entry : fs::directory_iterator(root)) {
      if (entry.is_directory() && entry.path().filename().string().rfind(scene, 0) == 0U &&
          fs::is_regular_file(entry.path() / poseName)) candidates.push_back(entry.path() / poseName);
    }
    if (candidates.size() == 1U) return candidates.front();
  }
  throw std::runtime_error("场景找不到 pose.json: " + scene);
}

void requireRequestedNavigationTrajectory(const fs::path& metaPath,
                                          bool smoothingRequested) {
  if (!smoothingRequested) return;
  QFile file(QString::fromStdString(metaPath.string()));
  if (!file.open(QIODevice::ReadOnly))
    throw std::runtime_error(
        "已开启组合导航轨迹平滑，但合图场景缺少 meta.json: " +
        metaPath.string());
  const QJsonObject meta = QJsonDocument::fromJson(file.readAll()).object();
  if (!meta.value(QStringLiteral("navigation_trajectory_smoothed")).toBool(false))
    throw std::runtime_error(
        "已开启组合导航轨迹平滑，但现有标准数据不是平滑版本；请先重新运行原始数据合并: " +
        metaPath.string());
}

struct SceneLidarImuCalibration {
  fs::path file;
  bool explicitSelection{false};
};

SceneLidarImuCalibration lidarImuCalibrationForScene(
    const PipelineRequest& request, const std::string& scene) {
  if (request.lidarImuCalibrationRoot.empty()) return {};
  if (fs::is_regular_file(request.lidarImuCalibrationRoot)) {
    // UI 当前明确打开/保存的文件优先级最高。该文件用于数据集阶段修正
    // 四路雷达到后轴的外参；合图阶段只校验文件，并保持后轴单位变换。
    (void)LidarImuCalibration::readBodyToImu(request.lidarImuCalibrationRoot);
    return {request.lidarImuCalibrationRoot, true};
  }
  std::string truck;
  const std::array<fs::path, 2> metaCandidates{{
      request.datasetOutput / scene / "meta.json",
      poseForScene(request, scene).parent_path() / "meta.json"}};
  for (const fs::path& metaPath : metaCandidates) {
    QFile meta(QString::fromStdString(metaPath.string()));
    if (!meta.open(QIODevice::ReadOnly)) continue;
    truck = QJsonDocument::fromJson(meta.readAll()).object()
                .value(QStringLiteral("vehicle")).toString().toStdString();
    if (!truck.empty()) break;
  }
  const fs::path existing = LidarImuCalibration::findGeneratedFileForTruck(
      truck, request.lidarImuCalibrationRoot);
  return {existing, false};
}

QString stageSummary(const QString& name, std::size_t frames,
                     std::chrono::steady_clock::time_point started) {
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  const double averageMilliseconds = frames > 0U ? seconds * 1000.0 / static_cast<double>(frames) : 0.0;
  return QStringLiteral("%1完成：总帧数 %2，总耗时 %3 s，平均帧耗时 %4 ms。")
      .arg(name).arg(frames).arg(seconds, 0, 'f', 3).arg(averageMilliseconds, 0, 'f', 3);
}

std::size_t fileWorkerCount(std::size_t itemCount, int configuredMaximum) {
  if (itemCount <= 1U) return itemCount;
  const unsigned int hardware = std::max(1U, std::thread::hardware_concurrency());
  const std::size_t automaticLimit = std::min<std::size_t>(16U, std::max<std::size_t>(2U, hardware));
  const std::size_t configuredLimit = configuredMaximum > 0
      ? static_cast<std::size_t>(configuredMaximum)
      : automaticLimit;
  return std::max<std::size_t>(1U, std::min({itemCount, automaticLimit, configuredLimit}));
}

}  // namespace

PipelineController::PipelineController(QObject* parent) : QObject(parent) {}

PipelineSettings PipelineController::currentSettings() const {
  std::lock_guard lock(settingsMutex_);
  return settings_;
}

void PipelineController::updateSettings(PipelineSettings settings) {
  std::lock_guard lock(settingsMutex_);
  settings_ = std::move(settings);
  Q_EMIT logMessage(QStringLiteral("参数已更新，将从下一帧开始生效。"));
}

void PipelineController::cancel() {
  cancellation_.cancelled.store(true, std::memory_order_relaxed);
  const qint64 group = activeProcessGroup_.load(std::memory_order_relaxed);
  if (group > 0) ::kill(-static_cast<pid_t>(group), SIGTERM);
  setPaused(false);
}

void PipelineController::setVisualizationOptions(bool inferenceEnabled, bool refineEnabled,
                                                 bool mergeEnabled) {
  visualizeInference_.store(inferenceEnabled, std::memory_order_relaxed);
  visualizeRefine_.store(refineEnabled, std::memory_order_relaxed);
  visualizeMerge_.store(mergeEnabled, std::memory_order_relaxed);
}

void PipelineController::setPaused(bool paused) {
  {
    std::lock_guard lock(pauseMutex_);
    paused_ = paused;
  }
  pauseCondition_.notify_all();
  const qint64 group = activeProcessGroup_.load(std::memory_order_relaxed);
  if (group > 0) ::kill(-static_cast<pid_t>(group), paused ? SIGSTOP : SIGCONT);
  Q_EMIT logMessage(paused ? QStringLiteral("任务已暂停。") : QStringLiteral("任务继续。"));
}

void PipelineController::waitIfPaused() {
  std::unique_lock lock(pauseMutex_);
  pauseCondition_.wait(lock, [&] { return !paused_ || cancellation_.isCancelled(); });
}

void PipelineController::start(PipelineRequest request) {
  cancellation_.cancelled.store(false, std::memory_order_relaxed);
  setVisualizationOptions(request.visualizeInference, request.visualizeRefine, request.visualizeMerge);
  {
    std::lock_guard lock(settingsMutex_);
    settings_ = request.settings;
  }
  Q_EMIT runningChanged(true);
  try {
    PipelineSettings settings = currentSettings();
    const bool runRtf = request.target == PipelineRunTarget::RtfToClip ||
                        (request.target == PipelineRunTarget::All && request.runRtfStage);
    const bool runDataset = request.target == PipelineRunTarget::Dataset ||
                            (request.target == PipelineRunTarget::All && settings.runDatasetStage);
    const bool runInference = request.target == PipelineRunTarget::Inference ||
                              (request.target == PipelineRunTarget::All && settings.runInferenceStage);
    const bool runRefine = request.target == PipelineRunTarget::Refine ||
                           (request.target == PipelineRunTarget::All && settings.runRefineStage);
    const bool runMerge = request.target == PipelineRunTarget::Merge ||
                          (request.target == PipelineRunTarget::All && settings.merge.enabled);
    if (runRtf) {
      if (request.rtfInputs.empty()) throw std::invalid_argument("rtfbag->clip 需要至少一个输入");
      if (!fs::is_regular_file(request.rtfScript))
        throw std::runtime_error("找不到 rtf2ros.sh: " + request.rtfScript.string());
      if (request.dataClipOutput.empty()) throw std::invalid_argument("data_clip 输出目录为空");
      if (settings.dataset.saveRos2Mcap && request.ros2BagOutput.empty())
        throw std::invalid_argument("已启用 ROS2 MCAP 保存，但输出目录为空");

      const auto stageStarted = std::chrono::steady_clock::now();
      QStringList arguments;
      arguments << QStringLiteral("bash")
                << QString::fromStdString(request.rtfScript.string())
                << QStringLiteral("--output")
                << QString::fromStdString(request.dataClipOutput.string());
      if (settings.dataset.saveRos2Mcap) {
        arguments << QStringLiteral("--mcap-output")
                  << QString::fromStdString(request.ros2BagOutput.string());
      }
      arguments << QStringLiteral("--");
      for (const InputItem& input : request.rtfInputs)
        arguments << QString::fromStdString(input.sourcePath.string());

      QProcess process;
      process.setProcessChannelMode(QProcess::MergedChannels);
      process.start(QStringLiteral("setsid"), arguments);
      if (!process.waitForStarted(5000))
        throw std::runtime_error(("无法启动 rtf2ros.sh: " + process.errorString()).toStdString());
      activeProcessGroup_.store(process.processId(), std::memory_order_relaxed);
      {
        std::lock_guard lock(pauseMutex_);
        if (paused_) ::kill(-static_cast<pid_t>(process.processId()), SIGSTOP);
      }
      Q_EMIT logMessage(QStringLiteral("rtfbag->clip 已启动：%1 个选择项 -> %2")
                            .arg(request.rtfInputs.size())
                            .arg(QString::fromStdString(request.dataClipOutput.string())));
      if (settings.dataset.saveRos2Mcap) {
        Q_EMIT logMessage(
            QStringLiteral("ROS2 MCAP 并行保存：%1")
                .arg(QString::fromStdString(request.ros2BagOutput.string())));
      }

      QByteArray pending;
      QStringList recentOutput;
      const QRegularExpression progressPattern(
          QStringLiteral("^RTF2ROS_PROGRESS\\s+(\\d+)\\s+(\\d+)\\s*(.*)$"));
      while (process.state() != QProcess::NotRunning) {
        process.waitForReadyRead(200);
        pending += process.readAll();
        qsizetype newline = -1;
        while ((newline = pending.indexOf('\n')) >= 0) {
          const QString line = QString::fromLocal8Bit(pending.left(newline)).trimmed();
          pending.remove(0, newline + 1);
          if (line.isEmpty()) continue;
          const QRegularExpressionMatch match = progressPattern.match(line);
          if (match.hasMatch()) {
            Q_EMIT progressChanged({PipelineStage::RtfToClip,
                                    match.captured(1).toULongLong(),
                                    match.captured(2).toULongLong(),
                                    match.captured(3)});
          } else {
            Q_EMIT logMessage(QStringLiteral("[rtf2ros] %1").arg(line));
          }
          recentOutput.push_back(line);
          while (recentOutput.size() > 12) recentOutput.removeFirst();
        }
        if (cancellation_.isCancelled() && process.state() != QProcess::NotRunning) {
          const qint64 group = activeProcessGroup_.load(std::memory_order_relaxed);
          if (group > 0) ::kill(-static_cast<pid_t>(group), SIGTERM);
        }
      }
      pending += process.readAll();
      if (!pending.trimmed().isEmpty()) {
        const QString tail = QString::fromLocal8Bit(pending).trimmed();
        Q_EMIT logMessage(QStringLiteral("[rtf2ros] %1").arg(tail));
        recentOutput.push_back(tail);
      }
      activeProcessGroup_.store(0, std::memory_order_relaxed);
      if (cancellation_.isCancelled()) throw std::runtime_error("任务已取消");
      if (process.exitStatus() != QProcess::NormalExit || process.exitCode() != 0)
        throw std::runtime_error(
            QStringLiteral("rtfbag->clip 失败（退出码 %1）\n%2")
                .arg(process.exitCode()).arg(recentOutput.join('\n')).toStdString());
      Q_EMIT logMessage(stageSummary(QStringLiteral("rtfbag->clip"), 0U, stageStarted));
    }
    if (runDataset && request.inputs.empty())
      throw std::invalid_argument("原始数据合并需要选择 .bag 输入目录");

    std::vector<fs::path> datasetStageBins;
    if (runDataset) {
      const auto stageStarted = std::chrono::steady_clock::now();
      const std::vector<BagDescriptor> bags = HbDatasetProcessor::discoverBags(request.inputs);
      if (bags.empty()) {
        if (request.target == PipelineRunTarget::Dataset) throw std::runtime_error("选择内容中未发现 .bag 目录");
        Q_EMIT logMessage(QStringLiteral("未发现 .bag 目录，跳过数据集合并阶段。"));
      }
      HbDatasetProcessor processor;
      std::vector<std::size_t> bagFrameTotals;
      bagFrameTotals.reserve(bags.size());
      for (const BagDescriptor& bag : bags)
        bagFrameTotals.push_back(std::max<std::size_t>(
            HbDatasetProcessor::sourceFrameCount(bag), 1U));
      const std::size_t totalDatasetFrames = std::accumulate(
          bagFrameTotals.begin(), bagFrameTotals.end(), std::size_t{0});
      Q_EMIT progressChanged({PipelineStage::Dataset, 0U, totalDatasetFrames,
                              QStringLiteral("准备处理 %1 个 bag").arg(bags.size())});
      const std::size_t workerCount = std::min<std::size_t>(
          bags.size(), static_cast<std::size_t>(std::max(settings.dataset.maxWorkers, 1)));
      std::atomic<std::size_t> nextBag{0U};
      std::atomic<std::size_t> datasetFrames{0U};
      std::atomic<std::size_t> globalSourceFrames{0U};
      std::vector<std::shared_ptr<std::atomic<std::size_t>>> bagSourceFrames;
      bagSourceFrames.reserve(bags.size());
      for (std::size_t index = 0; index < bags.size(); ++index)
        bagSourceFrames.push_back(std::make_shared<std::atomic<std::size_t>>(0U));
      std::mutex datasetManifestMutex;
      std::vector<std::future<void>> workers;
      workers.reserve(workerCount);
      for (std::size_t worker = 0; worker < workerCount; ++worker) {
        workers.push_back(std::async(std::launch::async, [&, worker] {
          (void)worker;
          while (true) {
            const std::size_t index = nextBag.fetch_add(1U);
            if (index >= bags.size()) return;
            waitIfPaused();
            if (cancellation_.isCancelled()) throw std::runtime_error("任务已取消");
            const PipelineSettings frameSettings = currentSettings();
            DatasetCallbacks callbacks;
            callbacks.log = [this](const QString& message) { Q_EMIT logMessage(message); };
            callbacks.progress = [&, this, index](const StageProgress& progress) {
              waitIfPaused();
              if (cancellation_.isCancelled()) throw std::runtime_error("任务已取消");
              const bool useProgress = progress.phase == QStringLiteral("merge") ||
                  (!frameSettings.dataset.mergeLidars &&
                   progress.phase == QStringLiteral("standard"));
              if (!useProgress) return;
              const std::size_t estimate = bagFrameTotals[index];
              const std::size_t target = progress.phase == QStringLiteral("merge")
                  ? std::min(progress.current, estimate)
                  : std::min(progress.current *
                                 static_cast<std::size_t>(std::max(frameSettings.dataset.maxSweeps, 1)),
                             estimate);
              std::size_t previous = bagSourceFrames[index]->load(std::memory_order_relaxed);
              while (previous < target &&
                     !bagSourceFrames[index]->compare_exchange_weak(
                         previous, target, std::memory_order_relaxed)) {}
              if (target <= previous) return;
              const std::size_t global = globalSourceFrames.fetch_add(
                  target - previous, std::memory_order_relaxed) + target - previous;
              Q_EMIT progressChanged(
                  {PipelineStage::Dataset, global, totalDatasetFrames,
                   QStringLiteral("%1 · %2")
                       .arg(QString::fromStdString(bags[index].path.filename().string()))
                       .arg(progress.item)});
            };
            // 数据整理阶段不提供可视化开关，因此不构造/传输预览点，优先保证批处理吞吐。
            callbacks.preview = {};
            processor.process(bags[index], request.datasetOutput, request.calibrationRoot,
                              request.lidarImuCalibrationRoot,
                              frameSettings.dataset, cancellation_, callbacks);
            const std::size_t estimate = bagFrameTotals[index];
            const std::size_t previous = bagSourceFrames[index]->exchange(
                estimate, std::memory_order_relaxed);
            if (estimate > previous) {
              const std::size_t global = globalSourceFrames.fetch_add(
                  estimate - previous, std::memory_order_relaxed) + estimate - previous;
              Q_EMIT progressChanged(
                  {PipelineStage::Dataset, global, totalDatasetFrames,
                   QString::fromStdString(bags[index].path.filename().string())});
            }
            std::vector<fs::path> sceneBins = InputCatalog::standardLidarBins(
                request.datasetOutput / bags[index].sceneTimestamp);
            datasetFrames.fetch_add(sceneBins.size(), std::memory_order_relaxed);
            std::lock_guard manifestLock(datasetManifestMutex);
            datasetStageBins.insert(datasetStageBins.end(), sceneBins.begin(), sceneBins.end());
          }
        }));
      }
      for (auto& worker : workers) worker.get();
      Q_EMIT logMessage(stageSummary(QStringLiteral("原始数据合并"),
                                     datasetFrames.load(std::memory_order_relaxed), stageStarted));
    }

    std::vector<fs::path> inferenceFiles;
    if (runInference) {
      const auto stageStarted = std::chrono::steady_clock::now();
      if (runDataset) {
        inferenceFiles = std::move(datasetStageBins);
      } else {
        inferenceFiles = filterByExplicitSelection(
            InputCatalog::standardLidarBins(request.datasetOutput), request.inputs,
            request.datasetOutput);
      }
      std::sort(inferenceFiles.begin(), inferenceFiles.end());
      inferenceFiles.erase(std::unique(inferenceFiles.begin(), inferenceFiles.end()), inferenceFiles.end());
      if (inferenceFiles.empty())
        throw std::runtime_error("未找到 scene/lidars/LIDAR_CAR/*.bin；已拒绝扫描 back_lidar 等原始雷达目录");
      Q_EMIT logMessage(QStringLiteral("SANet 输入发现：仅处理 LIDAR_CAR，共 %1 帧。").arg(inferenceFiles.size()));

      std::unique_ptr<SanetInference> inference;
      QByteArray activeFingerprint;
      for (std::size_t index = 0; index < inferenceFiles.size(); ++index) {
        waitIfPaused();
        if (cancellation_.isCancelled()) throw std::runtime_error("任务已取消");
        settings = currentSettings();
        const QByteArray fingerprint = QJsonDocument(
            SettingsCodec::toJson(settings).value(QStringLiteral("inference")).toObject())
                                           .toJson(QJsonDocument::Compact);
        if (!inference || activeFingerprint != fingerprint) {
          // 运行参数改变时在帧边界重建会话；模型初始化期间 UI 仍由独立线程正常刷新。
          inference = std::make_unique<SanetInference>(request.modelPath, settings.inference);
          activeFingerprint = fingerprint;
          const auto providers = inference->session().activeProviders();
          Q_EMIT logMessage(QStringLiteral("ONNX Runtime 后端：%1")
                                .arg(QString::fromStdString(providers.empty() ? "N/A" : providers.front())));
        }
        const fs::path& file = inferenceFiles[index];
        const std::string scene = sceneFor(file);
        Q_EMIT progressChanged({PipelineStage::Inference, index + 1U, inferenceFiles.size(),
                                QString::fromStdString(file.filename().string())});
        InferenceResult result = inference->infer(file);
        if (result.boundaryAdjustedPoints > 0U) {
          Q_EMIT logMessage(QStringLiteral(
              "边界数值修正：%1 有 %2 个点被归入最后一个合法体素。")
                                .arg(QString::fromStdString(file.filename().string()))
                                .arg(result.boundaryAdjustedPoints));
        }
        inference->save(result, request.inferenceOutput / scene, file.stem().string());
        if (visualizeInference_.load(std::memory_order_relaxed)) {
          FramePreview preview = inference->makePreview(result);
          preview.beforePath = file;
          preview.afterPath = request.inferenceOutput / scene / "pcd" / (file.stem().string() + ".pcd");
          Q_EMIT previewReady(std::move(preview));
        }
      }
      Q_EMIT logMessage(stageSummary(QStringLiteral("OCC推理"), inferenceFiles.size(), stageStarted));
    }

    std::map<std::string, std::vector<fs::path>> refinedByScene;
    if (runRefine) {
      const auto stageStarted = std::chrono::steady_clock::now();
      std::vector<fs::path> pcdFiles;
      if (runInference) {
        pcdFiles.reserve(inferenceFiles.size());
        for (const fs::path& input : inferenceFiles) {
          const fs::path output = request.inferenceOutput / sceneFor(input) / "pcd" /
                                  fs::path(input.stem().string() + ".pcd");
          if (fs::is_regular_file(output)) pcdFiles.push_back(output);
        }
      } else {
        pcdFiles = filterByExplicitSelection(semanticPcdFiles(request.inferenceOutput),
                                             request.inputs, request.inferenceOutput);
      }
      if (pcdFiles.empty()) throw std::runtime_error("未找到可精修的 .pcd 点云");
      settings = currentSettings();
      const PipelineSettings refineSettingsSnapshot = settings;
      const std::size_t workers = fileWorkerCount(pcdFiles.size(), refineSettingsSnapshot.dataset.maxWorkers);
      std::vector<fs::path> refinedOutputs(pcdFiles.size());
      std::vector<std::string> refinedScenes(pcdFiles.size());
      std::atomic<std::size_t> nextIndex{0U};
      std::atomic<std::size_t> completedFrames{0U};
      std::atomic_bool stopRefineWorkers{false};
      std::mutex errorMutex;
      std::exception_ptr firstError;
      const auto rememberError = [&](std::exception_ptr error) {
        std::lock_guard lock(errorMutex);
        if (!firstError) firstError = error;
        stopRefineWorkers.store(true, std::memory_order_relaxed);
      };
      const auto refineWorker = [&] {
        try {
          for (;;) {
            waitIfPaused();
            if (stopRefineWorkers.load(std::memory_order_relaxed)) break;
            if (cancellation_.isCancelled()) throw std::runtime_error("任务已取消");
            const std::size_t index = nextIndex.fetch_add(1U, std::memory_order_relaxed);
            if (index >= pcdFiles.size()) break;
            GroundRefiner refiner(refineSettingsSnapshot.refine);
            const std::string scene = sceneFor(pcdFiles[index]);
            const fs::path output = request.refineOutput / scene / pcdFiles[index].filename();
            refinedScenes[index] = scene;
            refinedOutputs[index] = output;
            const bool sourceHasDetections = fs::is_regular_file(detectionPathForPcd(pcdFiles[index]));
            const bool outputDetectionsReady = !sourceHasDetections ||
                fs::is_regular_file(refinedDetectionPathForOutput(output));
            // When this same run rebuilt four-lidar LIDAR_CAR frames, any old
            // refined PCD has the previous coordinates even if its filename is
            // unchanged.  Never reuse it through skipExisting.
            if (!runDataset && refineSettingsSnapshot.refine.outputFilterGroupEnabled &&
                refineSettingsSnapshot.refine.skipExisting && fs::is_regular_file(output) &&
                outputDetectionsReady) {
              if (visualizeRefine_.load(std::memory_order_relaxed)) {
                FramePreview preview = cloudPreview(output, PreviewKind::Refine);
                preview.beforePath = pcdFiles[index];
                preview.before = cloudPreview(pcdFiles[index], PreviewKind::Refine).after;
                Q_EMIT previewReady(std::move(preview));
              }
            } else {
              RefineResult result = refiner.process(pcdFiles[index]);
              QString error;
              if (!refiner.save(result, output, &error)) throw std::runtime_error(error.toStdString());
              if (visualizeRefine_.load(std::memory_order_relaxed)) {
                FramePreview preview = refiner.makePreview(result);
                preview.kind = PreviewKind::Refine;
                preview.beforePath = pcdFiles[index];
                preview.afterPath = output;
                Q_EMIT previewReady(std::move(preview));
              }
            }
            const std::size_t done = completedFrames.fetch_add(1U, std::memory_order_relaxed) + 1U;
            Q_EMIT progressChanged({PipelineStage::Refine, done, pcdFiles.size(),
                                    QString::fromStdString(pcdFiles[index].filename().string())});
          }
        } catch (...) {
          rememberError(std::current_exception());
        }
      };
      std::vector<std::future<void>> refineTasks;
      refineTasks.reserve(workers);
      for (std::size_t worker = 0U; worker < workers; ++worker)
        refineTasks.push_back(std::async(std::launch::async, refineWorker));
      for (auto& task : refineTasks) task.get();
      if (firstError) std::rethrow_exception(firstError);
      for (std::size_t index = 0U; index < refinedOutputs.size(); ++index) {
        if (!refinedOutputs[index].empty()) refinedByScene[refinedScenes[index]].push_back(refinedOutputs[index]);
      }
      Q_EMIT logMessage(stageSummary(QStringLiteral("逐帧精修"), pcdFiles.size(), stageStarted));
    }

    settings = currentSettings();
    if (runMerge) {
      const auto stageStarted = std::chrono::steady_clock::now();
      if (refinedByScene.empty()) {
        std::vector<fs::path> pcdFiles = filterByExplicitSelection(
            refinedPcdFiles(request.refineOutput), request.inputs, request.refineOutput);
        if (pcdFiles.empty()) throw std::runtime_error("未找到可合图的精修 PCD");
        for (const fs::path& file : pcdFiles) refinedByScene[sceneFor(file)].push_back(file);
      }
      SceneMerger merger(settings.merge, settings.refine);
      std::vector<SceneMergeSource> sceneSources;
      sceneSources.reserve(refinedByScene.size());
      for (auto& [scene, files] : refinedByScene) {
        waitIfPaused();
        if (cancellation_.isCancelled()) throw std::runtime_error("任务已取消");
        std::sort(files.begin(), files.end());
        const SceneLidarImuCalibration calibration =
            lidarImuCalibrationForScene(request, scene);
        const fs::path& activeCalibration = calibration.file;
        const fs::path posePath = poseForScene(request, scene);
        const fs::path frameManifest = posePath.parent_path() /
            (settings.dataset.smoothNavigationTrajectory
                 ? "meta_smoothed.json" : "meta.json");
        requireRequestedNavigationTrajectory(
            frameManifest,
            settings.dataset.smoothNavigationTrajectory);
        const Eigen::Matrix4d bodyToImu = activeCalibration.empty()
            ? LidarImuCalibration::readSceneBodyToImu(posePath.parent_path() / "calib.json")
            : LidarImuCalibration::readBodyToImu(activeCalibration);
        const Eigen::Vector3d bodyToImuRpy = LidarImuCalibration::rpyFromTransform(bodyToImu);
        if (calibration.explicitSelection) {
          Q_EMIT logMessage(QStringLiteral(
                                "[%1] 场景 %2 使用当前明确打开/保存的 lidar→后轴中心标定：%3")
                                .arg(QDateTime::currentDateTime().toString(Qt::ISODateWithMs))
                                .arg(QString::fromStdString(scene))
                                .arg(QString::fromStdString(activeCalibration.string())));
        }
        Q_EMIT logMessage(QStringLiteral(
                              "[%1] 场景 %2 使用严格校验的后轴中心坐标链：%3；"
                              "x=%4 y=%5 z=%6 roll=%7 pitch=%8 yaw=%9")
                              .arg(QDateTime::currentDateTime().toString(Qt::ISODateWithMs))
                              .arg(QString::fromStdString(scene))
                              .arg(activeCalibration.empty()
                                       ? QString::fromStdString((posePath.parent_path() / "calib.json").string())
                                       : QString::fromStdString(activeCalibration.string()))
                              .arg(bodyToImu(0, 3), 0, 'f', 6)
                              .arg(bodyToImu(1, 3), 0, 'f', 6)
                              .arg(bodyToImu(2, 3), 0, 'f', 6)
                              .arg(bodyToImuRpy.x() * 180.0 / M_PI, 0, 'f', 4)
                              .arg(bodyToImuRpy.y() * 180.0 / M_PI, 0, 'f', 4)
                              .arg(bodyToImuRpy.z() * 180.0 / M_PI, 0, 'f', 4));
        sceneSources.push_back({scene, files, posePath, activeCalibration,
                                frameManifest});
      }
      const fs::path globalOutput = request.globalMapOutput / "global_map.pcd";
      const MergeResult globalResult = merger.mergeScenesToGlobal(
          sceneSources, globalOutput, cancellation_, [this](const StageProgress& progress) {
            Q_EMIT progressChanged(progress);
          });
      Q_EMIT logMessage(QStringLiteral("全局地图完成：%1，直接处理 %2 个 refined_frames 场景、%3 帧、%4 点")
                            .arg(QString::fromStdString(globalOutput.string()))
                            .arg(sceneSources.size()).arg(globalResult.frameCount)
                            .arg(globalResult.pointCount));
      if (globalResult.greenBeforeSparse > 0U) {
        Q_EMIT logMessage(QStringLiteral("合图内存绿色体素去重：%1 → %2 点（未生成 local_maps）。")
                              .arg(globalResult.greenBeforeSparse)
                              .arg(globalResult.greenAfterSparse));
      }
      if (globalResult.redBeforeSparse > 0U) {
        Q_EMIT logMessage(QStringLiteral("合图内存红色体素去重：%1 → %2 点（独立阈值，未生成 local_maps）。")
                              .arg(globalResult.redBeforeSparse)
                              .arg(globalResult.redAfterSparse));
      }
      if (globalResult.staleFramesSkipped > 0U) {
        Q_EMIT logMessage(QStringLiteral(
            "合图已跳过 %1 个不属于当前 data_merged/meta.json 帧清单的历史 refined_frames；"
            "未放宽位姿容差，未删除原文件。")
                              .arg(globalResult.staleFramesSkipped));
      }
      if (visualizeMerge_.load(std::memory_order_relaxed))
        Q_EMIT previewReady(cloudPreview(globalOutput, PreviewKind::GlobalMap, 0U));
      Q_EMIT logMessage(stageSummary(QStringLiteral("合并地图"), globalResult.frameCount, stageStarted));
    }
    settings = currentSettings();
    Q_EMIT completed(true, request.target == PipelineRunTarget::All
                               ? QStringLiteral("全部处理阶段完成。")
                               : QStringLiteral("独立处理阶段完成。"));
  } catch (const std::exception& exception) {
    const bool cancelled = cancellation_.isCancelled();
    Q_EMIT completed(false, cancelled ? QStringLiteral("任务已取消。") : QString::fromUtf8(exception.what()));
  }
  Q_EMIT runningChanged(false);
}

void PipelineController::refreshPreview(PreviewRefreshRequest request) {
  try {
    if (request.kind == PreviewKind::Inference) {
      if (!visualizeInference_.load(std::memory_order_relaxed) || !fs::is_regular_file(request.inputPath)) {
        Q_EMIT previewRefreshFinished(false, request.saveResult,
                                      QStringLiteral("OCC 推理预览未开启或输入不存在。"));
        return;
      }
      SanetInference inference(request.modelPath, request.settings.inference);
      InferenceResult result = inference.infer(request.inputPath);
      FramePreview preview = inference.makePreview(result);
      preview.beforePath = request.inputPath;
      if (request.saveResult) {
        if (request.outputPath.empty()) throw std::invalid_argument("预览覆盖保存路径为空");
        inference.save(result, request.outputPath.parent_path().parent_path(),
                       request.outputPath.stem().string());
        preview.afterPath = request.outputPath;
        Q_EMIT logMessage(QStringLiteral("当前参数重算结果已覆盖保存：%1")
                              .arg(QString::fromStdString(request.outputPath.string())));
      }
      Q_EMIT previewReady(std::move(preview));
    } else if (request.kind == PreviewKind::Refine) {
      if (!visualizeRefine_.load(std::memory_order_relaxed) || !fs::is_regular_file(request.inputPath)) {
        Q_EMIT previewRefreshFinished(false, request.saveResult,
                                      QStringLiteral("逐帧精修预览未开启或输入不存在。"));
        return;
      }
      GroundRefiner refiner(request.settings.refine);
      RefineResult result = refiner.process(request.inputPath);
      if (request.saveResult) {
        if (request.outputPath.empty()) throw std::invalid_argument("预览覆盖保存路径为空");
        QString error;
        if (!refiner.save(result, request.outputPath, &error))
          throw std::runtime_error(error.toStdString());
      }
      FramePreview preview = refiner.makePreview(result);
      preview.kind = PreviewKind::Refine;
      preview.beforePath = request.inputPath;
      if (request.saveResult) {
        preview.afterPath = request.outputPath;
        Q_EMIT logMessage(QStringLiteral("当前参数重算结果已覆盖保存：%1")
                              .arg(QString::fromStdString(request.outputPath.string())));
      }
      Q_EMIT previewReady(std::move(preview));
    }
    Q_EMIT previewRefreshFinished(true, request.saveResult, QString());
  } catch (const std::exception& exception) {
    const QString message = QStringLiteral("当前预览重算失败：%1").arg(QString::fromUtf8(exception.what()));
    Q_EMIT logMessage(message);
    Q_EMIT previewRefreshFinished(false, request.saveResult, message);
  }
}

}  // namespace groundextractor
