#pragma once

#include "groundextractor/core/settings.hpp"
#include "groundextractor/core/types.hpp"

#include <QObject>

#include <condition_variable>
#include <atomic>
#include <mutex>

namespace groundextractor {

struct PipelineRequest {
  PipelineRunTarget target{PipelineRunTarget::All};
  std::vector<InputItem> rtfInputs;
  std::vector<InputItem> inputs;
  fs::path rtfScript;
  fs::path dataClipOutput;
  fs::path ros2BagOutput;
  fs::path datasetOutput;
  fs::path inferenceOutput;
  fs::path refineOutput;
  fs::path globalMapOutput;
  fs::path calibrationRoot;
  fs::path lidarImuCalibrationRoot;
  fs::path modelPath;
  fs::path poseRoot;
  PipelineSettings settings{SettingsCodec::defaults()};
  bool visualizeInference{false};
  bool visualizeRefine{false};
  bool visualizeMerge{false};
  bool runRtfStage{false};
};

struct PreviewRefreshRequest {
  PreviewKind kind{PreviewKind::Refine};
  fs::path inputPath;
  fs::path outputPath;
  fs::path modelPath;
  PipelineSettings settings{SettingsCodec::defaults()};
  bool saveResult{false};
};

class PipelineController : public QObject {
  Q_OBJECT

 public:
  explicit PipelineController(QObject* parent = nullptr);

 public Q_SLOTS:
  void start(PipelineRequest request);
  void cancel();
  void setPaused(bool paused);
  void updateSettings(PipelineSettings settings);
  void setVisualizationOptions(bool inferenceEnabled, bool refineEnabled, bool mergeEnabled);
  void refreshPreview(PreviewRefreshRequest request);

 Q_SIGNALS:
  void logMessage(QString message);
  void progressChanged(groundextractor::StageProgress progress);
  void previewReady(groundextractor::FramePreview preview);
  void previewRefreshFinished(bool success, bool savedResult, QString message);
  void completed(bool success, QString message);
  void runningChanged(bool running);

 private:
  void waitIfPaused();
  [[nodiscard]] PipelineSettings currentSettings() const;

  mutable std::mutex settingsMutex_;
  PipelineSettings settings_;
  std::mutex pauseMutex_;
  std::condition_variable pauseCondition_;
  bool paused_{false};
  CancellationToken cancellation_;
  std::atomic_bool visualizeInference_{false};
  std::atomic_bool visualizeRefine_{false};
  std::atomic_bool visualizeMerge_{false};
  std::atomic<qint64> activeProcessGroup_{0};
};

}  // namespace groundextractor

Q_DECLARE_METATYPE(groundextractor::PipelineRequest)
Q_DECLARE_METATYPE(groundextractor::PreviewRefreshRequest)
Q_DECLARE_METATYPE(groundextractor::PipelineSettings)
Q_DECLARE_METATYPE(groundextractor::StageProgress)
Q_DECLARE_METATYPE(groundextractor::FramePreview)
