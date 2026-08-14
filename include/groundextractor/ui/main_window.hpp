#pragma once

#include "groundextractor/core/settings.hpp"
#include "groundextractor/calibration/manual_calibration_workspace.hpp"
#include "groundextractor/postprocess/manual_box_editor.hpp"
#include "groundextractor/ui/pipeline_controller.hpp"
#include "groundextractor/ui/point_cloud_view.hpp"

#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMainWindow>
#include <QProgressBar>
#include <QPoint>
#include <QPushButton>
#include <QTextEdit>
#include <QThread>
#include <QFutureWatcher>

#include <memory>

class QFormLayout;
class QGroupBox;
class QComboBox;
class QStackedWidget;
class QTimer;
class QScrollArea;
class QTabWidget;
class QDoubleSpinBox;
class QVBoxLayout;
class QRadioButton;

namespace groundextractor {

class MainWindow : public QMainWindow {
  Q_OBJECT

 public:
  explicit MainWindow(QWidget* parent = nullptr);
  ~MainWindow() override;

 Q_SIGNALS:
  void startRequested(groundextractor::PipelineRequest request);
  void cancelRequested();
  void pauseRequested(bool paused);
  void settingsChanged(groundextractor::PipelineSettings settings);
  void visualizationChanged(bool inferenceEnabled, bool refineEnabled, bool mergeEnabled);
  void refreshPreviewRequested(groundextractor::PreviewRefreshRequest request);

 protected:
  void closeEvent(QCloseEvent* event) override;

 private Q_SLOTS:
  void addRtfPaths();
  void addDataClipPaths();
  void clearRtfInputs();
  void clearDataClipInputs();
  void chooseDirectory(QLineEdit* target);
  void chooseModel();
  void startPipeline();
  void runRtfStage();
  void runDatasetStage();
  void runInferenceStage();
  void runRefineStage();
  void runMergeStage();
  void choosePcdMergeInputs();
  void mergeSelectedPcdFiles();
  void runGlobalNoiseFilters();
  void saveGlobalEdits();
  void togglePause();
  void onPreview(groundextractor::FramePreview preview);
  void onProgress(groundextractor::StageProgress progress);
  void onCompleted(bool success, const QString& message);
  void setRunning(bool running);
  void showPreviousFrame();
  void showNextFrame();
  void toggleAutoFrame(bool enabled);
  void jumpToFrame(int index);
  void searchFrame();
  void advanceAutoFrame();
  void toggleInferenceVisualization(bool enabled);
  void toggleRefineVisualization(bool enabled);
  void toggleMergeVisualization(bool enabled);
  void toggleProjectionMode(bool enabled);
  void printDetectionBoxInfoAt(QPoint position);
  void applyManualBoxes();
  void undoManualEdit();
  void redoManualEdit();
  void refreshCurrentPreview();
  void resetSettingsFromConfig();
  void saveSettingsToConfig();
  void saveLidarImuCalibration();
  void resetLidarImuCalibration();
  void loadLatestLidarImuCalibration();
  void refreshLidarImuCalibrationPreview();
  void changeCalibrationLidar(int index);
  void setNavigationTrajectorySmoothing(bool enabled);

 private:
  QWidget* buildControlPanel();
  QWidget* buildVisualizationPanel();
  QWidget* buildPathPanel();
  QWidget* buildParameterPanel();
  QWidget* buildParameterTabs();
  QWidget* buildCalibrationControlPanel();
  void refreshInputList();
  void applyRtfDefaults(const fs::path& selectedPath);
  void updateGlobalDetectionBoxesDefaultPath(bool force);
  [[nodiscard]] fs::path configuredGlobalDetectionRegistryPath() const;
  [[nodiscard]] fs::path configuredLidarImuCalibrationPath() const;
  void notifySettingsChanged();
  void appendLog(const QString& message);
  void startPipeline(PipelineRunTarget target);
  [[nodiscard]] PipelineRequest makeRequest(PipelineRunTarget target) const;
  void updateFrameNavigation();
  void syncFrameSelector();
  void updateFrameSelectionDisplay();
  void stopAutoFrame();
  void setStandaloneFrameTitle(const QString& title);
  void displayFrame(std::size_t index);
  void loadOfflineRefineFrames();
  void loadOfflineInferenceFrames();
  void loadOfflineGlobalMap();
  void showManualCloud();
  [[nodiscard]] bool ensureGlobalEditorLoaded();
  [[nodiscard]] std::vector<DetectionBox> currentGlobalDetectionBoxes() const;
  [[nodiscard]] std::vector<SelectionRectangle> currentSelectionRectangles() const;
  [[nodiscard]] std::vector<SelectionPolygon> currentSelectionPolygons() const;
  void updateGlobalEditControls();
  void clearDualVisualization();
  void emitVisualizationState();
  void showCalibrationWorkspace();
  void renderCalibrationTrajectory(bool resetView);
  void updateCalibrationSelection();
  void clearCalibrationSelection();
  void invalidateCalibrationWorkspace(const QString& reason);
  QLineEdit* pathRow(QFormLayout* form, const QString& label, const QString& initial,
                     bool filePath = false, const QString& fileFilter = QString(),
                     const QString& fileDialogTitle = QString());

  PipelineSettings settings_;
  std::vector<InputItem> rtfInputs_;
  std::vector<InputItem> inputs_;
  QListWidget* rtfInputList_{nullptr};
  QListWidget* inputList_{nullptr};
  QLineEdit* dataClipOutputEdit_{nullptr};
  QLineEdit* ros2BagOutputEdit_{nullptr};
  QLineEdit* datasetOutputEdit_{nullptr};
  QLineEdit* inferenceOutputEdit_{nullptr};
  QLineEdit* refineOutputEdit_{nullptr};
  QLineEdit* globalMapOutputEdit_{nullptr};
  QLineEdit* globalDetectionBoxesEdit_{nullptr};
  QLineEdit* calibrationEdit_{nullptr};
  QLineEdit* lidarImuCalibrationEdit_{nullptr};
  QLineEdit* modelEdit_{nullptr};
  QLineEdit* poseRootEdit_{nullptr};
  QListWidget* pcdMergeInputList_{nullptr};
  QLineEdit* pcdMergeOutputEdit_{nullptr};
  QPushButton* pcdMergeRunButton_{nullptr};
  QLabel* pcdMergeStatusLabel_{nullptr};
  std::vector<fs::path> pcdMergeInputs_;
  QString pcdMergeOutput_;
  PointCloudView* beforeView_{nullptr};
  PointCloudView* afterView_{nullptr};
  PointCloudView* globalView_{nullptr};
  QStackedWidget* visualizationStack_{nullptr};
  QGroupBox* beforeGroup_{nullptr};
  QGroupBox* afterGroup_{nullptr};
  QGroupBox* globalGroup_{nullptr};
  QLabel* maskView_{nullptr};
  QLabel* statusLabel_{nullptr};
  QComboBox* frameSelector_{nullptr};
  QLabel* framePositionLabel_{nullptr};
  QProgressBar* progressBar_{nullptr};
  QTextEdit* logView_{nullptr};
  QPushButton* startButton_{nullptr};
  QPushButton* pauseButton_{nullptr};
  QPushButton* cancelButton_{nullptr};
  QPushButton* previousFrameButton_{nullptr};
  QPushButton* autoFrameButton_{nullptr};
  QPushButton* nextFrameButton_{nullptr};
  QPushButton* datasetRunButton_{nullptr};
  QPushButton* rtfRunButton_{nullptr};
  QPushButton* inferenceRunButton_{nullptr};
  QPushButton* refineRunButton_{nullptr};
  QPushButton* mergeRunButton_{nullptr};
  QPushButton* inferenceVisualButton_{nullptr};
  QPushButton* refineVisualButton_{nullptr};
  QPushButton* mergeVisualButton_{nullptr};
  QPushButton* globalFilterRunButton_{nullptr};
  QPushButton* globalSaveButton_{nullptr};
  QPushButton* saveDetectionBoxesWithGlobalButton_{nullptr};
  QRadioButton* saveGlobalAsIntensityButton_{nullptr};
  QRadioButton* saveGlobalAsRgbButton_{nullptr};
  QPushButton* projectionButton_{nullptr};
  QPushButton* boxInfoPrintButton_{nullptr};
  QPushButton* manualConfirmButton_{nullptr};
  QPushButton* manualUndoButton_{nullptr};
  QPushButton* manualRedoButton_{nullptr};
  QLabel* manualStatusLabel_{nullptr};
  bool running_{false};
  bool paused_{false};
  bool refineProcessing_{false};
  bool globalFilterRunning_{false};
  bool runRtfStageInBatch_{true};
  bool resumeAllAfterCalibration_{false};
  PipelineStage displayedProgressStage_{PipelineStage::RtfToClip};
  std::size_t displayedProgressCurrent_{0U};
  std::size_t displayedProgressTotal_{0U};
  PipelineRunTarget activeTarget_{PipelineRunTarget::All};
  bool activeRunIncludesRtf_{false};
  QImage currentMask_;

  struct FrameRecord {
    PreviewKind kind{PreviewKind::Refine};
    QString title;
    fs::path beforePath;
    fs::path afterPath;
  };
  std::vector<FrameRecord> frameRecords_;
  std::size_t currentFrameIndex_{0};
  std::unique_ptr<ManualBoxEditor> manualEditor_;
  struct GlobalFilterTaskResult {
    GlobalNoisePlan plan;
    QString error;
    fs::path detectionRegistryPath;
    std::vector<std::size_t> registryIndicesForBoxes;
    bool detectionRegistryCreated{false};
  };
  QFutureWatcher<GlobalFilterTaskResult>* globalFilterWatcher_{nullptr};
  struct CalibrationPreviewTaskResult {
    CalibrationCloudPreview preview;
    QString error;
    std::uint64_t generation{0U};
  };
  QFutureWatcher<CalibrationPreviewTaskResult>* calibrationPreviewWatcher_{nullptr};
  std::uint64_t calibrationPreviewGeneration_{0U};
  bool calibrationPreviewPending_{false};
  QTimer* previewRefreshTimer_{nullptr};
  QScrollArea* parameterScroll_{nullptr};
  QTabWidget* parameterTabs_{nullptr};
  QDoubleSpinBox* calibrationSpin_[6]{nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  QComboBox* calibrationLidarCombo_{nullptr};
  QLabel* calibrationStatusLabel_{nullptr};
  QLabel* calibrationTrajectoryStatusLabel_{nullptr};
  QLabel* calibrationCloudStatusLabel_{nullptr};
  QTextEdit* calibrationLogView_{nullptr};
  QPushButton* calibrationSelectionButton_{nullptr};
  PointCloudView* calibrationTrajectoryView_{nullptr};
  PointCloudView* calibrationCloudView_{nullptr};
  QWidget* calibrationVisualizationPage_{nullptr};
  QTimer* calibrationRefreshTimer_{nullptr};
  ManualCalibrationWorkspace calibrationWorkspace_;
  std::vector<std::size_t> calibrationSelectedTrajectory_;
  bool calibrationResetCloudView_{true};
  fs::path calibrationSourceFile_;
  fs::path calibrationDefaultFile_;

  QThread workerThread_;
  PipelineController* controller_{nullptr};
};

}  // namespace groundextractor
