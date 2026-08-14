#include "groundextractor/ui/main_window.hpp"
#include "groundextractor/ui/point_cloud_view.hpp"
#include "groundextractor/io/point_cloud_io.hpp"

#include <QApplication>
#include <QAbstractSpinBox>
#include <QCheckBox>
#include <QComboBox>
#include <QAbstractItemView>
#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QElapsedTimer>
#include <QFileDialog>
#include <QFileSystemModel>
#include <QLineEdit>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMouseEvent>
#include <QPushButton>
#include <QPointer>
#include <QRadioButton>
#include <QStackedWidget>
#include <QStyleOptionButton>
#include <QSpinBox>
#include <QSettings>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QTextEdit>
#include <QTabWidget>
#include <QThread>
#include <QTemporaryDir>
#include <QTimer>
#include <QWheelEvent>

#include <iostream>
#include <cmath>
#include <stdexcept>

int main(int argc, char* argv[]) {
  qputenv("QT_QPA_PLATFORM", "offscreen");
  QApplication application(argc, argv);
  try {
    groundextractor::MainWindow window;
    const auto button = [&](const char* name) {
      QPushButton* result = window.findChild<QPushButton*>(QString::fromLatin1(name));
      if (!result) throw std::runtime_error(std::string("missing button: ") + name);
      return result;
    };
    if (button("primary")->text() != QStringLiteral("一键运行")) throw std::runtime_error("one-click label");
    for (const char* name : {"rtfRunButton", "datasetRunButton", "inferenceRunButton", "refineRunButton", "mergeRunButton"}) {
      if (button(name)->text() != QStringLiteral("运行")) throw std::runtime_error("stage run label");
    }
    auto* globalMapOutputEdit = window.findChild<QLineEdit*>(QStringLiteral("globalMapOutputEdit"));
    auto* globalDetectionBoxesEdit = window.findChild<QLineEdit*>(QStringLiteral("globalDetectionBoxesEdit"));
    auto* ros2BagOutputEdit =
        window.findChild<QLineEdit*>(QStringLiteral("ros2BagOutputEdit"));
    auto* saveRos2Mcap =
        window.findChild<QCheckBox*>(QStringLiteral("saveRos2McapCheck"));
    auto* smoothNavigation = window.findChild<QCheckBox*>(
        QStringLiteral("smoothNavigationTrajectoryCheck"));
    if (!window.findChild<QListWidget*>(QStringLiteral("rtfInputList")) ||
        !window.findChild<QListWidget*>(QStringLiteral("dataClipInputList")) ||
        !window.findChild<QLineEdit*>(QStringLiteral("dataClipOutputEdit")) ||
        !ros2BagOutputEdit || !saveRos2Mcap || !smoothNavigation ||
        !globalMapOutputEdit || !globalDetectionBoxesEdit)
      throw std::runtime_error("path configuration controls");
    // 该值来自用户可持久化的根 config.yaml，冒烟测试只验证控件存在；
    // 开关读写由 settings round-trip 测试覆盖，不能假定现场配置恒为关闭。
    globalMapOutputEdit->setText(QStringLiteral("/tmp/groundextractor-ui/data_output/global_map"));
    application.processEvents();
    if (globalDetectionBoxesEdit->text() !=
        QStringLiteral("/tmp/groundextractor-ui/data_output/global_detection_boxes_lidar-后轴中心.json"))
      throw std::runtime_error("global detection boxes default path");
    bool hasRunTab = false;
    bool hasCalibrationTab = false;
    QTabWidget* controlTabs = nullptr;
    int runTabIndex = -1;
    int calibrationTabIndex = -1;
    for (QTabWidget* tabs : window.findChildren<QTabWidget*>())
      for (int index = 0; index < tabs->count(); ++index)
        if (tabs->tabText(index) == QStringLiteral("运行")) {
          hasRunTab = true;
          controlTabs = tabs;
          runTabIndex = index;
        } else if (tabs->tabText(index) == QStringLiteral("标定")) {
          hasCalibrationTab = true;
          controlTabs = tabs;
          calibrationTabIndex = index;
        }
    if (!hasRunTab || !hasCalibrationTab)
      throw std::runtime_error("top-level run/calibration tabs");
    auto* greenSamplingGroup = window.findChild<QCheckBox*>(QStringLiteral("greenSamplingGroup"));
    auto* redSamplingGroup = window.findChild<QCheckBox*>(QStringLiteral("redSamplingGroup"));
    auto* greenVoxelSpin = window.findChild<QDoubleSpinBox*>(QStringLiteral("mergeGreenVoxelSizeSpin"));
    auto* redVoxelSpin = window.findChild<QDoubleSpinBox*>(QStringLiteral("mergeRedVoxelSizeSpin"));
    if (!greenSamplingGroup || !redSamplingGroup || !greenVoxelSpin || !redVoxelSpin ||
        !redSamplingGroup->isChecked() || redVoxelSpin->value() <= 0.0)
      throw std::runtime_error("independent green/red merge voxel controls");
    auto* calibrationTrajectoryView =
        window.findChild<groundextractor::PointCloudView*>(
            QStringLiteral("calibrationTrajectoryView"));
    auto* calibrationCloudView =
        window.findChild<groundextractor::PointCloudView*>(
            QStringLiteral("calibrationCloudView"));
    auto* calibrationLidarCombo =
        window.findChild<QComboBox*>(QStringLiteral("calibrationLidarCombo"));
    if (!calibrationTrajectoryView || !calibrationCloudView ||
        !calibrationLidarCombo || calibrationLidarCombo->count() != 2 ||
        calibrationLidarCombo->itemData(0).toString() !=
            QStringLiteral("transform_matrix_lidar_6") ||
        calibrationLidarCombo->itemData(1).toString() !=
            QStringLiteral("transform_matrix_lidar_2") ||
        !calibrationTrajectoryView->projectionSelectionEnabled() ||
        !button("calibrationSelectionButton")->isCheckable() ||
        !button("openLidarImuCalibrationButton") ||
        button("openLatestLidarImuCalibrationButton")->text() !=
            QStringLiteral("打开最新标定") ||
        !button("clearCalibrationSelectionButton") ||
        !window.findChild<QTextEdit*>(QStringLiteral("calibrationTrajectoryLog")) ||
        !window.findChild<QTextEdit*>(QStringLiteral("processingLog")))
      throw std::runtime_error("manual calibration dual-view controls");

    QTemporaryDir latestCalibrationDirectory;
    if (!latestCalibrationDirectory.isValid())
      throw std::runtime_error("latest calibration temporary directory");
    const std::filesystem::path latestRoot =
        latestCalibrationDirectory.path().toStdString();
    const std::filesystem::path latestBag = latestRoot / "data_clip" /
        "Perception_loc_01_Test_2020-01-01_1.bag";
    std::filesystem::create_directories(latestBag / "imu");
    std::filesystem::create_directories(latestBag / "front_lidar");
    std::filesystem::create_directories(latestBag / "back_lidar");
    QFile latestImu(QString::fromStdString((latestBag / "imu" / "IMU.csv").string()));
    if (!latestImu.open(QIODevice::WriteOnly))
      throw std::runtime_error("latest calibration IMU fixture");
    latestImu.write("1000000000,0,0,0,1,0,0,0\n");
    latestImu.close();
    groundextractor::RawPointCloud latestCloud;
    latestCloud.dimensions = 6;
    latestCloud.values = {5.F, 0.F, 0.F, 1.F, 0.F, 0.F};
    QString latestError;
    if (!groundextractor::PointCloudIO::writeBin(
            latestBag / "front_lidar" / "1000000000.bin",
            latestCloud, &latestError))
      throw std::runtime_error(latestError.toStdString());
    latestCloud.values = {7.F, 0.F, 0.F, 2.F, 0.F, 0.F};
    if (!groundextractor::PointCloudIO::writeBin(
            latestBag / "back_lidar" / "1000000000.bin",
            latestCloud, &latestError))
      throw std::runtime_error(latestError.toStdString());
    const std::filesystem::path latestPackage =
        latestRoot / "calibration_loc_v1";
    const std::filesystem::path latestSource = latestPackage / "calibration" /
        "perception_truck01.json";
    std::filesystem::create_directories(latestSource.parent_path());
    QFile latestSourceFile(QString::fromStdString(latestSource.string()));
    if (!latestSourceFile.open(QIODevice::WriteOnly))
      throw std::runtime_error("latest calibration source fixture");
    latestSourceFile.write(
        "{\"lidar\":[{"
        "\"transform_matrix_lidar_2\":[1,0,0,-2,0,1,0,0,0,0,1,0,0,0,0,1],"
        "\"transform_matrix_lidar_6\":[1,0,0,1,0,1,0,0,0,0,1,0,0,0,0,1]}]}");
    latestSourceFile.close();
    window.findChild<QLineEdit*>(QStringLiteral("dataClipOutputEdit"))->setText(
        QString::fromStdString((latestRoot / "data_clip").string()));
    window.findChild<QLineEdit*>(QStringLiteral("calibrationEdit"))->setText(
        QString::fromStdString(latestRoot.string()));
    window.findChild<QLineEdit*>(QStringLiteral("lidarImuCalibrationEdit"))->setText(
        QString::fromStdString(latestRoot.string()));
    button("openLatestLidarImuCalibrationButton")->click();
    application.processEvents();
    auto* calibrationX = window.findChild<QDoubleSpinBox*>(
        QStringLiteral("calibration0Spin"));
    auto* processingLog = window.findChild<QTextEdit*>(QStringLiteral("processingLog"));
    if (!calibrationX || std::abs(calibrationX->value() - 1.0) > 1e-9 ||
        !processingLog->toPlainText().contains(
            QStringLiteral("未找到最新 lidar-后轴中心 标定")))
      throw std::runtime_error("missing latest calibration must keep original parameters and log");

    calibrationLidarCombo->setCurrentIndex(1);
    application.processEvents();
    if (std::abs(calibrationX->value() + 2.0) > 1e-9 ||
        calibrationTrajectoryView->pointCount() != 1U ||
        !processingLog->toPlainText().contains(QStringLiteral("参考已切换为后雷达")))
      throw std::runtime_error(
          "rear-lidar mode must reload back_lidar frames and transform_matrix_lidar_2");
    calibrationLidarCombo->setCurrentIndex(0);
    application.processEvents();
    if (std::abs(calibrationX->value() - 1.0) > 1e-9)
      throw std::runtime_error("front-lidar mode must restore transform_matrix_lidar_6");

    const std::filesystem::path latestGenerated = latestPackage /
        "sensor-imu_calibration" / latestSource.filename();
    std::filesystem::create_directories(latestGenerated.parent_path());
    QFile latestGeneratedFile(QString::fromStdString(latestGenerated.string()));
    if (!latestGeneratedFile.open(QIODevice::WriteOnly))
      throw std::runtime_error("latest generated calibration fixture");
    latestGeneratedFile.write(
        "{\"calibration_type\":\"lidar_to_imu_manual\","
        "\"transform_semantics\":\"front_lidar_to_imu\","
        "\"source_frame\":\"front_lidar\",\"target_frame\":\"imu\","
        "\"transform_matrix\":[1,0,0,2,0,1,0,0,0,0,1,0,0,0,0,1]}");
    latestGeneratedFile.close();
    button("openLatestLidarImuCalibrationButton")->click();
    application.processEvents();
    if (std::abs(calibrationX->value() - 2.0) > 1e-9 ||
        !processingLog->toPlainText().contains(
            QStringLiteral("已打开最新 lidar-后轴中心 标定")))
      throw std::runtime_error("latest generated calibration must replace widget parameters");

    // 即使路径更新未发出 textEdited/textChanged（用于模拟外部或程序化路径更新），
    // 进入标定页也必须按当前路径重载；新矿山尚未转换时应清空旧轨迹。
    if (calibrationTrajectoryView->pointCount() != 1U || controlTabs == nullptr ||
        runTabIndex < 0 || calibrationTabIndex < 0)
      throw std::runtime_error("calibration source-switch fixture");
    {
      QSignalBlocker blocker(
          window.findChild<QLineEdit*>(QStringLiteral("dataClipOutputEdit")));
      window.findChild<QLineEdit*>(QStringLiteral("dataClipOutputEdit"))->setText(
          QString::fromStdString((latestRoot / "next_mine_data_clip").string()));
    }
    controlTabs->setCurrentIndex(calibrationTabIndex);
    application.processEvents();
    auto* calibrationStatus =
        window.findChild<QLabel*>(QStringLiteral("calibrationStatusLabel"));
    if (calibrationTrajectoryView->pointCount() != 0U ||
        calibrationStatus == nullptr ||
        !calibrationStatus->text().contains(QStringLiteral("加载失败")))
      throw std::runtime_error(
          "entering calibration tab must never retain previous mine trajectory");
    controlTabs->setCurrentIndex(runTabIndex);
    application.processEvents();

    // 后续可视化互斥测试从空窗口开始，避免本夹具加载的轨迹干扰其断言。
    calibrationTrajectoryView->setPoints({});
    calibrationCloudView->setPoints({});
    bool hasPathGroup = false;
    for (QGroupBox* group : window.findChildren<QGroupBox*>()) {
      hasPathGroup = hasPathGroup || group->title() == QStringLiteral("路径配置");
      if (group->title().contains(QStringLiteral("输入路径")) ||
          group->title().contains(QStringLiteral("输出与依赖")))
        throw std::runtime_error("obsolete split path group");
    }
    if (!hasPathGroup) throw std::runtime_error("unified path configuration group");
    QSettings pathSettings(QStringLiteral("Perception Engineering"),
                           QStringLiteral("GroundExtractor"));
    pathSettings.setValue(QStringLiteral("paths/recent"), QStringList{QStringLiteral("/tmp")});
    const auto verifyPathDialog = [&](const char* buttonName) {
      bool sawDialog = false;
      bool hasRecent = false;
      bool hasExtendedSelection = false;
      bool nonFileSystemViewWasModified = false;
      QTimer::singleShot(0, [&] {
        auto* dialog = qobject_cast<QFileDialog*>(QApplication::activeModalWidget());
        if (dialog == nullptr) return;
        sawDialog = true;
        auto* recent = dialog->findChild<QComboBox*>(QStringLiteral("recentPathCombo"));
        hasRecent = recent != nullptr && recent->findText(QStringLiteral("/tmp")) >= 0;
        for (QAbstractItemView* view : dialog->findChildren<QAbstractItemView*>()) {
          const bool fileSystemView =
              qobject_cast<QFileSystemModel*>(view->model()) != nullptr;
          hasExtendedSelection = hasExtendedSelection ||
              (fileSystemView &&
               view->selectionMode() == QAbstractItemView::ExtendedSelection);
          nonFileSystemViewWasModified = nonFileSystemViewWasModified ||
              (!fileSystemView &&
               view->selectionMode() == QAbstractItemView::ExtendedSelection);
        }
        dialog->reject();
      });
      button(buttonName)->click();
      if (!sawDialog || !hasRecent || !hasExtendedSelection ||
          nonFileSystemViewWasModified)
        throw std::runtime_error(
            "mixed path dialog must not treat sidebar selections as inputs");
    };
    verifyPathDialog("rtfAddPathButton");
    verifyPathDialog("dataClipAddPathButton");
    if (window.findChild<QPushButton*>(QStringLiteral("globalRefineRunButton")) ||
        window.findChild<QPushButton*>(QStringLiteral("globalRefineVisualButton")))
      throw std::runtime_error("global refinement must not be a pipeline stage");
    if (button("globalFilterRunButton")->text() != QStringLiteral("运行") ||
        button("manualUndoButton")->text() != QStringLiteral("回退") ||
        button("manualRedoButton")->text() != QStringLiteral("前进") ||
        button("globalSaveButton")->text() != QStringLiteral("保存"))
      throw std::runtime_error("global refinement action bar");
    if (!button("saveDetectionBoxesWithGlobalButton")->isCheckable() ||
        !button("saveDetectionBoxesWithGlobalButton")->isChecked())
      throw std::runtime_error("global detection boxes save toggle must default to enabled");
    auto* intensitySave = window.findChild<QRadioButton*>(
        QStringLiteral("saveGlobalAsIntensityButton"));
    auto* rgbSave = window.findChild<QRadioButton*>(
        QStringLiteral("saveGlobalAsRgbButton"));
    if (!intensitySave || !rgbSave || intensitySave->isChecked() ||
        !rgbSave->isChecked())
      throw std::runtime_error("global save format must default to RGB");
    intensitySave->setChecked(true);
    if (!intensitySave->isChecked() || rgbSave->isChecked())
      throw std::runtime_error("global save format switches must be exclusive");
    rgbSave->setChecked(true);
    if (intensitySave->isChecked() || !rgbSave->isChecked())
      throw std::runtime_error("global RGB save switch must exclusively restore RGB");
    if (button("globalSaveButton")->minimumHeight() < 38 ||
        button("saveDetectionBoxesWithGlobalButton")->minimumHeight() < 38 ||
        button("globalSaveButton")->sizePolicy().horizontalPolicy() !=
            QSizePolicy::Expanding ||
        button("saveDetectionBoxesWithGlobalButton")
                ->sizePolicy()
                .horizontalPolicy() != QSizePolicy::Expanding)
      throw std::runtime_error(
          QStringLiteral("global save controls must reserve enough space for complete labels: %1/%2 %3/%4")
              .arg(button("globalSaveButton")->minimumHeight())
              .arg(button("saveDetectionBoxesWithGlobalButton")->minimumHeight())
              .arg(static_cast<int>(button("globalSaveButton")->sizePolicy().horizontalPolicy()))
              .arg(static_cast<int>(button("saveDetectionBoxesWithGlobalButton")->sizePolicy().horizontalPolicy()))
              .toStdString());
    window.resize(1600, 900);
    window.show();
    for (QTabWidget* tabs : window.findChildren<QTabWidget*>()) {
      for (int index = 0; index < tabs->count(); ++index) {
        if (tabs->tabText(index) == QStringLiteral("参数") ||
            tabs->tabText(index) == QStringLiteral("全局精修"))
          tabs->setCurrentIndex(index);
      }
    }
    application.processEvents();
    if (button("globalSaveButton")->width() <
            button("globalSaveButton")->sizeHint().width() ||
        button("saveDetectionBoxesWithGlobalButton")->width() <
            button("saveDetectionBoxesWithGlobalButton")->sizeHint().width())
      throw std::runtime_error(
          "global save controls must not clip labels at actual panel width");
    window.hide();
    controlTabs->setCurrentIndex(runTabIndex);
    application.processEvents();
    if (!button("inferenceVisualButton")->isCheckable() ||
        !button("refineVisualButton")->isCheckable() || !button("mergeVisualButton")->isCheckable() ||
        !button("projectionButton")->isCheckable()) throw std::runtime_error("visual toggle state");
    if (button("resetParametersButton")->text() != QStringLiteral("重置") ||
        button("saveParametersButton")->text() != QStringLiteral("保存"))
      throw std::runtime_error("parameter reset/save buttons");
    if (button("previousFrameButton")->text() != QStringLiteral("上一帧") ||
        button("autoFrameButton")->text() != QStringLiteral("自动") ||
        button("nextFrameButton")->text() != QStringLiteral("下一帧") ||
        !button("autoFrameButton")->isCheckable())
      throw std::runtime_error("frame navigation");
    if (!window.findChild<QDoubleSpinBox*>(QStringLiteral("redClusterRadiusSpin")) ||
        !window.findChild<QSpinBox*>(QStringLiteral("redDeleteBelowSpin")) ||
        !window.findChild<QCheckBox*>(QStringLiteral("redRemoveGreenInKeptRegionsCheck")) ||
        !window.findChild<QDoubleSpinBox*>(QStringLiteral("redRegionCellSizeSpin")) ||
        !window.findChild<QSpinBox*>(QStringLiteral("redRegionDilationCellsSpin")))
      throw std::runtime_error("cluster red-filter parameter controls");
    auto* frameSelector = window.findChild<QComboBox*>(QStringLiteral("frameSelector"));
    if (!frameSelector || !frameSelector->isEditable())
      throw std::runtime_error("editable frame selector");
    auto* pipelineProgress =
        window.findChild<QProgressBar*>(QStringLiteral("pipelineProgressBar"));
    groundextractor::StageProgress newer{groundextractor::PipelineStage::Dataset,
                                         8U, 10U, QStringLiteral("newer")};
    groundextractor::StageProgress stale{groundextractor::PipelineStage::Dataset,
                                         4U, 10U, QStringLiteral("stale")};
    QMetaObject::invokeMethod(&window, "onProgress", Qt::DirectConnection,
                              Q_ARG(groundextractor::StageProgress, newer));
    QMetaObject::invokeMethod(&window, "onProgress", Qt::DirectConnection,
                              Q_ARG(groundextractor::StageProgress, stale));
    if (!pipelineProgress || pipelineProgress->maximum() != 10 ||
        pipelineProgress->value() != 8)
      throw std::runtime_error("monotonic global dataset progress");
    bool orderedParameterTabs = false;
    for (QTabWidget* tabs : window.findChildren<QTabWidget*>()) {
      const int mergeIndex = tabs->indexOf([&]() -> QWidget* {
        for (int index = 0; index < tabs->count(); ++index)
          if (tabs->tabText(index) == QStringLiteral("合并地图")) return tabs->widget(index);
        return nullptr;
      }());
      int globalIndex = -1;
      for (int index = 0; index < tabs->count(); ++index)
        if (tabs->tabText(index) == QStringLiteral("全局精修")) globalIndex = index;
      if (mergeIndex >= 0 && globalIndex > mergeIndex && tabs->count() == 5) orderedParameterTabs = true;
    }
    if (!orderedParameterTabs) throw std::runtime_error("five parameter tabs order");
    auto* pcdMergeList =
        window.findChild<QListWidget*>(QStringLiteral("pcdMergeInputList"));
    auto* pcdMergeOutput =
        window.findChild<QLineEdit*>(QStringLiteral("pcdMergeOutputEdit"));
    if (!pcdMergeList || !pcdMergeOutput ||
        !button("choosePcdMergeInputsButton") ||
        !button("clearPcdMergeInputsButton") ||
        !button("mergeSelectedPcdFilesButton") ||
        !window.findChild<QLabel*>(QStringLiteral("pcdMergeStatusLabel")))
      throw std::runtime_error("multi-PCD merge controls on merge-map parameter page");
    const int expectedFiveRows = pcdMergeList->frameWidth() * 2 +
                                 (pcdMergeList->fontMetrics().height() + 8) * 5;
    if (pcdMergeList->minimumHeight() != expectedFiveRows ||
        pcdMergeList->maximumHeight() != expectedFiveRows)
      throw std::runtime_error("selected PCD list must stay compact at about five rows");
    for (QAbstractSpinBox* spin : window.findChildren<QAbstractSpinBox*>())
      if (spin->minimumWidth() < 124 || spin->minimumHeight() < 36)
        throw std::runtime_error("numeric controls must reserve complete value space");
    for (QPushButton* candidate : window.findChildren<QPushButton*>())
      if (candidate->minimumHeight() < 40 ||
          candidate->minimumWidth() < candidate->sizeHint().width())
        throw std::runtime_error("buttons must reserve complete label space");
    const auto parameterGroups = window.findChildren<QCheckBox*>(QStringLiteral("parameterGroup"));
    if (parameterGroups.size() < 8) throw std::runtime_error("functional parameter group switches");
    bool hasRed = false, hasYellow = false, hasGreen = false, hasManual = false;
    for (QCheckBox* group : parameterGroups) {
      if (!group->isChecked() || group->text().contains('\n') || group->toolTip().isEmpty())
        throw std::runtime_error("parameter group default/one-line/tooltip");
      if (group->text() == QStringLiteral("噪点过滤"))
        throw std::runtime_error("redundant noise-filter title still visible");
      hasRed = hasRed || group->text() == QStringLiteral("红点过滤");
      hasYellow = hasYellow || group->text() == QStringLiteral("黄点过滤");
      hasGreen = hasGreen || group->text() == QStringLiteral("绿点过滤");
      hasManual = hasManual || group->text() == QStringLiteral("全局框除");
      if (group->text().contains(QStringLiteral("粉尘")) ||
          group->text().contains(QStringLiteral("小黄区")))
        throw std::runtime_error("removed parameter group still visible");
    }
    if (!hasRed || !hasYellow || !hasGreen || !hasManual)
      throw std::runtime_error("global refinement parameter groups");
    if (!window.findChild<QCheckBox*>(QStringLiteral("globalConeBoxCheck")) ||
        !window.findChild<QDoubleSpinBox*>(QStringLiteral("globalConeScoreSpin")) ||
        !window.findChild<QSpinBox*>(QStringLiteral("globalConeMinPointsSpin")) ||
        !window.findChild<QCheckBox*>(QStringLiteral("globalWarningSignBoxCheck")) ||
        !window.findChild<QDoubleSpinBox*>(QStringLiteral("globalWarningSignScoreSpin")) ||
        !window.findChild<QSpinBox*>(QStringLiteral("globalWarningSignMinPointsSpin")) ||
        !window.findChild<QCheckBox*>(QStringLiteral("globalStoneBoxCheck")) ||
        !window.findChild<QPushButton*>(QStringLiteral("globalBoxInfoPrintButton")) ||
        !window.findChild<QCheckBox*>(QStringLiteral("globalFalsePositiveBoxCheck")) ||
        !window.findChild<QDoubleSpinBox*>(QStringLiteral("globalFalsePositiveClusterRadiusSpin")) ||
        !window.findChild<QSpinBox*>(QStringLiteral("globalFalsePositiveMinBoxesSpin")))
      throw std::runtime_error("split cone/warning_signs/stone box filter controls");
    window.ensurePolished();
    bool sawVisibleParameterGroupSwitch = false;
    for (QCheckBox* checkBox : window.findChildren<QCheckBox*>()) {
      QStyleOptionButton option;
      option.initFrom(checkBox);
      option.text = checkBox->text();
      const QRect indicator = checkBox->style()->subElementRect(
          QStyle::SE_CheckBoxIndicator, &option, checkBox);
      if (std::abs(indicator.center().y() - checkBox->rect().center().y()) > 1)
        throw std::runtime_error("checkbox indicator is not vertically centered");
      if (checkBox->objectName() == QStringLiteral("parameterGroup")) {
        sawVisibleParameterGroupSwitch = sawVisibleParameterGroupSwitch ||
            (indicator.width() >= 10 && indicator.height() >= 10);
      }
    }
    if (!sawVisibleParameterGroupSwitch)
      throw std::runtime_error("parameter group switch indicator must remain visible");
    const auto pointViews = window.findChildren<groundextractor::PointCloudView*>();
    if (pointViews.size() != 5)
      throw std::runtime_error("dual/global/calibration point views");
    groundextractor::FramePreview wiredPreview;
    wiredPreview.kind = groundextractor::PreviewKind::Inference;
    wiredPreview.title = QStringLiteral("wired.pcd");
    wiredPreview.before = {{{0, 0, 0}, qRgb(255, 0, 0)}, {{1, 0, 0}, qRgb(255, 0, 0)}};
    wiredPreview.after = {{{0, 1, 0}, qRgb(0, 255, 0)}, {{1, 1, 0}, qRgb(0, 255, 0)}};
    if (!QMetaObject::invokeMethod(&window, "onPreview", Qt::DirectConnection,
                                   Q_ARG(groundextractor::FramePreview, wiredPreview)))
      throw std::runtime_error("preview slot invocation");
    int populatedViews = 0;
    for (groundextractor::PointCloudView* view : pointViews) if (view->pointCount() == 2U) ++populatedViews;
    if (populatedViews != 0) throw std::runtime_error("disabled visualization must remain empty");
    button("inferenceVisualButton")->setChecked(true);
    QMetaObject::invokeMethod(&window, "onPreview", Qt::DirectConnection,
                              Q_ARG(groundextractor::FramePreview, wiredPreview));
    populatedViews = 0;
    for (groundextractor::PointCloudView* view : pointViews) if (view->pointCount() == 2U) ++populatedViews;
    if (populatedViews != 2) throw std::runtime_error("before/after preview wiring");
    button("refineVisualButton")->setChecked(true);
    if (button("inferenceVisualButton")->isChecked() || !button("refineVisualButton")->isChecked())
      throw std::runtime_error("inference/refine visualization exclusivity");
    button("mergeVisualButton")->setChecked(true);
    if (button("refineVisualButton")->isChecked() || !button("mergeVisualButton")->isChecked())
      throw std::runtime_error("refine/merge visualization exclusivity");
    button("mergeVisualButton")->setChecked(false);
    for (groundextractor::PointCloudView* view : pointViews)
      if (view->pointCount() != 0U) throw std::runtime_error("visualization off must clear views");

    // 三帧离线精修：验证部分名称检索、下拉定位和自动连续读取旧结果。
    QTemporaryDir navigationDirectory;
    if (!navigationDirectory.isValid()) throw std::runtime_error("navigation temporary directory");
    const std::filesystem::path navigationRoot = navigationDirectory.path().toStdString();
    groundextractor::PcdCloud navigationCloud;
    navigationCloud.fields = {{"x",4,'F',1},{"y",4,'F',1},{"z",4,'F',1},
                              {"r",1,'U',1},{"g",1,'U',1},{"b",1,'U',1},
                              {"label",4,'I',1}};
    navigationCloud.values = {0.F,0.F,0.F,80.F,220.F,80.F,1.F,
                              1.F,0.F,0.F,255.F,0.F,0.F,6.F};
    navigationCloud.width = 2;
    QString navigationError;
    for (const char* name : {"LIDAR_001.pcd", "LIDAR_002.pcd", "LIDAR_003.pcd"}) {
      if (!groundextractor::PointCloudIO::writePcdAscii(
              navigationRoot / "inference" / "scene" / "pcd" / name,
              navigationCloud, &navigationError) ||
          !groundextractor::PointCloudIO::writePcdAscii(
              navigationRoot / "refined" / "scene" / name,
              navigationCloud, &navigationError))
        throw std::runtime_error(navigationError.toStdString());
    }
    window.findChild<QLineEdit*>(QStringLiteral("inferenceOutputEdit"))->setText(
        QString::fromStdString((navigationRoot / "inference").string()));
    window.findChild<QLineEdit*>(QStringLiteral("refineOutputEdit"))->setText(
        QString::fromStdString((navigationRoot / "refined").string()));
    button("refineVisualButton")->setChecked(true);
    application.processEvents();
    if (frameSelector->count() != 3 || frameSelector->currentIndex() != 0 ||
        frameSelector->itemText(0) != QStringLiteral("LIDAR_001.pcd") ||
        frameSelector->itemText(1) != QStringLiteral("LIDAR_002.pcd") ||
        frameSelector->itemText(2) != QStringLiteral("LIDAR_003.pcd") ||
        !button("autoFrameButton")->isEnabled())
      throw std::runtime_error("ordered refine frame selector");
    frameSelector->setEditText(QStringLiteral("002"));
    QMetaObject::invokeMethod(&window, "searchFrame", Qt::DirectConnection);
    QElapsedTimer navigationTimer;
    navigationTimer.start();
    while (navigationTimer.elapsed() < 3000 && frameSelector->currentIndex() != 1) {
      application.processEvents();
      QThread::msleep(2);
    }
    if (frameSelector->currentIndex() != 1 ||
        frameSelector->currentText() != QStringLiteral("LIDAR_002.pcd"))
      throw std::runtime_error("frame name search");
    navigationTimer.restart();
    while (navigationTimer.elapsed() < 3000 && !button("autoFrameButton")->isEnabled()) {
      application.processEvents();
      QThread::msleep(2);
    }
    QMetaObject::invokeMethod(&window, "jumpToFrame", Qt::DirectConnection, Q_ARG(int, 0));
    navigationTimer.restart();
    while (navigationTimer.elapsed() < 3000 &&
           (frameSelector->currentIndex() != 0 || !button("autoFrameButton")->isEnabled())) {
      application.processEvents();
      QThread::msleep(2);
    }
    if (frameSelector->currentIndex() != 0)
      throw std::runtime_error("manual frame dropdown jump");
    button("autoFrameButton")->click();
    if (!button("autoFrameButton")->isChecked())
      throw std::runtime_error("automatic refine highlight");
    button("autoFrameButton")->click();
    navigationTimer.restart();
    while (navigationTimer.elapsed() < 3000 && !button("autoFrameButton")->isEnabled()) {
      application.processEvents();
      QThread::msleep(2);
    }
    if (button("autoFrameButton")->isChecked() || frameSelector->currentIndex() != 1)
      throw std::runtime_error("automatic refine manual stop");
    QMetaObject::invokeMethod(&window, "jumpToFrame", Qt::DirectConnection, Q_ARG(int, 0));
    navigationTimer.restart();
    while (navigationTimer.elapsed() < 3000 &&
           (frameSelector->currentIndex() != 0 || !button("autoFrameButton")->isEnabled())) {
      application.processEvents();
      QThread::msleep(2);
    }
    button("autoFrameButton")->click();
    navigationTimer.restart();
    while (navigationTimer.elapsed() < 5000 &&
           (button("autoFrameButton")->isChecked() || frameSelector->currentIndex() != 2)) {
      application.processEvents();
      QThread::msleep(2);
    }
    if (button("autoFrameButton")->isChecked() || frameSelector->currentIndex() != 2 ||
        frameSelector->currentText() != QStringLiteral("LIDAR_003.pcd"))
      throw std::runtime_error("automatic offline refine browsing");
    button("refineVisualButton")->setChecked(false);

    // 全局精修必须先在内存生成统一快照，只有点击顶部“保存”才写回磁盘。
    QTemporaryDir globalEditDirectory;
    if (!globalEditDirectory.isValid()) throw std::runtime_error("global edit temporary directory");
    groundextractor::PcdCloud globalCloud;
    globalCloud.fields = {{"x",4,'F',1},{"y",4,'F',1},{"z",4,'F',1},{"r",1,'U',1},
                          {"g",1,'U',1},{"b",1,'U',1},{"label",4,'I',1}};
    const auto appendGlobalPoint = [&](float x, float y, float z, int label) {
      const bool green = label == 1;
      globalCloud.values.insert(globalCloud.values.end(), {x, y, z, green ? 80.0F : 255.0F,
          green ? 220.0F : 210.0F, green ? 80.0F : 0.0F, static_cast<float>(label)});
    };
    for (int index = 0; index < 49; ++index)
      appendGlobalPoint(10.0F + static_cast<float>(index) * 0.05F, 0.0F, 0.0F, 4);
    appendGlobalPoint(0.01F, 0.01F, 0.0F, 1);
    appendGlobalPoint(0.02F, 0.02F, 0.1F, 1);
    appendGlobalPoint(0.03F, 0.03F, 0.3F, 1);
    globalCloud.width = globalCloud.pointCount();
    const std::filesystem::path globalMapPath =
        std::filesystem::path(globalEditDirectory.path().toStdString()) / "global_map.pcd";
    QString globalWriteError;
    if (!groundextractor::PointCloudIO::writePcdAscii(globalMapPath, globalCloud, &globalWriteError))
      throw std::runtime_error(globalWriteError.toStdString());
    const std::filesystem::path globalFixtureRoot = globalEditDirectory.path().toStdString();
    const std::filesystem::path detectionPath =
        globalFixtureRoot / "refined" / "scene" / "det" / "LIDAR_100.json";
    groundextractor::DetectionBox fixtureBox;
    fixtureBox.bottomCenter = {1.0F, 2.0F, 0.0F};
    fixtureBox.size = {1.0F, 1.0F, 1.0F};
    fixtureBox.category = "cone";
    fixtureBox.score = 0.9F;
    if (!groundextractor::PointCloudIO::writeDetections(
            detectionPath, {fixtureBox}, QStringLiteral("100"), &globalWriteError))
      throw std::runtime_error(globalWriteError.toStdString());
    // 模拟改变雷达抽帧步长后遗留在 refined_frames 中的旧检测帧。它不在
    // 当前 meta.key_frame 清单内，且与当前 pose 相差远超容差；全局检测框
    // 投影必须像合并地图一样跳过它，而不是因旧文件中止全局精修。
    const std::filesystem::path staleDetectionPath =
        globalFixtureRoot / "refined" / "scene" / "det" /
        "LIDAR_1000000000.json";
    if (!groundextractor::PointCloudIO::writeDetections(
            staleDetectionPath, {fixtureBox}, QStringLiteral("1000000000"),
            &globalWriteError))
      throw std::runtime_error(globalWriteError.toStdString());
    const std::filesystem::path posePath =
        globalFixtureRoot / "poses" / "scene" / "pose.json";
    std::filesystem::create_directories(posePath.parent_path());
    QFile poseFile(QString::fromStdString(posePath.string()));
    if (!poseFile.open(QIODevice::WriteOnly)) throw std::runtime_error("global box pose fixture");
    poseFile.write("{\"100\":{\"rotation\":[0,0,0,1],\"translation\":[10,20,0]}}");
    poseFile.close();
    QFile metaFile(QString::fromStdString(
        (posePath.parent_path() / "meta.json").string()));
    if (!metaFile.open(QIODevice::WriteOnly))
      throw std::runtime_error("global box meta fixture");
    metaFile.write(
        "{\"key_frame\":{\"LIDAR_TOP\":[\"LIDAR_100.bin\"]}}");
    metaFile.close();
    const std::filesystem::path lidarImuPath = globalFixtureRoot /
        "sensor-imu_calibration" / "perception_truck01.json";
    const std::filesystem::path lidarSourcePath = globalFixtureRoot /
        "calibration" / "perception_truck01.json";
    std::filesystem::create_directories(lidarSourcePath.parent_path());
    QFile lidarSourceFile(QString::fromStdString(lidarSourcePath.string()));
    if (!lidarSourceFile.open(QIODevice::WriteOnly))
      throw std::runtime_error("global box source calibration fixture");
    lidarSourceFile.write(
        "{\"lidar\":[{\"transform_matrix_lidar_6\":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]}]}");
    lidarSourceFile.close();
    std::filesystem::create_directories(lidarImuPath.parent_path());
    QFile lidarImuFile(QString::fromStdString(lidarImuPath.string()));
    if (!lidarImuFile.open(QIODevice::WriteOnly)) throw std::runtime_error("global box lidar-后轴中心 fixture");
    lidarImuFile.write(
        "{\"calibration_type\":\"lidar_to_imu_manual\","
        "\"transform_semantics\":\"front_lidar_to_imu\","
        "\"source_frame\":\"front_lidar\",\"target_frame\":\"imu\","
        "\"transform_matrix\":[1,0,0,0,0,1,0,5,0,0,1,0,0,0,0,1]}");
    lidarImuFile.close();
    const std::filesystem::path originalRegistry =
        globalFixtureRoot / "global_detection_boxes.json";
    const QByteArray originalRegistryBytes(
        "{\"version\":1,\"objects\":[{\"TrackID\":\"global\",\"state\":\"keep\","
        "\"category\":\"cone\",\"score\":0.9,\"size\":[1,1,1],"
        "\"translation\":[11,22,0],\"yaw\":0}]}\n");
    QFile originalRegistryFile(QString::fromStdString(originalRegistry.string()));
    if (!originalRegistryFile.open(QIODevice::WriteOnly))
      throw std::runtime_error("original global box registry fixture");
    originalRegistryFile.write(originalRegistryBytes);
    originalRegistryFile.close();
    const std::filesystem::path calibratedRegistry =
        globalFixtureRoot / "global_detection_boxes_lidar-后轴中心.json";
    window.findChild<QLineEdit*>(QStringLiteral("globalMapOutputEdit"))->setText(
        globalEditDirectory.path());
    window.findChild<QLineEdit*>(QStringLiteral("refineOutputEdit"))->setText(
        QString::fromStdString((globalFixtureRoot / "refined").string()));
    window.findChild<QLineEdit*>(QStringLiteral("poseRootEdit"))->setText(
        QString::fromStdString((globalFixtureRoot / "poses").string()));
    window.findChild<QLineEdit*>(QStringLiteral("datasetOutputEdit"))->setText(
        QString::fromStdString((globalFixtureRoot / "poses").string()));
    window.findChild<QLineEdit*>(QStringLiteral("lidarImuCalibrationEdit"))->setText(
        QString::fromStdString(lidarImuPath.parent_path().string()));
    globalDetectionBoxesEdit->setText(QString::fromStdString(calibratedRegistry.string()));
    button("mergeVisualButton")->setChecked(true);
    application.processEvents();
    button("mergeVisualButton")->setChecked(false);
    application.processEvents();
    QFile calibratedRegistryFile(QString::fromStdString(calibratedRegistry.string()));
    if (!calibratedRegistryFile.open(QIODevice::ReadOnly))
      throw std::runtime_error("calibrated global box registry was not generated");
    const QJsonObject calibratedRoot =
        QJsonDocument::fromJson(calibratedRegistryFile.readAll()).object();
    const QJsonArray calibratedObjects = calibratedRoot.value(QStringLiteral("objects")).toArray();
    if (calibratedObjects.size() != 1)
      throw std::runtime_error("calibrated global box registry object count");
    const QJsonArray calibratedTranslation = calibratedObjects.at(0).toObject()
        .value(QStringLiteral("translation")).toArray();
    QFile preservedOriginal(QString::fromStdString(originalRegistry.string()));
    if (!preservedOriginal.open(QIODevice::ReadOnly) ||
        preservedOriginal.readAll() != originalRegistryBytes ||
        calibratedRoot.value(QStringLiteral("coordinate_frame")).toString() !=
            QStringLiteral("world_lidar_imu") ||
        std::abs(calibratedTranslation.at(0).toDouble() - 11.0) > 1e-6 ||
        std::abs(calibratedTranslation.at(1).toDouble() - 22.0) > 1e-6)
      throw std::runtime_error("global boxes must preserve original registry and use the rear-axle pose directly");

    // 后续全局过滤夹具不使用检测框，保持原有点数断言只覆盖点云过滤。
    window.findChild<QLineEdit*>(QStringLiteral("refineOutputEdit"))->setText(
        QString::fromStdString((globalFixtureRoot / "no_refined_boxes").string()));
    window.findChild<QLineEdit*>(QStringLiteral("inferenceOutputEdit"))->setText(
        QString::fromStdString((globalFixtureRoot / "no_inference_boxes").string()));
    button("mergeVisualButton")->setChecked(true);
    application.processEvents();
    if (window.findChild<groundextractor::PointCloudView*>(
            QStringLiteral("globalPointView"))->pointCount() <= globalCloud.pointCount())
      throw std::runtime_error("existing calibrated registry must remain readable without frame sources");
    button("mergeVisualButton")->setChecked(false);
    application.processEvents();
    globalDetectionBoxesEdit->setText(
        QString::fromStdString((globalFixtureRoot / "no_boxes" /
                                "global_detection_boxes_lidar-后轴中心.json").string()));
    window.findChild<QDoubleSpinBox*>(QStringLiteral("yellowClusterRadiusSpin"))->setValue(0.2);
    window.findChild<QSpinBox*>(QStringLiteral("yellowDeleteBelowSpin"))->setValue(50);
    window.findChild<QDoubleSpinBox*>(QStringLiteral("greenGridSizeSpin"))->setValue(0.2);
    window.findChild<QDoubleSpinBox*>(QStringLiteral("greenZSpanSpin"))->setValue(0.2);
    window.findChild<QDoubleSpinBox*>(QStringLiteral("greenRemoveHeightSpin"))->setValue(0.2);
    button("globalFilterRunButton")->click();
    QElapsedTimer globalTimer;
    globalTimer.start();
    bool sawGlobalRunning = false;
    while (globalTimer.elapsed() < 10'000) {
      application.processEvents();
      sawGlobalRunning = sawGlobalRunning || !button("globalFilterRunButton")->isEnabled();
      if (sawGlobalRunning && button("globalFilterRunButton")->isEnabled()) break;
      QThread::msleep(5);
    }
    if (!sawGlobalRunning || !button("globalFilterRunButton")->isEnabled() ||
        !button("manualUndoButton")->isEnabled() || !button("globalSaveButton")->isEnabled())
      throw std::runtime_error("global in-memory filter controls");
    if (groundextractor::PointCloudIO::readPcd(globalMapPath).pointCount() != globalCloud.pointCount())
      throw std::runtime_error("global filter wrote disk before explicit save");
    auto* editedGlobalView =
        window.findChild<groundextractor::PointCloudView*>(QStringLiteral("globalPointView"));
    if (editedGlobalView->pointCount() != 2U)
      throw std::runtime_error("global yellow/green filter preview");
    button("manualUndoButton")->click();
    application.processEvents();
    if (!button("manualRedoButton")->isEnabled() || editedGlobalView->pointCount() != globalCloud.pointCount())
      throw std::runtime_error("unified global undo");
    button("manualRedoButton")->click();
    application.processEvents();
    if (editedGlobalView->pointCount() != 2U)
      throw std::runtime_error("unified global redo");
    button("globalSaveButton")->click();
    application.processEvents();
    if (!button("globalSaveButton")->isEnabled() ||
        groundextractor::PointCloudIO::readPcd(globalMapPath).pointCount() != 2U)
      throw std::runtime_error("explicit global save");
    if (qEnvironmentVariableIsSet("GROUNDEXTRACTOR_REAL_DATA") &&
        qEnvironmentVariableIsSet("GROUNDEXTRACTOR_REAL_MODEL") &&
        qEnvironmentVariableIsSet("GROUNDEXTRACTOR_REAL_OUTPUT")) {
      window.findChild<QLineEdit*>(QStringLiteral("datasetOutputEdit"))->setText(
          QString::fromLocal8Bit(qgetenv("GROUNDEXTRACTOR_REAL_DATA")));
      window.findChild<QLineEdit*>(QStringLiteral("modelEdit"))->setText(
          QString::fromLocal8Bit(qgetenv("GROUNDEXTRACTOR_REAL_MODEL")));
      window.findChild<QLineEdit*>(QStringLiteral("inferenceOutputEdit"))->setText(
          QString::fromLocal8Bit(qgetenv("GROUNDEXTRACTOR_REAL_OUTPUT")));
      button("inferenceVisualButton")->setChecked(true);
      button("inferenceRunButton")->click();
      QElapsedTimer timer;
      timer.start();
      bool sawRunning = false;
      while (timer.elapsed() < 20'000) {
        application.processEvents();
        sawRunning = sawRunning || !button("inferenceRunButton")->isEnabled();
        if (sawRunning && button("inferenceRunButton")->isEnabled()) break;
        QThread::msleep(10);
      }
      if (!sawRunning || !button("inferenceRunButton")->isEnabled())
        throw std::runtime_error("real independent inference timeout");
      int realPopulated = 0;
      for (groundextractor::PointCloudView* view : pointViews) if (view->pointCount() > 1000U) ++realPopulated;
      if (realPopulated < 2) throw std::runtime_error("real inference preview points");

      if (qEnvironmentVariableIsSet("GROUNDEXTRACTOR_REAL_REFINE_OUTPUT")) {
        window.findChild<QLineEdit*>(QStringLiteral("refineOutputEdit"))->setText(
            QString::fromLocal8Bit(qgetenv("GROUNDEXTRACTOR_REAL_REFINE_OUTPUT")));
        button("refineVisualButton")->setChecked(true);
        button("refineRunButton")->click();
        timer.restart();
        sawRunning = false;
        bool navigationBlocked = false;
        while (timer.elapsed() < 30'000) {
          application.processEvents();
          sawRunning = sawRunning || !button("refineRunButton")->isEnabled();
          if (sawRunning) navigationBlocked = navigationBlocked || !button("previousFrameButton")->isEnabled();
          if (sawRunning && button("refineRunButton")->isEnabled()) break;
          QThread::msleep(10);
        }
        if (!sawRunning || !navigationBlocked || !button("refineRunButton")->isEnabled())
          throw std::runtime_error("real independent refine control state");
        if (!button("previousFrameButton")->isEnabled())
          throw std::runtime_error("offline previous-frame navigation");
        auto* realBeforeView = window.findChild<groundextractor::PointCloudView*>(QStringLiteral("beforePointView"));
        realBeforeView->resize(600, 400);
        QMouseEvent continuityPress(QEvent::MouseButtonPress, QPointF(160, 150), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
        QMouseEvent continuityMove(QEvent::MouseMove, QPointF(225, 185), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
        QApplication::sendEvent(realBeforeView, &continuityPress);
        QApplication::sendEvent(realBeforeView, &continuityMove);
        const QQuaternion frameOrientation = realBeforeView->cameraOrientation();
        const QVector3D framePan = realBeforeView->cameraPan();
        const float frameDistance = realBeforeView->cameraDistance();
        const QVector3D framePivot = realBeforeView->cameraPivot();
        const QString lastFrame =
            window.findChild<QComboBox*>(QStringLiteral("frameSelector"))->currentText();
        button("previousFrameButton")->click();
        application.processEvents();
        const QString recomputingFrame =
            window.findChild<QComboBox*>(QStringLiteral("frameSelector"))->currentText();
        if (recomputingFrame == lastFrame)
          throw std::runtime_error("previous-frame refresh");
        if (recomputingFrame.contains(QStringLiteral("重算")) ||
            recomputingFrame.contains(QStringLiteral("运算")) ||
            recomputingFrame.contains(QStringLiteral("正在")) ||
            recomputingFrame.isEmpty())
          throw std::runtime_error("frame title must remain stable while recomputing");
        if (realBeforeView->cameraOrientation() != frameOrientation || realBeforeView->cameraPan() != framePan ||
            realBeforeView->cameraDistance() != frameDistance || realBeforeView->cameraPivot() != framePivot)
          throw std::runtime_error("offline frame navigation must preserve camera");

        if (qEnvironmentVariableIsSet("GROUNDEXTRACTOR_REAL_MERGE_OUTPUT") &&
            qEnvironmentVariableIsSet("GROUNDEXTRACTOR_REAL_POSE_ROOT")) {
          const QString mapRoot = QString::fromLocal8Bit(qgetenv("GROUNDEXTRACTOR_REAL_MERGE_OUTPUT"));
          window.findChild<QLineEdit*>(QStringLiteral("globalMapOutputEdit"))->setText(mapRoot + QStringLiteral("/global"));
          window.findChild<QLineEdit*>(QStringLiteral("poseRootEdit"))->setText(
              QString::fromLocal8Bit(qgetenv("GROUNDEXTRACTOR_REAL_POSE_ROOT")));
          button("mergeVisualButton")->setChecked(true);
          button("mergeRunButton")->click();
          timer.restart();
          sawRunning = false;
          while (timer.elapsed() < 30'000) {
            application.processEvents();
            sawRunning = sawRunning || !button("mergeRunButton")->isEnabled();
            if (sawRunning && button("mergeRunButton")->isEnabled()) break;
            QThread::msleep(10);
          }
          if (!sawRunning || !button("mergeRunButton")->isEnabled())
            throw std::runtime_error("real independent merge timeout");
          if (window.findChild<QStackedWidget*>(QStringLiteral("visualizationStack"))->currentIndex() != 1 ||
              window.findChild<groundextractor::PointCloudView*>(QStringLiteral("globalPointView"))->pointCount() < 1000U)
            throw std::runtime_error("global map visualization");

          button("projectionButton")->setChecked(true);
          application.processEvents();
          auto* globalView = window.findChild<groundextractor::PointCloudView*>(QStringLiteral("globalPointView"));
          const QQuaternion manualOrientation = globalView->cameraOrientation();
          const QVector3D manualPivot = globalView->cameraPivot();
          globalView->resize(600, 400);
          const QVector2D manualProjectionCenter = globalView->projectionCenter();
          const float manualProjectionScale = globalView->projectionHalfHeight();
          QMouseEvent realPress(QEvent::MouseButtonPress, QPointF(5, 5), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
          QMouseEvent realMove(QEvent::MouseMove, QPointF(595, 395), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
          QMouseEvent realRelease(QEvent::MouseButtonRelease, QPointF(595, 395), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
          QApplication::sendEvent(globalView, &realPress);
          QApplication::sendEvent(globalView, &realMove);
          QApplication::sendEvent(globalView, &realRelease);
          if (globalView->selectionRectangles().size() != 1U)
            throw std::runtime_error("real global-map manual rectangle");
          button("manualConfirmButton")->click();
          application.processEvents();
          if (!button("manualUndoButton")->isEnabled() ||
              globalView->projectionCenter() != manualProjectionCenter ||
              globalView->projectionHalfHeight() != manualProjectionScale)
            throw std::runtime_error("manual confirm must preserve projection camera");
          button("manualUndoButton")->click();
          application.processEvents();
          if (!button("manualRedoButton")->isEnabled() ||
              globalView->projectionCenter() != manualProjectionCenter ||
              globalView->projectionHalfHeight() != manualProjectionScale)
            throw std::runtime_error("manual undo must preserve projection camera");
          button("manualRedoButton")->click();
          application.processEvents();
          if (globalView->projectionCenter() != manualProjectionCenter ||
              globalView->projectionHalfHeight() != manualProjectionScale)
            throw std::runtime_error("manual redo must preserve projection camera");
          button("manualUndoButton")->click();  // 验证后恢复测试地图。
          const QVector2D manualExitProjectionCenter = globalView->projectionCenter();
          const float manualExitProjectionScale = globalView->projectionHalfHeight();
          button("projectionButton")->setChecked(false);
          application.processEvents();
          const float expectedManualExitDistance = manualExitProjectionScale / 0.41421356237F;
          if (globalView->cameraOrientation() != manualOrientation || globalView->cameraPan().length() > 1e-5F ||
              std::abs(globalView->cameraDistance() - expectedManualExitDistance) > 1e-3F ||
              std::abs(globalView->cameraPivot().x() - manualExitProjectionCenter.x()) > 1e-4F ||
              std::abs(globalView->cameraPivot().y() - manualExitProjectionCenter.y()) > 1e-4F ||
              std::abs(globalView->cameraPivot().z() - manualPivot.z()) > 1e-4F)
            throw std::runtime_error("manual projection exit must inherit projection camera");

          button("globalFilterRunButton")->click();
          timer.restart();
          sawRunning = false;
          while (timer.elapsed() < 30'000) {
            application.processEvents();
            sawRunning = sawRunning || !button("globalFilterRunButton")->isEnabled();
            if (sawRunning && button("globalFilterRunButton")->isEnabled()) break;
            QThread::msleep(10);
          }
          if (!sawRunning || !button("globalFilterRunButton")->isEnabled() || globalView->pointCount() < 1000U)
            throw std::runtime_error("real independent global refinement");
        }
      }
    }
    auto* selectionView = window.findChild<groundextractor::PointCloudView*>(QStringLiteral("beforePointView"));
    auto* synchronizedView = window.findChild<groundextractor::PointCloudView*>(QStringLiteral("afterPointView"));
    groundextractor::PointCloudView pivotView;
    pivotView.resize(400, 300);
    pivotView.setPoints({{{-10, 0, 0}, qRgb(255, 0, 0)},
                         {{10, 0, 0}, qRgb(0, 255, 0)}}, true);
    const QVector3D oldPivot = pivotView.cameraPivot();
    const QVector3D targetPivot(10.0F, 0.0F, 0.0F);
    const QQuaternion pivotOrientation = pivotView.cameraOrientation();
    const QVector3D targetOffset = pivotOrientation.rotatedVector(targetPivot - oldPivot);
    pivotView.applyCameraState(pivotOrientation, -targetOffset, pivotView.cameraDistance(), oldPivot);
    if (!pivotView.recenterPivotFromViewportCenter(3.0F) ||
        (pivotView.cameraPivot() - targetPivot).length() > 1e-4F ||
        pivotView.cameraPan().length() > 1e-4F)
      throw std::runtime_error("viewport-center ray pivot selection");
    pivotView.setProjectionSelectionEnabled(true);
    if ((pivotView.projectionCenter() - QVector2D(targetPivot.x(), targetPivot.y())).length() > 1e-4F)
      throw std::runtime_error("projection must inherit current picked focus");
    pivotView.setProjectionSelectionEnabled(false);
    selectionView->resize(400, 300);
    const std::vector<groundextractor::PreviewPoint> initialCloud{
        {{-2, -1, 0}, qRgb(255, 0, 0)}, {{2, 1, 1}, qRgb(0, 255, 0)}};
    selectionView->setPoints(initialCloud, true);
    synchronizedView->setPoints(initialCloud);
    const float originalYaw = selectionView->yawDegrees();
    QMouseEvent rotatePress(QEvent::MouseButtonPress, QPointF(100, 100), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QMouseEvent rotateMove(QEvent::MouseMove, QPointF(150, 120), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(selectionView, &rotatePress);
    QApplication::sendEvent(selectionView, &rotateMove);
    if (selectionView->yawDegrees() == originalYaw) throw std::runtime_error("3D left-drag rotation");
    if (selectionView->cameraOrientation() != synchronizedView->cameraOrientation())
      throw std::runtime_error("before/after camera rotation synchronization");
    const QVector3D originalPan = selectionView->cameraPan();
    QMouseEvent panPress(QEvent::MouseButtonPress, QPointF(100, 100), Qt::RightButton, Qt::RightButton, Qt::NoModifier);
    QMouseEvent panMove(QEvent::MouseMove, QPointF(120, 140), Qt::NoButton, Qt::RightButton, Qt::NoModifier);
    QApplication::sendEvent(selectionView, &panPress);
    QApplication::sendEvent(selectionView, &panMove);
    if (selectionView->cameraPan() == originalPan) throw std::runtime_error("3D right-drag pan");
    if (selectionView->cameraPan() != synchronizedView->cameraPan())
      throw std::runtime_error("before/after camera pan synchronization");
    const float originalDistance = selectionView->cameraDistance();
    QWheelEvent orbitWheel(QPointF(200, 150), QPointF(200, 150), QPoint(), QPoint(0, 120),
                           Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
    QApplication::sendEvent(selectionView, &orbitWheel);
    if (selectionView->cameraDistance() == originalDistance) throw std::runtime_error("3D wheel zoom");
    if (selectionView->cameraDistance() != synchronizedView->cameraDistance())
      throw std::runtime_error("before/after camera zoom synchronization");
    const QQuaternion preservedOrientation = selectionView->cameraOrientation();
    const QVector3D preservedPan = selectionView->cameraPan();
    const QVector3D preservedPivot = selectionView->cameraPivot();
    const float preservedDistance = selectionView->cameraDistance();
    const std::vector<groundextractor::PreviewPoint> nextCloud{
        {{-20, -10, -2}, qRgb(255, 0, 0)}, {{20, 10, 2}, qRgb(0, 255, 0)}};
    selectionView->setPoints(nextCloud);
    if (selectionView->cameraOrientation() != preservedOrientation ||
        selectionView->cameraPan() != preservedPan ||
        selectionView->cameraPivot() != preservedPivot ||
        selectionView->cameraDistance() != preservedDistance)
      throw std::runtime_error("frame refresh must preserve camera state");
    if (selectionView->cameraPivot() != synchronizedView->cameraPivot())
      throw std::runtime_error("before/after visual center synchronization");
    QMouseEvent fullPitchPress1(QEvent::MouseButtonPress, QPointF(100, 100), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QMouseEvent fullPitchMove1(QEvent::MouseMove, QPointF(100, 700), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(selectionView, &fullPitchPress1);
    QApplication::sendEvent(selectionView, &fullPitchMove1);
    const QQuaternion firstUnboundedPitch = selectionView->cameraOrientation();
    QMouseEvent fullPitchPress2(QEvent::MouseButtonPress, QPointF(100, 100), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QMouseEvent fullPitchMove2(QEvent::MouseMove, QPointF(100, 700), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(selectionView, &fullPitchPress2);
    QApplication::sendEvent(selectionView, &fullPitchMove2);
    if (selectionView->cameraOrientation() == firstUnboundedPitch)
      throw std::runtime_error("3D rotation must not clamp at vertical poles");
    const QQuaternion beforeProjectionOrientation = selectionView->cameraOrientation();
    const QVector3D beforeProjectionPan = selectionView->cameraPan();
    const QVector3D beforeProjectionPivot = selectionView->cameraPivot();
    const QVector3D beforeProjectionViewportCenter = beforeProjectionPivot +
        beforeProjectionOrientation.conjugated().rotatedVector(
            QVector3D(-beforeProjectionPan.x(), -beforeProjectionPan.y(), 0.0F));
    selectionView->setProjectionSelectionEnabled(true);
    if (std::abs(selectionView->projectionCenter().x() - beforeProjectionViewportCenter.x()) > 1e-5F ||
        std::abs(selectionView->projectionCenter().y() - beforeProjectionViewportCenter.y()) > 1e-5F)
      throw std::runtime_error("projection must preserve visual center");
    QMouseEvent press(QEvent::MouseButtonPress, QPointF(60, 50), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QMouseEvent move(QEvent::MouseMove, QPointF(280, 220), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
    QMouseEvent release(QEvent::MouseButtonRelease, QPointF(280, 220), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(selectionView, &press);
    QApplication::sendEvent(selectionView, &move);
    QApplication::sendEvent(selectionView, &release);
    if (selectionView->selectionRectangles().size() != 1U)
      throw std::runtime_error("projection left-drag selection");
    const std::vector<QRectF> rectangleBeforePan = selectionView->selectionWorldRectangles();
    const QVector2D originalProjectionCenter = selectionView->projectionCenter();
    QMouseEvent projectionPanPress(QEvent::MouseButtonPress, QPointF(150, 100), Qt::RightButton, Qt::RightButton, Qt::NoModifier);
    QMouseEvent projectionPanMove(QEvent::MouseMove, QPointF(180, 130), Qt::NoButton, Qt::RightButton, Qt::NoModifier);
    QMouseEvent projectionPanRelease(QEvent::MouseButtonRelease, QPointF(180, 130), Qt::RightButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(selectionView, &projectionPanPress);
    QApplication::sendEvent(selectionView, &projectionPanMove);
    QApplication::sendEvent(selectionView, &projectionPanRelease);
    if (selectionView->projectionCenter() == originalProjectionCenter)
      throw std::runtime_error("projection right-drag pan");
    const std::vector<QRectF> rectangleAfterPan = selectionView->selectionWorldRectangles();
    if (rectangleAfterPan.size() != rectangleBeforePan.size() ||
        rectangleAfterPan.front() != rectangleBeforePan.front())
      throw std::runtime_error("projection pan must not move existing selection rectangles");
    QMouseEvent secondPress(QEvent::MouseButtonPress, QPointF(80, 70), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QMouseEvent secondMove(QEvent::MouseMove, QPointF(120, 100), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
    QMouseEvent secondRelease(QEvent::MouseButtonRelease, QPointF(120, 100), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(selectionView, &secondPress);
    QApplication::sendEvent(selectionView, &secondMove);
    QApplication::sendEvent(selectionView, &secondRelease);
    const std::vector<QRectF> rectangleAfterRebuild = selectionView->selectionWorldRectangles();
    if (rectangleAfterRebuild.size() != 2U || rectangleAfterRebuild.front() != rectangleBeforePan.front())
      throw std::runtime_error("projection rebuild must keep previous rectangles fixed");
    const float originalProjectionScale = selectionView->projectionHalfHeight();
    QWheelEvent projectionWheel(QPointF(200, 150), QPointF(200, 150), QPoint(), QPoint(0, 120),
                                Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
    QApplication::sendEvent(selectionView, &projectionWheel);
    if (selectionView->projectionHalfHeight() == originalProjectionScale)
      throw std::runtime_error("projection wheel zoom");
    const QVector2D exitProjectionCenter = selectionView->projectionCenter();
    const float exitProjectionScale = selectionView->projectionHalfHeight();
    selectionView->clearSelectionRectangles();
    selectionView->setProjectionSelectionEnabled(false);
    const float expectedExitDistance = exitProjectionScale / 0.41421356237F;
    if (selectionView->cameraOrientation() != beforeProjectionOrientation ||
        selectionView->cameraPan().length() > 1e-5F ||
        std::abs(selectionView->cameraDistance() - expectedExitDistance) > 1e-3F ||
        std::abs(selectionView->cameraPivot().x() - exitProjectionCenter.x()) > 1e-4F ||
        std::abs(selectionView->cameraPivot().y() - exitProjectionCenter.y()) > 1e-4F ||
        std::abs(selectionView->cameraPivot().z() - beforeProjectionPivot.z()) > 1e-4F)
      throw std::runtime_error("projection exit must inherit projection camera");
    bool hasGlobalMap = false;
    for (QGroupBox* group : window.findChildren<QGroupBox*>())
      hasGlobalMap = hasGlobalMap || group->title() == QStringLiteral("全局地图");
    if (!hasGlobalMap) throw std::runtime_error("global map group");
    if (!window.styleSheet().contains(QStringLiteral("QPushButton#primary:hover")))
      throw std::runtime_error("primary hover style");
    if (!window.styleSheet().contains(QStringLiteral("QCheckBox::indicator")) ||
        !window.styleSheet().contains(QStringLiteral("width:11px")) ||
        !window.styleSheet().contains(QStringLiteral("#39a9ff")) ||
        !window.styleSheet().contains(QStringLiteral("QCheckBox#parameterGroup::indicator")) ||
        !window.styleSheet().contains(QStringLiteral("width:13px")) ||
        !window.styleSheet().contains(QStringLiteral("background:transparent")) ||
        window.styleSheet().contains(QStringLiteral("QCheckBox#parameterGroup::indicator { width:0px")) ||
        window.styleSheet().contains(QStringLiteral("#parameterGroupRow { background:#14283a")) ||
        window.styleSheet().contains(QStringLiteral("QGroupBox::title { subcontrol-origin: margin; left: 12px; color: #8ec5ff;\n                        padding: 0 5px; background: #101722")) ||
        !window.styleSheet().contains(QStringLiteral("#parameterGroupRow { background:transparent")))
      throw std::runtime_error("bright blue checkbox indicator style");
    if (QSpinBox* spin = window.findChild<QSpinBox*>()) {
      spin->resize(120, 30);
      spin->setFocus();
      const int value = spin->value();
      QWheelEvent editorWheel(QPointF(25, 15), QPointF(25, 15), QPoint(), QPoint(0, 120),
                              Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
      QApplication::sendEvent(spin, &editorWheel);
      if (spin->value() != value) throw std::runtime_error("spin editor wheel must be ignored");
      QWheelEvent buttonWheel(QPointF(118, 4), QPointF(118, 4), QPoint(), QPoint(0, 120),
                              Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
      QApplication::sendEvent(spin, &buttonWheel);
      if (spin->value() == value) throw std::runtime_error("spin arrow wheel must remain active");
    } else {
      throw std::runtime_error("parameter spin box missing");
    }
    bool hasBeijingLiteral = false;
    for (QTextEdit* edit : window.findChildren<QTextEdit*>())
      if (edit->isReadOnly() && edit->toPlainText().contains(QStringLiteral("北京时间"))) hasBeijingLiteral = true;
    if (hasBeijingLiteral) throw std::runtime_error("log must not contain Beijing literal");
    QPointer<QPushButton> fixedResetButton = button("resetParametersButton");
    fixedResetButton->click();
    application.processEvents();
    application.processEvents();
    QPushButton* rebuiltResetButton = window.findChild<QPushButton*>(QStringLiteral("resetParametersButton"));
    if (!rebuiltResetButton || rebuiltResetButton != fixedResetButton.data())
      throw std::runtime_error("fixed parameter action bar must survive control rebuild");
    if (qEnvironmentVariableIsSet("GROUNDEXTRACTOR_UI_SCREENSHOT")) {
      if (qEnvironmentVariableIsSet("GROUNDEXTRACTOR_UI_SHOW_MANUAL")) {
        for (QTabWidget* tabs : window.findChildren<QTabWidget*>()) {
          for (int index = 0; index < tabs->count(); ++index) {
            if (tabs->tabText(index) == QStringLiteral("参数") ||
                tabs->tabText(index) == QStringLiteral("全局精修")) tabs->setCurrentIndex(index);
          }
        }
      }
      if (qEnvironmentVariableIsSet("GROUNDEXTRACTOR_UI_SHOW_REFINE")) {
        for (QTabWidget* tabs : window.findChildren<QTabWidget*>()) {
          for (int index = 0; index < tabs->count(); ++index) {
            if (tabs->tabText(index) == QStringLiteral("参数") ||
                tabs->tabText(index) == QStringLiteral("逐帧精修")) tabs->setCurrentIndex(index);
          }
        }
      }
      std::vector<groundextractor::PreviewPoint> sample;
      for (int x = -30; x <= 30; ++x) for (int y = -20; y <= 20; ++y) {
        sample.push_back({QVector3D(x * 0.5F, y * 0.5F, static_cast<float>(std::sin(x * 0.2F))),
                          qRgb(80 + (x + 30) * 2, 180, 220)});
      }
      for (groundextractor::PointCloudView* view : pointViews)
        view->setPoints(sample);
      window.show();
      application.processEvents();
      application.processEvents();
      window.grab().save(QString::fromLocal8Bit(qgetenv("GROUNDEXTRACTOR_UI_SCREENSHOT")), "PNG");
    }
    std::cout << "groundextractor ui smoke: OK\n";
    return 0;
  } catch (const std::exception& exception) {
    std::cerr << "groundextractor ui smoke: FAILED: " << exception.what() << '\n';
    return 1;
  }
}
