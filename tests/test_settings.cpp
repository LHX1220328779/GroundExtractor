#include "groundextractor/core/settings.hpp"

#include <QFile>
#include <QTemporaryDir>

#include <cmath>
#include <stdexcept>

void testSettings() {
  const std::filesystem::path defaultConfig =
      groundextractor::SettingsCodec::defaultConfigPath();
  std::error_code executableError;
  const std::filesystem::path expectedConfig = std::filesystem::weakly_canonical(
      std::filesystem::read_symlink("/proc/self/exe", executableError)
          .parent_path().parent_path().parent_path() / "config.yaml");
  if (executableError || defaultConfig != expectedConfig ||
      defaultConfig.parent_path().filename() == "bin")
    throw std::runtime_error("must use project-root config.yaml");
  const groundextractor::PipelineSettings defaults = groundextractor::SettingsCodec::defaults();
  if (defaults.inference.backend != groundextractor::DeviceBackend::Cpu ||
      defaults.dataset.imageSamplingStride < 1 ||
      defaults.inference.loadDim != 6 || !defaults.globalRefine.redFilterGroupEnabled ||
      !defaults.globalRefine.yellowFilterGroupEnabled ||
      std::abs(defaults.globalRefine.yellowClusterRadius - 0.2F) > 1e-6F ||
      defaults.globalRefine.yellowDeleteBelowPoints <= 0 ||
      !defaults.globalRefine.greenFilterGroupEnabled ||
      defaults.globalRefine.greenGridSize <= 0.0F ||
      defaults.globalRefine.greenZSpanThreshold < 0.0F ||
      defaults.globalRefine.greenRemoveAboveMinimum < 0.0F ||
      !defaults.refine.lowRegionGroupEnabled ||
      !defaults.globalRefine.redRemoveGreenInKeptRegions ||
      std::abs(defaults.globalRefine.redClusterRadius - 0.2F) > 1e-6F ||
      defaults.globalRefine.redDeleteBelowPoints <= 0 ||
      defaults.globalRefine.redRegionCellSize <= 0.0F ||
      defaults.globalRefine.redRegionDilationCells < 0 ||
      !defaults.globalRefine.boxFilterGroupEnabled ||
      !defaults.globalRefine.filterConeBoxes || defaults.globalRefine.coneMinimumPoints < 0 ||
      defaults.globalRefine.coneScoreThreshold < 0.0F || defaults.globalRefine.coneScoreThreshold > 1.0F ||
      !defaults.globalRefine.filterWarningSignBoxes || defaults.globalRefine.warningSignMinimumPoints < 0 ||
      defaults.globalRefine.warningSignScoreThreshold < 0.0F || defaults.globalRefine.warningSignScoreThreshold > 1.0F ||
      !defaults.globalRefine.filterStoneBoxes || defaults.globalRefine.stoneMinimumPoints < 0 ||
      defaults.globalRefine.stoneScoreThreshold < 0.0F || defaults.globalRefine.stoneScoreThreshold > 1.0F ||
      defaults.globalRefine.falsePositiveClusterRadius <= 0.0F ||
      defaults.globalRefine.falsePositiveMinimumBoxes < 1 ||
      !defaults.refine.greenSamplingGroupEnabled || defaults.refine.greenVoxelScope != QStringLiteral("local") ||
      !defaults.refine.redSamplingGroupEnabled || defaults.refine.redVoxelSize <= 0.0)
    throw std::runtime_error("root config.yaml defaults");

  QTemporaryDir directory;
  if (!directory.isValid()) throw std::runtime_error("settings temporary directory");
  const std::filesystem::path copy = directory.path().toStdString() + "/config.yaml";
  std::filesystem::copy_file(groundextractor::SettingsCodec::defaultConfigPath(), copy);
  groundextractor::PipelineSettings modified = defaults;
  modified.inference.scoreThreshold = 0.37F;
  modified.globalRefine.redRegionDilationCells = 7;
  modified.globalRefine.yellowDeleteBelowPoints = 37;
  modified.globalRefine.stoneMinimumPoints = 11;
  modified.globalRefine.falsePositiveFilterEnabled = true;
  modified.globalRefine.falsePositiveClusterRadius = 1.75F;
  modified.globalRefine.falsePositiveMinimumBoxes = 4;
  modified.refine.redSamplingGroupEnabled = false;
  modified.refine.redVoxelSize = 0.45;
  modified.dataset.imageSamplingStride = 3;
  modified.dataset.saveRos2Mcap = true;
  modified.dataset.smoothNavigationTrajectory = true;
  QString error;
  if (!groundextractor::SettingsCodec::saveFile(copy, modified, &error))
    throw std::runtime_error(error.toStdString());
  QFile saved(QString::fromStdString(copy.string()));
  if (!saved.open(QIODevice::ReadOnly)) throw std::runtime_error("saved config read");
  const QString text = QString::fromUtf8(saved.readAll());
  if (!text.contains(QStringLiteral("调参建议")) ||
      !text.contains(QStringLiteral("score_threshold: 0.370000004768372")) ||
      !text.contains(QStringLiteral("red_region_dilation_cells: 7")) ||
      !text.contains(QStringLiteral("yellow_delete_below_points: 37")) ||
      !text.contains(QStringLiteral("stone_minimum_points: 11")) ||
      !text.contains(QStringLiteral("false_positive_filter_enabled: true")) ||
      !text.contains(QStringLiteral("false_positive_cluster_radius: 1.75")) ||
      !text.contains(QStringLiteral("false_positive_minimum_boxes: 4")) ||
      !text.contains(QStringLiteral("red_sampling_group_enabled: false")) ||
      !text.contains(QStringLiteral("red_voxel_size: 0.45")) ||
      !text.contains(QStringLiteral("image_sampling_stride: 3")) ||
      !text.contains(QStringLiteral("save_ros2_mcap: true")) ||
      !text.contains(QStringLiteral("smooth_navigation_trajectory: true")) ||
      text.contains(QStringLiteral("yellow_delete_above_points")))
    throw std::runtime_error("config save value/comment preservation");
  groundextractor::PipelineSettings loaded;
  if (!groundextractor::SettingsCodec::loadFile(copy, &loaded, &error) ||
      std::abs(loaded.inference.scoreThreshold - modified.inference.scoreThreshold) > 1e-6F ||
      loaded.globalRefine.redRegionDilationCells != 7 ||
      loaded.globalRefine.yellowDeleteBelowPoints != 37 ||
      loaded.globalRefine.stoneMinimumPoints != 11 ||
      !loaded.globalRefine.falsePositiveFilterEnabled ||
      std::abs(loaded.globalRefine.falsePositiveClusterRadius - 1.75F) > 1e-6F ||
      loaded.globalRefine.falsePositiveMinimumBoxes != 4 ||
      loaded.refine.redSamplingGroupEnabled ||
      std::abs(loaded.refine.redVoxelSize - 0.45) > 1e-9 ||
      loaded.dataset.imageSamplingStride != 3 ||
      !loaded.dataset.saveRos2Mcap)
    throw std::runtime_error("config save/load round trip");
  if (!loaded.dataset.smoothNavigationTrajectory)
    throw std::runtime_error("config save/load round trip");

  for (const QString& legacyScope : {QStringLiteral("global"), QStringLiteral("both")}) {
    QString legacyText = text;
    legacyText.replace(QStringLiteral("green_voxel_scope: \"local\""),
                       QStringLiteral("green_voxel_scope: \"%1\"").arg(legacyScope));
    QFile legacy(QString::fromStdString(copy.string()));
    if (!legacy.open(QIODevice::WriteOnly | QIODevice::Truncate))
      throw std::runtime_error("legacy config write");
    legacy.write(legacyText.toUtf8());
    legacy.close();
    groundextractor::PipelineSettings legacyLoaded;
    if (!groundextractor::SettingsCodec::loadFile(copy, &legacyLoaded, &error) ||
        legacyLoaded.refine.greenVoxelScope != QStringLiteral("local"))
      throw std::runtime_error("legacy green voxel scope normalization");
  }
}
