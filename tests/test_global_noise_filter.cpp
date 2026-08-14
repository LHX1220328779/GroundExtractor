#include "groundextractor/postprocess/global_noise_filter.hpp"
#include "groundextractor/postprocess/manual_box_editor.hpp"

#include <QTemporaryDir>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace {

constexpr std::array<std::array<int, 2>, 12> kTestBoxEdges{{
    {{0, 1}}, {{1, 2}}, {{2, 3}}, {{3, 0}}, {{4, 5}}, {{5, 6}},
    {{6, 7}}, {{7, 4}}, {{0, 4}}, {{1, 5}}, {{2, 6}}, {{3, 7}}}};

std::array<std::array<float, 3>, 8> testBoxCorners(
    const groundextractor::DetectionBox& box) {
  std::array<std::array<float, 3>, 8> result{};
  const float cosine = std::cos(box.yaw);
  const float sine = std::sin(box.yaw);
  constexpr std::array<std::array<float, 3>, 8> offsets{{
      {{-0.5F, -0.5F, 0.0F}}, {{-0.5F, -0.5F, 1.0F}},
      {{-0.5F, 0.5F, 1.0F}},  {{-0.5F, 0.5F, 0.0F}},
      {{0.5F, -0.5F, 0.0F}},  {{0.5F, -0.5F, 1.0F}},
      {{0.5F, 0.5F, 1.0F}},   {{0.5F, 0.5F, 0.0F}}}};
  for (std::size_t index = 0U; index < offsets.size(); ++index) {
    const float localX = offsets[index][0] * box.size[0];
    const float localY = offsets[index][1] * box.size[1];
    result[index] = {localX * cosine - localY * sine + box.bottomCenter[0],
                     localX * sine + localY * cosine + box.bottomCenter[1],
                     offsets[index][2] * box.size[2] + box.bottomCenter[2]};
  }
  return result;
}

std::size_t appendDetectionBoxLinePoints(groundextractor::PcdCloud* cloud,
                                         const groundextractor::DetectionBox& box,
                                         float sampleStep = 0.04F) {
  const std::size_t begin = cloud->pointCount();
  const auto corners = testBoxCorners(box);
  for (const auto& edge : kTestBoxEdges) {
    const auto& start = corners[static_cast<std::size_t>(edge[0])];
    const auto& end = corners[static_cast<std::size_t>(edge[1])];
    const float dx = end[0] - start[0];
    const float dy = end[1] - start[1];
    const float dz = end[2] - start[2];
    const float length = std::sqrt(dx * dx + dy * dy + dz * dz);
    const int segments = std::max(1, static_cast<int>(std::ceil(length / sampleStep)));
    for (int sample = 0; sample <= segments; ++sample) {
      const float ratio = static_cast<float>(sample) / static_cast<float>(segments);
      cloud->values.insert(cloud->values.end(),
                           {start[0] + dx * ratio, start[1] + dy * ratio,
                            start[2] + dz * ratio, 255.0F, 255.0F,
                            255.0F, 101.0F});
    }
  }
  cloud->width = cloud->pointCount();
  return cloud->pointCount() - begin;
}

}  // namespace

void testGlobalNoiseFilter() {
  {
    groundextractor::PcdCloud redCloud;
    redCloud.fields = {{"x",4,'F',1},{"y",4,'F',1},{"z",4,'F',1},{"r",1,'U',1},
                       {"g",1,'U',1},{"b",1,'U',1},{"label",4,'I',1}};
    const auto appendRedCase = [&](float x, float y, int label) {
      const bool green = label == 1;
      redCloud.values.insert(redCloud.values.end(), {x,y,0.0F,green?80.0F:255.0F,
          green?220.0F:0.0F,green?80.0F:0.0F,static_cast<float>(label)});
    };
    appendRedCase(0.00F, 0.0F, 6);
    appendRedCase(0.05F, 0.0F, 6);
    appendRedCase(0.10F, 0.0F, 6);  // 小红簇：删除。
    appendRedCase(5.00F, 0.0F, 6);
    appendRedCase(5.05F, 0.0F, 6);
    appendRedCase(5.10F, 0.0F, 6);
    appendRedCase(5.15F, 0.0F, 6);  // 达阈值：保留并形成二维红区。
    appendRedCase(5.06F, 0.02F, 1); // 开关开启时删除红区内绿点。
    appendRedCase(50.00F, 0.0F, 6);
    appendRedCase(50.05F, 0.0F, 6); // 白框保护的小红簇：不删除。
    redCloud.width = redCloud.pointCount();

    groundextractor::GlobalRefineSettings redSettings = groundextractor::SettingsCodec::defaults().globalRefine;
    redSettings.yellowFilterGroupEnabled = false;
    redSettings.greenFilterGroupEnabled = false;
    redSettings.redClusterRadius = 0.2F;
    redSettings.redDeleteBelowPoints = 4;
    redSettings.redRemoveGreenInKeptRegions = true;
    redSettings.redRegionCellSize = 0.2F;
    redSettings.redRegionDilationCells = 1;
    const auto redPlan = groundextractor::GlobalNoiseFilter(redSettings).analyze(
        redCloud, {{49.0, 51.0, -1.0, 1.0}});
    if (redPlan.statistics.redClusters != 2U || redPlan.statistics.redKeptClusters != 1U ||
        redPlan.statistics.removedRedClusters != 1U || redPlan.statistics.removedRedPoints != 3U ||
        redPlan.statistics.removedGreenByRed != 1U || redPlan.removeIndices.size() != 4U ||
        redPlan.statistics.redRegionCells == 0U)
      throw std::runtime_error("red cluster global noise plan");
    for (const std::size_t index : redPlan.removeIndices) {
      if (index >= 8U) throw std::runtime_error("white rectangle must protect red clusters");
    }
    redSettings.redRemoveGreenInKeptRegions = false;
    const auto redOnlyPlan = groundextractor::GlobalNoiseFilter(redSettings).analyze(
        redCloud, {{49.0, 51.0, -1.0, 1.0}});
    if (redOnlyPlan.statistics.removedGreenByRed != 0U || redOnlyPlan.removeIndices.size() != 3U)
      throw std::runtime_error("red-region green removal switch");
  }

  {
    groundextractor::PcdCloud boxCloud;
    boxCloud.fields = {{"x",4,'F',1},{"y",4,'F',1},{"z",4,'F',1},{"r",1,'U',1},
                       {"g",1,'U',1},{"b",1,'U',1},{"label",4,'I',1}};
    const auto appendBoxPoint = [&](float x, float y, float z) {
      boxCloud.values.insert(boxCloud.values.end(),
                             {x, y, z, 255.0F, 0.0F, 0.0F, 6.0F});
    };
    appendBoxPoint(0.0F, 0.0F, 0.2F);
    appendBoxPoint(0.2F, 0.0F, 0.3F);
    appendBoxPoint(4.9F, 0.0F, 0.8F);
    appendBoxPoint(5.1F, 0.0F, 0.9F);
    appendBoxPoint(9.0F, 0.0F, 0.2F);
    boxCloud.width = boxCloud.pointCount();

    groundextractor::DetectionBox cone;
    cone.bottomCenter = {0.0F, 0.0F, 0.0F};
    cone.size = {1.0F, 1.0F, 1.0F};
    cone.score = 0.1F;
    cone.category = "cone";
    groundextractor::DetectionBox stone;
    stone.bottomCenter = {5.0F, 0.0F, 0.0F};
    stone.size = {1.0F, 1.0F, 1.0F};
    stone.score = 0.9F;
    stone.category = "stone";

    groundextractor::GlobalRefineSettings boxSettings =
        groundextractor::SettingsCodec::defaults().globalRefine;
    boxSettings.redFilterGroupEnabled = false;
    boxSettings.yellowFilterGroupEnabled = false;
    boxSettings.greenFilterGroupEnabled = false;
    boxSettings.boxFilterGroupEnabled = true;
    boxSettings.falsePositiveFilterEnabled = false;
    boxSettings.detectionBoxMargin = 0.0F;
    boxSettings.detectionBoxXyExpand = 0.0F;
    boxSettings.coneScoreThreshold = 0.5F;
    boxSettings.coneMinimumPoints = 2;
    boxSettings.warningSignScoreThreshold = 0.5F;
    boxSettings.warningSignMinimumPoints = 2;
    boxSettings.stoneScoreThreshold = 0.5F;
    boxSettings.stoneMinimumPoints = 3;

    const std::vector<groundextractor::DetectionBox> boxes{cone, stone};
    const auto boxPlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        boxCloud, {}, boxes);
    if (boxPlan.statistics.detectionBoxesActivated != 1U ||
        boxPlan.statistics.removedDetectionPoints != 2U ||
        boxPlan.removeIndices.size() != 2U ||
        boxPlan.removedDetectionBoxIndices != std::vector<std::size_t>{0U})
      throw std::runtime_error("global detection box category/min-point filter");

    boxSettings.falsePositiveFilterEnabled = true;
    boxSettings.falsePositiveClusterRadius = 0.75F;
    boxSettings.falsePositiveMinimumBoxes = 1;
    const auto lowConfidenceWithFalsePositiveSwitch =
        groundextractor::GlobalNoiseFilter(boxSettings).analyze(boxCloud, {}, boxes);
    if (lowConfidenceWithFalsePositiveSwitch.statistics.detectionBoxesActivated != 1U ||
        lowConfidenceWithFalsePositiveSwitch.statistics.falsePositiveBoxesActivated != 0U ||
        lowConfidenceWithFalsePositiveSwitch.statistics.removedDetectionPoints != 2U ||
        lowConfidenceWithFalsePositiveSwitch.removeIndices.size() != 2U)
      throw std::runtime_error("false-positive switch must not alter low-confidence box deletion path");
    boxSettings.falsePositiveFilterEnabled = false;
    boxSettings.falsePositiveMinimumBoxes = 3;

    groundextractor::PcdCloud boxLineCloud = boxCloud;
    const std::size_t generatedLinePoints = appendDetectionBoxLinePoints(&boxLineCloud, cone);
    for (int whitePoint = 0; whitePoint < 5; ++whitePoint) {
      boxLineCloud.values.insert(boxLineCloud.values.end(),
                                 {0.0F, 0.0F, 0.75F, 255.0F, 255.0F, 255.0F, 6.0F});
    }
    boxLineCloud.width = boxLineCloud.pointCount();
    boxSettings.coneMinimumPoints = 100;
    const auto linePointPlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        boxLineCloud, {}, {cone});
    (void)generatedLinePoints;
    const std::size_t expectedLinePlanRemoved = 7U;
    if (linePointPlan.statistics.detectionBoxesActivated != 1U ||
        linePointPlan.statistics.removedDetectionPoints != expectedLinePlanRemoved ||
        linePointPlan.removeIndices.size() != expectedLinePlanRemoved ||
        linePointPlan.removedDetectionBoxIndices != std::vector<std::size_t>{0U})
      throw std::runtime_error("white detection box line points must be hidden by registry instead of point deletion");

    groundextractor::PcdCloud crossingLineCloud;
    crossingLineCloud.fields = boxCloud.fields;
    // 第 0 个点是目标 cone 自己的框线点：故意放在框体积外 3cm，要求零扩张也能按边线归属删掉。
    crossingLineCloud.values.insert(crossingLineCloud.values.end(),
                                    {1.03F, 1.0F, 0.5F, 255.0F, 255.0F, 255.0F, 101.0F});
    // 第 1 个点是保留 warning_signs 的框线点：它落在 cone 体积内部，但不属于 cone 边线，不能被误删。
    crossingLineCloud.values.insert(crossingLineCloud.values.end(),
                                    {0.5F, 0.5F, 0.5F, 255.0F, 255.0F, 255.0F, 101.0F});
    crossingLineCloud.width = crossingLineCloud.pointCount();
    groundextractor::DetectionBox largeCone = cone;
    largeCone.size = {2.0F, 2.0F, 1.0F};
    largeCone.score = 0.1F;
    groundextractor::DetectionBox retainedWarning = cone;
    retainedWarning.category = "warning_signs";
    retainedWarning.size = {1.0F, 1.0F, 1.0F};
    retainedWarning.score = 0.9F;
    boxSettings.coneMinimumPoints = 1;
    boxSettings.detectionBoxMargin = 0.0F;
    boxSettings.detectionBoxXyExpand = 0.0F;
    const auto crossingLinePlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        crossingLineCloud, {}, {largeCone, retainedWarning});
    if (crossingLinePlan.statistics.detectionBoxesActivated != 1U ||
        crossingLinePlan.statistics.removedDetectionPoints != 0U ||
        !crossingLinePlan.removeIndices.empty() ||
        crossingLinePlan.removedDetectionBoxIndices != std::vector<std::size_t>{0U})
      throw std::runtime_error("zero expansion must hide target box lines through registry without deleting line points");

    boxSettings.coneMinimumPoints = 1;
    const auto enoughUpperPlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        boxCloud, {}, {cone});
    if (enoughUpperPlan.statistics.detectionBoxesActivated != 0U ||
        !enoughUpperPlan.removeIndices.empty())
      throw std::runtime_error("global detection box upper-three-quarter threshold");
    boxSettings.coneMinimumPoints = 2;

    groundextractor::PcdCloud expandedBoxCloud = boxCloud;
    expandedBoxCloud.values.insert(expandedBoxCloud.values.end(),
                                   {0.7F, 0.0F, 0.8F, 255.0F, 0.0F, 0.0F, 6.0F});
    expandedBoxCloud.width = expandedBoxCloud.pointCount();
    boxSettings.detectionBoxXyExpand = 0.3F;
    const auto expandedPlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        expandedBoxCloud, {}, {cone});
    if (expandedPlan.statistics.detectionBoxesActivated != 1U ||
        expandedPlan.statistics.removedDetectionPoints != 3U ||
        expandedPlan.removeIndices.size() != 3U)
      throw std::runtime_error("expanded deletion area must not count toward upper threshold");
    const auto expandedInspection = groundextractor::GlobalNoiseFilter(boxSettings).inspectDetectionBox(
        expandedBoxCloud, 0U, {cone});
    if (expandedInspection.upperNonWhitePoints != 1U ||
        expandedInspection.expandedPointCount != 3U ||
        !expandedInspection.wouldDelete)
      throw std::runtime_error("box inspection must match strict upper count and expanded deletion area");
    boxSettings.detectionBoxXyExpand = 0.0F;

    groundextractor::PcdCloud overlapCloud;
    overlapCloud.fields = boxCloud.fields;
    overlapCloud.values = {0.0F, 0.0F, 0.8F, 255.0F, 0.0F, 0.0F, 6.0F};
    overlapCloud.width = 1U;
    groundextractor::DetectionBox overlapCone = cone;
    overlapCone.score = 0.1F;
    groundextractor::DetectionBox overlappingWarning = cone;
    overlappingWarning.category = "warning_signs";
    overlappingWarning.score = 0.9F;
    boxSettings.coneMinimumPoints = 1;
    const auto overlapPlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        overlapCloud, {}, {overlapCone, overlappingWarning});
    if (overlapPlan.statistics.detectionBoxesActivated != 0U ||
        overlapPlan.statistics.removedDetectionPoints != 0U ||
        !overlapPlan.removeIndices.empty())
      throw std::runtime_error("upper count must include non-white points even when they also lie in crossing boxes");
    boxSettings.coneMinimumPoints = 2;

    boxSettings.filterConeBoxes = false;
    const auto disabledPlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        boxCloud, {}, boxes);
    if (disabledPlan.statistics.detectionBoxesActivated != 0U ||
        !disabledPlan.removeIndices.empty())
      throw std::runtime_error("global detection box per-category switch");

    groundextractor::DetectionBox warning = cone;
    warning.category = "warning_signs";
    warning.score = 0.1F;
    const auto warningEnabledPlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        boxCloud, {}, {warning});
    if (warningEnabledPlan.statistics.detectionBoxesActivated != 1U ||
        warningEnabledPlan.statistics.removedDetectionPoints != 2U)
      throw std::runtime_error("warning_signs filter must be independent from cone switch");
    boxSettings.filterWarningSignBoxes = false;
    const auto warningDisabledPlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        boxCloud, {}, {warning});
    if (warningDisabledPlan.statistics.detectionBoxesActivated != 0U ||
        !warningDisabledPlan.removeIndices.empty())
      throw std::runtime_error("warning_signs per-category switch");
    boxSettings.filterWarningSignBoxes = true;

    boxSettings.filterConeBoxes = true;
    cone.score = 0.9F;
    const auto scorePlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        boxCloud, {}, {cone});
    if (scorePlan.statistics.detectionBoxesActivated != 0U ||
        !scorePlan.removeIndices.empty())
      throw std::runtime_error("global detection box score threshold");

    cone.score = 0.0F;
    boxSettings.coneScoreThreshold = 0.0F;
    const auto zeroThresholdPlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        boxCloud, {}, {cone});
    if (zeroThresholdPlan.statistics.detectionBoxesActivated != 0U ||
        !zeroThresholdPlan.removeIndices.empty())
      throw std::runtime_error("zero score threshold must not delete every box");

    groundextractor::PcdCloud falsePositiveCloud;
    falsePositiveCloud.fields = boxCloud.fields;
    const auto appendFalsePositivePoint = [&](float x, float y) {
      falsePositiveCloud.values.insert(falsePositiveCloud.values.end(),
                                      {x, y, 0.5F, 255.0F, 0.0F, 0.0F, 6.0F});
    };
    appendFalsePositivePoint(0.0F, 0.0F);
    appendFalsePositivePoint(0.5F, 0.0F);
    appendFalsePositivePoint(5.0F, 0.0F);
    appendFalsePositivePoint(5.4F, 0.0F);
    appendFalsePositivePoint(5.8F, 0.0F);
    falsePositiveCloud.width = falsePositiveCloud.pointCount();
    const auto makeClusterBox = [](float x) {
      groundextractor::DetectionBox box;
      box.bottomCenter = {x, 0.0F, 0.0F};
      box.size = {0.4F, 0.4F, 1.0F};
      box.score = 0.99F;
      box.category = "cone";
      return box;
    };
    std::vector<groundextractor::DetectionBox> clusterBoxes{
        makeClusterBox(0.0F), makeClusterBox(0.5F), makeClusterBox(5.0F),
        makeClusterBox(5.4F), makeClusterBox(5.8F)};
    boxSettings.coneScoreThreshold = 0.5F;
    boxSettings.coneMinimumPoints = 100;
    boxSettings.falsePositiveFilterEnabled = true;
    boxSettings.falsePositiveClusterRadius = 0.75F;
    boxSettings.falsePositiveMinimumBoxes = 3;
    const auto falsePositivePlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        falsePositiveCloud, {}, clusterBoxes);
    if (falsePositivePlan.statistics.detectionBoxesActivated != 0U ||
        falsePositivePlan.statistics.falsePositiveBoxClusters != 1U ||
        falsePositivePlan.statistics.falsePositiveBoxesActivated != 2U ||
        falsePositivePlan.statistics.removedDetectionPoints != 2U ||
        falsePositivePlan.removeIndices.size() != 2U)
      throw std::runtime_error("isolated detection box clusters must be removable as false positives");
    for (const std::size_t index : falsePositivePlan.removeIndices)
      if (index >= 2U) throw std::runtime_error("dense detection box cluster must be preserved");

    groundextractor::PcdCloud falsePositiveLineCloud;
    falsePositiveLineCloud.fields = boxCloud.fields;
    std::size_t sparseClusterLinePoints = 0U;
    sparseClusterLinePoints += appendDetectionBoxLinePoints(&falsePositiveLineCloud, clusterBoxes[0]);
    sparseClusterLinePoints += appendDetectionBoxLinePoints(&falsePositiveLineCloud, clusterBoxes[1]);
    const std::size_t denseClusterLineBegin = falsePositiveLineCloud.pointCount();
    appendDetectionBoxLinePoints(&falsePositiveLineCloud, clusterBoxes[2]);
    appendDetectionBoxLinePoints(&falsePositiveLineCloud, clusterBoxes[3]);
    appendDetectionBoxLinePoints(&falsePositiveLineCloud, clusterBoxes[4]);
    const auto falsePositiveLinePlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        falsePositiveLineCloud, {}, clusterBoxes);
    (void)sparseClusterLinePoints;
    (void)denseClusterLineBegin;
    if (falsePositiveLinePlan.statistics.detectionBoxesActivated != 0U ||
        falsePositiveLinePlan.statistics.falsePositiveBoxClusters != 1U ||
        falsePositiveLinePlan.statistics.falsePositiveBoxesActivated != 2U ||
        falsePositiveLinePlan.statistics.removedDetectionPoints != 0U ||
        !falsePositiveLinePlan.removeIndices.empty() ||
        falsePositiveLinePlan.removedDetectionBoxIndices != std::vector<std::size_t>({0U, 1U}))
      throw std::runtime_error("false-positive box clusters must be hidden by registry instead of line deletion");

    boxSettings.falsePositiveFilterEnabled = false;
    const auto falsePositiveDisabledPlan = groundextractor::GlobalNoiseFilter(boxSettings).analyze(
        falsePositiveCloud, {}, clusterBoxes);
    if (falsePositiveDisabledPlan.statistics.falsePositiveBoxesActivated != 0U ||
        !falsePositiveDisabledPlan.removeIndices.empty())
      throw std::runtime_error("false-positive detection box filter switch");
  }

  {
    groundextractor::PcdCloud yellowBoxCloud;
    yellowBoxCloud.fields = {{"x",4,'F',1},{"y",4,'F',1},{"z",4,'F',1},{"r",1,'U',1},
                             {"g",1,'U',1},{"b",1,'U',1},{"label",4,'I',1}};
    const auto appendYellow = [&](float x, float y) {
      yellowBoxCloud.values.insert(yellowBoxCloud.values.end(),
                                   {x, y, 0.2F, 255.0F, 210.0F, 0.0F, 4.0F});
    };
    appendYellow(0.0F, 0.0F);
    appendYellow(0.2F, 0.0F);
    appendYellow(5.0F, 0.0F);
    appendYellow(5.1F, 0.0F);
    yellowBoxCloud.width = yellowBoxCloud.pointCount();

    groundextractor::DetectionBox cone;
    cone.bottomCenter = {0.0F, 0.0F, 0.0F};
    cone.size = {1.0F, 1.0F, 1.0F};
    cone.score = 0.9F;
    cone.category = "warning_signs";
    groundextractor::GlobalRefineSettings yellowSettings =
        groundextractor::SettingsCodec::defaults().globalRefine;
    yellowSettings.redFilterGroupEnabled = false;
    yellowSettings.greenFilterGroupEnabled = false;
    yellowSettings.yellowFilterGroupEnabled = true;
    yellowSettings.boxFilterGroupEnabled = true;
    yellowSettings.falsePositiveFilterEnabled = false;
    yellowSettings.yellowClusterRadius = 0.2F;
    yellowSettings.yellowDeleteBelowPoints = 3;
    yellowSettings.coneScoreThreshold = 0.5F;
    yellowSettings.coneMinimumPoints = 1;
    const auto yellowPlan = groundextractor::GlobalNoiseFilter(yellowSettings).analyze(
        yellowBoxCloud, {}, {cone});
    if (yellowPlan.statistics.removedYellowPoints != 2U ||
        yellowPlan.statistics.removedDetectionPoints != 0U ||
        yellowPlan.removeIndices.size() != 2U ||
        yellowPlan.removeIndices[0] < 2U || yellowPlan.removeIndices[1] < 2U)
      throw std::runtime_error("yellow filter must only delete outside detection boxes");

    groundextractor::DetectionBox vehicle = cone;
    vehicle.category = "vehicle";
    vehicle.score = 0.0F;
    yellowSettings.boxFilterGroupEnabled = false;
    const auto yellowIgnoredUnsupportedBox = groundextractor::GlobalNoiseFilter(yellowSettings).analyze(
        yellowBoxCloud, {}, {vehicle});
    if (yellowIgnoredUnsupportedBox.statistics.removedYellowPoints != 4U ||
        yellowIgnoredUnsupportedBox.statistics.removedDetectionPoints != 0U ||
        yellowIgnoredUnsupportedBox.removeIndices.size() != 4U)
      throw std::runtime_error("yellow filter must ignore unsupported detection boxes");
  }

  groundextractor::PcdCloud cloud;
  cloud.fields = {{"x",4,'F',1},{"y",4,'F',1},{"z",4,'F',1},{"r",1,'U',1},
                  {"g",1,'U',1},{"b",1,'U',1},{"label",4,'I',1}};
  const auto append = [&](float x, float y, float z, int label) {
    const bool green = label == 1;
    cloud.values.insert(cloud.values.end(), {x,y,z,green?80.0F:255.0F,
        green?220.0F:210.0F,green?80.0F:0.0F,static_cast<float>(label)});
  };
  for (int i=0;i<49;++i) append(10.0F+i*0.05F,0.0F,0.0F,4);  // 小于阈值：删除。
  const std::size_t protectedYellowBegin = cloud.pointCount();
  for (int i=0;i<10;++i) append(20.0F+i*0.03F,0.0F,0.0F,4);  // 白框内小簇：仍保留。
  const std::size_t protectedYellowEnd = cloud.pointCount();
  for (int i=0;i<50;++i) append(30.0F+i*0.05F,0.0F,0.0F,4);  // 等于阈值：保留。
  for (int i=0;i<51;++i) append(40.0F+i*0.05F,0.0F,0.0F,4);  // 大于阈值：保留。
  append(0.01F,0.01F,0.0F,1); append(0.02F,0.02F,0.1F,1); append(0.03F,0.03F,0.3F,1);
  append(20.01F,0.01F,0.0F,1); append(20.02F,0.02F,0.1F,1);
  const std::size_t protectedGreenHigh = cloud.pointCount();
  append(20.03F,0.03F,0.7F,1);  // 白框保护同样覆盖其他自动过滤。
  append(100.0F,100.0F,0.0F,1); append(101.0F,100.0F,0.0F,1);
  append(100.0F,101.0F,0.0F,1);
  const std::size_t manualTarget = cloud.pointCount();
  append(100.2F,100.2F,2.0F,6);
  cloud.width = cloud.pointCount();

  groundextractor::GlobalRefineSettings settings = groundextractor::SettingsCodec::defaults().globalRefine;
  settings.redFilterGroupEnabled = false;
  settings.yellowClusterRadius = 0.2F;
  settings.yellowDeleteBelowPoints = 50;
  settings.greenGridSize = 0.2F;
  settings.greenZSpanThreshold = 0.2F;
  settings.greenRemoveAboveMinimum = 0.2F;
  const std::vector<groundextractor::SelectionRectangle> protectedRegions{{19.0,23.0,-1.0,1.0}};
  const auto plan = groundextractor::GlobalNoiseFilter(settings).analyze(cloud, protectedRegions);
  if (plan.statistics.removedYellowClusters != 1U || plan.statistics.removedYellowPoints != 49U ||
      plan.statistics.removedGreenPoints != 1U || plan.removeIndices.size() != 50U)
    throw std::runtime_error("yellow/green global noise plan");
  for (const std::size_t index : plan.removeIndices) {
    if ((index >= protectedYellowBegin && index < protectedYellowEnd) ||
        index == protectedGreenHigh) {
      throw std::runtime_error("white rectangle must protect every enclosed point");
    }
  }

  QTemporaryDir directory;
  const std::filesystem::path path = directory.path().toStdString() + "/global_map.pcd";
  QString error;
  if (!groundextractor::PointCloudIO::writePcdAscii(path, cloud, &error))
    throw std::runtime_error(error.toStdString());
  const auto sampled = groundextractor::PointCloudIO::readPcd(path, nullptr, 7U);
  if (sampled.pointCount() == 0U || sampled.pointCount() > 7U ||
      sampled.fields.size() != cloud.fields.size())
    throw std::runtime_error("PCD parse-time preview sampling");
  groundextractor::ManualBoxEditor editor;
  editor.load(path);
  const auto manualResult = editor.apply({{99.5, 101.5, 99.5, 101.5}});
  const int label = editor.cloud().fieldIndex("label");
  if (manualResult.flattenedPoints != 1U ||
      static_cast<int>(editor.cloud().point(manualTarget)[label]) != 1)
    throw std::runtime_error("manual edit before global noise snapshot");
  editor.applyNoisePlan(plan);
  if (!editor.dirty() || editor.cloud().pointCount() != cloud.pointCount()-50U ||
      groundextractor::PointCloudIO::readPcd(path).pointCount() != cloud.pointCount())
    throw std::runtime_error("global edits must remain memory-only before save");
  if (!editor.undo() || editor.cloud().pointCount()!=cloud.pointCount() ||
      static_cast<int>(editor.cloud().point(manualTarget)[label]) != 1 ||
      !editor.undo() || static_cast<int>(editor.cloud().point(manualTarget)[label]) != 6 ||
      !editor.redo() || static_cast<int>(editor.cloud().point(manualTarget)[label]) != 1 ||
      !editor.redo() || editor.cloud().pointCount()!=cloud.pointCount()-50U)
    throw std::runtime_error("manual/filter unified chronological undo/redo");
  if (!editor.save(&error) || editor.dirty() ||
      groundextractor::PointCloudIO::readPcd(path).pointCount()!=cloud.pointCount()-50U)
    throw std::runtime_error("explicit global edit save");
}
