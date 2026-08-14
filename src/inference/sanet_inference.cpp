#include "groundextractor/inference/sanet_inference.hpp"

#include "groundextractor/core/preview_colors.hpp"

#include <QImage>
#include <QCoreApplication>
#include <QGuiApplication>
#include <QPainter>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace groundextractor {
namespace {

constexpr std::array<std::array<std::uint8_t, 3>, 7> kSemanticPalette{{
    {{90, 90, 90}}, {{80, 220, 80}}, {{160, 80, 220}}, {{0, 90, 255}},
    {{255, 210, 0}}, {{0, 220, 0}}, {{255, 0, 0}}}};
constexpr std::array<std::array<std::uint8_t, 3>, 7> kOccupancyPalette{{
    {{255, 255, 255}}, {{128, 128, 128}}, {{0, 180, 0}}, {{0, 90, 255}},
    {{255, 210, 0}}, {{0, 220, 220}}, {{255, 0, 0}}}};
constexpr std::array<std::array<int, 2>, 12> kBoxEdges{{
    {{0, 1}}, {{1, 2}}, {{2, 3}}, {{3, 0}}, {{4, 5}}, {{5, 6}},
    {{6, 7}}, {{7, 4}}, {{0, 4}}, {{1, 5}}, {{2, 6}}, {{3, 7}}}};

float packRgb(std::uint8_t red, std::uint8_t green, std::uint8_t blue) {
  const std::uint32_t integer = (static_cast<std::uint32_t>(red) << 16U) |
                                (static_cast<std::uint32_t>(green) << 8U) | blue;
  float packed{};
  std::memcpy(&packed, &integer, sizeof(packed));
  return packed;
}

std::array<std::array<float, 3>, 8> boxCorners(const DetectionBox& box) {
  std::array<std::array<float, 3>, 8> result{};
  const float cosine = std::cos(box.yaw);
  const float sine = std::sin(box.yaw);
  // 顺序严格对应 Python BOX_CORNER_OFFSETS_BOTTOM，确保框线采样行序也一致。
  constexpr std::array<std::array<float, 3>, 8> offsets{{
      {{-0.5F,-0.5F,0.0F}},{{-0.5F,-0.5F,1.0F}},{{-0.5F,0.5F,1.0F}},{{-0.5F,0.5F,0.0F}},
      {{0.5F,-0.5F,0.0F}},{{0.5F,-0.5F,1.0F}},{{0.5F,0.5F,1.0F}},{{0.5F,0.5F,0.0F}}}};
  for (std::size_t index = 0; index < offsets.size(); ++index) {
    const float localX = offsets[index][0] * box.size[0];
    const float localY = offsets[index][1] * box.size[1];
    result[index] = {localX * cosine - localY * sine + box.bottomCenter[0],
                     localX * sine + localY * cosine + box.bottomCenter[1],
                     offsets[index][2] * box.size[2] + box.bottomCenter[2]};
  }
  return result;
}

void appendWhiteBoxes(PcdCloud* output, const std::vector<DetectionBox>& boxes) {
  for (const DetectionBox& box : boxes) {
    const auto corners = boxCorners(box);
    for (const auto edge : kBoxEdges) {
      const auto& start = corners[static_cast<std::size_t>(edge[0])];
      const auto& end = corners[static_cast<std::size_t>(edge[1])];
      const float dx = end[0] - start[0], dy = end[1] - start[1], dz = end[2] - start[2];
      const float length = std::sqrt(dx * dx + dy * dy + dz * dz);
      const int steps = std::max(1, static_cast<int>(std::ceil(length / 0.04F)));
      for (int step = 0; step <= steps; ++step) {
        const float ratio = static_cast<float>(step) / static_cast<float>(steps);
        output->values.insert(output->values.end(), {
            start[0] + ratio * dx, start[1] + ratio * dy, start[2] + ratio * dz,
            packRgb(255, 255, 255), 255.0F, 255.0F, 255.0F, 0.0F, 101.0F});
      }
    }
  }
  output->width = output->pointCount();
}

}  // namespace

SanetInference::SanetInference(const fs::path& modelPath, InferenceSettings settings)
    : settings_(std::move(settings)), preprocessor_(settings_), decoder_(settings_),
      session_(modelPath, settings_) {}

RawPointCloud SanetInference::filterToModelRange(const RawPointCloud& cloud) const {
  RawPointCloud output;
  output.sourcePath = cloud.sourcePath;
  output.dimensions = cloud.dimensions;
  output.values.reserve(cloud.values.size());
  const auto& range = settings_.pointCloudRange;
  for (std::size_t index = 0; index < cloud.pointCount(); ++index) {
    const float* point = cloud.point(index);
    if (!std::isfinite(point[0]) || !std::isfinite(point[1]) || !std::isfinite(point[2])) continue;
    if (point[0] < range[0] || point[0] > range[3] || point[1] < range[1] ||
        point[1] > range[4] || point[2] < range[2] || point[2] > range[5]) continue;
    output.values.insert(output.values.end(), point, point + cloud.dimensions);
  }
  return output;
}

OccupancyGrid SanetInference::maskOccupancy(const RawPointCloud& cloud,
                                            OccupancyGrid occupancy) const {
  if (occupancy.semantics.empty()) return occupancy;
  const std::size_t count = static_cast<std::size_t>(occupancy.shape[0]) * occupancy.shape[1] * occupancy.shape[2];
  if (occupancy.semantics.size() != count) throw std::runtime_error("occupancy 元素数与形状不一致");
  occupancy.lidarMask.assign(count, 0U);
  const auto& range = settings_.occupancyRange;
  const std::array<float, 3> interval{
      (range[3] - range[0]) / static_cast<float>(std::max(occupancy.shape[0] - 1, 1)),
      (range[4] - range[1]) / static_cast<float>(std::max(occupancy.shape[1] - 1, 1)),
      (range[5] - range[2]) / static_cast<float>(std::max(occupancy.shape[2] - 1, 1))};
  for (std::size_t pointIndex = 0; pointIndex < cloud.pointCount(); ++pointIndex) {
    const float* point = cloud.point(pointIndex);
    if (!std::isfinite(point[0]) || !std::isfinite(point[1]) || !std::isfinite(point[2])) continue;
    std::array<int, 3> cell{};
    bool valid = true;
    for (int axis = 0; axis < 3; ++axis) {
      const float clipped = std::clamp(point[axis], range[axis], range[axis + 3]);
      cell[axis] = static_cast<int>(std::floor((clipped - range[axis]) / interval[axis]));
      valid = valid && point[axis] >= range[axis] && point[axis] <= range[axis + 3] &&
              cell[axis] >= 0 && cell[axis] < occupancy.shape[axis];
    }
    if (!valid) continue;
    const std::size_t offset = (static_cast<std::size_t>(cell[0]) * occupancy.shape[1] + cell[1]) * occupancy.shape[2] + cell[2];
    occupancy.lidarMask[offset] = 1U;
  }
  for (std::size_t index = 0; index < count; ++index) {
    if (occupancy.lidarMask[index] == 0U) occupancy.semantics[index] = 0U;
  }
  return occupancy;
}

PcdCloud SanetInference::makeSemanticPcd(const RawPointCloud& cloud,
                                         const OccupancyGrid& occupancy,
                                         const std::vector<DetectionBox>& boxes) const {
  PcdCloud output;
  output.sourcePath = cloud.sourcePath;
  output.fields = {{"x", 4, 'F', 1}, {"y", 4, 'F', 1}, {"z", 4, 'F', 1},
                   {"rgb", 4, 'F', 1}, {"r", 1, 'U', 1}, {"g", 1, 'U', 1},
                   {"b", 1, 'U', 1}, {"intensity", 4, 'F', 1}, {"label", 4, 'I', 1}};
  output.values.reserve(cloud.pointCount() * output.fields.size() + boxes.size() * 4096U);
  const auto& range = settings_.occupancyRange;
  const auto& voxelSize = settings_.occupancyVoxelSize;
  for (std::size_t pointIndex = 0; pointIndex < cloud.pointCount(); ++pointIndex) {
    const float* point = cloud.point(pointIndex);
    int label = 0;
    if (!occupancy.semantics.empty()) {
      std::array<int, 3> cell{};
      bool valid = true;
      for (int axis = 0; axis < 3; ++axis) {
        cell[axis] = static_cast<int>(std::floor((point[axis] - range[axis]) / voxelSize[axis]));
        valid = valid && cell[axis] >= 0 && cell[axis] < occupancy.shape[axis];
      }
      if (valid) {
        const std::size_t offset = (static_cast<std::size_t>(cell[0]) * occupancy.shape[1] + cell[1]) * occupancy.shape[2] + cell[2];
        label = occupancy.semantics[offset];
      }
    }
    const auto color = kSemanticPalette[static_cast<std::size_t>(label % static_cast<int>(kSemanticPalette.size()))];
    output.values.insert(output.values.end(), {point[0], point[1], point[2],
                                               packRgb(color[0], color[1], color[2]),
                                               static_cast<float>(color[0]), static_cast<float>(color[1]),
                                               static_cast<float>(color[2]), cloud.dimensions > 3 ? point[3] : 0.0F,
                                               static_cast<float>(label)});
  }
  appendWhiteBoxes(&output, boxes);
  return output;
}

PcdCloud SanetInference::makeOverlayPcd(const RawPointCloud& cloud,
                                        const OccupancyGrid& occupancy,
                                        const std::vector<DetectionBox>& boxes) const {
  PcdCloud output;
  output.sourcePath = cloud.sourcePath;
  output.fields = {{"x", 4, 'F', 1}, {"y", 4, 'F', 1}, {"z", 4, 'F', 1},
                   {"rgb", 4, 'F', 1}, {"r", 1, 'U', 1}, {"g", 1, 'U', 1},
                   {"b", 1, 'U', 1}, {"intensity", 4, 'F', 1}, {"label", 4, 'I', 1}};
  const std::size_t occupiedCount = static_cast<std::size_t>(std::count_if(
      occupancy.semantics.begin(), occupancy.semantics.end(), [](std::uint8_t label) { return label > 0U; }));
  output.values.reserve((cloud.pointCount() + occupiedCount * 14U) * output.fields.size());
  for (std::size_t index = 0; index < cloud.pointCount(); ++index) {
    const float* point = cloud.point(index);
    output.values.insert(output.values.end(), {point[0], point[1], point[2], packRgb(0, 255, 0),
                                               0.0F, 255.0F, 0.0F,
                                               cloud.dimensions > 3 ? point[3] : 0.0F, 0.0F});
  }
  constexpr std::array<std::array<float, 3>, 14> offsets{{
      {{-1,-1,-1}},{{-1,-1,1}},{{-1,1,-1}},{{-1,1,1}},{{1,-1,-1}},{{1,-1,1}},{{1,1,-1}},{{1,1,1}},
      {{-1,0,0}},{{1,0,0}},{{0,-1,0}},{{0,1,0}},{{0,0,-1}},{{0,0,1}}}};
  const auto& range = settings_.occupancyRange;
  const auto& voxel = settings_.occupancyVoxelSize;
  for (int ix = 0; ix < occupancy.shape[0]; ++ix) for (int iy = 0; iy < occupancy.shape[1]; ++iy) {
    for (int iz = 0; iz < occupancy.shape[2]; ++iz) {
      const std::size_t flat = (static_cast<std::size_t>(ix) * occupancy.shape[1] + iy) * occupancy.shape[2] + iz;
      const int label = occupancy.semantics.empty() ? 0 : occupancy.semantics[flat];
      if (label <= 0) continue;
      const std::array<float, 3> center{range[0] + (static_cast<float>(ix) + 0.5F) * voxel[0],
                                        range[1] + (static_cast<float>(iy) + 0.5F) * voxel[1],
                                        range[2] + (static_cast<float>(iz) + 0.5F) * voxel[2]};
      const auto color = kOccupancyPalette[static_cast<std::size_t>(label % static_cast<int>(kOccupancyPalette.size()))];
      for (const auto& offset : offsets) {
        output.values.insert(output.values.end(), {
            center[0] + offset[0] * voxel[0] * 0.5F,
            center[1] + offset[1] * voxel[1] * 0.5F,
            center[2] + offset[2] * voxel[2] * 0.5F,
            packRgb(color[0], color[1], color[2]), static_cast<float>(color[0]),
            static_cast<float>(color[1]), static_cast<float>(color[2]), 0.0F, static_cast<float>(label)});
      }
    }
  }
  appendWhiteBoxes(&output, boxes);
  return output;
}

QImage SanetInference::makeBevImage(const InferenceResult& result) const {
  constexpr int width = 1500, height = 1000;
  constexpr float minimumX = -50.0F, maximumX = 100.0F, minimumY = -50.0F, maximumY = 50.0F;
  QImage image(width, height, QImage::Format_RGB888);
  image.fill(Qt::white);
  QPainter painter(&image);
  painter.setRenderHint(QPainter::Antialiasing, true);
  const auto pixel = [](float x, float y) {
    return QPointF((x - minimumX) / (maximumX - minimumX) * width,
                   height - (y - minimumY) / (maximumY - minimumY) * height);
  };
  painter.setPen(QPen(QColor(100, 100, 100, 100), 1.0));
  const std::size_t stride = std::max<std::size_t>(1U, result.pointsInRange.pointCount() / 250'000U);
  for (std::size_t index = 0; index < result.pointsInRange.pointCount(); index += stride) {
    const float* point = result.pointsInRange.point(index);
    if (point[0] >= minimumX && point[0] <= maximumX && point[1] >= minimumY && point[1] <= maximumY)
      painter.drawPoint(pixel(point[0], point[1]));
  }
  if (!result.occupancy.semantics.empty()) {
    for (int ix = 0; ix < result.occupancy.shape[0]; ++ix) for (int iy = 0; iy < result.occupancy.shape[1]; ++iy) {
      int label = 0;
      for (int iz = 0; iz < result.occupancy.shape[2]; ++iz) {
        const std::size_t flat = (static_cast<std::size_t>(ix) * result.occupancy.shape[1] + iy) * result.occupancy.shape[2] + iz;
        label = std::max(label, static_cast<int>(result.occupancy.semantics[flat]));
      }
      if (label == 0) continue;
      const auto color = kOccupancyPalette[static_cast<std::size_t>(label % static_cast<int>(kOccupancyPalette.size()))];
      QColor fill(color[0], color[1], color[2], 165);
      painter.fillRect(QRectF(pixel(settings_.occupancyRange[0] + ix * settings_.occupancyVoxelSize[0],
                                      settings_.occupancyRange[1] + (iy + 1) * settings_.occupancyVoxelSize[1]),
                              pixel(settings_.occupancyRange[0] + (ix + 1) * settings_.occupancyVoxelSize[0],
                                      settings_.occupancyRange[1] + iy * settings_.occupancyVoxelSize[1])), fill);
    }
  }
  const bool canDrawText = qobject_cast<QGuiApplication*>(QCoreApplication::instance()) != nullptr;
  if (canDrawText) painter.setFont(QFont(QStringLiteral("Noto Sans CJK SC"), 12));
  for (const DetectionBox& box : result.detections) {
    const auto corners = boxCorners(box);
    QPolygonF polygon;
    for (const int corner : {0, 3, 7, 4, 0}) polygon << pixel(corners[corner][0], corners[corner][1]);
    painter.setPen(QPen(QColor(255, 130, 0), 3.0));
    painter.drawPolyline(polygon);
    painter.setPen(QPen(Qt::blue, 2.0));
    painter.drawLine(pixel(box.bottomCenter[0], box.bottomCenter[1]),
                     pixel(box.bottomCenter[0] + std::cos(box.yaw) * box.size[0] * 0.5F,
                           box.bottomCenter[1] + std::sin(box.yaw) * box.size[0] * 0.5F));
    if (canDrawText) {
      painter.setPen(Qt::black);
      painter.drawText(pixel(box.bottomCenter[0], box.bottomCenter[1]),
                       QStringLiteral("%1 %2").arg(QString::fromStdString(box.category)).arg(box.score, 0, 'f', 2));
    }
  }
  return image;
}

InferenceResult SanetInference::infer(const fs::path& pointCloudPath) const {
  RawPointCloud raw = PointCloudIO::readBin(pointCloudPath, settings_.loadDim);
  PillarBatch pillars = preprocessor_.build(raw);
  OnnxOutputs outputs = session_.run(pillars);
  InferenceResult result;
  result.boundaryAdjustedPoints = pillars.boundaryAdjustedPoints;
  result.pointsInRange = filterToModelRange(raw);
  result.detections = decoder_.decode(outputs.detectionTensors);
  result.detections.erase(std::remove_if(result.detections.begin(), result.detections.end(), [&](const DetectionBox& box) {
    const auto& range = settings_.postCenterRange;
    return box.score < settings_.scoreThreshold || box.bottomCenter[0] < range[0] || box.bottomCenter[0] > range[3] ||
           box.bottomCenter[1] < range[1] || box.bottomCenter[1] > range[4];
  }), result.detections.end());
  const OccupancyGrid rawOccupancy = outputs.occupancy;
  result.occupancy = maskOccupancy(result.pointsInRange, std::move(outputs.occupancy));
  // 与 Python 保持一致：NPZ 保存 lidar mask 后的语义；语义 PCD 则用未 mask
  // 的网络 OCC 为每个原始点查标签，避免把同一体素内未命中 mask 单元的点置 0。
  if (settings_.saveSemanticPcd) {
    result.semanticCloud = settings_.pcdOverlayMode
                               ? makeOverlayPcd(result.pointsInRange, result.occupancy, result.detections)
                               : makeSemanticPcd(result.pointsInRange, rawOccupancy, result.detections);
  }
  return result;
}

void SanetInference::save(const InferenceResult& result, const fs::path& frameOutputDirectory,
                          const std::string& token) const {
  QString error;
  if (settings_.saveDetections) {
    const fs::path detDirectory = frameOutputDirectory / "det";
    if (!PointCloudIO::writeBin(detDirectory / (token + ".bin"), result.pointsInRange, &error) ||
        !PointCloudIO::writeDetections(detDirectory / (token + ".json"), result.detections,
                                       QString::fromStdString(token), &error)) {
      throw std::runtime_error(error.toStdString());
    }
  }
  if (settings_.saveOccupancy && !result.occupancy.semantics.empty()) {
    std::vector<std::uint8_t> emptyMask;
    std::vector<NpyArrayView> arrays{
        {"semantics", "|u1", {static_cast<std::size_t>(result.occupancy.shape[0]),
                                static_cast<std::size_t>(result.occupancy.shape[1]),
                                static_cast<std::size_t>(result.occupancy.shape[2])},
         result.occupancy.semantics.data(), result.occupancy.semantics.size()},
        {"mask_lidar", "|b1", {static_cast<std::size_t>(result.occupancy.shape[0]),
                                 static_cast<std::size_t>(result.occupancy.shape[1]),
                                 static_cast<std::size_t>(result.occupancy.shape[2])},
         result.occupancy.lidarMask.data(), result.occupancy.lidarMask.size()},
        {"mask_camera", "|b1", {0U}, emptyMask.data(), 0U}};
    if (!result.occupancy.confidence.empty()) {
      arrays.push_back({"occ_score", "<f4", {static_cast<std::size_t>(result.occupancy.shape[0]),
                                               static_cast<std::size_t>(result.occupancy.shape[1]),
                                               static_cast<std::size_t>(result.occupancy.shape[2])},
                        result.occupancy.confidence.data(), result.occupancy.confidence.size() * sizeof(float)});
    }
    if (!PointCloudIO::writeNpz(frameOutputDirectory / "occ" / (token + ".npz"), arrays, &error)) {
      throw std::runtime_error(error.toStdString());
    }
  }
  if (settings_.saveSemanticPcd && !result.semanticCloud.fields.empty() &&
      !PointCloudIO::writePcdAscii(frameOutputDirectory / "pcd" / (token + ".pcd"), result.semanticCloud, &error)) {
    throw std::runtime_error(error.toStdString());
  }
  if (settings_.savePng) {
    fs::create_directories(frameOutputDirectory);
    if (!makeBevImage(result).save(QString::fromStdString((frameOutputDirectory / (token + ".png")).string()), "PNG"))
      throw std::runtime_error("BEV PNG 保存失败: " + (frameOutputDirectory / (token + ".png")).string());
  }
}

FramePreview SanetInference::makePreview(const InferenceResult& result, std::size_t maximumPoints) const {
  FramePreview preview;
  preview.kind = PreviewKind::Inference;
  preview.title = QString::fromStdString(result.pointsInRange.sourcePath.filename().string());
  preview.beforePath = result.pointsInRange.sourcePath;
  preview.boxes = result.detections;
  const std::size_t rawStride = std::max<std::size_t>(1U, result.pointsInRange.pointCount() /
      std::max<std::size_t>(maximumPoints, 1U));
  const auto [minimumIntensity, maximumIntensity] = intensityMinMaxRange(result.pointsInRange);
  for (std::size_t index = 0; index < result.pointsInRange.pointCount(); index += rawStride) {
    const float* point = result.pointsInRange.point(index);
    const QRgb color = result.pointsInRange.dimensions > 3
                          ? intensityRedYellowColor(point[3], minimumIntensity, maximumIntensity)
                          : qRgb(170, 170, 170);
    preview.before.push_back({QVector3D(point[0], point[1], point[2]), color});
  }
  const std::size_t stride = std::max<std::size_t>(1U, result.semanticCloud.pointCount() / std::max<std::size_t>(maximumPoints, 1U));
  const int x = result.semanticCloud.fieldIndex("x"), y = result.semanticCloud.fieldIndex("y"), z = result.semanticCloud.fieldIndex("z");
  const int r = result.semanticCloud.fieldIndex("r"), g = result.semanticCloud.fieldIndex("g"), b = result.semanticCloud.fieldIndex("b");
  if (x >= 0 && y >= 0 && z >= 0) {
    for (std::size_t index = 0; index < result.semanticCloud.pointCount(); index += stride) {
      const float* point = result.semanticCloud.point(index);
      preview.after.push_back({QVector3D(point[x], point[y], point[z]),
                               qRgb(r >= 0 ? static_cast<int>(point[r]) : 180,
                                    g >= 0 ? static_cast<int>(point[g]) : 180,
                                    b >= 0 ? static_cast<int>(point[b]) : 180)});
    }
  }
  return preview;
}

}  // namespace groundextractor
