#include "groundextractor/inference/centerpoint_decoder.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace groundextractor {
namespace {

constexpr float kModelScoreThreshold = 0.1F;

struct Candidate {
  float score;
  int category;
  int y;
  int x;
};

const TensorData& requireTensor(const TensorMap& outputs, const std::string& name,
                                int channels) {
  const auto iterator = outputs.find(name);
  if (iterator == outputs.end()) throw std::runtime_error("ONNX 缺少检测输出: " + name);
  const TensorData& tensor = iterator->second;
  if (tensor.shape.size() != 4U || tensor.shape[0] != 1 || tensor.shape[1] != channels) {
    throw std::runtime_error("ONNX 输出形状不符合 CenterHead 契约: " + name);
  }
  const std::size_t expected = static_cast<std::size_t>(tensor.shape[0] * tensor.shape[1] *
                                                        tensor.shape[2] * tensor.shape[3]);
  if (tensor.values.size() != expected) throw std::runtime_error("ONNX 输出数据长度错误: " + name);
  return tensor;
}

float at(const TensorData& tensor, int channel, int y, int x) {
  const std::size_t height = static_cast<std::size_t>(tensor.shape[2]);
  const std::size_t width = static_cast<std::size_t>(tensor.shape[3]);
  return tensor.values[(static_cast<std::size_t>(channel) * height + static_cast<std::size_t>(y)) * width +
                       static_cast<std::size_t>(x)];
}

struct Point2 {
  float x;
  float y;
};

std::array<Point2, 4> rectangle(const DetectionBox& box) {
  const float halfX = box.size[0] * 0.5F;
  const float halfY = box.size[1] * 0.5F;
  const float cosine = std::cos(box.yaw);
  const float sine = std::sin(box.yaw);
  const std::array<Point2, 4> local{{{-halfX, -halfY}, {halfX, -halfY},
                                     {halfX, halfY}, {-halfX, halfY}}};
  std::array<Point2, 4> world{};
  for (std::size_t index = 0; index < local.size(); ++index) {
    world[index] = {local[index].x * cosine - local[index].y * sine + box.bottomCenter[0],
                    local[index].x * sine + local[index].y * cosine + box.bottomCenter[1]};
  }
  return world;
}

float cross(const Point2& a, const Point2& b, const Point2& c) {
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

Point2 intersection(const Point2& a, const Point2& b, const Point2& c, const Point2& d) {
  const float abX = b.x - a.x;
  const float abY = b.y - a.y;
  const float cdX = d.x - c.x;
  const float cdY = d.y - c.y;
  const float denominator = abX * cdY - abY * cdX;
  if (std::abs(denominator) < 1e-8F) return b;
  const float t = ((c.x - a.x) * cdY - (c.y - a.y) * cdX) / denominator;
  return {a.x + t * abX, a.y + t * abY};
}

std::vector<Point2> clipPolygon(std::vector<Point2> subject, const std::array<Point2, 4>& clip) {
  for (std::size_t edge = 0; edge < clip.size() && !subject.empty(); ++edge) {
    const Point2 clipStart = clip[edge];
    const Point2 clipEnd = clip[(edge + 1U) % clip.size()];
    std::vector<Point2> output;
    Point2 previous = subject.back();
    bool previousInside = cross(clipStart, clipEnd, previous) >= -1e-6F;
    for (const Point2 current : subject) {
      const bool currentInside = cross(clipStart, clipEnd, current) >= -1e-6F;
      if (currentInside != previousInside) output.push_back(intersection(previous, current, clipStart, clipEnd));
      if (currentInside) output.push_back(current);
      previous = current;
      previousInside = currentInside;
    }
    subject = std::move(output);
  }
  return subject;
}

float polygonArea(const std::vector<Point2>& polygon) {
  if (polygon.size() < 3U) return 0.0F;
  double area = 0.0;
  for (std::size_t index = 0; index < polygon.size(); ++index) {
    const Point2& current = polygon[index];
    const Point2& next = polygon[(index + 1U) % polygon.size()];
    area += static_cast<double>(current.x) * next.y - static_cast<double>(current.y) * next.x;
  }
  return static_cast<float>(std::abs(area) * 0.5);
}

}  // namespace

CenterPointDecoder::CenterPointDecoder(InferenceSettings settings) : settings_(std::move(settings)) {}

const std::vector<std::string>& CenterPointDecoder::classNames() {
  static const std::vector<std::string> names{
      "car", "truck", "cyclist", "pedestrian", "cone", "unknown",
      "excavator_head", "excavator_body", "mining_truck", "stone", "warning_signs"};
  return names;
}

const std::vector<std::vector<std::string>>& CenterPointDecoder::taskClasses() {
  static const std::vector<std::vector<std::string>> tasks{
      {"car"}, {"truck"}, {"cyclist"}, {"pedestrian", "cone"}, {"unknown"},
      {"excavator_head"}, {"excavator_body"}, {"mining_truck"}, {"stone"}, {"warning_signs"}};
  return tasks;
}

std::vector<DetectionBox> CenterPointDecoder::decode(const TensorMap& outputs) const {
  std::vector<DetectionBox> boxes;
  int labelOffset = 0;
  for (int taskId = 0; taskId < static_cast<int>(taskClasses().size()); ++taskId) {
    std::vector<DetectionBox> taskBoxes = decodeTask(outputs, taskId, labelOffset);
    boxes.insert(boxes.end(), std::make_move_iterator(taskBoxes.begin()), std::make_move_iterator(taskBoxes.end()));
    labelOffset += static_cast<int>(taskClasses()[static_cast<std::size_t>(taskId)].size());
  }
  return boxes;
}

std::vector<DetectionBox> CenterPointDecoder::decodeTask(const TensorMap& outputs, int taskId,
                                                         int labelOffset) const {
  const std::string suffix = "_" + std::to_string(taskId);
  const int categories = static_cast<int>(taskClasses()[static_cast<std::size_t>(taskId)].size());
  const TensorData& heatmap = requireTensor(outputs, "heatmap" + suffix, categories);
  const TensorData& reg = requireTensor(outputs, "reg" + suffix, 2);
  const TensorData& heightTensor = requireTensor(outputs, "height" + suffix, 1);
  const TensorData& dimensions = requireTensor(outputs, "dim" + suffix, 3);
  const TensorData& rotation = requireTensor(outputs, "rot" + suffix, 2);
  const TensorData& velocity = requireTensor(outputs, "vel" + suffix, 2);
  const int height = static_cast<int>(heatmap.shape[2]);
  const int width = static_cast<int>(heatmap.shape[3]);

  std::vector<Candidate> candidates;
  candidates.reserve(static_cast<std::size_t>(categories * height * width));
  for (int category = 0; category < categories; ++category) {
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        const float raw = at(heatmap, category, y, x);
        const float score = 1.0F / (1.0F + std::exp(-raw));
        candidates.push_back({score, category, y, x});
      }
    }
  }
  const std::size_t keepCount = std::min<std::size_t>(500U, candidates.size());
  std::partial_sort(candidates.begin(), candidates.begin() + static_cast<std::ptrdiff_t>(keepCount),
                    candidates.end(), [](const Candidate& left, const Candidate& right) {
                      return left.score > right.score;
                    });
  candidates.resize(keepCount);

  std::vector<DetectionBox> decoded;
  decoded.reserve(candidates.size());
  for (const Candidate& candidate : candidates) {
    if (!(candidate.score > kModelScoreThreshold)) continue;
    DetectionBox box;
    const float xGrid = static_cast<float>(candidate.x) + at(reg, 0, candidate.y, candidate.x);
    const float yGrid = static_cast<float>(candidate.y) + at(reg, 1, candidate.y, candidate.x);
    box.bottomCenter[0] = xGrid * settings_.outputSizeFactor * settings_.voxelSize[0] + settings_.pointCloudRange[0];
    box.bottomCenter[1] = yGrid * settings_.outputSizeFactor * settings_.voxelSize[1] + settings_.pointCloudRange[1];
    box.bottomCenter[2] = at(heightTensor, 0, candidate.y, candidate.x);  // NMS 前暂存几何中心 Z。
    for (int axis = 0; axis < 3; ++axis) box.size[axis] = std::exp(at(dimensions, axis, candidate.y, candidate.x));
    box.yaw = std::atan2(at(rotation, 0, candidate.y, candidate.x),
                         at(rotation, 1, candidate.y, candidate.x));
    box.velocity = {at(velocity, 0, candidate.y, candidate.x), at(velocity, 1, candidate.y, candidate.x)};
    box.score = candidate.score;
    box.label = labelOffset + candidate.category;
    box.category = classNames().at(static_cast<std::size_t>(box.label));
    const auto& range = settings_.postCenterRange;
    if (box.bottomCenter[0] < range[0] || box.bottomCenter[0] > range[3] ||
        box.bottomCenter[1] < range[1] || box.bottomCenter[1] > range[4] ||
        box.bottomCenter[2] < range[2] || box.bottomCenter[2] > range[5]) {
      continue;
    }
    decoded.push_back(box);
  }
  decoded = rotatedNms(std::move(decoded));
  for (DetectionBox& box : decoded) box.bottomCenter[2] -= box.size[2] * 0.5F;
  return decoded;
}

float CenterPointDecoder::rotatedIou(const DetectionBox& left, const DetectionBox& right) {
  if (left.size[0] <= 0.0F || left.size[1] <= 0.0F || right.size[0] <= 0.0F || right.size[1] <= 0.0F) return 0.0F;
  const auto leftCorners = rectangle(left);
  const auto rightCorners = rectangle(right);
  const std::vector<Point2> subject(leftCorners.begin(), leftCorners.end());
  const float intersectionArea = polygonArea(clipPolygon(subject, rightCorners));
  const float unionArea = left.size[0] * left.size[1] + right.size[0] * right.size[1] - intersectionArea;
  return unionArea > 0.0F ? intersectionArea / unionArea : 0.0F;
}

std::vector<DetectionBox> CenterPointDecoder::rotatedNms(std::vector<DetectionBox> boxes) const {
  std::sort(boxes.begin(), boxes.end(), [](const DetectionBox& left, const DetectionBox& right) {
    return left.score > right.score;
  });
  if (boxes.size() > static_cast<std::size_t>(settings_.nmsPreMax)) boxes.resize(static_cast<std::size_t>(settings_.nmsPreMax));
  std::vector<DetectionBox> kept;
  kept.reserve(std::min<std::size_t>(boxes.size(), static_cast<std::size_t>(settings_.nmsPostMax)));
  std::vector<bool> suppressed(boxes.size(), false);
  for (std::size_t index = 0; index < boxes.size(); ++index) {
    if (suppressed[index]) continue;
    kept.push_back(boxes[index]);
    if (kept.size() >= static_cast<std::size_t>(settings_.nmsPostMax)) break;
    for (std::size_t other = index + 1U; other < boxes.size(); ++other) {
      if (!suppressed[other] && rotatedIou(boxes[index], boxes[other]) > settings_.nmsIouThreshold) {
        suppressed[other] = true;
      }
    }
  }
  return kept;
}

}  // namespace groundextractor
