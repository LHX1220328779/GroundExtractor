#pragma once

#include "groundextractor/core/settings.hpp"
#include "groundextractor/core/types.hpp"

#include <map>

namespace groundextractor {

struct TensorData {
  std::vector<std::int64_t> shape;
  std::vector<float> values;
};

using TensorMap = std::map<std::string, TensorData>;

class CenterPointDecoder {
 public:
  explicit CenterPointDecoder(InferenceSettings settings);

  [[nodiscard]] std::vector<DetectionBox> decode(const TensorMap& outputs) const;
  [[nodiscard]] static float rotatedIou(const DetectionBox& left, const DetectionBox& right);

  static const std::vector<std::string>& classNames();
  static const std::vector<std::vector<std::string>>& taskClasses();

 private:
  std::vector<DetectionBox> decodeTask(const TensorMap& outputs, int taskId,
                                       int labelOffset) const;
  std::vector<DetectionBox> rotatedNms(std::vector<DetectionBox> boxes) const;

  InferenceSettings settings_;
};

}  // namespace groundextractor
