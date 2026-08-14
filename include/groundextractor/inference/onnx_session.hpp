#pragma once

#include "groundextractor/core/settings.hpp"
#include "groundextractor/inference/centerpoint_decoder.hpp"
#include "groundextractor/inference/pillar_preprocessor.hpp"

#include <memory>

namespace groundextractor {

struct OnnxOutputs {
  TensorMap detectionTensors;
  OccupancyGrid occupancy;
};

class OnnxSession {
 public:
  OnnxSession(const fs::path& modelPath, const InferenceSettings& settings);
  ~OnnxSession();
  OnnxSession(OnnxSession&&) noexcept;
  OnnxSession& operator=(OnnxSession&&) noexcept;
  OnnxSession(const OnnxSession&) = delete;
  OnnxSession& operator=(const OnnxSession&) = delete;

  [[nodiscard]] OnnxOutputs run(const PillarBatch& input) const;
  [[nodiscard]] std::vector<std::string> inputNames() const;
  [[nodiscard]] std::vector<std::string> outputNames() const;
  [[nodiscard]] std::vector<std::string> activeProviders() const;
  [[nodiscard]] static std::vector<std::string> availableProviders();
  [[nodiscard]] static bool gpuAvailable();

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace groundextractor
