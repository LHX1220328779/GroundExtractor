#include "groundextractor/inference/onnx_session.hpp"

#if GROUNDEXTRACTOR_HAS_ONNXRUNTIME
#include <onnxruntime_cxx_api.h>
#endif

#include <algorithm>
#include <cctype>
#include <cstring>
#include <stdexcept>

namespace groundextractor {
namespace {

std::string lowercase(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
  return value;
}

bool contains(const std::vector<std::string>& values, const std::string& target) {
  return std::find(values.begin(), values.end(), target) != values.end();
}

}  // namespace

#if GROUNDEXTRACTOR_HAS_ONNXRUNTIME
class OnnxSession::Impl {
 public:
  Impl(const fs::path& modelPath, const InferenceSettings& settings)
      : env(ORT_LOGGING_LEVEL_WARNING, "groundextractor"), allocator(), settings(settings) {
    options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    options.SetExecutionMode(settings.parallelExecution ? ExecutionMode::ORT_PARALLEL
                                                        : ExecutionMode::ORT_SEQUENTIAL);
    if (settings.cpuThreads > 0) options.SetIntraOpNumThreads(settings.cpuThreads);
    if (settings.interOpThreads > 0) options.SetInterOpNumThreads(settings.interOpThreads);

    // const std::size_t hardwareConcurrency = std::max<std::size_t>(std::thread::hardware_concurrency(), 1U);
    // const int intraOp = settings.cpuThreads > 0 ? settings.cpuThreads : static_cast<int>(hardwareConcurrency);
    // const int interOp = settings.interOpThreads > 0 ? settings.interOpThreads : std::min(static_cast<int>(hardwareConcurrency / 2), 4);
    // options.SetIntraOpNumThreads(intraOp);
    // options.SetInterOpNumThreads(interOp);
    // options.SetExecutionMode(ExecutionMode::ORT_PARALLEL);

    const std::vector<std::string> providers = Ort::GetAvailableProviders();
    if (settings.backend == DeviceBackend::Gpu) {
      if (!contains(providers, "CUDAExecutionProvider")) {
        throw std::runtime_error("已手动选择 GPU，但当前 ONNX Runtime 不含 CUDAExecutionProvider；请安装 GPU 版运行库或改回 CPU。");
      }
      OrtCUDAProviderOptions cudaOptions{};
      cudaOptions.device_id = 0;
      options.AppendExecutionProvider_CUDA(cudaOptions);
    }
    session = std::make_unique<Ort::Session>(env, modelPath.c_str(), options);

    const std::size_t inputCount = session->GetInputCount();
    for (std::size_t index = 0; index < inputCount; ++index) {
      auto name = session->GetInputNameAllocated(index, allocator);
      inputNames.emplace_back(name.get());
    }
    const std::size_t outputCount = session->GetOutputCount();
    for (std::size_t index = 0; index < outputCount; ++index) {
      auto name = session->GetOutputNameAllocated(index, allocator);
      outputNames.emplace_back(name.get());
    }
    activeProviders = settings.backend == DeviceBackend::Gpu
                          ? std::vector<std::string>{"CUDAExecutionProvider", "CPUExecutionProvider"}
                          : std::vector<std::string>{"CPUExecutionProvider"};
  }

  Ort::Env env;
  Ort::SessionOptions options;
  Ort::AllocatorWithDefaultOptions allocator;
  InferenceSettings settings;
  std::unique_ptr<Ort::Session> session;
  std::vector<std::string> inputNames;
  std::vector<std::string> outputNames;
  std::vector<std::string> activeProviders;
};
#else
class OnnxSession::Impl {};
#endif

OnnxSession::OnnxSession(const fs::path& modelPath, const InferenceSettings& settings) {
#if GROUNDEXTRACTOR_HAS_ONNXRUNTIME
  impl_ = std::make_unique<Impl>(modelPath, settings);
#else
  (void)modelPath;
  (void)settings;
  throw std::runtime_error("构建时未启用 ONNX Runtime");
#endif
}

OnnxSession::~OnnxSession() = default;
OnnxSession::OnnxSession(OnnxSession&&) noexcept = default;
OnnxSession& OnnxSession::operator=(OnnxSession&&) noexcept = default;

OnnxOutputs OnnxSession::run(const PillarBatch& input) const {
#if GROUNDEXTRACTOR_HAS_ONNXRUNTIME
  if (!impl_ || !impl_->session) throw std::runtime_error("ONNX 会话未初始化");
  if (input.spatialSize <= 0)
    throw std::invalid_argument("PointPillars 空间网格大小无效");
  for (int index = 0; index < input.validPillars; ++index) {
    const std::int64_t value = input.indices[static_cast<std::size_t>(index)];
    if (value < 0 || value >= input.spatialSize) {
      throw std::runtime_error("PointPillars 索引越界: " + std::to_string(value) +
                               "，合法范围 [0," + std::to_string(input.spatialSize - 1) + "]");
    }
  }
  Ort::MemoryInfo memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  const std::array<std::int64_t, 4> featureShape{
      input.maxVoxels, input.featureChannels, 1, input.maxPoints};
  const std::array<std::int64_t, 1> vectorShape{input.maxVoxels};
  std::vector<Ort::Value> values;
  values.reserve(impl_->inputNames.size());
  std::vector<const char*> inputNamePointers;
  inputNamePointers.reserve(impl_->inputNames.size());
  for (const std::string& name : impl_->inputNames) {
    inputNamePointers.push_back(name.c_str());
    const std::string normalized = lowercase(name);
    if (normalized.find("feature") != std::string::npos) {
      values.push_back(Ort::Value::CreateTensor<float>(
          memory, const_cast<float*>(input.features.data()), input.features.size(),
          featureShape.data(), featureShape.size()));
    } else if (normalized.find("num") != std::string::npos) {
      values.push_back(Ort::Value::CreateTensor<std::int32_t>(
          memory, const_cast<std::int32_t*>(input.numPoints.data()), input.numPoints.size(),
          vectorShape.data(), vectorShape.size()));
    } else if (normalized.find("coor") != std::string::npos || normalized.find("indice") != std::string::npos ||
               normalized.find("index") != std::string::npos) {
      values.push_back(Ort::Value::CreateTensor<std::int64_t>(
          memory, const_cast<std::int64_t*>(input.indices.data()), input.indices.size(),
          vectorShape.data(), vectorShape.size()));
    } else {
      throw std::runtime_error("无法映射 ONNX 输入名: " + name);
    }
  }
  std::vector<const char*> outputNamePointers;
  outputNamePointers.reserve(impl_->outputNames.size());
  for (const std::string& name : impl_->outputNames) outputNamePointers.push_back(name.c_str());
  std::vector<Ort::Value> outputs = impl_->session->Run(
      Ort::RunOptions{nullptr}, inputNamePointers.data(), values.data(), values.size(),
      outputNamePointers.data(), outputNamePointers.size());

  OnnxOutputs result;
  for (std::size_t index = 0; index < outputs.size(); ++index) {
    const std::string& name = impl_->outputNames[index];
    Ort::Value& output = outputs[index];
    const auto info = output.GetTensorTypeAndShapeInfo();
    const std::vector<std::int64_t> shape = info.GetShape();
    const std::size_t count = info.GetElementCount();
    if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
      throw std::runtime_error("当前仅支持 float32 ONNX 输出: " + name);
    }
    const float* data = output.GetTensorData<float>();
    if (name == "occupancy") {
      if (shape.size() != 4U || shape[0] != 1) throw std::runtime_error("occupancy 输出必须为 [1,X,Y,Z]");
      result.occupancy.shape = {static_cast<int>(shape[1]), static_cast<int>(shape[2]), static_cast<int>(shape[3])};
      result.occupancy.semantics.resize(count);
      std::transform(data, data + count, result.occupancy.semantics.begin(), [](float value) {
        return static_cast<std::uint8_t>(std::clamp(std::lround(value), 0L, 255L));
      });
    } else if (name == "occupancy_score" || name == "occ_score" || name == "occupancy_confidence" ||
               name == "occ_confidence") {
      result.occupancy.confidence.assign(data, data + count);
    } else {
      result.detectionTensors.emplace(name, TensorData{shape, std::vector<float>(data, data + count)});
    }
  }
  return result;
#else
  (void)input;
  throw std::runtime_error("构建时未启用 ONNX Runtime");
#endif
}

std::vector<std::string> OnnxSession::inputNames() const {
#if GROUNDEXTRACTOR_HAS_ONNXRUNTIME
  return impl_ ? impl_->inputNames : std::vector<std::string>{};
#else
  return {};
#endif
}

std::vector<std::string> OnnxSession::outputNames() const {
#if GROUNDEXTRACTOR_HAS_ONNXRUNTIME
  return impl_ ? impl_->outputNames : std::vector<std::string>{};
#else
  return {};
#endif
}

std::vector<std::string> OnnxSession::activeProviders() const {
#if GROUNDEXTRACTOR_HAS_ONNXRUNTIME
  return impl_ ? impl_->activeProviders : std::vector<std::string>{};
#else
  return {};
#endif
}

std::vector<std::string> OnnxSession::availableProviders() {
#if GROUNDEXTRACTOR_HAS_ONNXRUNTIME
  return Ort::GetAvailableProviders();
#else
  return {};
#endif
}

bool OnnxSession::gpuAvailable() {
  return contains(availableProviders(), "CUDAExecutionProvider");
}

}  // namespace groundextractor
