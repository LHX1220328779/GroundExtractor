#include "groundextractor/dataset/hb_dataset_processor.hpp"
#include "groundextractor/inference/sanet_inference.hpp"
#include "groundextractor/postprocess/ground_refiner.hpp"
#include "groundextractor/postprocess/scene_merger.hpp"

#include <QCoreApplication>
#include <QCommandLineParser>

#include <chrono>
#include <iostream>

int main(int argc, char* argv[]) {
  QCoreApplication application(argc, argv);
  QCommandLineParser parser;
  parser.setApplicationDescription(QStringLiteral("GroundExtractor 无界面验证/批处理入口"));
  parser.addHelpOption();
  parser.addOptions({
      {{"r", "mode"}, QStringLiteral("运行模式：dataset/infer/refine/merge"), QStringLiteral("mode"), QStringLiteral("infer")},
      {{"m", "model"}, QStringLiteral("ONNX 模型路径"), QStringLiteral("onnx")},
      {{"i", "input"}, QStringLiteral("单帧 BIN 路径"), QStringLiteral("bin")},
      {{"o", "output"}, QStringLiteral("输出场景目录"), QStringLiteral("directory")},
      {{"t", "threads"}, QStringLiteral("CPU 线程数；不传时读取 config.yaml"), QStringLiteral("count")},
      {{"p", "pose"}, QStringLiteral("merge 模式的 pose.json"), QStringLiteral("json")},
      {{"c", "calibration"}, QStringLiteral("dataset 模式的标定根目录"), QStringLiteral("directory")},
      {QStringLiteral("lidar-后轴中心-calibration"), QStringLiteral("dataset 模式的 lidar-后轴中心 标定目录"), QStringLiteral("directory")},
      {QStringLiteral("green-voxel"), QStringLiteral("合图内存绿色降采样尺寸；不传时读取 config.yaml"), QStringLiteral("meter")},
      {QStringLiteral("red-voxel"), QStringLiteral("合图内存红色降采样尺寸；不传时读取 config.yaml"), QStringLiteral("meter")},
      {QStringLiteral("overlay"), QStringLiteral("infer 保存 OCC 立方体叠加 PCD")},
      {QStringLiteral("png"), QStringLiteral("infer 保存 BEV PNG")},
      {QStringLiteral("no-cameras"), QStringLiteral("dataset 不复制相机，仅生成点云数据集")},
      {QStringLiteral("gpu"), QStringLiteral("显式使用 GPU；默认始终为 CPU")},
  });
  parser.process(application);
  const QString mode = parser.value(QStringLiteral("mode"));
  if (parser.value(QStringLiteral("input")).isEmpty() || parser.value(QStringLiteral("output")).isEmpty() ||
      (mode == QStringLiteral("infer") && parser.value(QStringLiteral("model")).isEmpty()) ||
      (mode == QStringLiteral("merge") && parser.value(QStringLiteral("pose")).isEmpty()) ||
      (mode == QStringLiteral("dataset") && parser.value(QStringLiteral("calibration")).isEmpty())) {
    parser.showHelp(2);
  }
  try {
    const std::filesystem::path input = parser.value(QStringLiteral("input")).toStdString();
    const std::filesystem::path output = parser.value(QStringLiteral("output")).toStdString();
    const auto start = std::chrono::steady_clock::now();
    if (mode == QStringLiteral("dataset")) {
      groundextractor::DatasetSettings datasetSettings = groundextractor::SettingsCodec::defaults().dataset;
      if (parser.isSet(QStringLiteral("no-cameras"))) datasetSettings.copyCameras = false;
      const groundextractor::InputItem item{input, {}, std::filesystem::is_directory(input)};
      const std::vector<groundextractor::BagDescriptor> bags =
          groundextractor::HbDatasetProcessor::discoverBags({item});
      if (bags.empty()) throw std::runtime_error("输入中没有发现 .bag 目录");
      groundextractor::HbDatasetProcessor processor;
      groundextractor::CancellationToken cancellation;
      groundextractor::DatasetCallbacks callbacks;
      callbacks.log = [](const QString& message) { std::cout << message.toStdString() << '\n'; };
      for (const auto& bag : bags) {
        processor.process(bag, output, parser.value(QStringLiteral("calibration")).toStdString(),
                          parser.value(QStringLiteral("lidar-后轴中心-calibration")).toStdString(),
                          datasetSettings, cancellation, callbacks);
      }
      std::cout << "bags=" << bags.size() << '\n';
    } else if (mode == QStringLiteral("infer")) {
      groundextractor::InferenceSettings settings = groundextractor::SettingsCodec::defaults().inference;
      settings.backend = parser.isSet(QStringLiteral("gpu")) ? groundextractor::DeviceBackend::Gpu
                                                              : groundextractor::DeviceBackend::Cpu;
      if (parser.isSet(QStringLiteral("threads")))
        settings.cpuThreads = parser.value(QStringLiteral("threads")).toInt();
      if (parser.isSet(QStringLiteral("overlay"))) settings.pcdOverlayMode = true;
      if (parser.isSet(QStringLiteral("png"))) settings.savePng = true;
      const std::filesystem::path model = parser.value(QStringLiteral("model")).toStdString();
      groundextractor::SanetInference inference(model, settings);
      groundextractor::InferenceResult result = inference.infer(input);
      inference.save(result, output, input.stem().string());
      const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      std::cout << "points=" << result.pointsInRange.pointCount()
                << " pillars_model=" << settings.maxVoxels << " detections=" << result.detections.size()
                << " occupancy=" << result.occupancy.semantics.size()
                << " seconds=" << seconds << '\n';
    } else if (mode == QStringLiteral("refine")) {
      groundextractor::RefineSettings refineSettings = groundextractor::SettingsCodec::defaults().refine;
      groundextractor::GroundRefiner refiner(refineSettings);
      const groundextractor::RefineResult result = refiner.process(input);
      QString error;
      if (!refiner.save(result, output, &error)) throw std::runtime_error(error.toStdString());
      std::cout << "red=" << result.statistics.redPoints
                << " corrected=" << result.statistics.correctedPoints
                << " saved=" << result.statistics.savedPoints << '\n';
    } else if (mode == QStringLiteral("merge")) {
      const std::filesystem::path pose = parser.value(QStringLiteral("pose")).toStdString();
      const std::vector<std::filesystem::path> files = groundextractor::SceneMerger::orderedPcdFiles(
          input, pose.parent_path() / "meta.json");
      groundextractor::CancellationToken cancellation;
      const groundextractor::PipelineSettings configured = groundextractor::SettingsCodec::defaults();
      groundextractor::RefineSettings refineSettings = configured.refine;
      if (parser.isSet(QStringLiteral("green-voxel"))) {
        refineSettings.greenVoxelSize = parser.value(QStringLiteral("green-voxel")).toDouble();
        if (refineSettings.greenVoxelSize <= 0.0) refineSettings.greenVoxelScope = QStringLiteral("off");
      }
      if (parser.isSet(QStringLiteral("red-voxel"))) {
        refineSettings.redVoxelSize = parser.value(QStringLiteral("red-voxel")).toDouble();
        refineSettings.redSamplingGroupEnabled = refineSettings.redVoxelSize > 0.0;
      }
      groundextractor::SceneMerger merger(configured.merge, refineSettings);
      const auto result = merger.merge(files, pose, output, cancellation);
      std::cout << "frames=" << result.frameCount << " points=" << result.pointCount
                << " green=" << result.greenBeforeSparse << "->" << result.greenAfterSparse
                << " red=" << result.redBeforeSparse << "->" << result.redAfterSparse << '\n';
    } else {
      throw std::invalid_argument("--mode 只能为 dataset/infer/refine/merge");
    }
    return 0;
  } catch (const std::exception& exception) {
    std::cerr << "groundextractor_cli: " << exception.what() << '\n';
    return 1;
  }
}
