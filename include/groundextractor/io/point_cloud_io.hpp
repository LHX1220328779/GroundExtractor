#pragma once

#include "groundextractor/core/types.hpp"

#include <QJsonObject>

#include <map>

namespace groundextractor {

struct NpyArrayView {
  std::string name;
  std::string descriptor;
  std::vector<std::size_t> shape;
  const void* data{nullptr};
  std::size_t byteCount{0};
};

class PointCloudIO {
 public:
  static RawPointCloud readBin(const fs::path& path, int preferredDimensions);
  static bool writeBin(const fs::path& path, const RawPointCloud& cloud, QString* error = nullptr);

  // maximumPoints=0 读取全部；大于 0 时在解析阶段等间隔采样，避免预览先加载整图。
  static PcdCloud readPcd(
      const fs::path& path,
      std::vector<std::array<double, 3>>* preciseXyz = nullptr,
      std::size_t maximumPoints = 0U);
  static bool writePcdAscii(const fs::path& path, const PcdCloud& cloud,
                            QString* error = nullptr, int xyzPrecision = 4,
                            const std::vector<std::array<double, 3>>* preciseXyz = nullptr);
  static bool writePcdBinaryCompressed(
      const fs::path& path, const PcdCloud& cloud, QString* error = nullptr,
      const std::vector<std::array<double, 3>>* preciseXyz = nullptr);
  // 拼接字段布局完全一致的 PCD，不改变点属性值；最终统一输出为
  // binary_compressed，输入可为本类支持的任意 PCD DATA 编码。
  static bool mergePcdFiles(const std::vector<fs::path>& inputs,
                            const fs::path& output, QString* error = nullptr,
                            std::size_t* mergedPoints = nullptr);

  static std::vector<DetectionBox> readDetections(const fs::path& path);
  static bool writeDetections(const fs::path& path, const std::vector<DetectionBox>& boxes,
                              const QString& token, QString* error = nullptr);

  static bool writeNpz(const fs::path& path, const std::vector<NpyArrayView>& arrays,
                       QString* error = nullptr);

 private:
  static std::vector<std::uint8_t> makeNpy(const NpyArrayView& array);
};

}  // namespace groundextractor
