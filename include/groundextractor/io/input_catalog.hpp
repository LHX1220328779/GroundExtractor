#pragma once

#include "groundextractor/core/types.hpp"

#include <set>

namespace groundextractor {

class InputCatalog {
 public:
  static std::vector<InputItem> collectFolder(const fs::path& root);
  static std::vector<InputItem> collectFiles(const std::vector<fs::path>& files);
  static fs::path outputPath(const InputItem& item, const fs::path& outputRoot,
                             const std::optional<std::string>& extension = std::nullopt);
  static bool isSupportedFile(const fs::path& path);
  static bool isBagDirectory(const fs::path& path);
  // SANet 只接收标准数据集 scene/lidars/LIDAR_CAR/*.bin，禁止回退扫描 back_lidar 等原始目录。
  static std::vector<fs::path> standardLidarBins(const fs::path& root);
  static std::vector<fs::path> standardLidarBins(const std::vector<InputItem>& inputs);
};

}  // namespace groundextractor
