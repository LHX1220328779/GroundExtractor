#pragma once

#include "groundextractor/core/settings.hpp"
#include "groundextractor/core/types.hpp"
#include "groundextractor/io/point_cloud_io.hpp"

#include <functional>

namespace groundextractor {

struct MergeResult {
  fs::path outputPath;
  std::size_t frameCount{0};
  std::size_t pointCount{0};
  std::size_t greenBeforeSparse{0};
  std::size_t greenAfterSparse{0};
  std::size_t redBeforeSparse{0};
  std::size_t redAfterSparse{0};
  std::size_t staleFramesSkipped{0};
};

struct SceneMergeSource {
  std::string scene;
  std::vector<fs::path> pcdFiles;
  fs::path poseJson;
  fs::path lidarImuCalibrationFile;
  fs::path frameManifestJson;
};

class SceneMerger {
 public:
  SceneMerger(MergeSettings mergeSettings, RefineSettings refineSettings);

  [[nodiscard]] MergeResult merge(const std::vector<fs::path>& pcdFiles,
                                  const fs::path& poseJson, const fs::path& outputPath,
                                  const CancellationToken& cancellation,
                                  const std::function<void(const StageProgress&)>& progress = {},
                                  const fs::path& lidarImuCalibrationFile = {}) const;
  // 将多个场景的 refined_frames 直接变换并写成 global_map.pcd。
  [[nodiscard]] MergeResult mergeScenesToGlobal(
      const std::vector<SceneMergeSource>& scenes, const fs::path& outputPath,
      const CancellationToken& cancellation,
      const std::function<void(const StageProgress&)>& progress = {}) const;
  [[nodiscard]] static std::vector<fs::path> orderedPcdFiles(const fs::path& pcdDirectory,
                                                            const fs::path& metaJson = {});

 private:
  MergeSettings mergeSettings_;
  RefineSettings refineSettings_;
};

}  // namespace groundextractor
