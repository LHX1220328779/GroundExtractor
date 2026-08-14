#pragma once

#include "groundextractor/core/settings.hpp"
#include "groundextractor/core/types.hpp"

#include <functional>
#include <map>

namespace groundextractor {

struct DatasetCallbacks {
  std::function<void(const QString&)> log;
  std::function<void(const StageProgress&)> progress;
  std::function<void(const FramePreview&)> preview;
};

struct BagDescriptor {
  fs::path path;
  std::string location;
  std::string truck;
  std::string sceneTimestamp;
};

class HbDatasetProcessor {
 public:
  [[nodiscard]] static std::vector<BagDescriptor> discoverBags(const std::vector<InputItem>& inputs);
  [[nodiscard]] static std::size_t sourceFrameCount(const BagDescriptor& bag);

  void process(const BagDescriptor& bag, const fs::path& destinationRoot,
               const fs::path& calibrationRoot, const fs::path& lidarImuCalibrationRoot,
               const DatasetSettings& settings,
               const CancellationToken& cancellation, const DatasetCallbacks& callbacks = {}) const;

 private:
  struct TimedFile { std::int64_t timestamp; fs::path path; };
  struct ImuPose {
    // 来自后轴轨迹文件 data_clip/<bag>/imu/IMU.csv（路径名为历史兼容）：
    // timestamp 是 INS 消息内部 UTC 纳秒；rotation 固定为 [qx,qy,qz,qw]；
    // translation 是上游 INS 局部导航坐标 [st_point_3d.x, st_point_3d.y,
    // f_pos_alt]。它不是本项目由经纬度计算出的坐标，也尚未减去首帧。
    std::int64_t timestamp;
    std::array<double, 4> rotation{};
    std::array<double, 3> translation{};
  };
  struct SynchronizedFile {
    TimedFile file;
    ImuPose pose;
  };

  fs::path mergeLidars(const BagDescriptor& bag, const fs::path& calibrationRoot,
                       const fs::path& lidarImuCalibrationRoot,
                       const fs::path& outputDirectory,
                       const DatasetSettings& settings, const CancellationToken& cancellation,
                       const DatasetCallbacks& callbacks) const;
  void buildStandardDataset(const BagDescriptor& bag, const fs::path& mergedBinDirectory,
                            const fs::path& destinationRoot, const fs::path& calibrationRoot,
                            const fs::path& lidarImuCalibrationRoot,
                            const DatasetSettings& settings, const CancellationToken& cancellation,
                            const DatasetCallbacks& callbacks) const;

  static fs::path findCalibration(const BagDescriptor& bag, const fs::path& calibrationRoot);
  static std::vector<TimedFile> listTimedFiles(const fs::path& directory, const std::string& extension);
  static std::vector<ImuPose> readImu(const fs::path& imuDirectory,
                                      bool smoothNavigationTrajectory);
};

}  // namespace groundextractor
