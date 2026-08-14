#include <exception>
#include <iostream>

void testPillarPreprocessor();
void testGroundRefiner();
void testGlobalNoiseFilter();
void testManualBoxEditor();
void testLidarImuCalibration();
void testManualCalibrationWorkspace();
void testHbDatasetProcessor();
void testSettings();
void testPipelineController();
void testPointCloudIoMerge();

int main() {
  try {
    testPillarPreprocessor();
    testGroundRefiner();
    testGlobalNoiseFilter();
    testManualBoxEditor();
    testLidarImuCalibration();
    testManualCalibrationWorkspace();
    testHbDatasetProcessor();
    testSettings();
    testPipelineController();
    testPointCloudIoMerge();
    std::cout << "groundextractor tests: OK\n";
    return 0;
  } catch (const std::exception& exception) {
    std::cerr << "groundextractor tests: FAILED: " << exception.what() << '\n';
    return 1;
  }
}
