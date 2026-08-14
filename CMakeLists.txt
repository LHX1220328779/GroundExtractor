cmake_minimum_required(VERSION 3.22)

project(GroundExtractor VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# 构建产物只写入 build，源码目录中的 bin 仅由 cmake --install 更新，
# 避免把旧容器编译出的二进制误当作本次构建结果。
set(GROUNDEXTRACTOR_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${GROUNDEXTRACTOR_RUNTIME_OUTPUT_DIRECTORY}")
set(GROUNDEXTRACTOR_TEST_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/tests")

option(GROUNDEXTRACTOR_BUILD_TESTS "构建单元测试；交接前建议保持开启。" ON)
option(GROUNDEXTRACTOR_ENABLE_ONNXRUNTIME "启用纯 C++ ONNX Runtime 推理。" ON)
option(GROUNDEXTRACTOR_BUILD_RTFBAG_CONVERTER
       "使用当前容器的 MDC SDK 构建 rtfbag 转换器。" ON)

if(GROUNDEXTRACTOR_BUILD_TESTS)
  # Must precede add_subdirectory(components/rtfbag_converter), otherwise
  # that component's add_test() call is silently absent from root CTest.
  enable_testing()
endif()

find_package(Qt5 5.15 REQUIRED COMPONENTS Core Gui Widgets OpenGL Concurrent)
find_package(OpenCV 4.5 REQUIRED COMPONENTS core imgproc imgcodecs videoio)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)


file(MAKE_DIRECTORY "${CMAKE_RUNTIME_OUTPUT_DIRECTORY}")
if(GROUNDEXTRACTOR_ENABLE_ONNXRUNTIME)
  include(cmake/FindONNXRuntime.cmake)
  get_filename_component(ONNXRUNTIME_LIBRARY_DIR "${ONNXRUNTIME_LIBRARY}" DIRECTORY)
  file(GLOB ONNXRUNTIME_PROVIDER_LIBRARIES CONFIGURE_DEPENDS
       "${ONNXRUNTIME_LIBRARY_DIR}/libonnxruntime_providers_*.so")
endif()

add_library(groundextractor_core
  include/groundextractor/calibration/lidar_imu_calibration.hpp
  include/groundextractor/ui/pipeline_controller.hpp
  src/core/settings.cpp
  src/core/navigation_trajectory_smoother.cpp
  src/core/navigation_trajectory_smoother.cpp
  src/calibration/lidar_imu_calibration.cpp
  src/calibration/manual_calibration_workspace.cpp
  src/io/input_catalog.cpp
  src/io/point_cloud_io.cpp
  src/dataset/hb_dataset_processor.cpp
  src/inference/pillar_preprocessor.cpp
  src/inference/centerpoint_decoder.cpp
  src/inference/onnx_session.cpp
  src/inference/sanet_inference.cpp
  src/postprocess/ground_refiner.cpp
  src/postprocess/global_noise_filter.cpp
  src/postprocess/manual_box_editor.cpp
  src/postprocess/scene_merger.cpp
  src/ui/pipeline_controller.cpp
)

# 场景合并的 0.3m 体素键必须跨编译器保持确定性。禁止该源文件把三个乘加
# 收缩成 FMA，否则恰位于体素边界的点会因最后一位舍入而落入相邻体素。
set_source_files_properties(src/postprocess/scene_merger.cpp
  PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")

target_include_directories(groundextractor_core PUBLIC include)
target_link_libraries(groundextractor_core
  PUBLIC Qt5::Core Qt5::Gui ${OpenCV_LIBS} yaml-cpp
         Eigen3::Eigen Threads::Threads
)
target_include_directories(groundextractor_core SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(groundextractor_core PUBLIC QT_NO_KEYWORDS)
target_compile_options(groundextractor_core PRIVATE -Wall -Wextra -Wpedantic)

if(GROUNDEXTRACTOR_ENABLE_ONNXRUNTIME)
  target_link_libraries(groundextractor_core PUBLIC ONNXRuntime::ONNXRuntime)
  target_compile_definitions(groundextractor_core PUBLIC GROUNDEXTRACTOR_HAS_ONNXRUNTIME=1)
else()
  target_compile_definitions(groundextractor_core PUBLIC GROUNDEXTRACTOR_HAS_ONNXRUNTIME=0)
endif()

add_executable(groundextractor
  include/groundextractor/ui/main_window.hpp
  include/groundextractor/ui/point_cloud_view.hpp
  src/main.cpp
  src/ui/main_window.cpp
  src/ui/point_cloud_view.cpp
)
find_package(PkgConfig REQUIRED)
pkg_check_modules(XCB REQUIRED IMPORTED_TARGET xcb)
target_link_libraries(groundextractor PRIVATE
  groundextractor_core Qt5::Widgets Qt5::OpenGL Qt5::Concurrent PkgConfig::XCB
)
target_compile_options(groundextractor PRIVATE -Wall -Wextra -Wpedantic)

add_executable(groundextractor_cli src/cli_main.cpp)
target_link_libraries(groundextractor_cli PRIVATE groundextractor_core)
set_target_properties(groundextractor groundextractor_cli PROPERTIES
  # 运行库与可执行文件一起交付到 bin；构建和安装均只使用包内相对路径，
  # 不把编译机的 ONNX Runtime 绝对路径写入交付产物。
  BUILD_WITH_INSTALL_RPATH TRUE
  INSTALL_RPATH "$ORIGIN"
)

if(GROUNDEXTRACTOR_BUILD_RTFBAG_CONVERTER)
  add_subdirectory(components/rtfbag_converter)
endif()

install(TARGETS groundextractor groundextractor_cli RUNTIME DESTINATION bin)
if(GROUNDEXTRACTOR_ENABLE_ONNXRUNTIME)
  install(FILES "${ONNXRUNTIME_LIBRARY}" DESTINATION bin RENAME libonnxruntime.so.1)
  if(ONNXRUNTIME_PROVIDER_LIBRARIES)
    install(FILES ${ONNXRUNTIME_PROVIDER_LIBRARIES} DESTINATION bin)
  endif()
endif()
install(PROGRAMS rtf2ros.sh DESTINATION .)
install(FILES config.yaml event_map_topic.yaml DESTINATION .)
install(PROGRAMS scripts/check_runtime.sh DESTINATION scripts)
if(EXISTS "${CMAKE_SOURCE_DIR}/bin/perceptioncalibration_occ")
  install(PROGRAMS "${CMAKE_SOURCE_DIR}/bin/perceptioncalibration_occ" DESTINATION bin)
endif()
install(DIRECTORY docs/ DESTINATION share/doc/groundextractor)
install(DIRECTORY resources/ DESTINATION share/groundextractor)

if(GROUNDEXTRACTOR_BUILD_TESTS)
  add_executable(groundextractor_tests
    tests/test_main.cpp
    tests/test_pillar_preprocessor.cpp
    tests/test_ground_refiner.cpp
    tests/test_global_noise_filter.cpp
    tests/test_manual_box_editor.cpp
    tests/test_lidar_imu_calibration.cpp
    tests/test_manual_calibration_workspace.cpp
    tests/test_hb_dataset_processor.cpp
    tests/test_settings.cpp
    tests/test_pipeline_controller.cpp
    tests/test_point_cloud_io.cpp
  )
  target_link_libraries(groundextractor_tests PRIVATE groundextractor_core)
  target_compile_options(groundextractor_tests PRIVATE -Wall -Wextra -Wpedantic)
  set_target_properties(groundextractor_tests PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${GROUNDEXTRACTOR_TEST_OUTPUT_DIRECTORY}"
    BUILD_RPATH "$ORIGIN/../../bin")
  add_test(NAME groundextractor_tests COMMAND groundextractor_tests)

  add_executable(groundextractor_ui_tests
    include/groundextractor/ui/main_window.hpp
    include/groundextractor/ui/point_cloud_view.hpp
    tests/test_ui_smoke.cpp
    src/ui/main_window.cpp
    src/ui/point_cloud_view.cpp
  )
  target_link_libraries(groundextractor_ui_tests PRIVATE
    groundextractor_core Qt5::Widgets Qt5::OpenGL Qt5::Concurrent)
  target_compile_options(groundextractor_ui_tests PRIVATE -Wall -Wextra -Wpedantic)
  set_target_properties(groundextractor_ui_tests PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${GROUNDEXTRACTOR_TEST_OUTPUT_DIRECTORY}"
    BUILD_RPATH "$ORIGIN/../../bin")
  add_test(NAME groundextractor_ui_tests COMMAND groundextractor_ui_tests)
  set_tests_properties(groundextractor_ui_tests PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
endif()
