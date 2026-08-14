set(MDC_PLATFORM_ROOT "$ENV{MDC_PLATFORM_ROOT}")
if(NOT MDC_PLATFORM_ROOT)
  set(MDC_PLATFORM_ROOT "/opt/platform/mdc_platform")
endif()
set(MDC_PLATFORM_ROOT "${MDC_PLATFORM_ROOT}" CACHE PATH
    "Huawei MDC platform SDK root used to build the rtfbag converter")

find_path(MDC_RTFBAG_INCLUDE_DIR
  NAMES rtf/rtfbag/RtfBagReader.h
  PATHS "${MDC_PLATFORM_ROOT}/include"
  NO_DEFAULT_PATH)
find_library(MDC_RTFTOOLS_LIBRARY
  NAMES rtftools
  PATHS "${MDC_PLATFORM_ROOT}/lib64" "${MDC_PLATFORM_ROOT}/lib"
  NO_DEFAULT_PATH)
find_library(MDC_SECUREC_LIBRARY
  NAMES securec
  PATHS "${MDC_PLATFORM_ROOT}/lib64" "${MDC_PLATFORM_ROOT}/lib"
  NO_DEFAULT_PATH)
find_library(MDC_LOGGING_LIBRARY
  NAMES logging
  PATHS "${MDC_PLATFORM_ROOT}/lib64" "${MDC_PLATFORM_ROOT}/lib"
  NO_DEFAULT_PATH)
find_library(MDC_ARA_CORE_LIBRARY
  NAMES ara_core
  PATHS "${MDC_PLATFORM_ROOT}/lib64" "${MDC_PLATFORM_ROOT}/lib"
  NO_DEFAULT_PATH)

if(NOT MDC_RTFBAG_INCLUDE_DIR OR NOT MDC_RTFTOOLS_LIBRARY OR
   NOT MDC_SECUREC_LIBRARY OR NOT MDC_LOGGING_LIBRARY OR
   NOT MDC_ARA_CORE_LIBRARY)
  message(FATAL_ERROR
    "无法构建 perceptioncalibration_new：${MDC_PLATFORM_ROOT} 不是完整的 "
    "MDC SDK（需要 RtfBagReader.h、librtftools、libsecurec、liblogging、"
    "libara_core）。"
    "请安装/挂载与目标容器匹配的 MDC SDK；仅在明确不需要 "
    "rtfbag->clip 时设置 -DGROUNDEXTRACTOR_BUILD_RTFBAG_CONVERTER=OFF。")
endif()

find_package(PkgConfig REQUIRED)
pkg_check_modules(RTFBAG_FFMPEG REQUIRED IMPORTED_TARGET
  libavcodec libavutil libswscale)

add_executable(perceptioncalibration_new
  clip_converter.cpp
  imu_normalizer.hpp
  mcap_ros2_writer.hpp
)
target_include_directories(perceptioncalibration_new PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/vendor/generated"
  "${MDC_RTFBAG_INCLUDE_DIR}"
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(perceptioncalibration_new PRIVATE
  ${MDC_RTFTOOLS_LIBRARY}
  ${MDC_SECUREC_LIBRARY}
  ${MDC_LOGGING_LIBRARY}
  ${MDC_ARA_CORE_LIBRARY}
  PkgConfig::RTFBAG_FFMPEG
  ${OpenCV_LIBS}
  yaml-cpp
  Eigen3::Eigen
)
target_link_options(perceptioncalibration_new PRIVATE
  "LINKER:-rpath-link,${MDC_PLATFORM_ROOT}/lib64"
  "LINKER:-rpath-link,${MDC_PLATFORM_ROOT}/lib")
target_compile_options(perceptioncalibration_new PRIVATE
  -Wall -Wextra -Wpedantic)
set_target_properties(perceptioncalibration_new PROPERTIES
  BUILD_RPATH "${MDC_PLATFORM_ROOT}/lib64;${MDC_PLATFORM_ROOT}/lib"
  INSTALL_RPATH "${MDC_PLATFORM_ROOT}/lib64;${MDC_PLATFORM_ROOT}/lib"
)

install(TARGETS perceptioncalibration_new RUNTIME DESTINATION bin)

if(GROUNDEXTRACTOR_BUILD_TESTS)
  add_executable(rtfbag_imu_normalizer_tests
    test_imu_normalizer.cpp
    imu_normalizer.hpp
  )
  target_compile_options(rtfbag_imu_normalizer_tests PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME rtfbag_imu_normalizer_tests
           COMMAND rtfbag_imu_normalizer_tests)
endif()
