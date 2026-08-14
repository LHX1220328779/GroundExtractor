#!/usr/bin/env bash
set -Eeuo pipefail

PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${GROUNDEXTRACTOR_BUILD_DIR:-${PROJECT_ROOT}/build}"
BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
JOBS="${BUILD_JOBS:-$(nproc)}"
AUTO_INSTALL_DEPS="${AUTO_INSTALL_DEPS:-ON}"
DRY_RUN="${DRY_RUN:-OFF}"
RUN_TESTS="${RUN_TESTS:-ON}"
CLEAN_BUILD="${CLEAN_BUILD:-ON}"
ENABLE_ONNXRUNTIME="${GROUNDEXTRACTOR_ENABLE_ONNXRUNTIME:-ON}"
MDC_PLATFORM_ROOT="${MDC_PLATFORM_ROOT:-/opt/platform/mdc_platform}"

log() { printf '[GroundExtractor] %s\n' "$*"; }
fail() { printf '[GroundExtractor][ERROR] %s\n' "$*" >&2; exit 1; }

run_as_root() {
  if [[ "$(id -u)" -eq 0 ]]; then
    "$@"
  elif command -v sudo >/dev/null 2>&1; then
    sudo "$@"
  else
    fail "安装缺失依赖需要 root 权限或 sudo"
  fi
}

packages=(
  build-essential cmake pkg-config
  qtbase5-dev libqt5opengl5-dev
  libopencv-dev libeigen3-dev libyaml-cpp-dev libgl1-mesa-dev
  libavcodec-dev libavutil-dev libswscale-dev
  util-linux
)

find_onnxruntime_root() {
  local candidates=()
  [[ -n "${ONNXRUNTIME_ROOT:-}" ]] && candidates+=("${ONNXRUNTIME_ROOT}")
  candidates+=("${PROJECT_ROOT}/third_party/onnxruntime")

  local root include_ok libdir lib
  for root in "${candidates[@]}"; do
    [[ -n "${root}" ]] || continue
    include_ok=OFF
    [[ -f "${root}/include/onnxruntime_cxx_api.h" ]] && include_ok=ON
    [[ -f "${root}/include/onnxruntime/core/session/onnxruntime_cxx_api.h" ]] &&
      include_ok=ON
    [[ "${include_ok}" == "ON" ]] || continue
    for libdir in "${root}/lib" "${root}/lib64"; do
      [[ -d "${libdir}" ]] || continue
      shopt -s nullglob
      local libs=("${libdir}"/libonnxruntime.so
                  "${libdir}"/libonnxruntime.so.1
                  "${libdir}"/libonnxruntime.so.*)
      shopt -u nullglob
      for lib in "${libs[@]}"; do
        if [[ -f "${lib}" ]]; then
          printf '%s\n' "${root}"
          return 0
        fi
      done
    done
  done
  return 1
}

check_mdc_sdk() {
  local missing=()
  [[ -f "${MDC_PLATFORM_ROOT}/include/rtf/rtfbag/RtfBagReader.h" ]] ||
    missing+=("${MDC_PLATFORM_ROOT}/include/rtf/rtfbag/RtfBagReader.h")
  if [[ ! -e "${MDC_PLATFORM_ROOT}/lib64/librtftools.so" &&
        ! -e "${MDC_PLATFORM_ROOT}/lib/librtftools.so" ]]; then
    missing+=("${MDC_PLATFORM_ROOT}/{lib64,lib}/librtftools.so")
  fi
  if ((${#missing[@]} > 0)); then
    fail "当前容器缺少 MDC rtfbag SDK，无法生成 perceptioncalibration_new: ${missing[*]}。请安装或只读挂载完整 ${MDC_PLATFORM_ROOT}；该专有 SDK 不能由 apt 自动安装。"
  fi
  log "MDC SDK: ${MDC_PLATFORM_ROOT}（转换器将针对当前容器重新编译）"
}

command -v dpkg-query >/dev/null 2>&1 ||
  fail "仅支持使用 apt/dpkg 的 Debian 或 Ubuntu 环境"
[[ "${JOBS}" =~ ^[1-9][0-9]*$ ]] || fail "BUILD_JOBS 必须是正整数"

missing_packages=()
for package in "${packages[@]}"; do
  dpkg-query -W -f='${Status}' "${package}" 2>/dev/null |
    grep -q 'install ok installed' || missing_packages+=("${package}")
done

if ((${#missing_packages[@]} == 0)); then
  log "系统编译依赖已满足。"
elif [[ "${DRY_RUN}" == "ON" ]]; then
  log "缺失系统依赖: ${missing_packages[*]}"
elif [[ "${AUTO_INSTALL_DEPS}" == "ON" ]]; then
  log "安装缺失系统依赖: ${missing_packages[*]}"
  run_as_root apt-get update
  run_as_root env DEBIAN_FRONTEND=noninteractive apt-get install -y \
    "${missing_packages[@]}"
else
  fail "缺失系统依赖: ${missing_packages[*]}"
fi

if [[ "${ENABLE_ONNXRUNTIME}" == "ON" ]]; then
  onnxruntime_root="$(find_onnxruntime_root)" ||
    fail "未找到 ONNX Runtime SDK。请保留 third_party/onnxruntime 或设置 ONNXRUNTIME_ROOT；仅做非推理构建时可设置 GROUNDEXTRACTOR_ENABLE_ONNXRUNTIME=OFF。"
  log "ONNX Runtime SDK: ${onnxruntime_root}"
fi
check_mdc_sdk

if [[ "${DRY_RUN}" == "ON" ]]; then
  log "DRY_RUN=ON：环境审计完成，不执行编译。"
  exit 0
fi

if [[ "${CLEAN_BUILD}" == "ON" && -e "${BUILD_DIR}" ]]; then
  log "清理旧构建目录，防止复用其他容器的 CMake 缓存和目标文件"
  rm -rf -- "${BUILD_DIR}" ||
    fail "无法清理旧构建目录 ${BUILD_DIR}；请修正复制工程后的目录权限"
fi

cmake_arguments=(
  -S "${PROJECT_ROOT}"
  -B "${BUILD_DIR}"
  "-DCMAKE_BUILD_TYPE=${BUILD_TYPE}"
  "-DGROUNDEXTRACTOR_ENABLE_ONNXRUNTIME=${ENABLE_ONNXRUNTIME}"
  "-DGROUNDEXTRACTOR_BUILD_RTFBAG_CONVERTER=ON"
  "-DMDC_PLATFORM_ROOT=${MDC_PLATFORM_ROOT}"
)
[[ -n "${ONNXRUNTIME_ROOT:-}" ]] &&
  cmake_arguments+=("-DONNXRUNTIME_ROOT=${ONNXRUNTIME_ROOT}")

log "配置工程: ${BUILD_DIR}"
cmake "${cmake_arguments[@]}"
log "编译工程: ${JOBS} 并行任务"
cmake --build "${BUILD_DIR}" --parallel "${JOBS}"

if [[ "${RUN_TESTS}" == "ON" ]]; then
  log "运行自动化测试"
  ctest --test-dir "${BUILD_DIR}" --output-on-failure
fi

runtime_directory="${PROJECT_ROOT}/bin"
mkdir -p "${runtime_directory}"
[[ -w "${runtime_directory}" ]] ||
  fail "${runtime_directory} 不可写；请调整复制工程的目录归属后重新构建"

deploy_runtime_file() {
  local source="$1" destination="$2" temporary="${2}.new.$$"
  [[ -f "${source}" ]] || fail "缺少待部署构建产物: ${source}"
  install -m 0755 "${source}" "${temporary}"
  mv -f "${temporary}" "${destination}"
}

log "部署当前环境构建产物到 ${runtime_directory}"
deploy_runtime_file "${BUILD_DIR}/bin/groundextractor" \
  "${runtime_directory}/groundextractor"
deploy_runtime_file "${BUILD_DIR}/bin/groundextractor_cli" \
  "${runtime_directory}/groundextractor_cli"
deploy_runtime_file "${BUILD_DIR}/bin/perceptioncalibration_new" \
  "${runtime_directory}/perceptioncalibration_new"

if [[ "${ENABLE_ONNXRUNTIME}" == "ON" ]]; then
  onnx_library=
  for candidate in "${onnxruntime_root}/lib/libonnxruntime.so" \
                   "${onnxruntime_root}/lib64/libonnxruntime.so"; do
    if [[ -f "${candidate}" ]]; then
      onnx_library="$(readlink -f -- "${candidate}")"
      break
    fi
  done
  [[ -n "${onnx_library}" ]] || fail "未找到 ONNX Runtime 运行库"
  deploy_runtime_file "${onnx_library}" \
    "${runtime_directory}/libonnxruntime.so.1"

  shopt -s nullglob
  provider_libraries=("${onnxruntime_root}"/lib/libonnxruntime_providers_*.so
                      "${onnxruntime_root}"/lib64/libonnxruntime_providers_*.so)
  shopt -u nullglob
  for provider in "${provider_libraries[@]}"; do
    deploy_runtime_file "$(readlink -f -- "${provider}")" \
      "${runtime_directory}/$(basename -- "${provider}")"
  done
fi

log "执行交付运行时检查"
"${PROJECT_ROOT}/scripts/check_runtime.sh"
log "构建完成，可运行 ${PROJECT_ROOT}/bin/groundextractor"
