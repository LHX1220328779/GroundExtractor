#!/usr/bin/env bash
set -Eeuo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="${ROOT}/bin/groundextractor"
RTF="${ROOT}/rtf2ros.sh"
CALIB="${ROOT}/bin/perceptioncalibration_new"

ok() { printf '[OK] %s\n' "$*"; }
warn() { printf '[WARN] %s\n' "$*"; }
fail_count=0
bad() { printf '[MISS] %s\n' "$*"; fail_count=$((fail_count + 1)); }

[[ -x "${BIN}" ]] && ok "主程序: ${BIN}" || bad "缺少可执行主程序: ${BIN}"
[[ -x "${RTF}" ]] && ok "rtfbag 转换脚本: ${RTF}" || bad "缺少 UI 会查找的根目录 rtf2ros.sh: ${RTF}"
[[ -x "${CALIB}" ]] && ok "rtfbag 转换器: ${CALIB}" || bad "缺少 perceptioncalibration_new: ${CALIB}"
[[ -f "${ROOT}/config.yaml" ]] && ok "配置文件: ${ROOT}/config.yaml" || bad "缺少 config.yaml"
[[ -d "${ROOT}/onnx" && -n "$(find "${ROOT}/onnx" -maxdepth 1 -name '*.onnx' -print -quit)" ]] && ok "ONNX 模型目录: ${ROOT}/onnx" || bad "缺少 ONNX 模型"
[[ -f "${ROOT}/bin/libonnxruntime.so.1" && ! -L "${ROOT}/bin/libonnxruntime.so.1" ]] && ok "ONNX Runtime 运行库: ${ROOT}/bin/libonnxruntime.so.1" || bad "缺少 ONNX Runtime 真实库文件"
[[ -f "${ROOT}/bin/libonnxruntime_providers_shared.so" && ! -L "${ROOT}/bin/libonnxruntime_providers_shared.so" ]] && ok "ONNX Runtime Provider库: ${ROOT}/bin/libonnxruntime_providers_shared.so" || bad "缺少 ONNX Runtime Provider真实库文件"
[[ -f "${ROOT}/event_map_topic.yaml" ]] && ok "项目根事件映射: ${ROOT}/event_map_topic.yaml" || bad "缺少 event_map_topic.yaml"

if find "${ROOT}/bin" -maxdepth 1 -type l -lname '/*' -print -quit | grep -q .; then
  find "${ROOT}/bin" -maxdepth 1 -type l -lname '/*' -print
  bad "bin 中仍存在指向原容器绝对路径的软链接"
else
  ok "bin 中无跨容器失效的绝对软链接"
fi

if [[ -d /opt/platform/mdc_platform/lib || -d /opt/platform/mdc_platform/lib64 ]]; then
  ok "MDC 平台库: /opt/platform/mdc_platform"
else
  warn "未发现 /opt/platform/mdc_platform；不影响已生成数据处理，但 rtfbag->clip 可能不能运行。"
fi

printf '\n[ldd] groundextractor\n'
if ldd "${BIN}" | grep -q 'not found'; then
  ldd "${BIN}" | grep 'not found' || true
  bad "groundextractor 存在缺失动态库"
else
  ok "groundextractor 动态库依赖完整"
fi

printf '\n[ldd] perceptioncalibration_new\n'
if ldd "${CALIB}" | grep -q 'not found'; then
  ldd "${CALIB}" | grep 'not found' || true
  bad "perceptioncalibration_new 存在缺失动态库"
else
  ok "perceptioncalibration_new 动态库依赖完整"
fi
if ! converter_topics="$("${CALIB}" --event-map "${ROOT}/event_map_topic.yaml" --list 2>&1)"; then
  printf '%s\n' "${converter_topics}"
  bad "perceptioncalibration_new 无法读取项目根 event_map_topic.yaml"
else
  ok "perceptioncalibration_new 话题配置探测通过"
fi
if readelf -d "${CALIB}" 2>/dev/null | grep -q '/home/project/'; then
  readelf -d "${CALIB}" | grep '/home/project/' || true
  bad "perceptioncalibration_new 仍包含项目外 /home/project 运行路径"
else
  ok "perceptioncalibration_new 不依赖其他 /home/project 可执行文件或运行库"
fi

if ((fail_count > 0)); then
  printf '\n检查完成：发现 %d 个必须修复的问题。\n' "${fail_count}"
  exit 1
fi
printf '\n检查完成：核心运行文件齐全。\n'
