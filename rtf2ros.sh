#!/usr/bin/env bash
set -Eeuo pipefail

usage() {
  cat >&2 <<'USAGE'
用法:
  rtf2ros.sh <rtfbag目录> <data_clip目录> [最大文件数]
  rtf2ros.sh --output <data_clip目录> [--mcap-output <ros2bag目录>] [--max-files N] [--workers N] -- <rtfbag文件或目录>...
  rtf2ros.sh --check-runtime
USAGE
}

die() { printf '[rtf2ros][ERROR] %s\n' "$*" >&2; exit 1; }
log() { printf '[rtf2ros] %s\n' "$*"; }

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ "$(basename "${SCRIPT_DIR}")" == "bin" ]]; then
  PACKAGE_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
else
  PACKAGE_ROOT="${SCRIPT_DIR}"
fi
OUTPUT=
MCAP_OUTPUT=
MAX_FILES=0
WORKERS="${RTF2ROS_WORKERS:-0}"
CHECK_RUNTIME=OFF
INPUTS=()
if [[ $# -ge 1 && "$1" != --* ]]; then
  [[ $# -ge 2 && $# -le 3 ]] || { usage; exit 2; }
  INPUTS=("$1")
  OUTPUT="$2"
  MAX_FILES="${3:-0}"
else
  while (($#)); do
    case "$1" in
      --output) [[ $# -ge 2 ]] || die "--output 缺少参数"; OUTPUT="$2"; shift 2 ;;
      --mcap-output) [[ $# -ge 2 ]] || die "--mcap-output 缺少参数"; MCAP_OUTPUT="$2"; shift 2 ;;
      --max-files) [[ $# -ge 2 ]] || die "--max-files 缺少参数"; MAX_FILES="$2"; shift 2 ;;
      --workers) [[ $# -ge 2 ]] || die "--workers 缺少参数"; WORKERS="$2"; shift 2 ;;
      --check-runtime) CHECK_RUNTIME=ON; shift ;;
      --) shift; INPUTS+=("$@"); break ;;
      -h|--help) usage; exit 0 ;;
      *) INPUTS+=("$1"); shift ;;
    esac
  done
fi

if [[ "${CHECK_RUNTIME}" != "ON" ]]; then
  [[ -n "${OUTPUT}" ]] || die "data_clip 输出目录为空"
  ((${#INPUTS[@]})) || die "未提供 rtfbag 文件或目录"
  if [[ -n "${MCAP_OUTPUT}" && "$(readlink -m -- "${MCAP_OUTPUT}")" == "$(readlink -m -- "${OUTPUT}")" ]]; then
    die "ROS2 MCAP 输出目录不能与 data_clip 输出目录相同"
  fi
fi
[[ "${MAX_FILES}" =~ ^[0-9]+$ ]] || die "最大文件数必须是非负整数: ${MAX_FILES}"
[[ "${WORKERS}" =~ ^[0-9]+$ ]] || die "并发数必须是非负整数: ${WORKERS}"
CONVERTER="${PACKAGE_ROOT}/bin/perceptioncalibration_new"
[[ -x "${CONVERTER}" ]] ||
  die "找不到当前环境构建的转换器: ${CONVERTER}；请先在项目根目录执行 ./build.sh"

missing_dependencies="$({ ldd "${CONVERTER}" 2>/dev/null || true; } |
  awk '$2 == "=>" && $3 == "not" {print $1}')"
if [[ -n "${missing_dependencies}" ]]; then
  die "perceptioncalibration_new 与当前环境不兼容，缺少动态库: ${missing_dependencies//$'\n'/, }；请在当前容器执行 ./build.sh，不能复用其他容器的二进制"
fi
# 话题配置只有一个权威来源：项目根目录 event_map_topic.yaml。
EVENT_MAP_TOPIC="${PACKAGE_ROOT}/event_map_topic.yaml"
[[ -f "${EVENT_MAP_TOPIC}" ]] || die "找不到事件映射: ${EVENT_MAP_TOPIC}"
mapfile -t configured_topics < <(
  awk -F: '
    /^[[:space:]]*topic_name[[:space:]]*:/ {
      value=$2
      sub(/[[:space:]]*#.*/, "", value)
      gsub(/^[[:space:]\047"]+|[[:space:]\047"]+$/, "", value)
      if (value != "") print value
    }
  ' "${EVENT_MAP_TOPIC}"
)
((${#configured_topics[@]} > 0)) || die "事件映射中没有 topic_name: ${EVENT_MAP_TOPIC}"
if ! supported_events="$("${CONVERTER}" --event-map "${EVENT_MAP_TOPIC}" --list 2>&1)"; then
  die $'无法读取转换器支持的话题列表，转换器原始错误如下:\n'"${supported_events}"
fi
converter_usage="$("${CONVERTER}" --help 2>&1)" ||
  die "无法读取转换器参数列表"
grep -Fq -- "--mcap-output" <<<"${converter_usage}" ||
  die "项目内 perceptioncalibration_new 版本过旧，不支持 ROS2 MCAP 输出"
grep -Fq -- "--require-lidar-imu-coverage" <<<"${converter_usage}" ||
  die "项目内 perceptioncalibration_new 版本过旧，不支持 LiDAR/IMU 包络校验"
for topic in "${configured_topics[@]}"; do
  grep -Fq -- " -> ${topic} as [" <<<"${supported_events}" ||
    die "转换器不支持 event_map_topic.yaml 中的话题: ${topic}"
done
log "事件映射已加载：${#configured_topics[@]} 个话题全部启用（all events）"
if [[ "${CHECK_RUNTIME}" == "ON" ]]; then
  log "运行时依赖检查通过: ${CONVERTER}"
  exit 0
fi

mkdir -p "${OUTPUT}"
if [[ -n "${MCAP_OUTPUT}" ]]; then
  mkdir -p "${MCAP_OUTPUT}"
  log "ROS2 MCAP 并行输出已启用：${MCAP_OUTPUT}"
fi
declare -A SEEN=()
BAGS=()
add_bag() {
  local source="$1" canonical
  canonical="$(readlink -f -- "${source}")" || return
  [[ -z "${SEEN[${canonical}]:-}" ]] || return
  SEEN["${canonical}"]=1
  BAGS+=("${canonical}")
}
for input in "${INPUTS[@]}"; do
  [[ -e "${input}" ]] || die "输入不存在: ${input}"
  if [[ -f "${input}" ]]; then
    [[ "${input,,}" == *.bag ]] && add_bag "${input}"
  elif [[ -d "${input}" ]]; then
    while IFS= read -r -d '' bag; do add_bag "${bag}"; done < <(
      find "${input}" -type f -iname '*.bag' -print0 | sort -z
    )
  fi
done

TOTAL=${#BAGS[@]}
if ((MAX_FILES > 0 && TOTAL > MAX_FILES)); then TOTAL=${MAX_FILES}; fi
((TOTAL > 0)) || die "所选路径中未发现 .bag 文件"

# rtfbag 的 30 s 分段是连续记录，上段尾部 LiDAR 可由下段开头 IMU 覆盖。
# 仅把同系列且序号连续的下一段用于前视；转换器还会检查真实 IMU 时间差，
# 所以即使文件名碰巧连续，也不会跨不连续的录制区间误配。
BAG_SERIES=()
BAG_SEQUENCE=()
IMU_LOOKAHEAD=()
for ((index = 0; index < TOTAL; ++index)); do
  item="$(basename "${BAGS[index]}")"
  stem="${item%.*}"
  BAG_SERIES[index]=""
  BAG_SEQUENCE[index]=""
  IMU_LOOKAHEAD[index]=""
  if [[ "${stem}" =~ ^(.*)_[0-9]{4}-[0-9]{2}-[0-9]{2}-[0-9]{2}-[0-9]{2}-[0-9]{2}_([0-9]+)$ ]]; then
    BAG_SERIES[index]="${BASH_REMATCH[1]}"
    BAG_SEQUENCE[index]="$((10#${BASH_REMATCH[2]}))"
  fi
done
for ((index = 0; index < TOTAL; ++index)); do
  [[ -n "${BAG_SERIES[index]}" ]] || continue
  expected_sequence=$((BAG_SEQUENCE[index] + 1))
  for ((candidate = 0; candidate < TOTAL; ++candidate)); do
    if [[ "${BAG_SERIES[candidate]}" == "${BAG_SERIES[index]}" &&
          "${BAG_SEQUENCE[candidate]}" == "${expected_sequence}" ]]; then
      IMU_LOOKAHEAD[index]="${BAGS[candidate]}"
      break
    fi
  done
done

if ((WORKERS == 0)); then
  # 24 核实机 6 包落盘基准：2/3/4 路分别 12.02/8.37/8.00 秒。
  # 三路之后收益已明显收敛，因此默认不按核心数继续铺满。
  if ((TOTAL > 2)) && (( $(nproc) >= 8 )); then
    WORKERS=3
  elif ((TOTAL > 1)) && (( $(nproc) >= 4 )); then
    WORKERS=2
  else
    WORKERS=1
  fi
fi
((WORKERS > TOTAL)) && WORKERS=${TOTAL}
((WORKERS > 4)) && WORKERS=4
printf 'RTF2ROS_TOTAL %d\n' "${TOTAL}"
log "任务调度: ${TOTAL} 个文件，${WORKERS} 路有限并发"

start="${SECONDS}"
job_root="$(mktemp -d "${TMPDIR:-/tmp}/rtf2ros.XXXXXX")"
pids=()
job_indices=()
cleanup() {
  local pid
  for pid in "${pids[@]:-}"; do kill "${pid}" 2>/dev/null || true; done
  rm -rf "${job_root}"
}
trap cleanup EXIT INT TERM

convert_one() {
  local index="$1" input="${BAGS[$1]}" item output stem mcap_directory
  local -a converter_arguments=(--event-map "${EVENT_MAP_TOPIC}" --save
    --require-lidar-imu-coverage)
  item="$(basename "${input}")"
  output="${OUTPUT%/}/${item}"
  if [[ -n "${MCAP_OUTPUT}" ]]; then
    stem="${item%.*}"
    mcap_directory="${MCAP_OUTPUT%/}/${stem}"
    converter_arguments+=(--mcap-output "${mcap_directory}")
  fi
  log "转换 $((index + 1))/${TOTAL}: ${input}"
  if [[ "${item}" == *pinhole* || "${item}" == *fisheye* ]]; then
    converter_arguments+=(-D 0.2)
  fi
  if [[ -n "${IMU_LOOKAHEAD[index]}" ]]; then
    converter_arguments+=(--imu-lookahead-bag "${IMU_LOOKAHEAD[index]}")
  fi
  converter_arguments+=("${input}" "${output}")
  "${CONVERTER}" "${converter_arguments[@]}"
}

completed=0
next=0
while ((next < TOTAL || ${#pids[@]} > 0)); do
  while ((next < TOTAL && ${#pids[@]} < WORKERS)); do
    convert_one "${next}" >"${job_root}/${next}.log" 2>&1 &
    pids+=("$!")
    job_indices+=("${next}")
    next=$((next + 1))
  done

  pid="${pids[0]}"
  index="${job_indices[0]}"
  if ! wait "${pid}"; then
    cat "${job_root}/${index}.log"
    die "转换失败: ${BAGS[index]}"
  fi
  cat "${job_root}/${index}.log"
  completed=$((completed + 1))
  printf 'RTF2ROS_PROGRESS %d %d %s\n' "${completed}" "${TOTAL}" "$(basename "${BAGS[index]}")"
  pids=("${pids[@]:1}")
  job_indices=("${job_indices[@]:1}")
done
trap - EXIT INT TERM
rm -rf "${job_root}"
if [[ -n "${MCAP_OUTPUT}" ]]; then
  log "完成 ${TOTAL} 个文件，耗时 $((SECONDS - start)) 秒，data_clip=${OUTPUT}，ROS2 MCAP=${MCAP_OUTPUT}"
else
  log "完成 ${TOTAL} 个文件，耗时 $((SECONDS - start)) 秒，输出 ${OUTPUT}"
fi
