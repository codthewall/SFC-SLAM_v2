#!/usr/bin/env bash
# 多序列基准：按 TUM RGB-D 的公开口径跑一组序列，输出一行一序列的 CSV。
#
# 用法：
#   scripts/bench.sh <tag> [序列...]
#     tag       结果文件名后缀：results/bench_<tag>.csv
#     序列      省略时跑默认五条：fr1_desk fr1_desk2 fr1_room fr2_xyz fr3_office
#
# 环境变量：
#   SFC_DATASET_ROOT  TUM 数据集根目录（默认 /e/forwork/FishBot）
#   SFC_BENCH_SED     额外注入的 sed 表达式，用来临时改配置（例如
#                     's/keyFrameMinParallaxDeg: .*/keyFrameMinParallaxDeg: 0.0/'
#                     或整段替换 Tracking 参数做 A/B）
#   SFC_BENCH_BIN     被测可执行文件（默认 build/msvc-release/sfc_slam_run.exe）
#   SFC_BENCH_EVAL    评测器（默认 build/msvc/sfc_evaluate.exe）
#   SFC_BENCH_TEMPLATE 配置模板（默认 config/tum_freiburg1_desk2.yaml）
#                     序列级开关（depthScaleCorrection、σ 随距离项、重力先验、闭环）
#                     是逐序列的，跨序列复用同一模板等于用别人的标定去评测，
#                     所以跑 fr2_desk 一类有自己的 config/tum_<seq>.yaml 的序列时，
#                     必须用本变量指向它。见 R-034/R-038。
#
# 设计取舍：
# - 本机只装了 freiburg1_desk2 一条序列，其余四条会「跳过并说明」，不会伪造数据。
#   缺哪条、缺在哪个路径都写清楚，避免以后有人把「跑过 bench」当成「五条都过了」。
# - 每条序列的内参不同（fr1 525/319.5/239.5、fr2 520.9/325.1/249.7、
#   fr3 535.4/320.1/247.6）。用错内参的 ATE 没有可比性，所以内参随序列一起换。
# - 关键帧数与地图点数从运行日志末尾的「已关闭」汇总行取，跟踪成功同理；
#   评测器只管轨迹精度。两边口径不同，故 CSV 里分列。
set -u

cd "$(dirname "$0")/.." || exit 1

TAG=${1:?用法：scripts/bench.sh <tag> [序列...]}
shift || true
SEQUENCES=("$@")
if [ ${#SEQUENCES[@]} -eq 0 ]; then
  SEQUENCES=(fr1_desk fr1_desk2 fr1_room fr2_xyz fr3_office)
fi

ROOT=${SFC_DATASET_ROOT:-/e/forwork/FishBot}
BIN=${SFC_BENCH_BIN:-./build/msvc-release/sfc_slam_run.exe}
EVAL=${SFC_BENCH_EVAL:-./build/msvc/sfc_evaluate.exe}
TEMPLATE=${SFC_BENCH_TEMPLATE:-config/tum_freiburg1_desk2.yaml}
CSV="results/bench_${TAG}.csv"
mkdir -p results/logs

# 序列 → 数据集目录名 / 内参。fr1、fr2、fr3 的标定各不相同，必须逐条给。
sequence_dataset() {
  case "$1" in
    fr1_desk | fr1_desk2 | fr1_room) echo "rgbd_dataset_freiburg1_${1#fr1_}" ;;
    fr2_desk) echo "rgbd_dataset_freiburg2_desk" ;;
    fr2_xyz) echo "rgbd_dataset_freiburg2_xyz" ;;
    fr3_office) echo "rgbd_dataset_freiburg3_office" ;;
    fr3_long_office_household) echo "rgbd_dataset_freiburg3_long_office_household" ;;
    *) echo "rgbd_dataset_${1}" ;;
  esac
}

sequence_intrinsics() {
  case "$1" in
    fr1_*) echo "525.0 525.0 319.5 239.5" ;;
    fr2_*) echo "520.9 521.0 325.1 249.7" ;;
    fr3_*) echo "535.4 539.2 320.1 247.6" ;;
    *) echo "525.0 525.0 319.5 239.5" ;;
  esac
}

# TUM 数据集有时是「同名目录套同名目录」，两种都认。
resolve_dataset() {
  local name=$1
  local nested="$ROOT/$name/$name"
  if [ -f "$nested/groundtruth.txt" ]; then
    echo "$nested"
  elif [ -f "$ROOT/$name/groundtruth.txt" ]; then
    echo "$ROOT/$name"
  else
    echo ""
  fi
}

# MSYS 路径（/e/forwork/...）只有 bash 认，写进 YAML 交给 Windows 的 sfc_slam_run
# 会直接报「数据集目录不存在」。所以按 bash 判定存在性，落盘时转成 E:/forwork/...。
to_windows_path() {
  local path=$1
  if [[ "$path" =~ ^/([a-zA-Z])/(.*)$ ]]; then
    echo "${BASH_REMATCH[1]^^}:/${BASH_REMATCH[2]}"
  else
    echo "$path"
  fi
}

echo "序列,帧数,跟踪成功,跟踪失败,关键帧,地图点,ATE_RMSE,ATE_中位,ATE_最大,RPE_平移,RPE_旋转,关联对,轨迹行数,wall_秒" > "$CSV"

SKIPPED=()
FAILED=()

for SEQ in "${SEQUENCES[@]}"; do
  DATASET=$(resolve_dataset "$(sequence_dataset "$SEQ")")
  if [ -z "$DATASET" ]; then
    echo "[$SEQ] 跳过：未找到 $(sequence_dataset "$SEQ")/groundtruth.txt（SFC_DATASET_ROOT=$ROOT）"
    SKIPPED+=("$SEQ")
    continue
  fi
  read -r FX FY CX CY <<< "$(sequence_intrinsics "$SEQ")"

  CFG="build/bench_${TAG}_${SEQ}.yaml"
  TRAJ="results/bench_${TAG}_${SEQ}.txt"
  LOG="results/bench_${TAG}_${SEQ}.log"
  JSON="results/bench_${TAG}_${SEQ}.json"

  cp "$TEMPLATE" "$CFG" || exit 1
  sed -i "s#datasetPath: .*#datasetPath: \"$(to_windows_path "$DATASET")\"#" "$CFG"
  sed -i "s#trajectoryPath: .*#trajectoryPath: \"${TRAJ}\"#" "$CFG"
  sed -i "s#logPath: .*#logPath: \"results/logs\"#" "$CFG"
  sed -i "s/^  fx: .*/  fx: ${FX}/; s/^  fy: .*/  fy: ${FY}/; \
          s/^  cx: .*/  cx: ${CX}/; s/^  cy: .*/  cy: ${CY}/" "$CFG"
  if [ -n "${SFC_BENCH_SED:-}" ]; then sed -i "$SFC_BENCH_SED" "$CFG"; fi

  START=$(date +%s)
  "$BIN" "$CFG" > "$LOG" 2>&1
  RC=$?
  END=$(date +%s)
  WALL=$((END - START))
  ROWS=$(wc -l < "$TRAJ" 2>/dev/null || echo 0)

  if [ "$RC" -ne 0 ] || [ "${ROWS:-0}" -eq 0 ]; then
    echo "[$SEQ] 失败：exit=$RC rows=$ROWS，日志尾部："
    tail -8 "$LOG"
    FAILED+=("$SEQ")
    continue
  fi

  # 运行日志里的一句话汇总：处理 N 帧，跟踪成功 M 帧，失败 K 帧，地图 X 关键帧 Y 点。
  SUMMARY=$(grep -a "已关闭" "$LOG" | tail -1)
  FRAMES=$(echo "$SUMMARY" | sed -n 's/.*处理 \([0-9]\+\) 帧.*/\1/p')
  TRACKED=$(echo "$SUMMARY" | sed -n 's/.*跟踪成功 \([0-9]\+\) 帧.*/\1/p')
  FAILEDF=$(echo "$SUMMARY" | sed -n 's/.*失败 \([0-9]\+\) 帧.*/\1/p')
  KFS=$(echo "$SUMMARY" | sed -n 's/.*地图 \([0-9]\+\) 关键帧.*/\1/p')
  POINTS=$(echo "$SUMMARY" | sed -n 's/.*关键帧 \([0-9]\+\) 点.*/\1/p')

  REPORT=$("$EVAL" "$DATASET/groundtruth.txt" "$TRAJ" --max-diff 0.02 --outlier 0.5 \
    --label "$SEQ" --out "$JSON" 2>&1)
  ATE_RMSE=$(echo "$REPORT" | sed -n 's/^ATE  RMSE *: \([-0-9.eE+]*\).*/\1/p')
  ATE_MED=$(echo "$REPORT" | sed -n 's/^ATE  中位数 *: \([-0-9.eE+]*\).*/\1/p')
  ATE_MAX=$(echo "$REPORT" | sed -n 's/^ATE  最大 *: \([-0-9.eE+]*\).*/\1/p')
  RPE_T=$(echo "$REPORT" | sed -n 's/^RPE 平移 RMSE *: \([-0-9.eE+]*\).*/\1/p')
  RPE_R=$(echo "$REPORT" | sed -n 's/^RPE 旋转 RMSE *: \([-0-9.eE+]*\).*/\1/p')
  PAIRS=$(echo "$REPORT" | sed -n 's/^关联采样对 *: \([0-9]\+\).*/\1/p')

  printf '%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n' \
    "$SEQ" "${FRAMES:-?}" "${TRACKED:-?}" "${FAILEDF:-?}" "${KFS:-?}" "${POINTS:-?}" \
    "${ATE_RMSE:-?}" "${ATE_MED:-?}" "${ATE_MAX:-?}" "${RPE_T:-?}" "${RPE_R:-?}" \
    "${PAIRS:-?}" "$ROWS" "$WALL" >> "$CSV"

  printf '[%s] 帧 %s（成功 %s）、KF %s、点 %s、ATE %s m、RPE %s m / %s°、%s s\n' \
    "$SEQ" "${FRAMES:-?}" "${TRACKED:-?}" "${KFS:-?}" "${POINTS:-?}" \
    "${ATE_RMSE:-?}" "${RPE_T:-?}" "${RPE_R:-?}" "$WALL"
done

echo
echo "结果写入 $CSV"
if [ ${#SKIPPED[@]} -gt 0 ]; then
  echo "跳过（数据集缺失）：${SKIPPED[*]}"
fi
if [ ${#FAILED[@]} -gt 0 ]; then
  echo "失败（看日志）：${FAILED[*]}"
  exit 1
fi
