#!/bin/bash
# 时间戳体检：对本机已装的两条序列各跑一次 sfc_probe_time_sync，报告落 results/。
#
# 用法：scripts/probe_time_sync.sh [序列...]
#   省略时跑 fr1_desk2 fr2_desk（本机只有这两条，见 scripts/bench.sh 的说明）
#
# 环境变量：
#   SFC_DATASET_ROOT   数据集根目录（默认 /e/forwork/FishBot）
#   SFC_PROBE_BIN      探针（默认 build/msvc-release/sfc_probe_time_sync.exe）
#
# 只读数据集与 GT，不构造 System、不写管线状态。
set -u

cd "$(dirname "$0")/.." || exit 1

ROOT=${SFC_DATASET_ROOT:-/e/forwork/FishBot}
BIN=${SFC_PROBE_BIN:-./build/msvc-release/sfc_probe_time_sync.exe}

SEQUENCES=("$@")
if [ ${#SEQUENCES[@]} -eq 0 ]; then
  SEQUENCES=(fr1_desk2 fr2_desk)
fi

sequence_dataset() {
  case "$1" in
    fr1_desk | fr1_desk2 | fr1_room) echo "rgbd_dataset_freiburg1_${1#fr1_}" ;;
    fr2_desk) echo "rgbd_dataset_freiburg2_desk" ;;
    fr2_xyz) echo "rgbd_dataset_freiburg2_xyz" ;;
    fr3_office) echo "rgbd_dataset_freiburg3_office" ;;
    *) echo "rgbd_dataset_${1}" ;;
  esac
}

sequence_focal() {
  case "$1" in
    fr1_*) echo "525.0" ;;
    fr2_*) echo "520.9" ;;
    fr3_*) echo "535.4" ;;
    *) echo "521.0" ;;
  esac
}

mkdir -p results
if [ ! -x "$BIN" ]; then
  echo "找不到探针 $BIN（先构建：cmake --build build/msvc-release --target sfc_probe_time_sync）"
  exit 1
fi

FAILED=()
for SEQ in "${SEQUENCES[@]}"; do
  NAME=$(sequence_dataset "$SEQ")
  # 数据集有时是「同名目录套同名目录」，两种都认（与 bench.sh 同规则）。
  if [ -f "$ROOT/$NAME/$NAME/groundtruth.txt" ]; then
    DATASET="$ROOT/$NAME/$NAME"
  elif [ -f "$ROOT/$NAME/groundtruth.txt" ]; then
    DATASET="$ROOT/$NAME"
  else
    echo "[$SEQ] 跳过：未找到 $NAME/groundtruth.txt（SFC_DATASET_ROOT=$ROOT）"
    FAILED+=("$SEQ(missing)")
    continue
  fi
  OUT="results/probe_time_sync_${SEQ}.txt"
  echo "=== $SEQ ($DATASET) ==="
  # MSYS 会把 /e/... 当成 Windows 路径去转换，探针拿到的参数会变形。
  MSYS_NO_PATHCONV=1 "$BIN" --dataset "$DATASET" --focal "$(sequence_focal "$SEQ")" --out "$OUT" \
    2>&1 | tee "$OUT.log"
  echo
done

echo "报告：results/probe_time_sync_<序列>.txt"
if [ ${#FAILED[@]} -gt 0 ]; then
  echo "未跑：${FAILED[*]}"
fi
