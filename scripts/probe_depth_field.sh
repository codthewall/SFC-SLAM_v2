#!/usr/bin/env bash
# 深度形变场测量（计划 P2）：对一条序列跑两遍位姿口径，再对比低阶面。
#
#   1) oracle 口径：--gt，只作诊断上限（R-035，不进验收）
#   2) 部署口径：估轨迹，这才是 A1 立项/交付要看的数
#
# 用法：bash scripts/probe_depth_field.sh fr2_desk
#       bash scripts/probe_depth_field.sh fr1_desk2
# 产物：results/depth_field_<seq>_{gt,est}.csv 与同名 .txt 报告
set -euo pipefail

SEQ=${1:?用法: probe_depth_field.sh <fr1_desk2|fr2_desk>}
ROOT=${SFC_DATASET_ROOT:-/e/forwork/FishBot}
BIN=${SFC_PROBE_FIELD_BIN:-./build/msvc-release/sfc_probe_depth_field.exe}
STRIDE=${SFC_PROBE_FIELD_STRIDE:-5}
STEP=${SFC_PROBE_FIELD_STEP:-16}

case "$SEQ" in
  fr1_desk2)
    CFG=config/tum_freiburg1_desk2.yaml
    DATASET="$ROOT/rgbd_dataset_freiburg1_desk2/rgbd_dataset_freiburg1_desk2"
    TRAJ=results/bench_w0-fr1_desk2_fr1_desk2.txt
    ;;
  fr2_desk)
    CFG=config/tum_freiburg2_desk.yaml
    DATASET="$ROOT/rgbd_dataset_freiburg2_desk"
    TRAJ=results/bench_w0-fr2_desk_fr2_desk.txt
    ;;
  *)
    echo "未知序列 $SEQ" >&2
    exit 1
    ;;
esac

if [[ ! -f "$TRAJ" ]]; then
  echo "缺少估计轨迹 $TRAJ（先跑 scripts/bench.sh）" >&2
  exit 1
fi

for MODE in gt est; do
  OUT="results/depth_field_${SEQ}_${MODE}"
  if [[ "$MODE" == "gt" ]]; then
    "$BIN" "$CFG" --traj "$TRAJ" --gt "$DATASET/groundtruth.txt" \
      --stride "$STRIDE" --step "$STEP" --out "${OUT}.csv" --emit-field "${OUT}.yaml" \
      2>&1 | tee "${OUT}.txt"
  else
    "$BIN" "$CFG" --traj "$TRAJ" \
      --stride "$STRIDE" --step "$STEP" --out "${OUT}.csv" --emit-field "${OUT}.yaml" \
      2>&1 | tee "${OUT}.txt"
  fi
  echo
done
