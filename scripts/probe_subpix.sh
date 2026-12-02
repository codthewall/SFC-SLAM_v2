#!/usr/bin/env bash
# 亚像素精化探针：按 depthScaleCorrection 邻域跑全量 fr2_desk，验证 ORB 精化窗口的效果。
# 用法：scripts/probe_subpix.sh <window> <depthScaleCorrection>
#   window = 0 表示关闭（与旧实现逐位相同）。
set -u
cd /e/forwork/FishBot/SFC-SLAM_v2 || exit 1
WINDOW=${1:?需要精化窗口半径}
CORRECTION=${2:?需要 depthScaleCorrection}
NAME="subspx_${WINDOW}_$(printf "%.6f" "$CORRECTION" | sed 's#0\.##; s#0*$##')"
SUBPIX=""
if [ "$WINDOW" != "0" ]; then
  SUBPIX="s#^  gridCellSize: 32#  gridCellSize: 32\n  subpixelRefineWindow: ${WINDOW}#;"
fi
build/probe_conn.sh "$NAME" "${SUBPIX} s#^  depthScaleCorrection: .*#  depthScaleCorrection: ${CORRECTION}#"
