#!/bin/bash
# 深度回灌探针：把 LocalMapping.foldTrackingDepth 打开后跑一遍 fr2_desk 全量。
#
# 用法：scripts/probe_depth_fold.sh <maxDeltaMeters> [depthScaleCorrection]
#   例：scripts/probe_depth_fold.sh 0.10 0.9625
#
# 只注入 foldTrackingDepth / foldTrackingDepthMaxDeltaMeters 两个键（锚在
# useMeasuredDepth 之后），其余参数沿用 config/tum_freiburg2_desk.yaml。
set -euo pipefail
cd "$(dirname "$0")/.."

delta=${1:?用法: probe_depth_fold.sh <maxDeltaMeters> [scaleCorrection]}
correction=${2:-0.9625}

tag="df$(echo "$delta" | tr -d '.')_s$(echo "$correction" | awk '{printf "%.6f", $1}' | sed 's/0*$//; s/\.$//' | tr -d '.')"
name="df_${tag}"

expr="s#^  depthScaleCorrection: .*#  depthScaleCorrection: ${correction}#;"
expr+=" s#^  useMeasuredDepth: true#&\n  foldTrackingDepth: true\n  foldTrackingDepthMaxDeltaMeters: ${delta}#"

bash build/probe_conn.sh "$name" "$expr" 2>&1 | tee "results/probe_fr2_${name}_summary.txt"
