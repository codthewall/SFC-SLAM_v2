#!/bin/bash
# 建点深度取样探针：把取样半径/跳变门限写进临时配置后跑一遍 fr2_desk 全量。
#
# 用法：scripts/probe_depth_sample.sh <radiusPixels> <discontinuityMeters> [depthScaleCorrection]
#   例：scripts/probe_depth_sample.sh 1 0.05 0.9625
#
# 只注入 LocalMapping 段里的两个键（用锚点插在 useMeasuredDepth 之后），其余参数
# 一律沿用 config/tum_freiburg2_desk.yaml。日志落在 results/probe_fr2_ds_<标签>.log。
set -euo pipefail
cd "$(dirname "$0")/.."

radius=${1:?用法: probe_depth_sample.sh <radius> <discontinuityMeters> [scaleCorrection]}
discontinuity=${2:?缺跳变门限，0 表示不剔除}
correction=${3:-0.9625}

tag="r${radius}_d${discontinuity}_s$(echo "$correction" | awk '{printf "%.6f", $1}' | sed 's/0*$//; s/\.$//' | tr -d '.')"
name="ds_${tag}"

expr="s#^  depthScaleCorrection: .*#  depthScaleCorrection: ${correction}#;"
expr+=" s#^  useMeasuredDepth: true#&\n  depthSampleRadiusPixels: ${radius}\n  depthSampleDiscontinuityMeters: ${discontinuity}#"

bash build/probe_conn.sh "$name" "$expr" 2>&1 | tee "results/probe_fr2_${name}.log"
