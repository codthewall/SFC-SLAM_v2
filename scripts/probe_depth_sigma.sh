#!/bin/bash
# 深度残差权重探针：把 Optimization.depthSigmaRelativeMeters 设成给定值跑一遍 fr2_desk 全量。
#
# 用法：scripts/probe_depth_sigma.sh <relSigma> [depthScaleCorrection]
#   例：scripts/probe_depth_sigma.sh 0.01 0.9625
#
# relSigma = 0 时不注入该键（走缺省），用于验证「与旧实现逐位相同」。
set -euo pipefail
cd "$(dirname "$0")/.."

rel=${1:?用法: probe_depth_sigma.sh <relSigma> [scaleCorrection]}
correction=${2:-0.9625}

tag="ds$(echo "$rel" | tr -d '.')_s$(echo "$correction" | awk '{printf "%.6f", $1}' | sed 's/0*$//; s/\.$//' | tr -d '.')"
name="ds_${tag}"

expr="s#^  depthScaleCorrection: .*#  depthScaleCorrection: ${correction}#;"
if [ "$(awk -v v="$rel" 'BEGIN{print (v>0)?1:0}')" = "1" ]; then
  expr+=" s#^  depthSigmaMeters: .*#&\n  depthSigmaRelativeMeters: ${rel}#"
fi

bash build/probe_conn.sh "$name" "$expr" 2>&1 | tee "results/probe_fr2_${name}_summary.txt"
