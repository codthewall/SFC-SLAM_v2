#!/usr/bin/env bash
# P0-3 tie-break 邻域探针：在 depthScaleCorrection 的邻域上各跑一次，
# 同时把 Tracking.matchTieBreakMargin 强制写成给定值。
#
# 用法：scripts/probe_tiebreak.sh <margin> <depthScaleCorrection>
#   例：scripts/probe_tiebreak.sh 8 0.9620
#
# ## 为什么把两个参数写在一个脚本里
#
# 判据（交接文档 §22 P0-3）是「同一参数邻域上 ATE 的 σ 从 4.34 降到 2 mm 以内，
# 且中位数不劣化」。σ 只有在同一组 depthScaleCorrection 取值上测才有意义，
# 所以每一点都要同时钉住两个键，避免手工拼接 sed 时漏掉一个。
#
# ## 为什么要显式写 matchTieBreakMargin: 0
#
# 基线臂必须真的把键写出来（值 0 ＝关闭），而不是依赖「配置里没有这个键」——
# 后者会走 settings.cpp 的 optional 缺省分支，和显式 0 是两条代码路径，
# 虽然行为应当相同，但探针要证的是行为，不是应当。
set -u
cd /e/forwork/FishBot/SFC-SLAM_v2 || exit 1

MARGIN=${1:?需要 tie-break 带宽（Hamming 位），0 表示关闭}
SCALE=${2:?需要 depthScaleCorrection 取值，例如 0.9620}

NAME="tb_m${MARGIN}_s${SCALE#0.}"
EXTRA="s#^  depthScaleCorrection: .*#  depthScaleCorrection: ${SCALE}#; s#^  matchRatioTest: .*#&\n  matchTieBreakMargin: ${MARGIN}#"

bash build/probe_conn.sh "${NAME}" "${EXTRA}" \
  | grep -E "ATE  RMSE|RPE 平移 RMSE|RPE 旋转 RMSE|wall=|matchTieBreakMargin"
