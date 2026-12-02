#!/usr/bin/env bash
# fr2 前 N 帧的快速筛选探针：跑 Release 限帧 → 评测 → 一行结论。
#
# 为什么要它：全量一次 215–239 s，筛参数时一轮四点要 15 分钟，一天只能做两三个实验；
# 前 400 帧约 31 s，同样能看出「方向对不对、量级大不大」。限帧会换分支（关键帧数
# 与全量不同），所以这里的数只用于**筛**，任何采纳决定都必须再按 R-040 在全量上复核。
#
# 用法：scripts/probe_screen.sh <名字> ["sed 表达式(可选)"] [帧数=400]
# 例子：scripts/probe_screen.sh q004 's#^  depthSigmaRelativeMeters: .*#  depthSigmaRelativeMeters: 0.0\n  depthSigmaQuadraticMeters: 0.004#'
set -u
cd /e/forwork/FishBot/SFC-SLAM_v2 || exit 1
NAME=${1:?需要名字}
EXTRA=${2:-}
FRAMES=${3:-400}
CFG="build/screen_fr2_${NAME}.yaml"
TRAJ="results/screen_fr2_${NAME}.txt"
LOG="results/screen_fr2_${NAME}.stdout"
GT=/e/forwork/FishBot/rgbd_dataset_freiburg2_desk/groundtruth.txt

mkdir -p results
cp config/tum_freiburg2_desk.yaml "$CFG"
sed -i "s#trajectoryPath: .*#trajectoryPath: \"${TRAJ}\"#" "$CFG"
sed -i "s#logPath: .*#logPath: \"results/logs\"#" "$CFG"
if [ -n "$EXTRA" ]; then sed -i "$EXTRA" "$CFG"; fi

START=$(date +%s)
./build/msvc-probe/sfc_slam_run.exe "$CFG" --max-frames "$FRAMES" > "$LOG" 2>&1
RC=$?
END=$(date +%s)
ROWS=$(wc -l < "$TRAJ" 2>/dev/null || echo 0)
echo "[$NAME] frames<=$FRAMES wall=$((END-START))s exit=$RC rows=$ROWS"
if [ "$RC" -ne 0 ] || [ "$ROWS" -eq 0 ]; then tail -15 "$LOG"; exit 1; fi
./build/msvc/sfc_evaluate.exe "$GT" "$TRAJ" \
  --max-diff 0.02 --outlier 0.5 --label "$NAME" 2>&1 \
  | grep -E "关联采样对|ATE  RMSE|RPE 平移 RMSE|RPE 旋转 RMSE|关键帧" | sed "s/^/[$NAME] /"
