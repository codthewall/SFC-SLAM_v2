/**
 * 姿态误差的起始时刻定位：pitch/roll/yaw 误差从第几帧开始偏，是"开局就歪"还是"逐帧漂"。
 *
 * 对齐方式与 analyze_y.js 完全一致（逐帧 R_gt·R_est^T 的欧拉角取中位数，平移取均值），
 * 这样两边的姿态误差数字可以直接对照。
 *
 * 用法: node scripts/analyze_attitude_onset.js <gt.txt> <est.txt> [阈值度=1.0] [稳定帧数=10]
 *
 * 输出：
 *   1) 前 40 帧的逐帧姿态误差（度）——看开局有没有台阶
 *   2) 首次越过阈值的帧号与时刻，以及该帧的水平里程
 *   3) pitch 误差积分对 y 位移的预测，与实测 y 误差对照（判断是不是积分关系）
 */

const fs = require('fs');

const [, , gtPath, estPath, thresholdArg, holdArg] = process.argv;
if (!gtPath || !estPath) {
  console.error('用法: node scripts/analyze_attitude_onset.js <gt.txt> <est.txt> [阈值度] [稳定帧数]');
  process.exit(2);
}
const thresholdDeg = thresholdArg ? Number(thresholdArg) : 1.0;
const holdFrames = holdArg ? Number(holdArg) : 10;

function readTum(path) {
  const rows = [];
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const trimmed = line.trim();
    if (!trimmed || trimmed.startsWith('#')) continue;
    const parts = trimmed.split(/\s+/).map(Number);
    if (parts.length < 8 || parts.some((value) => !Number.isFinite(value))) continue;
    rows.push({ t: parts[0], p: [parts[1], parts[2], parts[3]], q: [parts[4], parts[5], parts[6], parts[7]] });
  }
  return rows.sort((a, b) => a.t - b.t);
}

function quatToMatrix(q) {
  const [x, y, z, w] = q;
  const norm = Math.hypot(x, y, z, w) || 1;
  const [qx, qy, qz, qw] = [x / norm, y / norm, z / norm, w / norm];
  return [
    [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
    [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
    [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
  ];
}

const multiply = (a, b) =>
  [0, 1, 2].map((i) => [0, 1, 2].map((j) => a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j]));
const transpose = (a) => [0, 1, 2].map((i) => [0, 1, 2].map((j) => a[j][i]));

function eulerZyx(r) {
  const pitch = Math.asin(Math.max(-1, Math.min(1, -r[2][0])));
  const roll = Math.atan2(r[2][1], r[2][2]);
  const yaw = Math.atan2(r[1][0], r[0][0]);
  return [yaw, pitch, roll];
}

function matrixFromEuler([yaw, pitch, roll]) {
  const cy = Math.cos(yaw);
  const sy = Math.sin(yaw);
  const cp = Math.cos(pitch);
  const sp = Math.sin(pitch);
  const cr = Math.cos(roll);
  const sr = Math.sin(roll);
  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
}

const gt = readTum(gtPath);
const est = readTum(estPath);
const tolerance = 0.02;
const pairs = [];
let cursor = 0;
for (const sample of est) {
  while (cursor + 1 < gt.length && Math.abs(gt[cursor + 1].t - sample.t) <= Math.abs(gt[cursor].t - sample.t)) {
    cursor += 1;
  }
  if (Math.abs(gt[cursor].t - sample.t) <= tolerance) {
    pairs.push({ gt: gt[cursor], est: sample });
  }
}
const n = pairs.length;
if (n < 20) {
  console.error(`关联太少：${n}`);
  process.exit(1);
}

const median = (values) => {
  const sorted = [...values].sort((a, b) => a - b);
  return sorted[Math.floor(sorted.length / 2)];
};

const rawAngles = pairs.map((pair) => eulerZyx(multiply(quatToMatrix(pair.gt.q), transpose(quatToMatrix(pair.est.q)))));
const rotation = matrixFromEuler([0, 1, 2].map((index) => median(rawAngles.map((row) => row[index]))));

// 对齐后的逐帧姿态误差（度）：R_err = R_gt · (R_align · R_est)^T
const angleError = pairs.map((pair) => {
  const alignedEst = multiply(rotation, quatToMatrix(pair.est.q));
  const errorRotation = multiply(quatToMatrix(pair.gt.q), transpose(alignedEst));
  const [yaw, pitch, roll] = eulerZyx(errorRotation);
  return [yaw * 180 / Math.PI, pitch * 180 / Math.PI, roll * 180 / Math.PI];
});

const deg = (value) => value.toFixed(2).padStart(7);
console.log(`关联 ${n} 帧，跨度 ${(pairs[n - 1].gt.t - pairs[0].gt.t).toFixed(2)} s`);
console.log('');
console.log('【前 40 帧逐帧姿态误差（度）】');
console.log('  帧      时刻      yaw    pitch     roll');
for (let index = 0; index < Math.min(40, n); ++index) {
  const [yaw, pitch, roll] = angleError[index];
  console.log(
    `${String(index).padStart(4)}  ${pairs[index].gt.t.toFixed(3)}  ${deg(yaw)}  ${deg(pitch)}  ${deg(roll)}`,
  );
}

function onset(series, label) {
  for (let index = 0; index + holdFrames <= n; ++index) {
    let holds = true;
    for (let offset = 0; offset < holdFrames; ++offset) {
      if (Math.abs(series[index + offset]) <= thresholdDeg) {
        holds = false;
        break;
      }
    }
    if (holds) {
      return { index, label };
    }
  }
  return { index: -1, label };
}

console.log('');
console.log(`【首次连续 ${holdFrames} 帧超过 ${thresholdDeg}° 的时刻】`);
for (const [label, index] of [['pitch', 1], ['roll', 2], ['yaw', 0]]) {
  const found = onset(angleError.map((row) => row[index]), label);
  if (found.index < 0) {
    console.log(`  ${label.padEnd(6)} 全段没有连续 ${holdFrames} 帧超过阈值`);
    continue;
  }
  const pair = pairs[found.index];
  console.log(
    `  ${label.padEnd(6)} 第 ${found.index} 帧（t=${pair.gt.t.toFixed(3)}，相对起点 ${(pair.gt.t - pairs[0].gt.t).toFixed(2)} s）`,
  );
}

// pitch 误差积分 → 预测 y 位移误差：dy ≈ -∫ sin(pitch_err)·v_horizontal dt
const limits = pairs.slice(1).map((pair, index) => {
  const dt = pair.gt.t - pairs[index].gt.t;
  const dx = pair.gt.p[0] - pairs[index].gt.p[0];
  const dz = pair.gt.p[2] - pairs[index].gt.p[2];
  const travel = Math.hypot(dx, dz);
  const pitchError = angleError[index][1] * Math.PI / 180;
  return Math.sin(pitchError) * travel * 1000;
});
let accumulated = 0;
const predicted = limits.map((value) => (accumulated += value));

// 实测 y 误差：按 analyze_y 的口径先做刚体对齐（姿态取中位、平移取质心差），再取 y 分量
const sumOf = (key, index) => pairs.reduce((sum, pair) => sum + pair[key].p[index], 0) / n;
const centroidGt = [0, 1, 2].map((index) => sumOf('gt', index));
const centroidEst = [0, 1, 2].map((index) => sumOf('est', index));
const rotationCenter = [0, 1, 2].map(
  (i) => rotation[i][0] * centroidEst[0] + rotation[i][1] * centroidEst[1] + rotation[i][2] * centroidEst[2],
);
const translation = [0, 1, 2].map((i) => centroidGt[i] - rotationCenter[i]);

const measuredErrorY = pairs.map((pair) => {
  const p = pair.est.p;
  const alignedY = rotation[1][0] * p[0] + rotation[1][1] * p[1] + rotation[1][2] * p[2] + translation[1];
  return (alignedY - pair.gt.p[1]) * 1000;
});
const smooth = (series, halfWindow) =>
  series.map((_, index) => {
    const start = Math.max(0, index - halfWindow);
    const end = Math.min(series.length, index + halfWindow + 1);
    let total = 0;
    for (let i = start; i < end; ++i) total += series[i];
    return total / (end - start);
  });
const observed = smooth(measuredErrorY, 10);
const correlate = (a, b) => {
  const meanA = a.reduce((s, v) => s + v, 0) / a.length;
  const meanB = b.reduce((s, v) => s + v, 0) / b.length;
  let num = 0;
  let denA = 0;
  let denB = 0;
  for (let i = 0; i < a.length; ++i) {
    num += (a[i] - meanA) * (b[i] - meanB);
    denA += (a[i] - meanA) ** 2;
    denB += (b[i] - meanB) ** 2;
  }
  return num / Math.sqrt(denA * denB || 1);
};

console.log('');
console.log('【pitch 误差积分的预测 vs 实测 y 误差（去均值后）】');
const predictedCentered = predicted.map((v) => v - predicted.reduce((s, x) => s + x, 0) / predicted.length);
const observedCentered = observed.map((v) => v - observed.reduce((s, x) => s + x, 0) / observed.length);
const rms = (values) => Math.sqrt(values.reduce((s, v) => s + v * v, 0) / values.length);
console.log(`  预测 RMS ${rms(predictedCentered).toFixed(2)} mm / 实测 RMS ${rms(observedCentered).toFixed(2)} mm`);
console.log(`  相关系数（全程）${correlate(predictedCentered, observedCentered).toFixed(3)}`);
const prefixCount = Math.min(n, Number(process.env.PREFIX_FRAMES || 129));
console.log(
  `  相关系数（前 ${prefixCount} 帧）${correlate(predictedCentered.slice(0, prefixCount), observedCentered.slice(0, prefixCount)).toFixed(3)}`,
);
console.log(`  预测首尾差 ${(predicted[predicted.length - 1] - predicted[0]).toFixed(1)} mm`);
console.log(`  实测首尾差 ${(observed[observed.length - 1] - observed[0]).toFixed(1)} mm`);
console.log('');
console.log('  帧    预测mm   实测mm');
for (const index of [0, 10, 20, 40, 60, 80, 100, 128, 200, 300, 400, n - 1]) {
  if (index >= predictedCentered.length) continue;
  console.log(
    `${String(index).padStart(5)} ${predictedCentered[index].toFixed(1).padStart(8)} ${observedCentered[index].toFixed(1).padStart(8)}`,
  );
}
