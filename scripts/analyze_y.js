/**
 * 竖直方向（世界系 y）稳定性分析。
 *
 * 对齐方式：用真值与估计的**姿态**逐帧算 R_align = R_gt * R_est^T，取各欧拉角的
 * 中位数（对噪声鲁棒），再求平移均值。这样不需要 SVD，也不会被个别坏帧带偏。
 *
 * 用法: node scripts/analyze_y.js <gt.txt> <est.txt>
 */

const fs = require('fs');

const [, , gtPath, estPath] = process.argv;
if (!gtPath || !estPath) {
  console.error('用法: node scripts/analyze_y.js <gt.txt> <est.txt>');
  process.exit(2);
}

function readTum(path) {
  const rows = [];
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const trimmed = line.trim();
    if (!trimmed || trimmed.startsWith('#')) continue;
    const parts = trimmed.split(/\s+/).map(Number);
    if (parts.length < 8 || parts.some((value) => !Number.isFinite(value))) continue;
    rows.push({
      t: parts[0],
      p: [parts[1], parts[2], parts[3]],
      q: [parts[4], parts[5], parts[6], parts[7]],
    });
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
  const sy = -r[2][0];
  const pitch = Math.asin(Math.max(-1, Math.min(1, sy)));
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

function angleBetween(r) {
  // 小角度近似：轴线与旋转轴分量（误差通常 <2°，arcsin 足够）
  const roll = Math.atan2(r[2][1], r[2][2]);
  const pitch = Math.asin(Math.max(-1, Math.min(1, -r[2][0])));
  const yaw = Math.atan2(r[1][0], r[0][0]);
  return [yaw, pitch, roll];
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

// 1. 逐帧对齐旋转 → 每轴角度取中位
const angles = pairs.map((pair) => {
  const r = multiply(quatToMatrix(pair.gt.q), transpose(quatToMatrix(pair.est.q)));
  return eulerZyx(r);
});
const median = (values) => {
  const sorted = [...values].sort((a, b) => a - b);
  return sorted[Math.floor(sorted.length / 2)];
};
const rotation = matrixFromEuler([0, 1, 2].map((index) => median(angles.map((row) => row[index]))));

// 2. 平移取均值
const meanOf = (key, index) => pairs.reduce((sum, pair) => sum + pair[key].p[index], 0) / n;
const centroidGt = [meanOf('gt', 0), meanOf('gt', 1), meanOf('gt', 2)];
const centroidEst = [meanOf('est', 0), meanOf('est', 1), meanOf('est', 2)];
const rotationCenter = [0, 1, 2].map(
  (i) => rotation[i][0] * centroidEst[0] + rotation[i][1] * centroidEst[1] + rotation[i][2] * centroidEst[2],
);
const translation = [0, 1, 2].map((i) => centroidGt[i] - rotationCenter[i]);

const aligned = pairs.map((pair) => {
  const p = pair.est.p;
  return [0, 1, 2].map(
    (i) => rotation[i][0] * p[0] + rotation[i][1] * p[1] + rotation[i][2] * p[2] + translation[i],
  );
});
const error = aligned.map((point, index) =>
  [0, 1, 2].map((i) => (point[i] - pairs[index].gt.p[i]) * 1000),
);

const rms = (values) => Math.sqrt(values.reduce((sum, value) => sum + value * value, 0) / values.length);
const avg = (values) => values.reduce((sum, value) => sum + value, 0) / values.length;
const pct = (values, p) => {
  const sorted = [...values].sort((a, b) => a - b);
  return sorted[Math.min(sorted.length - 1, Math.floor(p * sorted.length))];
};
const distance = error.map((row) => Math.hypot(row[0], row[1], row[2]));

console.log(`关联 ${n} 帧，跨度 ${(pairs[n - 1].gt.t - pairs[0].gt.t).toFixed(1)} s`);
console.log('');
console.log('【逐轴绝对误差 mm】');
for (const [name, index] of [['x', 0], ['y 竖直', 1], ['z', 2]]) {
  const values = error.map((row) => Math.abs(row[index]));
  console.log(
    `  ${name.padEnd(7)} RMS ${rms(values).toFixed(2)}  中位 ${pct(values, 0.5).toFixed(2)}  最大 ${Math.max(...values).toFixed(2)}`,
  );
}
console.log(`  合计    RMS ${rms(distance).toFixed(2)}`);

const stepEst = [];
const stepGt = [];
const stepEstH = [];
const stepGtH = [];
for (let index = 1; index < n; index += 1) {
  stepEst.push((aligned[index][1] - aligned[index - 1][1]) * 1000);
  stepGt.push((pairs[index].gt.p[1] - pairs[index - 1].gt.p[1]) * 1000);
  stepEstH.push(Math.hypot(aligned[index][0] - aligned[index - 1][0], aligned[index][2] - aligned[index - 1][2]) * 1000);
  stepGtH.push(Math.hypot(pairs[index].gt.p[0] - pairs[index - 1].gt.p[0], pairs[index].gt.p[2] - pairs[index - 1].gt.p[2]) * 1000);
}
const stepError = stepEst.map((value, index) => value - stepGt[index]);
const accel = [];
const accelGt = [];
for (let index = 1; index < stepEst.length; index += 1) {
  accel.push(stepEst[index] - stepEst[index - 1]);
  accelGt.push(stepGt[index] - stepGt[index - 1]);
}

console.log('');
console.log('【竖直 y 的逐帧运动 mm/帧】');
console.log(`  真值增量 RMS ${rms(stepGt).toFixed(3)}  中位 |Δ| ${pct(stepGt.map(Math.abs), 0.5).toFixed(3)}`);
console.log(`  估计增量 RMS ${rms(stepEst).toFixed(3)}  中位 |Δ| ${pct(stepEst.map(Math.abs), 0.5).toFixed(3)}`);
console.log(`  增量误差 RMS ${rms(stepError).toFixed(3)}  中位 ${pct(stepError.map(Math.abs), 0.5).toFixed(3)}`);
console.log(
  `  y 加速度 RMS 估计 ${rms(accel).toFixed(3)} vs 真值 ${rms(accelGt).toFixed(3)} → 比值 ${(rms(accel) / Math.max(rms(accelGt), 1e-9)).toFixed(2)}`,
);
console.log(`  水平增量 RMS 估计 ${rms(stepEstH).toFixed(2)} vs 真值 ${rms(stepGtH).toFixed(2)}`);

const lag1 = (values) => {
  const m = avg(values);
  let num = 0;
  let den = 0;
  for (let index = 0; index < values.length; index += 1) {
    den += (values[index] - m) ** 2;
    if (index + 1 < values.length) num += (values[index] - m) * (values[index + 1] - m);
  }
  return den > 0 ? num / den : 0;
};
const yError = error.map((row) => row[1]);
console.log('');
console.log('【y 误差结构】');
console.log(`  lag1 自相关 ${lag1(yError).toFixed(3)}（>0.9 低频漂移；<0.3 逐帧白噪声）`);
console.log(`  RMS ${rms(yError).toFixed(2)}  极差 ${(Math.max(...yError) - Math.min(...yError)).toFixed(2)}`);
const windowSize = Math.max(20, Math.floor(n / 20));
const trend = [];
for (let index = 0; index + windowSize <= n; index += windowSize) {
  trend.push(avg(yError.slice(index, index + windowSize)).toFixed(0));
}
console.log(`  ${windowSize} 帧窗口 y 误差均值(mm): ${trend.join(' → ')}`);
const traveled = stepEstH.reduce((sum, value) => sum + value, 0) / 1000;
const drift = avg(yError.slice(-windowSize)) - avg(yError.slice(0, windowSize));
console.log(`  水平里程 ${traveled.toFixed(2)} m，首尾窗口 y 漂移 ${drift.toFixed(1)} mm`);

// 姿态：把估计姿态旋到真值系后，逐帧与真值比 roll/pitch/yaw，看倾斜是否跟着 y 误差走。
const tiltRows = pairs.map((pair, index) => {
  const estRot = multiply(rotation, quatToMatrix(pair.est.q));
  const err = angleBetween(multiply(transpose(quatToMatrix(pair.gt.q)), estRot));
  return {
    yaw: (err[0] * 180) / Math.PI,
    pitch: (err[1] * 180) / Math.PI,
    roll: (err[2] * 180) / Math.PI,
  };
});
console.log('');
console.log('【姿态误差（度）—— 倾斜漂移会直接投影成上下位移】');
for (const key of ['roll', 'pitch', 'yaw']) {
  const values = tiltRows.map((row) => row[key]);
  console.log(`  ${key.padEnd(5)} RMS ${rms(values).toFixed(3)}  均值 ${avg(values).toFixed(3)}  极差 ${(Math.max(...values) - Math.min(...values)).toFixed(3)}`);
}
const pitchTrend = [];
const yTrend = [];
for (let index = 0; index + windowSize <= n; index += windowSize) {
  pitchTrend.push(avg(tiltRows.slice(index, index + windowSize).map((row) => row.pitch)));
  yTrend.push(avg(yError.slice(index, index + windowSize)));
}
const correlation = (a, b) => {
  const ma = avg(a);
  const mb = avg(b);
  let num = 0;
  let da = 0;
  let db = 0;
  for (let index = 0; index < a.length; index += 1) {
    num += (a[index] - ma) * (b[index] - mb);
    da += (a[index] - ma) ** 2;
    db += (b[index] - mb) ** 2;
  }
  return da > 0 && db > 0 ? num / Math.sqrt(da * db) : 0;
};
console.log(`  pitch 误差 与 y 误差的窗口相关系数 ${correlation(pitchTrend, yTrend).toFixed(2)}（±1 表示倾斜漂移就是上下位移的来源）`);
console.log(`  pitch 窗口趋势(度): ${pitchTrend.map((value) => value.toFixed(2)).join(' → ')}`);

if (process.env.DUMP) {
  const lines = ['frame,yErr,pitchErr,rollErr'];
  for (let index = 0; index < n; index += 1) {
    lines.push([index, yError[index].toFixed(2), tiltRows[index].pitch.toFixed(3), tiltRows[index].roll.toFixed(3)].join(','));
  }
  fs.writeFileSync(process.env.DUMP, lines.join('\n'));
  console.log('series written to ' + process.env.DUMP);
}

// 竖直方向的「一次性跳变」：单帧 y 突跳超过 10 mm 的次数（这才会被看成抖动）
const jumps = stepError.filter((value) => Math.abs(value) > 10).length;
console.log('');
console.log(`【单帧 y 增量误差 >10 mm 的帧数】${jumps} / ${stepError.length}（占比 ${((jumps / stepError.length) * 100).toFixed(1)}%）`);
