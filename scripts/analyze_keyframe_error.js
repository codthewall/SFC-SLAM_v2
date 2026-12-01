/**
 * 逐帧误差分布分析：误差是集中在关键帧边界（前端问题），还是均匀铺在全轨迹（几何/数据底噪）。
 *
 * 对齐方式沿用 analyze_y.js：用真值与估计的**姿态**逐帧算 R_align = R_gt * R_est^T，
 * 取各欧拉角的中位数（对噪声鲁棒），再求平移均值。不做 SVD，避免个别坏帧带偏对齐。
 *
 * 用法: node scripts/analyze_keyframe_error.js <gt.txt> <est.txt> <run.log> [窗口秒数=5]
 */

const fs = require('fs');

const [, , gtPath, estPath, logPath, windowArg] = process.argv;
if (!gtPath || !estPath || !logPath) {
  console.error('用法: node scripts/analyze_keyframe_error.js <gt.txt> <est.txt> <run.log> [窗口秒数]');
  process.exit(2);
}
const windowSeconds = windowArg ? Number(windowArg) : 5;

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
  const norm = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  const [x, y, z, w] = q.map((value) => value / norm);
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}

const multiply = (a, b) =>
  [0, 1, 2].map((i) => [0, 1, 2].map((j) => a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j]));
const transpose = (a) => [0, 1, 2].map((i) => [0, 1, 2].map((j) => a[j][i]));

function eulerZyx(r) {
  const sy = -r[2][0];
  if (Math.abs(sy) >= 1) {
    return [Math.atan2(-r[1][2], r[1][1]), Math.atan2(sy, 0), 0];
  }
  return [Math.atan2(r[1][0], r[0][0]), Math.asin(sy), Math.atan2(r[2][1], r[2][2])];
}

function median(values) {
  const sorted = [...values].sort((a, b) => a - b);
  const mid = sorted.length >> 1;
  return sorted.length % 2 ? sorted[mid] : 0.5 * (sorted[mid - 1] + sorted[mid]);
}

function angleDelta(a, b) {
  let delta = a - b;
  while (delta > Math.PI) delta -= 2 * Math.PI;
  while (delta < -Math.PI) delta += 2 * Math.PI;
  return delta;
}

const groundTruth = readTum(gtPath);
const estimate = readTum(estPath);

// 与 sfc_evaluate 一致：只接受 0.02 s 内有真值采样的帧，避免跨空档插值算错。
const matched = [];
let cursor = 0;
for (const row of estimate) {
  while (cursor + 1 < groundTruth.length && groundTruth[cursor + 1].t <= row.t) cursor += 1;
  const candidates = [groundTruth[cursor], groundTruth[cursor + 1]].filter(Boolean);
  let best = null;
  for (const candidate of candidates) {
    const gap = Math.abs(candidate.t - row.t);
    if (gap <= 0.02 && (!best || gap < Math.abs(best.t - row.t))) best = candidate;
  }
  if (best) matched.push({ t: row.t, est: row, gt: best });
}

// 刚体对齐（Umeyama，不含尺度）：H = Σ(est-ē)(gt-ḡ)^T，R = polar(H)^T。
// polar 用牛顿迭代 X ← ½(X + X^{-T})，三阶矩阵收敛很快，不需要 SVD。
function determinant(a) {
  return (
    a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) -
    a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
    a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
  );
}

function inverse(a) {
  const d = determinant(a);
  return [
    [(a[1][1] * a[2][2] - a[1][2] * a[2][1]) / d, (a[0][2] * a[2][1] - a[0][1] * a[2][2]) / d, (a[0][1] * a[1][2] - a[0][2] * a[1][1]) / d],
    [(a[1][2] * a[2][0] - a[1][0] * a[2][2]) / d, (a[0][0] * a[2][2] - a[0][2] * a[2][0]) / d, (a[0][2] * a[1][0] - a[0][0] * a[1][2]) / d],
    [(a[1][0] * a[2][1] - a[1][1] * a[2][0]) / d, (a[0][1] * a[2][0] - a[0][0] * a[2][1]) / d, (a[0][0] * a[1][1] - a[0][1] * a[1][0]) / d],
  ];
}

function polarFactorization(matrix) {
  let x = matrix.map((row) => row.slice());
  for (let step = 0; step < 40; step += 1) {
    const inverseTranspose = transpose(inverse(x));
    x = [0, 1, 2].map((i) => [0, 1, 2].map((j) => 0.5 * (x[i][j] + inverseTranspose[i][j])));
  }
  return x;
}

const average = (values) => values.reduce((a, b) => a + b, 0) / values.length;
const estimateMean = [0, 1, 2].map((axis) => average(matched.map(({ est }) => est.p[axis])));
const referenceMean = [0, 1, 2].map((axis) => average(matched.map(({ gt }) => gt.p[axis])));
const covariance = [
  [0, 0, 0],
  [0, 0, 0],
  [0, 0, 0],
];
for (const { est, gt } of matched) {
  for (let i = 0; i < 3; i += 1) {
    for (let j = 0; j < 3; j += 1) {
      covariance[i][j] += (est.p[i] - estimateMean[i]) * (gt.p[j] - referenceMean[j]);
    }
  }
}
const rotation = transpose(polarFactorization(covariance));

const apply = (m, v) => [0, 1, 2].map((i) => m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2]);
const translation = [0, 1, 2].map((axis) =>
  referenceMean[axis] - apply(rotation, estimateMean)[axis]);
console.log(`对齐 R 行列式 ${determinant(rotation).toFixed(9)}（刚体应为 +1）`);

for (const entry of matched) {
  const predicted = apply(rotation, entry.est.p).map((value, axis) => value + translation[axis]);
  entry.error = Math.hypot(...predicted.map((value, axis) => value - entry.gt.p[axis]));
}

// 关键帧时间点来自 system_mapping.cpp 的 info 日志。
const keyframePattern = /新增关键帧\s+(\d+)\s+@\s+([\d.]+)\s+秒/g;
const keyframeTimes = [];
const logText = fs.readFileSync(logPath, 'utf8');
let hit = keyframePattern.exec(logText);
while (hit) {
  keyframeTimes.push(Number(hit[2]));
  hit = keyframePattern.exec(logText);
}
keyframeTimes.sort((a, b) => a - b);

const sumSquares = (values) => values.reduce((total, value) => total + value * value, 0);
const rms = (values) => (values.length ? Math.sqrt(sumSquares(values) / values.length) : NaN);
const mean = (values) => (values.length ? values.reduce((a, b) => a + b, 0) / values.length : NaN);

const overall = matched.map((entry) => entry.error);
const printGroup = (label, values) => {
  if (!values.length) {
    console.log(`${label.padEnd(22)} 无样本`);
    return;
  }
  console.log(
    `${label.padEnd(22)} n=${String(values.length).padStart(5)}  RMS=${(rms(values) * 1000).toFixed(2)} mm  ` +
      `均值=${(mean(values) * 1000).toFixed(2)} mm  中位=${(median(values) * 1000).toFixed(2)} mm  ` +
      `最大=${(Math.max(...values) * 1000).toFixed(2)} mm`,
  );
};

console.log(`真值 ${groundTruth.length} 行 / 估计 ${estimate.length} 行 / 匹配 ${matched.length} 对 / 关键帧 ${keyframeTimes.length} 个`);
console.log('');
printGroup('全部帧', overall);

// 按「距离最近关键帧的帧数」分组：关键帧本身就是 0。
const distanceToNearest = matched.map((entry) => {
  let nearest = Infinity;
  let index = -Infinity;
  for (let i = 0; i < keyframeTimes.length; i += 1) {
    const gap = Math.abs(keyframeTimes[i] - entry.t);
    if (gap < nearest) {
      nearest = gap;
      index = i;
    }
  }
  return { nearest, index };
});

const buckets = new Map();
const bucketOf = (entry, info) => {
  if (info.nearest <= 0.02) return '关键帧本身';
  // 用「上一关键帧之后过了几帧」更贴近问题：关键帧边界处的帧 vs 窗口中间的帧。
  const previous = keyframeTimes.filter((value) => value <= entry.t + 1e-6).pop();
  if (previous === undefined) return '首个关键帧之前';
  const elapsed = entry.t - previous;
  const gaps = keyframeTimes.filter((value) => value > previous);
  const span = gaps.length ? gaps[0] - previous : elapsed;
  const ratio = span > 0 ? elapsed / span : 0;
  if (ratio < 0.25) return '关键帧后 0-25%';
  if (ratio < 0.5) return '关键帧后 25-50%';
  if (ratio < 0.75) return '关键帧后 50-75%';
  return '关键帧后 75-100%';
};
for (let i = 0; i < matched.length; i += 1) {
  const label = bucketOf(matched[i], distanceToNearest[i]);
  if (!buckets.has(label)) buckets.set(label, []);
  buckets.get(label).push(matched[i].error);
}
console.log('');
for (const label of ['关键帧本身', '关键帧后 0-25%', '关键帧后 25-50%', '关键帧后 50-75%', '关键帧后 75-100%', '首个关键帧之前']) {
  if (buckets.has(label)) printGroup(label, buckets.get(label));
}

// 误差增长率：把误差当作时间的函数，看它是一路累积（漂移）还是原地抖动。
let growthSum = 0;
let growthWeight = 0;
for (let i = 1; i < matched.length; i += 1) {
  const dt = matched[i].t - matched[i - 1].t;
  if (dt <= 0 || dt > 0.2) continue;
  growthSum += Math.abs(matched[i].error - matched[i - 1].error);
  growthWeight += dt;
}
console.log('');
console.log(`误差逐帧变化率 ${(growthSum / growthWeight).toFixed(2)} mm/s（0 表示完全平滑，只有整体偏置）`);

// 逐窗口 RMS 序列，用来看误差是随时间单调长还是振荡。
const startTime = matched[0].t;
const windows = new Map();
for (const entry of matched) {
  const index = Math.floor((entry.t - startTime) / windowSeconds);
  if (!windows.has(index)) windows.set(index, []);
  windows.get(index).push(entry.error);
}
const series = [...windows.entries()].sort((a, b) => a[0] - b[0]);
console.log('');
console.log(`${windowSeconds} s 窗口 RMS 序列（mm）:`);
console.log(series.map(([, values]) => (rms(values) * 1000).toFixed(1)).join(' '));
