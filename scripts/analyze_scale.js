/**
 * 尺度来源分析：把「整段路径短 4.8%」拆成逐帧增量，看偏差是每一步都有（前端/BA 层面的
 * 系统性压缩），还是集中在一段时间里（全局漂移）。
 *
 * 对齐只用旋转，不用尺度：先把估计轨迹旋到真值系，再逐段比较步长，
 * 这样「步长比」本身就是尺度的直接读数，不会被对齐吸收。
 *
 * 用法: node scripts/analyze_scale.js <gt.txt> <est.txt> [窗口秒数=10]
 */

const fs = require('fs');

const [, , gtPath, estPath, windowArg] = process.argv;
if (!gtPath || !estPath) {
  console.error('用法: node scripts/analyze_scale.js <gt.txt> <est.txt> [窗口秒数]');
  process.exit(2);
}
const windowSeconds = windowArg ? Number(windowArg) : 10;

function readTum(path) {
  const rows = [];
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const trimmed = line.trim();
    if (!trimmed || trimmed.startsWith('#')) continue;
    const parts = trimmed.split(/\s+/).map(Number);
    if (parts.length < 8 || parts.some((value) => !Number.isFinite(value))) continue;
    rows.push({ t: parts[0], p: [parts[1], parts[2], parts[3]], q: parts.slice(4, 8) });
  }
  return rows.sort((a, b) => a.t - b.t);
}

function multiply(a, b) {
  return [0, 1, 2].map((i) => [0, 1, 2].map((j) => a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j]));
}
const transpose = (a) => [0, 1, 2].map((i) => [0, 1, 2].map((j) => a[j][i]));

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

function polar(matrix) {
  let x = matrix.map((row) => row.slice());
  for (let step = 0; step < 40; step += 1) {
    const inverseTranspose = transpose(inverse(x));
    x = [0, 1, 2].map((i) => [0, 1, 2].map((j) => 0.5 * (x[i][j] + inverseTranspose[i][j])));
  }
  return x;
}

const apply = (m, v) => [0, 1, 2].map((i) => m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2]);
const average = (values) => values.reduce((a, b) => a + b, 0) / values.length;
const median = (values) => {
  const sorted = [...values].sort((a, b) => a - b);
  const mid = sorted.length >> 1;
  return sorted.length % 2 ? sorted[mid] : 0.5 * (sorted[mid - 1] + sorted[mid]);
};

const groundTruth = readTum(gtPath);
const estimate = readTum(estPath);

const matched = [];
let cursor = 0;
for (const row of estimate) {
  while (cursor + 1 < groundTruth.length && groundTruth[cursor + 1].t <= row.t) cursor += 1;
  let best = null;
  for (const candidate of [groundTruth[cursor], groundTruth[cursor + 1]]) {
    if (!candidate) continue;
    if (Math.abs(candidate.t - row.t) <= 0.02 && (!best || Math.abs(candidate.t - row.t) < Math.abs(best.t - row.t))) {
      best = candidate;
    }
  }
  if (best) matched.push({ t: row.t, est: row.p, gt: best.p });
}

// 只用旋转对齐（H 去掉尺度信息也不影响 polar 给的方向）。
const estMean = [0, 1, 2].map((axis) => average(matched.map((m) => m.est[axis])));
const gtMean = [0, 1, 2].map((axis) => average(matched.map((m) => m.gt[axis])));
const covariance = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
for (const { est, gt } of matched) {
  for (let i = 0; i < 3; i += 1) {
    for (let j = 0; j < 3; j += 1) covariance[i][j] += (est[i] - estMean[i]) * (gt[j] - gtMean[j]);
  }
}
const rotation = transpose(polar(covariance));

const steps = [];
for (let i = 1; i < matched.length; i += 1) {
  const dt = matched[i].t - matched[i - 1].t;
  if (dt <= 0 || dt > 0.2) continue;
  const estStep = apply(rotation, matched[i].est).map((value, axis) => value - apply(rotation, matched[i - 1].est)[axis]);
  const gtStep = matched[i].gt.map((value, axis) => value - matched[i - 1].gt[axis]);
  const estLength = Math.hypot(...estStep);
  const gtLength = Math.hypot(...gtStep);
  if (gtLength < 1e-4) continue; // 静止帧的步长比是噪声，直接跳过
  steps.push({ t: matched[i].t, est: estLength, gt: gtLength, ratio: estLength / gtLength });
}

const ratios = steps.map((step) => step.ratio);
const totalEst = steps.reduce((sum, step) => sum + step.est, 0);
const totalGt = steps.reduce((sum, step) => sum + step.gt, 0);

console.log(`匹配 ${matched.length} 对，运动段 ${steps.length} 段（静止帧已跳过）`);
console.log(`路径总长  估计 ${totalEst.toFixed(3)} m / 真值 ${totalGt.toFixed(3)} m → 比值 ${(totalEst / totalGt).toFixed(4)}`);
console.log(`逐段步长比 均值 ${average(ratios).toFixed(4)} / 中位 ${median(ratios).toFixed(4)} / ` +
  `P10 ${ratios.slice().sort((a, b) => a - b)[Math.floor(ratios.length * 0.1)].toFixed(4)} / ` +
  `P90 ${ratios.slice().sort((a, b) => a - b)[Math.floor(ratios.length * 0.9)].toFixed(4)}`);

const windows = new Map();
for (const step of steps) {
  const index = Math.floor((step.t - steps[0].t) / windowSeconds);
  if (!windows.has(index)) windows.set(index, { est: 0, gt: 0 });
  const entry = windows.get(index);
  entry.est += step.est;
  entry.gt += step.gt;
}
console.log('');
console.log(`${windowSeconds} s 窗口的路径长比（估计/真值）:`);
console.log([...windows.values()].map((entry) => (entry.est / entry.gt).toFixed(3)).join(' '));

// 逐帧转角比：尺度问题不该影响转角，这里若也偏，说明是整体位姿问题而非纯平移尺度。
console.log('');
console.log('（下面这行用于对照：若步长比波动大而转角稳定，说明压缩是平移层面的）');
const stepLengths = steps.map((step) => step.est);
console.log(`步长 均值 ${(average(stepLengths) * 1000).toFixed(2)} mm / 最大 ${(Math.max(...stepLengths) * 1000).toFixed(2)} mm`);

// 不同时间跨度上的位移比：短跨度被逐帧抖动抬高，长跨度才接近真实尺度。
const LAGS = [1, 3, 5, 10, 30, 60, 150, 300];
console.log('');
console.log('不同时间跨度上的位移比（估计/真值，跨度越长抖动越被平掉）:');
for (const lag of LAGS) {
  let estSum = 0;
  let gtSum = 0;
  let weight = 0;
  for (let i = 0; i + lag < matched.length; i += 1) {
    const estA = apply(rotation, matched[i].est);
    const estB = apply(rotation, matched[i + lag].est);
    const estLength = Math.hypot(...estB.map((value, axis) => value - estA[axis]));
    const gtLength = Math.hypot(...matched[i + lag].gt.map((value, axis) => value - matched[i].gt[axis]));
    if (gtLength < 0.02) continue;
    estSum += estLength;
    gtSum += gtLength;
    weight += 1;
  }
  const seconds = (lag * 0.0333).toFixed(2);
  console.log(`  跨度 ${String(lag).padStart(3)} 帧 (${seconds}s)  n=${String(weight).padStart(4)}  比值 ${(estSum / gtSum).toFixed(4)}`);
}
