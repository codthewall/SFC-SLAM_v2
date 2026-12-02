#!/usr/bin/env node
// 单步误差的方向/大小分解：判定随机游走的「每步」到底是转角错了还是长度错了。
//
// ## 为什么按关键帧步长算
// 跟踪是对着上一个关键帧做 PnP，所以「一步」= 相邻两个关键帧之间的位移。逐帧增量
// 误差只有 1.4 mm，那是平滑后的结果；关键帧步长才是每次估计真正独立犯的错。
//
// ## 为什么按步长分层看
// 方向角误差 = asin(横向误差 / 步长)。步长接近 0 时方向角会被横向噪声放大成任意角度，
// 这是测量伪影，不是真实的转角错误。必须先把短步长分出来，确认长步长上的角度误差
// 不会随步长缩小而消失，才能说「方向误差是真的」。
//
// ## 为什么必须先做刚体对齐
// 估计轨迹在「首帧相机系」，TUM 真值在「Vicon 世界系」，两者差一个固定旋转。
// 不对齐就比逐帧方向，等于把两个不同坐标系里的向量直接相减：方向角会退化成
// 接近 90° 的随机值（实测 87-95°），而同期 ATE 只有 32 mm —— 自相矛盾。
// 所以先解 6 自由度刚体变换，把估计搬进真值系，再算步长。
//
// ## 输出
// 步长四分位分层 + 过滤短步长后的方向/大小能量占比。
//
// 用法：node scripts/analyze_step_direction.js <groundtruth.txt> <trajectory.txt> <run.log>

const fs = require('fs');

function loadTum(path) {
  const rows = [];
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const text = line.trim();
    if (!text || text.startsWith('#')) continue;
    const fields = text.split(/\s+/);
    if (fields.length < 8) continue;
    const values = fields.map(Number);
    if (!values.every(Number.isFinite)) continue;
    rows.push({ time: values[0], p: [values[1], values[2], values[3]] });
  }
  rows.sort((a, b) => a.time - b.time);
  return rows;
}

function loadKeyFrameTimes(logPath) {
  const text = fs.readFileSync(logPath, 'utf8');
  const pattern = /新增关键帧 (\d+) @ ([\d.]+) 秒/g;
  const times = [];
  let match;
  while ((match = pattern.exec(text)) !== null) times.push(Number(match[2]));
  times.sort((a, b) => a - b);
  return times;
}

function associate(gt, est, maxGapSeconds = 0.02) {
  const pairs = [];
  let cursor = 0;
  for (const sample of est) {
    while (
      cursor + 1 < gt.length &&
      Math.abs(gt[cursor + 1].time - sample.time) <= Math.abs(gt[cursor].time - sample.time)
    ) {
      cursor += 1;
    }
    const nearest = gt[cursor];
    if (!nearest || Math.abs(nearest.time - sample.time) > maxGapSeconds) continue;
    pairs.push({ time: sample.time, gt: nearest.p, est: sample.p });
  }
  pairs.sort((a, b) => a.time - b.time);
  return pairs;
}

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const norm = (v) => Math.hypot(v[0], v[1], v[2]);
const rms = (values) =>
  Math.sqrt(values.reduce((sum, x) => sum + x * x, 0) / Math.max(values.length, 1));
const median = (values) => {
  const sorted = [...values].sort((a, b) => a - b);
  return sorted[Math.floor(sorted.length / 2)];
};

const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];

const determinant3 = (m) =>
  m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
  m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
  m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);

function invert3(m) {
  const det = determinant3(m);
  if (Math.abs(det) < 1e-12) return null;
  return [
    [
      (m[1][1] * m[2][2] - m[1][2] * m[2][1]) / det,
      (m[0][2] * m[2][1] - m[0][1] * m[2][2]) / det,
      (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / det,
    ],
    [
      (m[1][2] * m[2][0] - m[1][0] * m[2][2]) / det,
      (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / det,
      (m[0][2] * m[1][0] - m[0][0] * m[1][2]) / det,
    ],
    [
      (m[1][0] * m[2][1] - m[1][1] * m[2][0]) / det,
      (m[0][1] * m[2][0] - m[0][0] * m[2][1]) / det,
      (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / det,
    ],
  ];
}

const matMul = (a, b) => a.map((row, i) => [0, 1, 2].map((j) => row.reduce((sum, _, k) => sum + a[i][k] * b[k][j], 0)));
const matT = (m) => [0, 1, 2].map((i) => [0, 1, 2].map((j) => m[j][i]));
const applyM = (m, v) => [0, 1, 2].map((i) => m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2]);

/// 极分解：A = R · U，R 是最近的正交阵（可能含反射）。牛顿迭代 R ← (R + R⁻ᵀ)/2。
/// 不用 Horn 四元数：那条路要解 4×4 特征向量，幂迭代容易收敛到模最大的负特征值，
/// 解出随机旋转（曾在 analyze_deformation.js 里量出 2507 mm 的错误 RMS）。
function polarRotation(m) {
  let current = m;
  for (let i = 0; i < 100; i += 1) {
    const inverse = invert3(matT(current));
    if (inverse === null) break;
    const next = [
      [0, 1, 2].map((j) => 0.5 * (current[0][j] + inverse[0][j])),
      [0, 1, 2].map((j) => 0.5 * (current[1][j] + inverse[1][j])),
      [0, 1, 2].map((j) => 0.5 * (current[2][j] + inverse[2][j])),
    ];
    const delta = Math.max(
      ...[0, 1, 2].flatMap((r) => [0, 1, 2].map((c) => Math.abs(next[r][c] - current[r][c])))
    );
    current = next;
    if (delta < 1e-14) break;
  }
  return current;
}

/// 解「真值 → 估计」的刚体变换：align · (gt − centroidGt) ≈ est − centroidEst。
function solveRigidToEstimate(pairs) {
  const centroidGt = [0, 0, 0];
  const centroidEst = [0, 0, 0];
  for (const pair of pairs) {
    centroidGt[0] += pair.gt[0];
    centroidGt[1] += pair.gt[1];
    centroidGt[2] += pair.gt[2];
    centroidEst[0] += pair.est[0];
    centroidEst[1] += pair.est[1];
    centroidEst[2] += pair.est[2];
  }
  const n = Math.max(pairs.length, 1);
  for (let i = 0; i < 3; i += 1) {
    centroidGt[i] /= n;
    centroidEst[i] /= n;
  }
  const crossCovariance = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  for (const pair of pairs) {
    const g = sub(pair.gt, centroidGt);
    const e = sub(pair.est, centroidEst);
    for (let i = 0; i < 3; i += 1) {
      for (let j = 0; j < 3; j += 1) crossCovariance[i][j] += e[i] * g[j];
    }
  }
  return {
    rotation: polarRotation(crossCovariance),
    centroidGt,
    centroidEst,
  };
}

function nearestIndex(pairs, time) {
  let best = -1;
  let bestGap = Infinity;
  for (let i = 0; i < pairs.length; i += 1) {
    const gap = Math.abs(pairs[i].time - time);
    if (gap < bestGap) {
      bestGap = gap;
      best = i;
    }
  }
  return { index: best, gap: bestGap };
}

function main() {
  const [, , gtPath, trajPath, logPath] = process.argv;
  if (!gtPath || !trajPath || !logPath) {
    console.error('用法: node scripts/analyze_step_direction.js <groundtruth.txt> <trajectory.txt> <run.log>');
    process.exit(1);
  }

  const rawPairs = associate(loadTum(gtPath), loadTum(trajPath));
  if (rawPairs.length < 8) {
    console.error('关联采样对太少，无法对齐。');
    process.exit(1);
  }

  // 把估计搬进真值系：estGT = Rᵀ · (est − centroidEst) + centroidGt。
  // R 解出来满足 R · (gt − centroidGt) ≈ (est − centroidEst)，所以要取转置反过来用。
  const alignment = solveRigidToEstimate(rawPairs);
  const rotationT = matT(alignment.rotation);
  const pairs = rawPairs.map((pair) => {
    const shifted = applyM(rotationT, sub(pair.est, alignment.centroidEst));
    return {
      time: pair.time,
      gt: pair.gt,
      est: [
        shifted[0] + alignment.centroidGt[0],
        shifted[1] + alignment.centroidGt[1],
        shifted[2] + alignment.centroidGt[2],
      ],
    };
  });

  const alignedRms = rms(pairs.map((pair) => norm(sub(pair.est, pair.gt)))) * 1000;
  console.log(`刚体对齐后位置误差 RMS ${alignedRms.toFixed(2)} mm（对齐前不做任何变换）`);

  const keyFrameTimes = loadKeyFrameTimes(logPath);
  const steps = [];

  for (let k = 1; k < keyFrameTimes.length; k += 1) {
    const from = nearestIndex(pairs, keyFrameTimes[k - 1]);
    const to = nearestIndex(pairs, keyFrameTimes[k]);
    if (from.index < 0 || to.index < 0) continue;
    if (from.gap > 0.05 || to.gap > 0.05) continue;
    const stepEst = sub(pairs[to.index].est, pairs[from.index].est);
    const stepGt = sub(pairs[to.index].gt, pairs[from.index].gt);
    const lengthEst = norm(stepEst);
    const lengthGt = norm(stepGt);
    if (lengthGt < 1e-6) continue;
    const cross = [
      stepEst[1] * stepGt[2] - stepEst[2] * stepGt[1],
      stepEst[2] * stepGt[0] - stepEst[0] * stepGt[2],
      stepEst[0] * stepGt[1] - stepEst[1] * stepGt[0],
    ];
    const dot = stepEst[0] * stepGt[0] + stepEst[1] * stepGt[1] + stepEst[2] * stepGt[2];
    const angle = Math.abs((Math.atan2(norm(cross), dot) * 180) / Math.PI);
    steps.push({
      lengthGt: lengthGt * 1000,
      angleDegrees: angle,
      sizeErrorMm: Math.abs(lengthEst - lengthGt) * 1000,
      totalErrorMm: norm(sub(stepEst, stepGt)) * 1000,
    });
  }

  if (steps.length === 0) {
    console.error('没有可分析的步长：关键帧时间与轨迹对不上。');
    process.exit(1);
  }

  steps.sort((a, b) => a.lengthGt - b.lengthGt);
  const quarter = Math.floor(steps.length / 4);

  const report = (label, rows) => {
    if (rows.length === 0) return;
    console.log(
      `${label.padEnd(12)} n=${String(rows.length).padStart(3)} ` +
        `步长中位 ${median(rows.map((r) => r.lengthGt)).toFixed(1)} mm  ` +
        `角度RMS ${rms(rows.map((r) => r.angleDegrees)).toFixed(2)}° ` +
        `中位 ${median(rows.map((r) => r.angleDegrees)).toFixed(2)}°  ` +
        `大小RMS ${rms(rows.map((r) => r.sizeErrorMm)).toFixed(2)} mm  ` +
        `总RMS ${rms(rows.map((r) => r.totalErrorMm)).toFixed(2)} mm`
    );
  };

  console.log(`关键帧步数 ${steps.length}（时间 ${keyFrameTimes[0].toFixed(2)} - ${keyFrameTimes[keyFrameTimes.length - 1].toFixed(2)} s）\n`);
  report('短步长25%', steps.slice(0, quarter));
  report('中步长50%', steps.slice(quarter, steps.length - quarter));
  report('长步长25%', steps.slice(steps.length - quarter));

  // 只保留步长够大的那些，方向角才不会被横向噪声放大成伪影。
  for (const threshold of [20, 40, 80]) {
    const filtered = steps.filter((s) => s.lengthGt >= threshold);
    if (filtered.length < 8) continue;
    const directionMm = filtered.map(
      (s) => Math.sin((s.angleDegrees * Math.PI) / 180) * s.lengthGt
    );
    const directionRms = rms(directionMm);
    const sizeRms = rms(filtered.map((s) => s.sizeErrorMm));
    const total = directionRms ** 2 + sizeRms ** 2;
    console.log(
      `\n步长 >= ${threshold} mm：n=${filtered.length}  ` +
        `方向折长度 RMS ${directionRms.toFixed(2)} mm  ` +
        `大小误差 RMS ${sizeRms.toFixed(2)} mm  ` +
        `总 RMS ${Math.sqrt(total).toFixed(2)} mm`
    );
    console.log(
      `             能量占比  方向 ${((directionRms ** 2 / total) * 100).toFixed(1)}%  ` +
        `大小 ${((sizeRms ** 2 / total) * 100).toFixed(1)}%`
    );
  }
}

main();
