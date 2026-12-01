#!/usr/bin/env node
// 真值空洞两侧的相对位姿误差：ATE 只统计「0.02 s 内找得到真值」的帧，fr2_desk 的
// groundtruth.txt 本身有运动捕捉掉帧（最长 11.99 s、25–47 s 只零星几十行），于是
// 误差最大的那一段恰好落在评测口径之外。这个脚本用空洞两端各一帧的相对位姿做检验：
//   E = (ΔT_gt)^-1 · ΔT_est
// 平移误差 = |t_E|，旋转误差 = 测地角(R_E)。它回答的是「空洞里有没有藏漂移」，
// 而不是「空洞里每帧错多少」——后者没有真值，任何数字都是编的。
//
// 用法：
//   node scripts/analyze_gap_error.js <groundtruth.txt> <estimated.txt> [最小间隔秒=1.0]
// 输出：每个空洞一行 + 汇总（加权平均误差 / 合计位移 / 每米误差）。

'use strict';

const fs = require('fs');

const kMatchToleranceSeconds = 0.02;

function parseTrajectory(path) {
  const samples = [];
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const trimmed = line.trim();
    if (trimmed === '' || trimmed.startsWith('#')) continue;
    const parts = trimmed.split(/\s+/);
    if (parts.length < 8) continue;
    const values = parts.map(parseFloat);
    if (values.some((value) => !Number.isFinite(value))) continue;
    const [timestamp, tx, ty, tz, qx, qy, qz, qw] = values;
    samples.push({ timestamp, t: [tx, ty, tz], q: [qx, qy, qz, qw] });
  }
  samples.sort((left, right) => left.timestamp - right.timestamp);
  return samples;
}

/// 四元数转 3×3 旋转（行主序）。
function rotationOf(q) {
  const [x, y, z, w] = q;
  const norm = Math.hypot(x, y, z, w) || 1.0;
  const [nx, ny, nz, nw] = [x / norm, y / norm, z / norm, w / norm];
  return [
    1 - 2 * (ny * ny + nz * nz), 2 * (nx * ny - nz * nw), 2 * (nx * nz + ny * nw),
    2 * (nx * ny + nz * nw), 1 - 2 * (nx * nx + nz * nz), 2 * (ny * nz - nx * nw),
    2 * (nx * nz - ny * nw), 2 * (ny * nz + nx * nw), 1 - 2 * (nx * nx + ny * ny),
  ];
}

function multiply(left, right) {
  const out = new Array(9).fill(0);
  for (let row = 0; row < 3; row += 1) {
    for (let column = 0; column < 3; column += 1) {
      let sum = 0;
      for (let index = 0; index < 3; index += 1) {
        sum += left[row * 3 + index] * right[index * 3 + column];
      }
      out[row * 3 + column] = sum;
    }
  }
  return out;
}

function transpose(matrix) {
  return [
    matrix[0], matrix[3], matrix[6],
    matrix[1], matrix[4], matrix[7],
    matrix[2], matrix[5], matrix[8],
  ];
}

function apply(matrix, vector) {
  return [
    matrix[0] * vector[0] + matrix[1] * vector[1] + matrix[2] * vector[2],
    matrix[3] * vector[0] + matrix[4] * vector[1] + matrix[5] * vector[2],
    matrix[6] * vector[0] + matrix[7] * vector[1] + matrix[8] * vector[2],
  ];
}

function rotationAngle(matrix) {
  const trace = matrix[0] + matrix[4] + matrix[8];
  const cosine = Math.min(1.0, Math.max(-1.0, (trace - 1.0) * 0.5));
  return Math.acos(cosine);
}

function norm(vector) {
  return Math.hypot(vector[0], vector[1], vector[2]);
}

/// 相对位姿：from→to。
function relative(from, to) {
  const rotationFrom = rotationOf(from.q);
  const rotationTo = rotationOf(to.q);
  const rotation = multiply(transpose(rotationFrom), rotationTo);
  const delta = [to.t[0] - from.t[0], to.t[1] - from.t[1], to.t[2] - from.t[2]];
  const translation = apply(transpose(rotationFrom), delta);
  return { rotation, translation };
}

function rotationBetween(left, right) {
  return multiply(transpose(left), right);
}

function nearest(samples, timestamp) {
  let low = 0;
  let high = samples.length - 1;
  let best = null;
  let bestDistance = Infinity;
  while (low <= high) {
    const middle = (low + high) >> 1;
    const candidate = samples[middle];
    const distance = Math.abs(candidate.timestamp - timestamp);
    if (distance < bestDistance) {
      bestDistance = distance;
      best = candidate;
    }
    if (candidate.timestamp < timestamp) low = middle + 1;
    else high = middle - 1;
  }
  if (best === null || bestDistance > kMatchToleranceSeconds) return null;
  return best;
}

function main() {
  const [truthPath, estimatePath, gapArgument] = process.argv.slice(2);
  if (!truthPath || !estimatePath) {
    console.error('用法: node scripts/analyze_gap_error.js <groundtruth.txt> <estimated.txt> [最小间隔秒=1.0]');
    process.exit(1);
  }
  const minGap = gapArgument === undefined ? 1.0 : parseFloat(gapArgument);

  const truth = parseTrajectory(truthPath);
  const estimate = parseTrajectory(estimatePath);
  if (truth.length === 0 || estimate.length === 0) {
    console.error('读不到轨迹');
    process.exit(1);
  }

  // 逐帧找真值；找不到的帧被评测器丢掉，这里只在「连续两帧都找到」时检查间隔。
  const matched = [];
  for (const sample of estimate) {
    const counterpart = nearest(truth, sample.timestamp);
    if (counterpart !== null) matched.push({ estimate: sample, truth: counterpart });
  }

  const gaps = [];
  for (let index = 1; index < matched.length; index += 1) {
    const previous = matched[index - 1];
    const current = matched[index];
    const span = current.truth.timestamp - previous.truth.timestamp;
    if (span < minGap) continue;
    const truthDelta = relative(previous.truth, current.truth);
    const estimateDelta = relative(previous.estimate, current.estimate);
    const errorRotation = rotationBetween(truthDelta.rotation, estimateDelta.rotation);
    const errorTranslation = [
      estimateDelta.translation[0] - truthDelta.translation[0],
      estimateDelta.translation[1] - truthDelta.translation[1],
      estimateDelta.translation[2] - truthDelta.translation[2],
    ];
    gaps.push({
      start: previous.truth.timestamp,
      span,
      truthMeters: norm(truthDelta.translation),
      estimateMeters: norm(estimateDelta.translation),
      errorMeters: norm(errorTranslation),
      errorDegrees: (rotationAngle(errorRotation) * 180.0) / Math.PI,
    });
  }

  if (gaps.length === 0) {
    console.log(`没有超过 ${minGap} s 的真值空洞（关联帧 ${matched.length} / ${estimate.length}）`);
    return;
  }

  const firstTimestamp = estimate[0].timestamp;
  console.log(`关联帧 ${matched.length} / ${estimate.length}（${((100.0 * matched.length) / estimate.length).toFixed(1)}%），空洞 ${gaps.length} 个`);
  console.log('起始偏移(s)  跨度(s)  真值位移(m)  估计位移(m)  平移误差(m)  旋转误差(°)');
  for (const gap of gaps) {
    console.log(
      `${(gap.start - firstTimestamp).toFixed(2).padStart(10)}  ${gap.span.toFixed(2).padStart(7)}  ` +
        `${gap.truthMeters.toFixed(3).padStart(11)}  ${gap.estimateMeters.toFixed(3).padStart(11)}  ` +
        `${gap.errorMeters.toFixed(4).padStart(11)}  ${gap.errorDegrees.toFixed(3).padStart(11)}`,
    );
  }

  const totalTruth = gaps.reduce((sum, gap) => sum + gap.truthMeters, 0);
  const totalError = gaps.reduce((sum, gap) => sum + gap.errorMeters, 0);
  const worst = gaps.reduce((left, right) => (right.errorMeters > left.errorMeters ? right : left));
  console.log(
    `\n合计：真值位移 ${totalTruth.toFixed(3)} m，平移误差 ${totalError.toFixed(4)} m` +
      `（每米 ${(totalError / Math.max(totalTruth, 1e-6)).toFixed(4)} m）`,
  );
  console.log(`最差空洞：起始 t0+${(worst.start - firstTimestamp).toFixed(2)} s、跨度 ${worst.span.toFixed(2)} s、平移误差 ${worst.errorMeters.toFixed(4)} m、旋转 ${worst.errorDegrees.toFixed(3)}°`);
}

main();
