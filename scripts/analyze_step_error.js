#!/usr/bin/env node
/**
 * @file analyze_step_error.js
 * @brief 把随机游走的「单步」拆成大小误差与方向误差，判定该拧深度还是拧姿态。
 *
 * ## 为什么必须拆
 * analyze_drift_scaling.js 已定死全程是 RMS ∝ T^0.52 的随机游走，每√帧 0.6556 mm
 * 是所有方案唯一要乘的系数。但「0.6556 mm/√帧」没有告诉我们要改哪里：
 *  - 若单步误差主要是**大小**错（估出来的步长偏长/偏短），那是深度通道或尺度，
 *    拧法是深度标定 / 深度残差权重；
 *  - 若主要是**方向**错（步长的模对了、指向偏了），那是姿态，拧法是旋转约束
 *    （重力、闭环、更强的 PnP）。
 * 两者的修法没有交集，所以必须先量。
 *
 * ## 怎么拆
 * 对每一对相邻关键帧（序号差 1，即真正承担累积的那一步）：
 *   e = (p_est[j] - p_est[i]) - (p_gt[j] - p_gt[i])       先在对齐后的坐标系里
 *   大小误差 = |Δp_est| - |Δp_gt|
 *   方向误差 = |Δp_est| * angle(Δp_est, Δp_gt)            把角度折成长度
 * 两者一阶正交（大小沿径向、方向切向），平方和≈总误差平方。
 *
 * 关键帧序号从运行日志的「新增关键帧 <id> @ <时间> 秒」抽取，与
 * analyze_step_unit.js 用同一个正则口径，保证两处对上的关键帧是同一批。
 *
 * ## 为什么不用连续的每一帧
 * 关键帧之间的帧是相对**同一个参考帧**解出来的，误差彼此不独立、也不会累积；
 * 真正把误差带进下一步的是关键帧边界。用相邻关键帧就是取最小的累积单元。
 *
 * 用法：
 *   node scripts/analyze_step_error.js <groundtruth.txt> <trajectory.txt> <run.log>
 */

'use strict';

const fs = require('fs');

function loadTum(path) {
  const rows = [];
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const text = line.trim();
    if (text.length === 0 || text.startsWith('#')) continue;
    const parts = text.split(/\s+/);
    if (parts.length < 8) continue;
    const values = parts.map(Number);
    if (!values.every(Number.isFinite)) continue;
    rows.push({ time: values[0], p: [values[1], values[2], values[3]] });
  }
  rows.sort((lhs, rhs) => lhs.time - rhs.time);
  return rows;
}

function loadKeyFrameTimes(logPath) {
  const text = fs.readFileSync(logPath, 'utf8');
  const pattern = /新增关键帧 (\d+) @ ([\d.]+) 秒/g;
  const times = [];
  let match = pattern.exec(text);
  while (match !== null) {
    times.push(Number(match[2]));
    match = pattern.exec(text);
  }
  times.sort((lhs, rhs) => lhs - rhs);
  return times;
}

function associate(gt, est, maxGapSeconds = 0.02) {
  const pairs = [];
  let cursor = 0;
  for (const sample of est) {
    while (cursor + 1 < gt.length
      && Math.abs(gt[cursor + 1].time - sample.time) <= Math.abs(gt[cursor].time - sample.time)) {
      cursor += 1;
    }
    const nearest = gt[cursor];
    if (!nearest || Math.abs(nearest.time - sample.time) > maxGapSeconds) continue;
    pairs.push({ time: sample.time, gt: nearest.p, est: sample.p });
  }
  pairs.sort((lhs, rhs) => lhs.time - rhs.time);
  return pairs;
}

function centroid(points) {
  const sum = [0, 0, 0];
  for (const p of points) { sum[0] += p[0]; sum[1] += p[1]; sum[2] += p[2]; }
  const n = points.length || 1;
  return [sum[0] / n, sum[1] / n, sum[2] / n];
}

function det3(m) {
  return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
    - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
    + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

function invert3(m) {
  const [a, b, c] = [m[0][0], m[0][1], m[0][2]];
  const [d, e, f] = [m[1][0], m[1][1], m[1][2]];
  const [g, h, i] = [m[2][0], m[2][1], m[2][2]];
  const det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
  if (Math.abs(det) < 1e-12) return null;
  return [
    [(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
    [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
    [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det],
  ];
}

function transpose(m) {
  return [[m[0][0], m[1][0], m[2][0]], [m[0][1], m[1][1], m[2][1]], [m[0][2], m[1][2], m[2][2]]];
}

function polarRotation(matrix) {
  let r = matrix.map((row) => row.slice());
  for (let step = 0; step < 60; step += 1) {
    const inverse = invert3(r);
    if (inverse === null) return null;
    const invT = transpose(inverse);
    let delta = 0;
    r = r.map((row, i) => row.map((value, j) => {
      const updated = 0.5 * (value + invT[i][j]);
      delta += Math.abs(updated - value);
      return updated;
    }));
    if (delta < 1e-14) break;
  }
  return r;
}

/** 求把 est 搬到 gt 系的对齐旋转（转置后的极因子，见 analyze_yaw_drift.js 的教训）。 */
function alignmentRotation(pairs) {
  const ce = centroid(pairs.map((p) => p.est));
  const cg = centroid(pairs.map((p) => p.gt));
  const cross = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < pairs.length; i += 1) {
    for (let a = 0; a < 3; a += 1) {
      for (let b = 0; b < 3; b += 1) {
        cross[a][b] += (pairs[i].est[a] - ce[a]) * (pairs[i].gt[b] - cg[b]);
      }
    }
  }
  if (Math.abs(det3(cross)) < 1e-12) return null;
  return { rotation: transpose(polarRotation(cross)), centroidEst: ce, centroidGt: cg };
}

function apply(r, v) {
  return [
    r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
    r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
    r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
  ];
}

const sub = (lhs, rhs) => [lhs[0] - rhs[0], lhs[1] - rhs[1], lhs[2] - rhs[2]];
const norm = (v) => Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);

function stats(values) {
  if (values.length === 0) return { rms: 0, mean: 0, median: 0, max: 0, p90: 0 };
  const squared = values.reduce((s, v) => s + v * v, 0);
  const sorted = values.slice().sort((lhs, rhs) => lhs - rhs);
  const pick = (q) => sorted[Math.min(sorted.length - 1, Math.floor(q * sorted.length))];
  return {
    rms: Math.sqrt(squared / values.length),
    mean: values.reduce((s, v) => s + v, 0) / values.length,
    median: pick(0.5),
    max: sorted[sorted.length - 1],
    p90: pick(0.9),
  };
}

function main() {
  const [gtPath, trajPath, logPath] = process.argv.slice(2);
  if (!gtPath || !trajPath || !logPath) {
    console.error('用法: node scripts/analyze_step_error.js <groundtruth.txt> <trajectory.txt> <run.log>');
    process.exit(1);
  }
  const pairs = associate(loadTum(gtPath), loadTum(trajPath));
  const keyFrameTimes = loadKeyFrameTimes(logPath);
  if (pairs.length < 100 || keyFrameTimes.length < 10) { console.error('样本不足'); process.exit(1); }

  const align = alignmentRotation(pairs);
  if (align === null) { console.error('对齐退化，样本近似共线'); process.exit(1); }
  const { rotation: r, centroidEst: ce, centroidGt: cg } = align;
  const toTruth = (p) => {
    const moved = apply(r, sub(p, ce));
    return [moved[0] + cg[0], moved[1] + cg[1], moved[2] + cg[2]];
  };

  // 关键帧时间 → 轨迹样本下标（取最近的一行，滞后超过 1 帧就算失配）。
  const indexOfTime = (t) => {
    let best = -1;
    let bestGap = Infinity;
    for (let i = 0; i < pairs.length; i += 1) {
      const gap = Math.abs(pairs[i].time - t);
      if (gap < bestGap) { bestGap = gap; best = i; }
    }
    return { index: best, gap: bestGap };
  };

  const magnitudeErrors = [];
  const directionErrors = [];
  const totalErrors = [];
  const stepLengths = [];
  const angleErrors = [];
  const offsets = [];
  let used = 0;
  let skipped = 0;
  for (let k = 1; k < keyFrameTimes.length; k += 1) {
    const first = indexOfTime(keyFrameTimes[k - 1]);
    const second = indexOfTime(keyFrameTimes[k]);
    if (first.index < 0 || second.index < 0 || first.gap > 0.05 || second.gap > 0.05) {
      skipped += 1;
      continue;
    }
    const stepEst = sub(toTruth(pairs[second.index].est), toTruth(pairs[first.index].est));
    const stepGt = sub(pairs[second.index].gt, pairs[first.index].gt);
    const lenEst = norm(stepEst);
    const lenGt = norm(stepGt);
    if (lenGt < 1e-6) { skipped += 1; continue; }
    const error = sub(stepEst, stepGt);
    // 方向误差折成长度：|Δp| * sinθ；用叉积/点积求 θ，避免 acos 在近零处的病态。
    const crossNorm = norm([
      stepEst[1] * stepGt[2] - stepEst[2] * stepGt[1],
      stepEst[2] * stepGt[0] - stepEst[0] * stepGt[2],
      stepEst[0] * stepGt[1] - stepEst[1] * stepGt[0],
    ]);
    const dot = stepEst[0] * stepGt[0] + stepEst[1] * stepGt[1] + stepEst[2] * stepGt[2];
    const angle = Math.atan2(crossNorm, dot);
    magnitudeErrors.push(Math.abs(lenEst - lenGt));
    directionErrors.push(lenEst * Math.abs(Math.sin(angle)));
    totalErrors.push(norm(error));
    stepLengths.push(lenGt);
    angleErrors.push(Math.abs(angle) * 180 / Math.PI);
    offsets.push(pairs[first.index].time - pairs[0].time);
    used += 1;
  }

  console.log(`关键帧对 ${used} 步（跳过 ${skipped}），跨度 ${(pairs[pairs.length - 1].time - pairs[0].time).toFixed(1)} s`);
  console.log(`真值步长 RMS ${(stats(stepLengths).rms * 1000).toFixed(2)} mm，中位 ${(stats(stepLengths).median * 1000).toFixed(2)} mm`);

  const show = (name, st) => console.log(`  ${name.padEnd(12)} RMS ${(st.rms * 1000).toFixed(3).padStart(8)} mm`
    + `  中位 ${(st.median * 1000).toFixed(3).padStart(8)}  p90 ${(st.p90 * 1000).toFixed(3).padStart(8)}`
    + `  最大 ${(st.max * 1000).toFixed(3).padStart(9)}`);
  const total = stats(totalErrors);
  const magnitude = stats(magnitudeErrors);
  const direction = stats(directionErrors);
  console.log('\n单步误差分解：');
  show('总误差', total);
  show('大小误差', magnitude);
  show('方向误差', direction);
  const angleStats = stats(angleErrors);
  console.log(`  步长方向角  RMS ${angleStats.rms.toFixed(3)}°  中位 ${angleStats.median.toFixed(3)}°  p90 ${angleStats.p90.toFixed(3)}°`);

  const magShare = magnitude.rms ** 2 / (total.rms ** 2);
  const dirShare = direction.rms ** 2 / (total.rms ** 2);
  console.log(`\n能量占比：大小 ${(magShare * 100).toFixed(1)}%   方向 ${(dirShare * 100).toFixed(1)}%`);

  // 每√步看着有多像常数：拿关键帧步数做横轴，误差应与 √k 成正比。
  const cumulative = [];
  let sumSquared = 0;
  for (let i = 0; i < totalErrors.length; i += 1) {
    sumSquared += totalErrors[i] ** 2;
    cumulative.push({ steps: i + 1, rms: Math.sqrt(sumSquared / (i + 1)) });
  }
  console.log('\n累计 RMS 与步数（末尾 5 个点）：');
  for (const point of cumulative.slice(-5)) {
    console.log(`  ${String(point.steps).padStart(4)} 步  ${(point.rms * 1000).toFixed(3)} mm`
      + `  每√步 ${(point.rms * 1000 / Math.sqrt(point.steps)).toFixed(4)}`);
  }

  if (magShare > 0.6) {
    console.log('\n判定：单步误差以**大小**为主 ⇒ 拧深度通道 / 尺度，不是姿态。');
  } else if (dirShare > 0.6) {
    console.log('\n判定：单步误差以**方向**为主 ⇒ 拧姿态（重力 / 旋转约束），不是深度。');
  } else {
    console.log('\n判定：大小与方向各占一半 ⇒ 两条都要动；优先做代价小的一方。');
  }
}

main();
