#!/usr/bin/env node
/**
 * @file analyze_drift_scaling.js
 * @brief 判定漂移是「随机游走（σ√N）」还是「确定性漂移（∝N）」。
 *
 * ## 为什么需要这个判定
 * analyze_locality.js 给出一条关键曲线：分段独立刚体对齐后，1 s 窗口 RMS 4.3 mm，
 * 5 s 10.2 mm，20 s 20.6 mm，全局 32.2 mm。它落得极接近 sqrt(T)，但那只用了六个
 * 采样点、且窗口之间互相重叠。要把它当成结论，必须换一个**不重叠**的口径再验一次：
 * 取轨迹的前缀（0–T 这段），各自独立对齐后算 RMS。前缀是嵌套的、不重叠的自由度，
 * 而且能一次给出十几个点，足以拟合指数：
 *     RMS(T) ∝ T^α
 *   α ≈ 0.5  ⇒ 随机游走：修法只能是「加绝对参考/闭环打断」，调 BA 权重无效
 *   α ≈ 1.0  ⇒ 确定性漂移：有系统性的偏置项（尺度、重力、畸变），修它
 *   α ≈ 0     ⇒ 局部抖动：修前端匹配
 * 三种结论对应三种完全不同的工程动作，这是做任何改动之前必须先钉死的东西。
 *
 * ## 为什么用前缀而不是后缀或滑窗
 * 前缀天然是「系统跑了 T 秒后累积了多少误差」，正好对应误差累积的物理过程；
 * 后缀会丢掉起始段的尺度信息，滑窗则因为重叠而低估自由度。
 *
 * 用法：
 *   node scripts/analyze_drift_scaling.js <groundtruth.txt> <trajectory.txt>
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
    const next = r.map((row, i) => row.map((value, j) => {
      const updated = 0.5 * (value + invT[i][j]);
      delta += Math.abs(updated - value);
      return updated;
    }));
    r = next;
    if (delta < 1e-14) break;
  }
  return r;
}

/** 刚体对齐后的逐帧残差模；退化时返回 null（调用方跳过该前缀）。 */
function rigidRms(pairs) {
  const est = pairs.map((p) => p.est);
  const truth = pairs.map((p) => p.gt);
  const ce = centroid(est);
  const cg = centroid(truth);
  const cross3 = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < pairs.length; i += 1) {
    for (let a = 0; a < 3; a += 1) {
      for (let b = 0; b < 3; b += 1) {
        cross3[a][b] += (est[i][a] - ce[a]) * (truth[i][b] - cg[b]);
      }
    }
  }
  if (Math.abs(det3(cross3)) < 1e-12) return null;
  const align = transpose(polarRotation(cross3)); // est → truth
  let sum = 0;
  for (let i = 0; i < pairs.length; i += 1) {
    const shifted = [est[i][0] - ce[0], est[i][1] - ce[1], est[i][2] - ce[2]];
    const moved = [
      align[0][0] * shifted[0] + align[0][1] * shifted[1] + align[0][2] * shifted[2],
      align[1][0] * shifted[0] + align[1][1] * shifted[1] + align[1][2] * shifted[2],
      align[2][0] * shifted[0] + align[2][1] * shifted[1] + align[2][2] * shifted[2],
    ];
    const dx = moved[0] + cg[0] - truth[i][0];
    const dy = moved[1] + cg[1] - truth[i][1];
    const dz = moved[2] + cg[2] - truth[i][2];
    sum += dx * dx + dy * dy + dz * dz;
  }
  return Math.sqrt(sum / pairs.length);
}

/** 最小二乘拟合 log(RMS) = log(a) + α·log(T)，返回 α 与拟合优度 R²。 */
function fitExponent(samples) {
  const xs = samples.map((s) => Math.log(s.duration));
  const ys = samples.map((s) => Math.log(s.rmsMeters));
  const n = xs.length;
  const mx = xs.reduce((s, v) => s + v, 0) / n;
  const my = ys.reduce((s, v) => s + v, 0) / n;
  let sxy = 0, sxx = 0, syy = 0;
  for (let i = 0; i < n; i += 1) {
    sxy += (xs[i] - mx) * (ys[i] - my);
    sxx += (xs[i] - mx) ** 2;
    syy += (ys[i] - my) ** 2;
  }
  const slope = sxy / sxx;
  const intercept = my - slope * mx;
  let residual = 0;
  for (let i = 0; i < n; i += 1) {
    const predicted = intercept + slope * xs[i];
    residual += (ys[i] - predicted) ** 2;
  }
  return { exponent: slope, r2: syy > 0 ? 1 - residual / syy : 0, coefficient: Math.exp(intercept) };
}

function main() {
  const [gtPath, trajPath] = process.argv.slice(2);
  if (!gtPath || !trajPath) {
    console.error('用法: node scripts/analyze_drift_scaling.js <groundtruth.txt> <trajectory.txt>');
    process.exit(1);
  }
  const pairs = associate(loadTum(gtPath), loadTum(trajPath));
  if (pairs.length < 100) { console.error(`关联帧太少（${pairs.length}）`); process.exit(1); }
  const t0 = pairs[0].time;
  const total = pairs[pairs.length - 1].time - t0;

  console.log(`关联采样对 ${pairs.length}，全程 ${total.toFixed(1)} s`);
  console.log('\n前缀分析（0–T 段各自独立刚体对齐；前缀彼此嵌套但不重叠地覆盖时长）：');
  console.log('     T(s)   帧数   RMS(mm)   每√帧(mm)  每帧(mm)');
  const samples = [];
  for (const duration of [2, 5, 10, 15, 20, 30, 40, 50, 60, 75, 90, total]) {
    if (duration > total) continue;
    const slice = pairs.filter((p) => p.time - t0 <= duration);
    if (slice.length < 20) continue;
    const rmsMeters = rigidRms(slice);
    if (rmsMeters === null) continue;
    samples.push({ duration, rmsMeters, frames: slice.length });
    console.log(`  ${duration.toFixed(1).padStart(7)}  ${String(slice.length).padStart(5)}`
      + `  ${(rmsMeters * 1000).toFixed(3).padStart(8)}`
      + `  ${(rmsMeters * 1000 / Math.sqrt(slice.length)).toFixed(4).padStart(9)}`
      + `  ${(rmsMeters * 1000 / slice.length).toFixed(5).padStart(8)}`);
  }

  const fit = fitExponent(samples);
  console.log(`\n幂律拟合 RMS ∝ T^α： α = ${fit.exponent.toFixed(4)}   R² = ${fit.r2.toFixed(5)}`
    + `   系数 ${(fit.coefficient * 1000).toFixed(4)} mm/s^α`);
  const verdict = fit.exponent < 0.35 ? '亚随机（局部抖动能解释大部分）'
    : fit.exponent < 0.65 ? '随机游走（σ√N）：只能靠绝对参考/闭环打断'
      : fit.exponent < 0.85 ? '混合：随机游走叠确定性偏置'
        : '确定性漂移（∝N）：有系统性偏置项要消';
  console.log(`判定：${verdict}`);

  // 「每√帧」是否稳定：若恒定则坐实随机游走。
  const perRootFrame = samples.map((s) => s.rmsMeters * 1000 / Math.sqrt(s.frames));
  const mean = perRootFrame.reduce((s, v) => s + v, 0) / perRootFrame.length;
  const spread = Math.sqrt(perRootFrame.reduce((s, v) => s + (v - mean) ** 2, 0) / perRootFrame.length);
  console.log(`「每√帧」均值 ${mean.toFixed(4)} mm，标准差 ${spread.toFixed(4)} mm，`
    + `变异系数 ${(spread / mean * 100).toFixed(1)}%（越小越坐实随机游走）`);
  console.log(`⇒ 外推：若把单帧随机误差压到当前的 1/K，全程 ATE 同步压到 1/K。`
    + `当前 ${mean.toFixed(3)} mm/√帧 ⇒ 要在 98.8 s 做到 5 mm，需压到 `
    + `${(5 / Math.sqrt(pairs.length)).toFixed(3)} mm/√帧，即 ${(mean / (5 / Math.sqrt(pairs.length))).toFixed(1)}×`);
}

main();
