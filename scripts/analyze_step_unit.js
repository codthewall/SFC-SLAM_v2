#!/usr/bin/env node
/**
 * @file analyze_step_unit.js
 * @brief 随机游走的「步」是按帧走的还是按关键帧走的——决定该拧前端还是拧地图。
 *
 * ## 为什么必须先问这一句
 * analyze_drift_scaling.js 已判定全程误差是随机游走（RMS ∝ T^0.52，R²=0.96）。
 * 随机游走的方差正比于**独立步数**，于是「步」是什么单位就成了唯一的杠杆：
 *  - 步 = 帧（30 Hz）：方差 ∝ 帧数，只能靠压低每帧 PnP 的随机误差，或者插值
 *  - 步 = 关键帧（约 2.7 Hz，每 12.5 帧一个）：方差 ∝ 关键帧数，同样时长里步数
 *    少 12 倍 ⇒ 同样的单步误差，全程误差只有 1/√12.5 ≈ 0.28 倍
 * 本项目跟踪时是「相对上一个关键帧」算 PnP，而非相对上一帧；关键帧之间的帧靠
 * 同一个参考帧解出来，相互之间**不独立累积**。所以理论上步应该落在关键帧上。
 * 但这是推理，必须用数据验：换成关键帧序号做横轴再拟合一次，看 R² 与 α 谁更像。
 *
 * ## 怎么验
 * 分别用「已处理帧数」和「关键帧数」当横轴拟合 RMS ∝ N^α：
 *  - 若关键帧横轴拟合的 R² 明显更高、且 α 更接近 0.5，则步 = 关键帧
 *  - 若两者差不多，说明关键帧之间也在累积（重投影共用参考帧但 PnP 各自独立）
 *
 * 用法：
 *   node scripts/analyze_step_unit.js <groundtruth.txt> <trajectory.txt> <run.log>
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
  const times = [];
  const pattern = /新增关键帧 (\d+) @ ([\d.]+) 秒/g;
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
  const align = transpose(polarRotation(cross3));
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

function fitPower(law) {
  const xs = law.map((s) => Math.log(s.steps));
  const ys = law.map((s) => Math.log(s.rmsMeters));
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
  for (let i = 0; i < n; i += 1) residual += (ys[i] - (intercept + slope * xs[i])) ** 2;
  return { exponent: slope, r2: syy > 0 ? 1 - residual / syy : 0, coefficient: Math.exp(intercept) };
}

function main() {
  const [gtPath, trajPath, logPath] = process.argv.slice(2);
  if (!gtPath || !trajPath || !logPath) {
    console.error('用法: node scripts/analyze_step_unit.js <groundtruth.txt> <trajectory.txt> <run.log>');
    process.exit(1);
  }
  const pairs = associate(loadTum(gtPath), loadTum(trajPath));
  const keyFrames = loadKeyFrameTimes(logPath);
  if (pairs.length < 100 || keyFrames.length < 10) { console.error('样本不足'); process.exit(1); }
  const t0 = pairs[0].time;
  const total = pairs[pairs.length - 1].time - t0;

  const byTime = [];
  const byFrame = [];
  const byKeyFrame = [];
  for (const duration of [3, 5, 8, 12, 18, 25, 35, 50, 70, 90, total]) {
    if (duration > total) continue;
    const slice = pairs.filter((p) => p.time - t0 <= duration);
    if (slice.length < 40) continue;
    const value = rigidRms(slice);
    if (value === null) continue;
    const kf = keyFrames.filter((t) => t <= slice[slice.length - 1].time).length;
    if (kf < 8) continue;
    byTime.push({ label: duration, steps: duration, rmsMeters: value });
    byFrame.push({ label: duration, steps: slice.length, rmsMeters: value, keyFrames: kf });
    byKeyFrame.push({ label: duration, steps: kf, rmsMeters: value, frames: slice.length });
  }

  console.log('   T(s)   帧数  关键帧  RMS(mm)');
  for (let i = 0; i < byFrame.length; i += 1) {
    console.log(`  ${byFrame[i].label.toFixed(1).padStart(6)}  ${String(byFrame[i].steps).padStart(5)}`
      + `  ${String(byFrame[i].keyFrames).padStart(5)}  ${(byFrame[i].rmsMeters * 1000).toFixed(3).padStart(8)}`);
  }

  const fitTime = fitPower(byTime);
  const fitFrame = fitPower(byFrame);
  const fitKeyFrame = fitPower(byKeyFrame);
  const show = (name, fit) => console.log(`  ${name.padEnd(14)} α=${fit.exponent.toFixed(4)}  R²=${fit.r2.toFixed(5)}`
    + `  系数 ${(fit.coefficient * 1000).toFixed(4)} mm/步^α`);
  console.log('\n三种横轴的幂律拟合：');
  show('时间(秒)', fitTime);
  show('已处理帧数', fitFrame);
  show('关键帧数', fitKeyFrame);

  console.log('\n每单位步长的误差（RMS/√步数），越稳定说明这个单位越接近真实步长：');
  const spread = (list) => {
    const values = list.map((s) => s.rmsMeters * 1000 / Math.sqrt(s.steps));
    const mean = values.reduce((s, v) => s + v, 0) / values.length;
    const sd = Math.sqrt(values.reduce((s, v) => s + (v - mean) ** 2, 0) / values.length);
    return { mean, cv: sd / mean * 100 };
  };
  const timeSpread = spread(byTime);
  const frameSpread = spread(byFrame);
  const kfSpread = spread(byKeyFrame);
  console.log(`  时间      均值 ${timeSpread.mean.toFixed(4)}  变异 ${timeSpread.cv.toFixed(1)}%`);
  console.log(`  帧数      均值 ${frameSpread.mean.toFixed(4)}  变异 ${frameSpread.cv.toFixed(1)}%`);
  console.log(`  关键帧数  均值 ${kfSpread.mean.toFixed(4)}  变异 ${kfSpread.cv.toFixed(1)}%`);

  const best = [
    { name: '时间', fit: fitTime, cv: timeSpread.cv },
    { name: '帧数', fit: fitFrame, cv: frameSpread.cv },
    { name: '关键帧数', fit: fitKeyFrame, cv: kfSpread.cv },
  ].sort((lhs, rhs) => rhs.fit.r2 - lhs.fit.r2)[0];
  console.log(`\n判定：最贴合随机游走步长的是「${best.name}」（R² ${best.fit.r2.toFixed(4)}，`
    + `每√步 ${(fitTime.r2 >= fitKeyFrame.r2 ? frameSpread.mean : kfSpread.mean).toFixed(4)} mm）`);
}

main();
