#!/usr/bin/env node
/**
 * @file analyze_gravity.js
 * @brief 从运行日志里抽出每一次 GravityPrior 估计，量化「窗间重力方向抖动」。
 *
 * ## 为什么要单独跑这个
 * 局部 BA 的重力先验是逐窗估的：每个窗口只有 5–6 个关键帧投票，估出来的方向
 * 会带着这个窗口自身的位姿误差，而重力边恰好就作用在 roll/pitch 上。所以
 * 「窗间方向抖多少」是 T3（逐段重力常驻）能不能成立的前置判据——抖 0.2° 说明
 * 逐窗估计已经很稳，加常驻先验没有空间；抖 1° 以上说明噪声本身就是振源。
 *
 * 用法：
 *   node scripts/analyze_gravity.js <run.log>
 */

const fs = require('fs');

const LINE = /重力方向 \(([-0-9.]+), ([-0-9.]+), ([-0-9.]+)\)，一致性 ([-0-9.]+)，用了 (\d+) 帧/;

function loadEstimates(path) {
  const text = fs.readFileSync(path, 'utf8');
  const estimates = [];
  for (const line of text.split(/\r?\n/)) {
    const match = LINE.exec(line);
    if (!match) continue;
    estimates.push({
      direction: [Number(match[1]), Number(match[2]), Number(match[3])],
      agreement: Number(match[4]),
      frames: Number(match[5]),
    });
  }
  return estimates;
}

function normalize(v) {
  const norm = Math.hypot(v[0], v[1], v[2]);
  return norm > 0 ? [v[0] / norm, v[1] / norm, v[2] / norm] : [0, 0, 0];
}

function dot(a, b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function degrees(radians) {
  return (radians * 180) / Math.PI;
}

function angleBetween(a, b) {
  return degrees(Math.acos(Math.min(1, Math.max(-1, dot(normalize(a), normalize(b))))));
}

/** 平均方向：把单位向量求和再归一化，长度就是一致性。 */
function meanDirection(estimates) {
  let sum = [0, 0, 0];
  for (const item of estimates) {
    const unit = normalize(item.direction);
    sum = [sum[0] + unit[0], sum[1] + unit[1], sum[2] + unit[2]];
  }
  const length = Math.hypot(sum[0], sum[1], sum[2]);
  if (length <= 0) return { direction: [0, 0, 0], agreement: 0 };
  return {
    direction: [sum[0] / length, sum[1] / length, sum[2] / length],
    agreement: length / estimates.length,
  };
}

function rms(values) {
  if (values.length === 0) return 0;
  return Math.sqrt(values.reduce((acc, value) => acc + value * value, 0) / values.length);
}

function median(values) {
  if (values.length === 0) return 0;
  const sorted = [...values].sort((a, b) => a - b);
  const middle = Math.floor(sorted.length / 2);
  return sorted.length % 2 === 0 ? (sorted[middle - 1] + sorted[middle]) / 2 : sorted[middle];
}

/** 一阶差分：相邻两次估计之间的夹角，衡量抖动频率成分。 */
function steps(estimates) {
  const result = [];
  for (let index = 1; index < estimates.length; index += 1) {
    result.push(angleBetween(estimates[index - 1].direction, estimates[index].direction));
  }
  return result;
}

function main() {
  const path = process.argv[2];
  if (!path) {
    console.error('用法：node scripts/analyze_gravity.js <run.log>');
    process.exit(1);
  }
  const estimates = loadEstimates(path);
  if (estimates.length === 0) {
    console.error('日志里没有 GravityPrior 记录（局部/全局 BA 可能都没开重力先验）');
    process.exit(1);
  }

  const mean = meanDirection(estimates);
  const deviations = estimates.map((item) => angleBetween(item.direction, mean.direction));
  const stepAngles = steps(estimates);
  const frameCounts = estimates.map((item) => item.frames);

  console.log(`重力先验估计次数 ${estimates.length}`);
  console.log(
    `平均方向 (${mean.direction.map((value) => value.toFixed(4)).join(', ')})，` +
      `合成一致性 ${mean.agreement.toFixed(4)}`
  );
  console.log(
    `相对平均方向的偏差：RMS ${rms(deviations).toFixed(4)}°，` +
      `均值 ${(deviations.reduce((a, b) => a + b, 0) / deviations.length).toFixed(4)}°，` +
      `中位 ${median(deviations).toFixed(4)}°，` +
      `最大 ${Math.max(...deviations).toFixed(4)}°`
  );
  if (stepAngles.length > 0) {
    console.log(
      `相邻估计夹角：RMS ${rms(stepAngles).toFixed(4)}°，` +
        `中位 ${median(stepAngles).toFixed(4)}°，` +
        `最大 ${Math.max(...stepAngles).toFixed(4)}°`
    );
  }
  console.log(
    `参与投票帧数：最小 ${Math.min(...frameCounts)}，最大 ${Math.max(...frameCounts)}，` +
      `均值 ${(frameCounts.reduce((a, b) => a + b, 0) / frameCounts.length).toFixed(2)}`
  );

  // 分位数：把偏差按大小排开，看它是「普遍小抖动 + 少数离群」还是「整体都抖」。
  const sorted = [...deviations].sort((a, b) => a - b);
  const quantile = (ratio) => sorted[Math.min(sorted.length - 1, Math.floor(ratio * sorted.length))];
  console.log(
    `偏差分位：p10 ${quantile(0.1).toFixed(4)}°  p50 ${quantile(0.5).toFixed(4)}°  ` +
      `p90 ${quantile(0.9).toFixed(4)}°  p99 ${quantile(0.99).toFixed(4)}°`
  );
}

main();
