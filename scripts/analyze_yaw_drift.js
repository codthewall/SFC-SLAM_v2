#!/usr/bin/env node
/**
 * @file analyze_yaw_drift.js
 * @brief 判定「位移误差是不是被 yaw 漂移转出来的」。
 *
 * 为什么需要这个脚本：b15 已测出姿态误差 RMS 2.004°（roll 0.964 / pitch 0.824 /
 * yaw 1.551），三者里 yaw 最大，而 yaw 恰恰是重力先验**完全约束不住**的那一个
 * 自由度（重力只钉住 pitch/roll 两条轴）。fr2_desk 全程只成功闭环 1 次，等于
 * yaw 没有任何绝对参考。若位移误差与 yaw 误差同相位，那修法就不是调 BA 权重，
 * 而是给 yaw 找绝对参考（竖平面法向 / 曼哈顿假设）。
 *
 * 与 analyze_pose_error_decomposition.js 的分工：那个脚本给的是能量分解的汇总
 * 数字（姿态投影 275.8%、残余平移 132.7%），回答「姿态能不能解释全部」；这个
 * 脚本给的是**逐秒时间序列**，回答「哪一段的误差由哪一条轴主导」——只有序列才
 * 看得出相位关系，汇总数字看不出。
 *
 * 口径：先把估计轨迹按刚体 6 自由度对齐到真值（与 sfc_evaluate 同向，但不含
 * 尺度、不加离群门限），再把对齐后的姿态误差拆成 roll/pitch/roll 三轴。yaw
 * 取旋转矩阵第三列在水平面上的方位角，避免万向锁。
 *
 * 用法：
 *   node scripts/analyze_yaw_drift.js <groundtruth.txt> <trajectory.txt>
 */

'use strict';

const fs = require('fs');

const DEG = 180 / Math.PI;

function loadTum(path) {
  const rows = [];
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const text = line.trim();
    if (text.length === 0 || text.startsWith('#')) continue;
    const parts = text.split(/\s+/);
    if (parts.length < 8) continue;
    const values = parts.map(Number);
    if (!values.every(Number.isFinite)) continue;
    rows.push({
      time: values[0],
      p: [values[1], values[2], values[3]],
      q: [values[4], values[5], values[6], values[7]],
    });
  }
  rows.sort((lhs, rhs) => lhs.time - rhs.time);
  return rows;
}

function quatToMatrix(q) {
  const [x, y, z, w] = q;
  const n = Math.hypot(x, y, z, w) || 1;
  const a = x / n, b = y / n, c = z / n, d = w / n;
  return [
    [1 - 2 * (b * b + c * c), 2 * (a * b - c * d), 2 * (a * c + b * d)],
    [2 * (a * b + c * d), 1 - 2 * (a * a + c * c), 2 * (b * c - a * d)],
    [2 * (a * c - b * d), 2 * (b * c + a * d), 1 - 2 * (a * a + b * b)],
  ];
}

function matMul(lhs, rhs) {
  const out = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i += 1) {
    for (let j = 0; j < 3; j += 1) {
      let sum = 0;
      for (let k = 0; k < 3; k += 1) sum += lhs[i][k] * rhs[k][j];
      out[i][j] = sum;
    }
  }
  return out;
}

function transpose(m) {
  return [
    [m[0][0], m[1][0], m[2][0]],
    [m[0][1], m[1][1], m[2][1]],
    [m[0][2], m[1][2], m[2][2]],
  ];
}

function associate(gt, est, maxGapSeconds = 0.02) {
  const pairs = [];
  let cursor = 0;
  for (const sample of est) {
    while (cursor + 1 < gt.length && Math.abs(gt[cursor + 1].time - sample.time) <= Math.abs(gt[cursor].time - sample.time)) {
      cursor += 1;
    }
    const nearest = gt[cursor];
    if (!nearest) continue;
    if (Math.abs(nearest.time - sample.time) > maxGapSeconds) continue;
    pairs.push({ time: sample.time, gt: nearest, est: sample });
  }
  return pairs;
}

function centroidOf(rows, key) {
  const sum = [0, 0, 0];
  for (const row of rows) {
    sum[0] += row[key].p[0];
    sum[1] += row[key].p[1];
    sum[2] += row[key].p[2];
  }
  const n = rows.length || 1;
  return [sum[0] / n, sum[1] / n, sum[2] / n];
}

function invert3(m) {
  const [a, b, c] = [m[0][0], m[0][1], m[0][2]];
  const [d, e, f] = [m[1][0], m[1][1], m[1][2]];
  const [g, h, i] = [m[2][0], m[2][1], m[2][2]];
  const det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
  if (Math.abs(det) < 1e-12) throw new Error('对齐矩阵奇异，无法求逆');
  const inv = [
    [(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
    [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
    [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det],
  ];
  return inv;
}

// 极分解：A = R·U，R 为最近正交阵。牛顿迭代 R ← (R + R⁻ᵀ)/2。
function polarRotation(matrix) {
  if (Math.abs(det3(matrix)) < 1e-12) {
    throw new Error('交叉协方差退化为零，无法求旋转对齐');
  }
  let r = matrix.map((row) => row.slice());
  for (let step = 0; step < 60; step += 1) {
    const invT = transpose(invert3(r));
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

function det3(m) {
  return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
    - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
    + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

function applyR(r, v) {
  return [
    r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
    r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
    r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
  ];
}

/** yaw：第三列（相机前向）在水平面上的方位角；退化时返回 null。 */
function yawOf(r) {
  const forward = [r[0][2], r[1][2], r[2][2]];
  const horizontal = Math.hypot(forward[0], forward[1]);
  if (horizontal < 0.15) return null; // 前向几乎竖直（俯视桌面），方位角病态
  return Math.atan2(forward[1], forward[0]);
}

/** 绕任意单位轴的转角，用于总转角。不给轴时返回旋转矩阵的转角。 */
function rotationAngleOf(r) {
  const trace = r[0][0] + r[1][1] + r[2][2];
  const cosine = Math.max(-1, Math.min(1, (trace - 1) / 2));
  return Math.acos(cosine);
}

function rollPitchOf(r) {
  const pitch = Math.asin(Math.max(-1, Math.min(1, -r[2][0])));
  const roll = Math.atan2(r[2][1], r[2][2]);
  return { roll: roll * DEG, pitch: pitch * DEG };
}

function rms(values) {
  if (values.length === 0) return 0;
  let sum = 0;
  for (const v of values) sum += v * v;
  return Math.sqrt(sum / values.length);
}

function median(values) {
  if (values.length === 0) return 0;
  const sorted = values.slice().sort((a, b) => a - b);
  const mid = sorted.length >> 1;
  return sorted.length % 2 === 0 ? 0.5 * (sorted[mid - 1] + sorted[mid]) : sorted[mid];
}

function main() {
  const [gtPath, trajPath] = process.argv.slice(2);
  if (!gtPath || !trajPath) {
    console.error('用法: node scripts/analyze_yaw_drift.js <groundtruth.txt> <trajectory.txt>');
    process.exit(1);
  }
  const gt = loadTum(gtPath);
  const est = loadTum(trajPath);
  const pairs = associate(gt, est);
  if (pairs.length < 10) {
    console.error(`关联到的帧太少（${pairs.length}），检查时间戳口径是否一致`);
    process.exit(1);
  }

  // 1) 位置刚体对齐（不含尺度）。
  const cg = centroidOf(pairs, 'gt');
  const ce = centroidOf(pairs, 'est');
  const cross = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (const row of pairs) {
    for (let i = 0; i < 3; i += 1) {
      for (let j = 0; j < 3; j += 1) {
        cross[i][j] += (row.est.p[i] - ce[i]) * (row.gt.p[j] - cg[j]);
      }
    }
  }
  // 极因子满足 align · (gt - cg) ≈ (est - ce)，即把真值搬到估计系。要把估计搬回
  // 真值系必须用转置——直接用 align 会量出「两倍臂长」的假误差（实测 2165 mm，
  // 真实 32 mm）。这个坑 b15 里踩过一次，这里必须写在代码旁边。
  const align = transpose(polarRotation(cross));

  // 2) 世界系姿态对齐：Σ R_truth · R_estᵀ 的极因子。
  const rotCross = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (const row of pairs) {
    const rt = quatToMatrix(row.gt.q);
    const re = quatToMatrix(row.est.q);
    const reT = transpose(re);
    for (let i = 0; i < 3; i += 1) {
      for (let j = 0; j < 3; j += 1) {
        rotCross[i][j] += rt[i][0] * reT[0][j] + rt[i][1] * reT[1][j] + rt[i][2] * reT[2][j];
      }
    }
  }
  const frameRotation = polarRotation(rotCross);

  // 3) 逐帧误差序列。
  const rows = [];
  for (const row of pairs) {
    const shifted = [row.est.p[0] - ce[0], row.est.p[1] - ce[1], row.est.p[2] - ce[2]];
    const aligned = applyR(align, shifted);
    const alignedWorld = [aligned[0] + cg[0], aligned[1] + cg[1], aligned[2] + cg[2]];
    const error = [
      (row.est.p[0] - row.gt.p[0]),
      (row.est.p[1] - row.gt.p[1]),
      (row.est.p[2] - row.gt.p[2]),
    ];
    const alignedError = [
      alignedWorld[0] - row.gt.p[0],
      alignedWorld[1] - row.gt.p[1],
      alignedWorld[2] - row.gt.p[2],
    ];
    const rt = quatToMatrix(row.gt.q);
    const re = quatToMatrix(row.est.q);
    const reT = transpose(re);
    const err = matMul(matMul(frameRotation, re), transpose(rt)); // F · R_est · R_truthᵀ
    const rp = rollPitchOf(err);
    const yawEst = yawOf(matMul(frameRotation, re));
    const yawTruth = yawOf(rt);
    let yawError = null;
    if (yawEst !== null && yawTruth !== null) {
      yawError = (yawEst - yawTruth) * DEG;
      while (yawError > 180) yawError -= 360;
      while (yawError < -180) yawError += 360;
    }
    rows.push({
      time: row.time,
      error,
      alignedError,
      total: rotationAngleOf(err) * DEG,
      roll: rp.roll,
      pitch: rp.pitch,
      yaw: yawError,
      posError: Math.hypot(alignedError[0], alignedError[1], alignedError[2]) * 1000,
    });
  }
  rows.sort((lhs, rhs) => lhs.time - rhs.time);
  const t0 = rows[0].time;

  // 4) 汇总。
  const posErrors = rows.map((r) => r.posError);
  const yawErrors = rows.filter((r) => r.yaw !== null).map((r) => r.yaw);
  const rollErrors = rows.map((r) => r.roll);
  const pitchErrors = rows.map((r) => r.pitch);
  console.log(`关联采样对 ${rows.length}`);
  console.log(`位置误差 RMS ${rms(posErrors).toFixed(3)} mm  中位 ${median(posErrors).toFixed(3)} mm`);
  console.log(`yaw   误差 RMS ${rms(yawErrors).toFixed(4)}°  中位 ${median(yawErrors).toFixed(4)}°  `
    + `极值 ${Math.min(...yawErrors).toFixed(3)}° / ${Math.max(...yawErrors).toFixed(3)}°`);
  console.log(`roll  误差 RMS ${rms(rollErrors).toFixed(4)}°  pitch 误差 RMS ${rms(pitchErrors).toFixed(4)}°`);

  // 5) 相关性：位移误差模与 yaw 误差模。
  const samples = rows.filter((r) => r.yaw !== null);
  const meanPos = samples.reduce((s, r) => s + r.posError, 0) / samples.length;
  const meanYaw = samples.reduce((s, r) => s + r.yaw, 0) / samples.length;
  let covPY = 0, varP = 0, varY = 0;
  for (const r of samples) {
    const dp = r.posError - meanPos;
    const dy = r.yaw - meanYaw;
    covPY += dp * dy;
    varP += dp * dp;
    varY += dy * dy;
  }
  const corr = (varP > 0 && varY > 0) ? covPY / Math.sqrt(varP * varY) : 0;
  console.log(`位移误差模 与 yaw 误差 的相关性 ${corr.toFixed(4)}（无符号量，只反映同起同伏）`);

  // 6) 逐秒打印：|pos| 与 yaw。
  console.log('\n  t(s)   |posErr|mm   yawErr°    roll°   pitch°');
  let bucketStart = rows[0].time;
  let bucket = [];
  const flush = () => {
    if (bucket.length === 0) return;
    const pos = bucket.map((r) => r.posError);
    const yaws = bucket.filter((r) => r.yaw !== null).map((r) => r.yaw);
    const rolls = bucket.map((r) => r.roll);
    const pitches = bucket.map((r) => r.pitch);
    console.log(`  ${(bucketStart - t0).toFixed(0).padStart(4)}   `
      + `${rms(pos).toFixed(2).padStart(9)}   `
      + `${(yaws.length ? rms(yaws) : NaN).toFixed(4).padStart(8)}   `
      + `${rms(rolls).toFixed(3).padStart(7)}   `
      + `${rms(pitches).toFixed(3).padStart(7)}`);
    bucket = [];
  };
  for (const row of rows) {
    while (row.time - bucketStart >= 1.0) {
      flush();
      bucketStart += 1.0;
    }
    bucket.push(row);
  }
  flush();

  // 7) yaw 是否在累积：首段与末段的均值差。
  const firstCount = Math.max(1, Math.floor(samples.length / 10));
  const head = samples.slice(0, firstCount).reduce((s, r) => s + r.yaw, 0) / firstCount;
  const tail = samples.slice(-firstCount).reduce((s, r) => s + r.yaw, 0) / firstCount;
  console.log(`\nyaw 误差 首段均值 ${head.toFixed(4)}°  末段均值 ${tail.toFixed(4)}°  差 ${(tail - head).toFixed(4)}°`);
  console.log(`yaw 误差 极差 ${(Math.max(...yawErrors) - Math.min(...yawErrors)).toFixed(4)}°`);
  console.log(`位移误差 极差 ${(Math.max(...posErrors) - Math.min(...posErrors)).toFixed(3)} mm`);
}

main();
