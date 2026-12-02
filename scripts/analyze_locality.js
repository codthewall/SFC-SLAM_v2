#!/usr/bin/env node
/**
 * @file analyze_locality.js
 * @brief 两个判定：误差的局部性（分段刚体能做到多低）、以及姿态误差积分能否解释位移误差。
 *
 * ## 为什么需要第一个判定
 * 全局刚体对齐后 RMS 32.2 mm，但全局 BA 的样本内重投影残差只有 1.55 px（1.5 m 处
 * 约 4.5 mm）。样本内残差小、轨迹却错，只有一种解释：**地图点和位姿一起被挪走了**，
 * 重投影对那种「整体性的形变」不敏感。要分清是「每段各自都对、段与段之间拼错」
 * 还是「每段内部就已经错了」，唯一直接的办法是**分段独立做刚体对齐**：按不同窗口
 * 长度切开分别对齐，看 RMS 随窗口缩小下降多快。
 *   - 窗口缩到 5 s 后 RMS 掉到几毫米 ⇒ 段内是好的，问题在段间（长程约束/锚定策略）
 *   - 窗口缩到 5 s 后 RMS 仍在 20 mm 以上 ⇒ 段内就错了（前端/局部 BA 本身）
 * 两种结论指向完全不同的修法，只看总 ATE 分不出来。
 *
 * ## 为什么需要第二个判定
 * 位移误差的成因有两条互斥的路：姿态错了（把后面的位移「转」出去），或者平移本身
 * 错了。用一阶关系可以直接算：
 *   dp/dt = v_est - v_true ≈ δθ(t) × v_true(t)
 * 其中 δθ(t) 是 t 时刻的**姿态误差**（世界系，左乘意义）。把 δθ × v_true 沿时间
 * 积分，得到「纯由姿态误差产生的位移误差」，再与实测位移误差比模长与相位：
 *   - 两者模长接近、残差大幅下降 ⇒ 位移误差基本是被姿态转出来的，修姿态即可
 *   - 积分出来远小于实测 ⇒ 姿态不是主因，得去查平移/尺度
 * 这一步把 b15 的「能量分解」升级成「时域积分」——能量分解看不出相位与积分效应，
 * 而位移误差恰恰是角速度误差的积分。
 *
 * 用法：
 *   node scripts/analyze_locality.js <groundtruth.txt> <trajectory.txt>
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
  if (Math.abs(det) < 1e-12) throw new Error('矩阵奇异，无法求逆');
  return [
    [(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
    [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
    [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det],
  ];
}

/** 极分解 A = R·U，R 为最近正交阵。牛顿迭代 R ← (R + R⁻ᵀ)/2。 */
function polarRotation(matrix) {
  if (Math.abs(det3(matrix)) < 1e-12) throw new Error('交叉协方差退化，无法求旋转');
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

function applyR(r, v) {
  return [
    r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
    r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
    r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
  ];
}

function applyRt(r, v) {
  return applyR(transpose(r), v);
}

function cross(lhs, rhs) {
  return [
    lhs[1] * rhs[2] - lhs[2] * rhs[1],
    lhs[2] * rhs[0] - lhs[0] * rhs[2],
    lhs[0] * rhs[1] - lhs[1] * rhs[0],
  ];
}

function norm(v) {
  return Math.hypot(v[0], v[1], v[2]);
}

/** 旋转矩阵 → 旋转向量（对数映射）；转角接近 π 时用对称部分兜底。 */
function logMap(r) {
  const trace = r[0][0] + r[1][1] + r[2][2];
  const cosine = Math.max(-1, Math.min(1, (trace - 1) / 2));
  const angle = Math.acos(cosine);
  const axisish = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
  if (angle < 1e-8) return [0.5 * axisish[0], 0.5 * axisish[1], 0.5 * axisish[2]];
  if (Math.PI - angle < 1e-6) {
    const scale = Math.sqrt(Math.max(0, (r[0][0] + 1) / 2));
    const sign = r[1][0] + r[0][1] < 0 ? -1 : 1;
    return [angle * scale, angle * sign * Math.sqrt(Math.max(0, (r[1][1] + 1) / 2)),
      angle * Math.sqrt(Math.max(0, (r[2][2] + 1) / 2))];
  }
  const factor = angle / (2 * Math.sin(angle));
  return [axisish[0] * factor, axisish[1] * factor, axisish[2] * factor];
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
    pairs.push({ time: sample.time, gt: nearest, est: sample });
  }
  pairs.sort((lhs, rhs) => lhs.time - rhs.time);
  return pairs;
}

function centroid(rows, get) {
  const sum = [0, 0, 0];
  for (const row of rows) {
    const p = get(row);
    sum[0] += p[0]; sum[1] += p[1]; sum[2] += p[2];
  }
  const n = rows.length || 1;
  return [sum[0] / n, sum[1] / n, sum[2] / n];
}

function rms(values) {
  if (values.length === 0) return 0;
  let sum = 0;
  for (const v of values) sum += v * v;
  return Math.sqrt(sum / values.length);
}

/**
 * 对一组 (est, truth) 点做对齐，返回逐点残差模（米）。
 *
 * 为什么要回落到平移对齐：短窗口里相机几乎不动，点云近似共线，交叉协方差
 * 秩亏，刚体解不唯一——强行解会求出任意旋转，残差反而更大。退化时只减质心
 * （3 自由度平移对齐），并在调用方标记，避免把求解失败当成「残差很低」。
 *
 * @return {{ residuals: number[], degenerate: boolean }}
 */
function rigidResiduals(pointsEst, pointsTruth) {
  const ce = centroid(pointsEst, (p) => p);
  const cg = centroid(pointsTruth, (p) => p);
  const cross3 = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < pointsEst.length; i += 1) {
    for (let a = 0; a < 3; a += 1) {
      for (let b = 0; b < 3; b += 1) {
        cross3[a][b] += (pointsEst[i][a] - ce[a]) * (pointsTruth[i][b] - cg[b]);
      }
    }
  }
  if (Math.abs(det3(cross3)) < 1e-12) {
    // 平移对齐：只把估计的质心搬到真值质心。
    return {
      residuals: pointsEst.map((p, index) => {
        const target = pointsTruth[index];
        return Math.hypot(p[0] - ce[0] - (target[0] - cg[0]),
          p[1] - ce[1] - (target[1] - cg[1]),
          p[2] - ce[2] - (target[2] - cg[2]));
      }),
      degenerate: true,
    };
  }
  const align = transpose(polarRotation(cross3)); // est → truth
  return {
    residuals: pointsEst.map((p, index) => {
      const shifted = [p[0] - ce[0], p[1] - ce[1], p[2] - ce[2]];
      const moved = applyR(align, shifted);
      const target = pointsTruth[index];
      return Math.hypot(moved[0] + cg[0] - target[0], moved[1] + cg[1] - target[1], moved[2] + cg[2] - target[2]);
    }),
    degenerate: false,
  };
}

function main() {
  const [gtPath, trajPath] = process.argv.slice(2);
  if (!gtPath || !trajPath) {
    console.error('用法: node scripts/analyze_locality.js <groundtruth.txt> <trajectory.txt>');
    process.exit(1);
  }
  const pairs = associate(loadTum(gtPath), loadTum(trajPath));
  if (pairs.length < 50) {
    console.error(`关联到的帧太少（${pairs.length}）`);
    process.exit(1);
  }
  const t0 = pairs[0].time;

  // ---------------------------------------------------------------- 判定一
  const estAll = pairs.map((r) => r.est.p);
  const truthAll = pairs.map((r) => r.gt.p);
  const globalResiduals = rigidResiduals(estAll, truthAll).residuals;
  console.log(`关联采样对 ${pairs.length}，跨度 ${(pairs[pairs.length - 1].time - t0).toFixed(1)} s`);
  console.log(`全局刚体对齐 RMS ${(rms(globalResiduals) * 1000).toFixed(3)} mm\n`);
  console.log('分段刚体对齐（每段独立对齐后再统计残差）：');
  console.log('  窗口      段数  退化段  最短段帧数   RMS(mm)   相对全局');
  for (const windowSeconds of [1, 2, 5, 10, 20, 40]) {
    const buckets = new Map();
    for (const row of pairs) {
      const index = Math.floor((row.time - t0) / windowSeconds);
      if (!buckets.has(index)) buckets.set(index, []);
      buckets.get(index).push(row);
    }
    const residuals = [];
    let minFrames = Infinity;
    let usedSegments = 0;
    let degenerateSegments = 0;
    for (const bucket of buckets.values()) {
      if (bucket.length < 4) continue; // 少于 4 帧无法定 6 自由度
      usedSegments += 1;
      minFrames = Math.min(minFrames, bucket.length);
      const solved = rigidResiduals(bucket.map((r) => r.est.p), bucket.map((r) => r.gt.p));
      if (solved.degenerate) degenerateSegments += 1;
      residuals.push(...solved.residuals);
    }
    if (residuals.length === 0) continue;
    const value = rms(residuals) * 1000;
    console.log(`  ${String(windowSeconds).padStart(4)} s   ${String(usedSegments).padStart(4)}`
      + `  ${String(degenerateSegments).padStart(5)}   ${String(minFrames).padStart(9)}`
      + `   ${value.toFixed(3).padStart(8)}   `
      + `${(value / (rms(globalResiduals) * 1000) * 100).toFixed(1).padStart(5)}%`);
  }

  // ---------------------------------------------------------------- 判定二
  // 位置与姿态都搬到真值系：位置用 alignᵀ，姿态用 frameRotation。
  const ce = centroid(estAll, (p) => p);
  const cg = centroid(truthAll, (p) => p);
  const cross3 = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < estAll.length; i += 1) {
    for (let a = 0; a < 3; a += 1) {
      for (let b = 0; b < 3; b += 1) {
        cross3[a][b] += (estAll[i][a] - ce[a]) * (truthAll[i][b] - cg[b]);
      }
    }
  }
  const toTruth = transpose(polarRotation(cross3)); // est → truth

  const rotCross = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  const estRotations = pairs.map((r) => quatToMatrix(r.est.q));
  const truthRotations = pairs.map((r) => quatToMatrix(r.gt.q));
  for (let i = 0; i < pairs.length; i += 1) {
    const reT = transpose(estRotations[i]);
    for (let a = 0; a < 3; a += 1) {
      for (let b = 0; b < 3; b += 1) {
        rotCross[a][b] += truthRotations[i][a][0] * reT[0][b]
          + truthRotations[i][a][1] * reT[1][b]
          + truthRotations[i][a][2] * reT[2][b];
      }
    }
  }
  const frameRotation = polarRotation(rotCross); // R_est_in_truth = frameRotation · R_est

  // 真值系下的估计位置与姿态误差（δθ 为左乘意义的世界系误差）。
  const measured = []; // 实测位移误差向量（米，真值系）
  const deltaTheta = []; // 姿态误差旋转向量（弧度，真值系）
  for (let i = 0; i < pairs.length; i += 1) {
    const aligned = applyR(toTruth, [estAll[i][0] - ce[0], estAll[i][1] - ce[1], estAll[i][2] - ce[2]]);
    const estInTruth = [aligned[0] + cg[0], aligned[1] + cg[1], aligned[2] + cg[2]];
    measured.push([
      estInTruth[0] - truthAll[i][0],
      estInTruth[1] - truthAll[i][1],
      estInTruth[2] - truthAll[i][2],
    ]);
    const estRotInTruth = matMul(frameRotation, estRotations[i]);
    deltaTheta.push(logMap(matMul(estRotInTruth, transpose(truthRotations[i]))));
  }

  // 真值速度（中心差分），用于 δθ × v 的积分。
  const velocity = pairs.map((row, index) => {
    const previous = pairs[Math.max(0, index - 1)];
    const next = pairs[Math.min(pairs.length - 1, index + 1)];
    const dt = next.time - previous.time;
    if (dt <= 0) return [0, 0, 0];
    return [
      (next.gt.p[0] - previous.gt.p[0]) / dt,
      (next.gt.p[1] - previous.gt.p[1]) / dt,
      (next.gt.p[2] - previous.gt.p[2]) / dt,
    ];
  });

  // 数值积分 dp/dt = δθ × v_true。分段梯形累积。
  const predicted = [];
  let accumulator = [0, 0, 0];
  for (let i = 0; i < pairs.length; i += 1) {
    if (i > 0) {
      const dt = pairs[i].time - pairs[i - 1].time;
      const ratePrev = cross(deltaTheta[i - 1], velocity[i - 1]);
      const rateNow = cross(deltaTheta[i], velocity[i]);
      accumulator = [
        accumulator[0] + 0.5 * (ratePrev[0] + rateNow[0]) * dt,
        accumulator[1] + 0.5 * (ratePrev[1] + rateNow[1]) * dt,
        accumulator[2] + 0.5 * (ratePrev[2] + rateNow[2]) * dt,
      ];
    }
    predicted.push([accumulator[0], accumulator[1], accumulator[2]]);
  }

  // 预测与实测各去掉均值（整体平移由对齐吸收，不影响形状比较）。
  const meanOf = (list) => {
    const sum = [0, 0, 0];
    for (const v of list) { sum[0] += v[0]; sum[1] += v[1]; sum[2] += v[2]; }
    const n = list.length || 1;
    return [sum[0] / n, sum[1] / n, sum[2] / n];
  };
  const meanMeasured = meanOf(measured);
  const meanPredicted = meanOf(predicted);
  const centeredMeasured = measured.map((v) => [v[0] - meanMeasured[0], v[1] - meanMeasured[1], v[2] - meanMeasured[2]]);
  const centeredPredicted = predicted.map((v) => [v[0] - meanPredicted[0], v[1] - meanPredicted[1], v[2] - meanPredicted[2]]);

  const magMeasured = centeredMeasured.map(norm);
  const magPredicted = centeredPredicted.map(norm);
  const difference = centeredMeasured.map((v, i) => [
    v[0] - centeredPredicted[i][0], v[1] - centeredPredicted[i][1], v[2] - centeredPredicted[i][2],
  ]);

  console.log('\n姿态误差积分是否解释位移误差（dp/dt = δθ × v_true 的数值积分）：');
  console.log(`  实测位移误差（去均值）RMS ${(rms(magMeasured) * 1000).toFixed(3)} mm`);
  console.log(`  姿态积分预测（去均值）RMS ${(rms(magPredicted) * 1000).toFixed(3)} mm`);
  console.log(`  相减后的残差        RMS ${(rms(difference.map(norm)) * 1000).toFixed(3)} mm`);

  // 逐分量相关性（形状是否同相）。
  const correlate = (lhs, rhs) => {
    const ml = lhs.reduce((s, v) => s + v, 0) / lhs.length;
    const mr = rhs.reduce((s, v) => s + v, 0) / rhs.length;
    let cov = 0, vl = 0, vr = 0;
    for (let i = 0; i < lhs.length; i += 1) {
      const dl = lhs[i] - ml, dr = rhs[i] - mr;
      cov += dl * dr; vl += dl * dl; vr += dr * dr;
    }
    return (vl > 0 && vr > 0) ? cov / Math.sqrt(vl * vr) : 0;
  };
  for (const [index, axis] of [[0, 'x'], [1, 'y'], [2, 'z']]) {
    console.log(`  ${axis} 分量 相关性 ${correlate(centeredMeasured.map((v) => v[index]),
      centeredPredicted.map((v) => v[index])).toFixed(4)}`);
  }
  console.log(`  模长 相关性 ${correlate(magMeasured, magPredicted).toFixed(4)}`);

  // 姿态误差按轴拆开：哪个轴的积分贡献最大。
  console.log('\n各轴姿态误差单独积分，看谁贡献位移误差：');
  const axisNames = ['roll(x)', 'pitch(y)', 'yaw(z)'];
  for (let axis = 0; axis < 3; axis += 1) {
    const only = deltaTheta.map((v) => {
      const out = [0, 0, 0];
      out[axis] = v[axis];
      return out;
    });
    let acc = [0, 0, 0];
    const series = [];
    for (let i = 0; i < pairs.length; i += 1) {
      if (i > 0) {
        const dt = pairs[i].time - pairs[i - 1].time;
        const a = cross(only[i - 1], velocity[i - 1]);
        const b = cross(only[i], velocity[i]);
        acc = [acc[0] + 0.5 * (a[0] + b[0]) * dt, acc[1] + 0.5 * (a[1] + b[1]) * dt,
          acc[2] + 0.5 * (a[2] + b[2]) * dt];
      }
      series.push([acc[0], acc[1], acc[2]]);
    }
    const mean = meanOf(series);
    const centered = series.map((v) => [v[0] - mean[0], v[1] - mean[1], v[2] - mean[2]]);
    console.log(`  ${axisNames[axis].padEnd(9)} 积分 RMS ${(rms(centered.map(norm)) * 1000).toFixed(3)} mm  `
      + `与实测相关性 ${correlate(magMeasured, centered.map(norm)).toFixed(4)}`);
  }

  // 逐 10 s 打印实测与预测，看相位。
  console.log('\n  t(s)   实测RMS  预测RMS   模长相关段内');
  let bucketStart = t0;
  let indices = [];
  const flush = () => {
    if (indices.length < 3) { indices = []; return; }
    const measuredBucket = indices.map((i) => centeredMeasured[i]);
    const predictedBucket = indices.map((i) => centeredPredicted[i]);
    console.log(`  ${(bucketStart - t0).toFixed(0).padStart(4)}   `
      + `${(rms(measuredBucket.map(norm)) * 1000).toFixed(2).padStart(7)}   `
      + `${(rms(predictedBucket.map(norm)) * 1000).toFixed(2).padStart(7)}   `
      + `${correlate(measuredBucket.map(norm), predictedBucket.map(norm)).toFixed(3).padStart(6)}`);
    indices = [];
  };
  for (let i = 0; i < pairs.length; i += 1) {
    while (pairs[i].time - bucketStart >= 10) { flush(); bucketStart += 10; }
    indices.push(i);
  }
  flush();
}

main();
