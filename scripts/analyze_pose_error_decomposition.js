#!/usr/bin/env node
/**
 * @file analyze_pose_error_decomposition.js
 * @brief 把「位移误差」拆成「姿态旋转误差投影」与「残余平移误差」两部分。
 *
 * ## 为什么这是决定性的一步
 * 前面几轮已经确定：fr2 的 ATE 32.2 mm 里，放开尺度只能收回 0.5 mm，
 * 误差一阶自相关 0.9974，40 s 平滑后仍留 12.9% 能量 —— 也就是说误差是
 * 极低频的，而不是逐帧抖动。极低频误差只有两个来源：
 *   (a) 姿态角（roll/pitch/yaw）有低频偏差，把本来估得挺准的相机位置
 *       绕某个支点转了出去。相机绕自身光心转 1°，位置不变、朝向变了，
 *       但**地图点会整体位移**，后续帧用这些点求位姿就会系统性偏。
 *   (b) 平移真的一点点漂了。
 * 两者的修法完全不同：(a) 的杠杆在姿态约束（重力边 / 位姿图旋转权重 /
 * 平面法向），(b) 的杠杆在平移观测（深度、基线、闭环）。
 *
 * 做法：对每帧用 GT 旋转与估计旋转算相对旋转 `R_err = R_est · R_gtᵀ`，
 * 再把它作用到「真值位置相对轨迹质心」的臂上：
 *   predicted_error = R_err · (p_gt − centroid) − (p_gt − centroid) + t_err
 * 分别统计 |R_err·臂| 与残差的能量占比。占比高 ⇒ 误差是「被转出来的」。
 *
 * 注意：这里的姿态误差含对齐残差，所以事先要用同一套刚体对齐求出
 * `R_align`，把估计旋转先对齐到真值系再做差，否则测的是坐标系夹角。
 *
 * 用法：
 *   node scripts/analyze_pose_error_decomposition.js <groundtruth.txt> <trajectory.txt>
 */

const fs = require('fs');

function loadTum(path) {
  const rows = [];
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const trimmed = line.trim();
    if (trimmed === '' || trimmed.startsWith('#')) continue;
    const parts = trimmed.split(/\s+/).map(Number);
    if (parts.length < 8 || parts.some((value) => !Number.isFinite(value))) continue;
    rows.push({
      time: parts[0],
      position: [parts[1], parts[2], parts[3]],
      quaternion: [parts[4], parts[5], parts[6], parts[7]], // x, y, z, w
    });
  }
  return rows;
}

function associate(groundtruth, estimated, maxGapSeconds = 0.02) {
  const pairs = [];
  let cursor = 0;
  for (const row of estimated) {
    while (cursor + 1 < groundtruth.length && groundtruth[cursor + 1].time <= row.time) cursor += 1;
    let best = null;
    let bestGap = Infinity;
    for (const index of [cursor, cursor + 1]) {
      if (index >= groundtruth.length) continue;
      const gap = Math.abs(groundtruth[index].time - row.time);
      if (gap < bestGap) {
        best = groundtruth[index];
        bestGap = gap;
      }
    }
    if (best && bestGap <= maxGapSeconds) pairs.push({ time: row.time, truth: best, estimate: row });
  }
  return pairs;
}

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const norm = (v) => Math.hypot(v[0], v[1], v[2]);

function centroid(vectors) {
  const sum = [0, 0, 0];
  for (const vector of vectors) {
    sum[0] += vector[0];
    sum[1] += vector[1];
    sum[2] += vector[2];
  }
  return sum.map((value) => value / vectors.length);
}

/** 四元数 (x,y,z,w) → 3×3。 */
function rotationOf([x, y, z, w]) {
  const n = Math.hypot(x, y, z, w) || 1;
  const [qx, qy, qz, qw] = [x / n, y / n, z / n, w / n];
  return [
    [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
    [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
    [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
  ];
}

const transpose = (m) => [
  [m[0][0], m[1][0], m[2][0]],
  [m[0][1], m[1][1], m[2][1]],
  [m[0][2], m[1][2], m[2][2]],
];

function multiply(a, b) {
  const out = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i += 1) {
    for (let j = 0; j < 3; j += 1) out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
  }
  return out;
}

const apply = (m, v) => [
  m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
  m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
  m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
];

function determinant3(m) {
  return (
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
    m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
    m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
  );
}

function invert3(m) {
  const det = determinant3(m);
  if (Math.abs(det) < 1e-300) return null;
  return [
    [(m[1][1] * m[2][2] - m[1][2] * m[2][1]) / det, (m[0][2] * m[2][1] - m[0][1] * m[2][2]) / det, (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / det],
    [(m[1][2] * m[2][0] - m[1][0] * m[2][2]) / det, (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / det, (m[0][2] * m[1][0] - m[0][0] * m[1][2]) / det],
    [(m[1][0] * m[2][1] - m[1][1] * m[2][0]) / det, (m[0][1] * m[2][0] - m[0][0] * m[2][1]) / det, (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / det],
  ];
}

/** 牛顿迭代求正交极因子（M = R·U）。 */
function polarFactor(matrix) {
  let current = matrix.map((row) => row.slice());
  for (let iteration = 0; iteration < 128; iteration += 1) {
    const inverse = invert3(current);
    if (!inverse) break;
    let delta = 0;
    const next = current.map((row, i) =>
      row.map((value, j) => {
        const updated = 0.5 * (value + inverse[j][i]);
        delta = Math.max(delta, Math.abs(updated - value));
        return updated;
      })
    );
    current = next;
    if (delta < 1e-15) break;
  }
  return current;
}

/** 由旋转阵求旋转向量（对数映射），返回弧度与轴。 */
function rotationVector(rotation) {
  const trace = rotation[0][0] + rotation[1][1] + rotation[2][2];
  const cosAngle = Math.min(1, Math.max(-1, (trace - 1) / 2));
  const angle = Math.acos(cosAngle);
  if (angle < 1e-9) return [0, 0, 0];
  const denominator = 2 * Math.sin(angle);
  const axis = [
    (rotation[2][1] - rotation[1][2]) / denominator,
    (rotation[0][2] - rotation[2][0]) / denominator,
    (rotation[1][0] - rotation[0][1]) / denominator,
  ];
  const length = Math.hypot(...axis) || 1;
  return axis.map((value) => (value / length) * angle);
}

function rms(values) {
  if (values.length === 0) return 0;
  return Math.sqrt(values.reduce((acc, value) => acc + value * value, 0) / values.length);
}

function main() {
  const [groundtruthPath, trajectoryPath] = process.argv.slice(2);
  if (!groundtruthPath || !trajectoryPath) {
    console.error('usage: node scripts/analyze_pose_error_decomposition.js <groundtruth.txt> <trajectory.txt>');
    process.exit(1);
  }
  const pairs = associate(loadTum(groundtruthPath), loadTum(trajectoryPath));
  if (pairs.length < 10) {
    console.error(`关联成功只有 ${pairs.length} 对`);
    process.exit(1);
  }

  // ── 第一步：位置刚体对齐（与评测口径一致，不含尺度） ──
  const truthCenter = centroid(pairs.map((pair) => pair.truth.position));
  const estimateCenter = centroid(pairs.map((pair) => pair.estimate.position));
  const cross = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (const pair of pairs) {
    const t = sub(pair.truth.position, truthCenter);
    const e = sub(pair.estimate.position, estimateCenter);
    for (let i = 0; i < 3; i += 1) {
      for (let j = 0; j < 3; j += 1) cross[i][j] += e[i] * t[j];
    }
  }
  const scale = Math.cbrt(Math.abs(determinant3(cross))) || 1;
  const align = polarFactor(cross.map((row) => row.map((value) => value / scale)));

  // ── 第二步：求「世界系旋转对齐」。位置对齐的 R 只解释位置残差，
  // 姿态还要单独对齐一次：真值在世界系 Vicon、估计在本项目首帧相机系，
  // 两者差一个固定旋转。不解这一步会量到 93° 的坐标系夹角（本脚本第一次
  // 就量成了 93.1°，几乎恒定），而不是姿态误差。
  const rotationCross = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (const pair of pairs) {
    const rotationTruth = rotationOf(pair.truth.quaternion);
    const rotationEstimate = rotationOf(pair.estimate.quaternion);
    const product = multiply(rotationTruth, transpose(rotationEstimate));
    for (let i = 0; i < 3; i += 1) {
      for (let j = 0; j < 3; j += 1) rotationCross[i][j] += product[i][j];
    }
  }
  const frameRotation = polarFactor(rotationCross);

  // ── 第三步：逐帧姿态误差（估计旋转先转到真值系） ──
  const angleErrors = [];
  const axisErrors = [];
  const projectedEnergies = [];
  const residualEnergies = [];
  const totalEnergies = [];
  const perFrame = [];
  for (const pair of pairs) {
    const rotationTruth = rotationOf(pair.truth.quaternion);
    const rotationEstimate = rotationOf(pair.estimate.quaternion);
    // R_err：把真值朝向转到估计朝向（都在真值世界系里比较）
    const rotationError = multiply(multiply(frameRotation, rotationEstimate), transpose(rotationTruth));
    const vector = rotationVector(rotationError);
    const angle = Math.hypot(...vector) * (180 / Math.PI);
    angleErrors.push(angle);
    axisErrors.push(vector);

    // 姿态误差把「真值位置相对质心的臂」转出去多少
    const arm = sub(pair.truth.position, truthCenter);
    const projected = sub(apply(rotationError, arm), arm);
    // 真实的位移误差：估计先绕质心转到真值系（与评测口径一致），再与真值相减。
    // 交叉协方差 M = Σ e·tᵀ 的极因子满足 R·t ≈ e（真值→估计），要用它的转置才
    // 能把估计搬回真值系。方向搞反时会量到两倍臂长（本脚本第一次算出 2165 mm）。
    const alignedEstimate = apply(transpose(align), sub(pair.estimate.position, estimateCenter)).map(
      (value, index) => value + truthCenter[index]
    );
    const actual = sub(alignedEstimate, pair.truth.position);
    const residual = sub(actual, projected);
    projectedEnergies.push(dot(projected, projected));
    residualEnergies.push(dot(residual, residual));
    totalEnergies.push(dot(actual, actual));
    perFrame.push({ time: pair.time, angle, projected: norm(projected), actual: norm(actual), residual: norm(residual) });
  }

  const projectedSum = projectedEnergies.reduce((a, b) => a + b, 0);
  const residualSum = residualEnergies.reduce((a, b) => a + b, 0);
  const totalSum = totalEnergies.reduce((a, b) => a + b, 0);
  const ratio = (part, whole) => (whole > 0 ? ((part / whole) * 100).toFixed(1) : 'n/a');

  console.log(`关联采样对 ${pairs.length}`);
  console.log(`位置刚体对齐后 RMS ${(Math.sqrt(totalSum / pairs.length) * 1000).toFixed(3)} mm`);
  console.log('');
  console.log('姿态误差（估计 vs 真值，对齐后）：');
  console.log(`  总转角 RMS ${rms(angleErrors).toFixed(3)}°  中位 ${[...angleErrors].sort((a, b) => a - b)[Math.floor(angleErrors.length / 2)].toFixed(3)}°  最大 ${Math.max(...angleErrors).toFixed(3)}°`);
  const meanAxis = centroid(axisErrors).map((value) => value * (180 / Math.PI));
  console.log(`  平均旋转向量 (${meanAxis.map((v) => v.toFixed(3)).join(', ')})°  ← 分量的正负说明哪个轴在系统性偏`);
  const axisRms = [0, 1, 2].map((axis) => rms(axisErrors.map((value) => value[axis] * (180 / Math.PI))));
  console.log(`  逐轴 RMS roll ${axisRms[0].toFixed(3)}° / pitch ${axisRms[1].toFixed(3)}° / yaw ${axisRms[2].toFixed(3)}°`);

  console.log('');
  console.log('误差能量分解：');
  console.log(`  姿态投影  ${ratio(projectedSum, totalSum)}%    RMS ${(Math.sqrt(projectedSum / pairs.length) * 1000).toFixed(2)} mm`);
  console.log(`  残余平移  ${ratio(residualSum, totalSum)}%    RMS ${(Math.sqrt(residualSum / pairs.length) * 1000).toFixed(2)} mm`);
  console.log(`  （两者正交分解，能量不严格相加）`);

  // ── 第三步：把姿态误差按「去掉一个低频成分」再投影，看能吃掉多少 ──
  // 若把每帧的姿态误差减去其 20 s 滑动平均（保留高频），投影能量会掉多少？
  // 掉得多 ⇒ 大头确实是低频姿态偏置，不是逐帧姿态噪声。
  const times = perFrame.map((entry) => entry.time);
  const windowSeconds = 20;
  const half = windowSeconds / 2;
  let sumHigh = 0;
  for (let i = 0; i < perFrame.length; i += 1) {
    const low = [0, 0, 0];
    let count = 0;
    for (let k = 0; k < perFrame.length; k += 1) {
      if (Math.abs(times[k] - times[i]) <= half) {
        low[0] += axisErrors[k][0];
        low[1] += axisErrors[k][1];
        low[2] += axisErrors[k][2];
        count += 1;
      }
    }
    const high = [axisErrors[i][0] - low[0] / count, axisErrors[i][1] - low[1] / count, axisErrors[i][2] - low[2] / count];
    const arm = sub(pairs[i].truth.position, truthCenter);
    const rotated = apply(expMap(high), arm);
    const projected = sub(rotated, arm);
    sumHigh += dot(projected, projected);
  }
  console.log('');
  console.log(`只用姿态误差的「高频部分」（去掉 ${windowSeconds} s 滑动平均）投影后能量 ${ratio(sumHigh, totalSum)}%`);
  console.log(`⇒ 剩下的 ${(100 - Number(ratio(sumHigh, totalSum))).toFixed(1)}% 来自姿态误差的「低频部分」`);

  console.log('');
  console.log('每 10 s 姿态误差（°）：');
  let next = times[0];
  for (let i = 0; i < perFrame.length; i += 1) {
    if (times[i] < next) continue;
    const error = perFrame[i];
    console.log(
      `  t=${times[i].toFixed(1).padStart(7)} s  转角 ${error.angle.toFixed(3).padStart(6)}°  ` +
        `投影 ${(error.projected * 1000).toFixed(1).padStart(6)} mm  实际 ${(error.actual * 1000).toFixed(1).padStart(6)} mm  ` +
        `残差 ${(error.residual * 1000).toFixed(1).padStart(6)} mm`
    );
    next += 10;
  }
}

/** 旋转向量 → 旋转阵（Rodrigues）。 */
function expMap(v) {
  const angle = Math.hypot(...v);
  if (angle < 1e-12) return [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const [x, y, z] = v.map((value) => value / angle);
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const t = 1 - c;
  return [
    [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
    [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
    [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
  ];
}

main();
