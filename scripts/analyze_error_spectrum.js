#!/usr/bin/env node
/**
 * @file analyze_error_spectrum.js
 * @brief 把对齐后的轨迹误差当成时间序列，判断它是「低频漂移」还是「高频抖动」。
 *
 * ## 为什么必须分开
 * 两种误差对应完全不同的修法：
 *   - 低频（< 0.1 Hz）：说明整段位姿被一个缓慢变化的偏置带跑。杠杆在后端一致性
 *     （位姿图 / 闭环 / 重力常驻），前端每帧再准也没用，因为每帧都准、
 *     累积起来仍然歪。
 *   - 高频（> 1 Hz）：说明每帧自身就估歪了，杠杆在特征、匹配、PnP，
 *     后端只能平均掉一部分。
 * 只看总 ATE 或只看几个时间窗的 RMS 都无法区分——一个方差很大的低频信号
 * 和一个方差很大的高频信号，在窗口统计上长得一模一样。
 *
 * 做法：先做刚体对齐拿到误差 e(t)，再做滑动平均 e_low = MA(e, W)，
 * 输出 |e_low| 占 |e| 的能量比例随 W 的变化。W 从 0.1 s 扫到 20 s，
 * 曲线在哪个尺度上饱和，误差的主能量就在那个时间尺度上。
 *
 * 用法：
 *   node scripts/analyze_error_spectrum.js <groundtruth.txt> <trajectory.txt>
 */

const fs = require('fs');

function loadTum(path) {
  const rows = [];
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const trimmed = line.trim();
    if (trimmed === '' || trimmed.startsWith('#')) continue;
    const parts = trimmed.split(/\s+/).map(Number);
    if (parts.length < 8 || parts.some((value) => !Number.isFinite(value))) continue;
    rows.push({ time: parts[0], position: [parts[1], parts[2], parts[3]] });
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
    if (best && bestGap <= maxGapSeconds) pairs.push({ time: row.time, truth: best.position, estimate: row.position });
  }
  return pairs;
}

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const norm = (v) => Math.hypot(v[0], v[1], v[2]);
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

function centroid(vectors) {
  const sum = [0, 0, 0];
  for (const vector of vectors) {
    sum[0] += vector[0];
    sum[1] += vector[1];
    sum[2] += vector[2];
  }
  return sum.map((value) => value / vectors.length);
}

/**
 * 刚体对齐：取「估计 = R·真值 + t」的最优 R。
 *
 * ## 为什么用极分解而不是四元数特征问题
 * 最小化 Σ|R·t − e|² 的最优 R 就是交叉协方差 `M = Σ e·tᵀ` 的正交极因子
 * （Kabsch 定理）。极分解只要 `R ← (R + R⁻ᵀ)/2` 迭代十余次就收敛，代码短、
 * 没有符号约定陷阱。Horn 的 4×4 四元数构造对「M 还是 Mᵀ」「四元数取 (w,x,y,z)
 * 还是 (x,y,z,w)」两处都敏感，写反了解出来是逆旋转，残差比未对齐还大，
 * 而且不会抛错——本仓库两个脚本先后踩过两次。
 * 最后用「对齐后残差 < 未对齐残差」做硬自检，出问题直接抛。
 */
function rigidAlign(pairs) {
  const truthCenter = centroid(pairs.map((pair) => pair.truth));
  const estimateCenter = centroid(pairs.map((pair) => pair.estimate));
  const m = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (const pair of pairs) {
    const t = sub(pair.truth, truthCenter);
    const e = sub(pair.estimate, estimateCenter);
    for (let i = 0; i < 3; i += 1) {
      for (let j = 0; j < 3; j += 1) m[i][j] += e[i] * t[j];
    }
  }
  // 极分解前先按奇异值把尺度归一掉：极因子只保留正交部分，尺度会被丢掉，
  // 但数值上把 M 缩到 O(1) 能让牛顿迭代更快进入二次收敛区。
  const scale = Math.cbrt(Math.abs(determinant3(m))) || 1;
  const normalized = m.map((row) => row.map((value) => value / scale));
  const rotation = polarFactor(normalized);
  const rotate = (v) => apply(rotation, v);
  const errors = pairs.map((pair) =>
    sub(rotate(sub(pair.truth, truthCenter)).map((value, i) => value + estimateCenter[i]), pair.estimate)
  );
  const raw = pairs.map((pair) => sub(pair.estimate, pair.truth));
  const rawRms = Math.sqrt(raw.reduce((acc, value) => acc + dot(value, value), 0) / raw.length);
  const alignedRms = Math.sqrt(errors.reduce((acc, value) => acc + dot(value, value), 0) / errors.length);
  if (alignedRms > rawRms) throw new Error(`刚体对齐解错了：对齐后 ${alignedRms} > 对齐前 ${rawRms}`);
  return { errors, times: pairs.map((pair) => pair.time), rotation };
}

const apply = (matrix, v) => [
  matrix[0][0] * v[0] + matrix[0][1] * v[1] + matrix[0][2] * v[2],
  matrix[1][0] * v[0] + matrix[1][1] * v[1] + matrix[1][2] * v[2],
  matrix[2][0] * v[0] + matrix[2][1] * v[1] + matrix[2][2] * v[2],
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

/** 牛顿迭代求正交极因子 R，满足 M = R·U（U 对称正定）。 */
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

function main() {
  const [groundtruthPath, trajectoryPath] = process.argv.slice(2);
  if (!groundtruthPath || !trajectoryPath) {
    console.error('用法：node scripts/analyze_error_spectrum.js <groundtruth.txt> <trajectory.txt>');
    process.exit(1);
  }
  const pairs = associate(loadTum(groundtruthPath), loadTum(trajectoryPath));
  if (pairs.length < 10) {
    console.error(`关联成功只有 ${pairs.length} 对`);
    process.exit(1);
  }
  const { errors, times } = rigidAlign(pairs);
  const totalEnergy = errors.reduce((acc, value) => acc + dot(value, value), 0);
  console.log(`关联采样对 ${pairs.length}（${times[0].toFixed(2)} – ${times[times.length - 1].toFixed(2)} s）`);
  console.log(`对齐后 RMS ${(Math.sqrt(totalEnergy / errors.length) * 1000).toFixed(3)} mm`);

  // 反向关联：真值有空洞的地方采样是缺的，所以「按帧序号取窗口」会把时间拉长。
  // 这里按真实时间戳取窗口，缺采样自动跳过。
  const medianStep = (times[times.length - 1] - times[0]) / (times.length - 1);
  console.log(`平均采样间隔 ${(medianStep * 1000).toFixed(1)} ms`);
  console.log('');
  console.log('滑动平均窗口   平滑后RMS   保留能量   说明');
  for (const windowSeconds of [0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 40]) {
    const smoothed = movingAverage(errors, times, windowSeconds);
    const energy = smoothed.reduce((acc, value) => acc + dot(value, value), 0);
    const rms = Math.sqrt(energy / smoothed.length);
    console.log(
      `${windowSeconds.toString().padStart(9)} s   ${(rms * 1000).toFixed(2).padStart(9)} mm   ` +
        `${((energy / totalEnergy) * 100).toFixed(1).padStart(6)}%   ${describe(windowSeconds)}`
    );
  }

  // 逐轴：把误差投影到重力方向与水平面。竖直方向占主导时，杠杆必然是姿态。
  console.log('');
  const mean = centroid(errors);
  console.log(`误差均值向量 (${mean.map((v) => (v * 1000).toFixed(2)).join(', ')}) mm —— 刚体对齐后应接近 0`);
  const axisRms = [0, 1, 2].map((axis) => Math.sqrt(errors.reduce((acc, value) => acc + value[axis] ** 2, 0) / errors.length));
  console.log(`逐轴 RMS x ${(axisRms[0] * 1000).toFixed(2)} / y ${(axisRms[1] * 1000).toFixed(2)} / z ${(axisRms[2] * 1000).toFixed(2)} mm`);

  // 一阶自相关：衡量「误差有多平滑」。0.99 以上说明相邻帧几乎相同，是纯低频。
  const centered = errors.map((value) => sub(value, mean));
  let numerator = 0;
  let denominator = 0;
  for (let i = 0; i < centered.length; i += 1) {
    denominator += dot(centered[i], centered[i]);
    if (i + 1 < centered.length) numerator += dot(centered[i], centered[i + 1]);
  }
  console.log(`一阶自相关 ${(numerator / denominator).toFixed(6)}`);

  // 每秒一次的误差向量，直接看形状：单调增长 = 漂移，来回摆 = 姿态偏置。
  console.log('');
  console.log('每秒误差向量（估计 − 真值，mm）与模长：');
  let nextSample = times[0];
  for (let i = 0; i < times.length; i += 1) {
    if (times[i] < nextSample) continue;
    const [x, y, z] = errors[i];
    console.log(
      `  t=${times[i].toFixed(1).padStart(7)} s   ` +
        `${(x * 1000).toFixed(1).padStart(8)} ${(y * 1000).toFixed(1).padStart(8)} ${(z * 1000).toFixed(1).padStart(8)}   ` +
        `|e|=${(norm(errors[i]) * 1000).toFixed(1).padStart(6)} mm`
    );
    nextSample += 1.0;
  }
}

function describe(windowSeconds) {
  if (windowSeconds <= 0.1) return '保留的是逐帧抖动';
  if (windowSeconds <= 1) return '百毫秒级：跟踪/匹配层面';
  if (windowSeconds <= 5) return '秒级：关键帧与局部 BA 层面';
  return '十秒级：累积漂移层面';
}

/** 按时间做居中滑动平均：窗口内所有采样按等权平均（采样近似等间隔）。 */
function movingAverage(errors, times, windowSeconds) {
  const half = windowSeconds / 2;
  const output = [];
  let left = 0;
  let right = 0;
  for (let i = 0; i < times.length; i += 1) {
    while (left < i && times[left] < times[i] - half) left += 1;
    while (right + 1 < times.length && times[right + 1] <= times[i] + half) right += 1;
    const sum = [0, 0, 0];
    for (let k = left; k <= right; k += 1) {
      sum[0] += errors[k][0];
      sum[1] += errors[k][1];
      sum[2] += errors[k][2];
    }
    const count = right - left + 1;
    output.push([sum[0] / count, sum[1] / count, sum[2] / count]);
  }
  return output;
}

main();
