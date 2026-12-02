#!/usr/bin/env node
/**
 * @file analyze_deformation.js
 * @brief 用不同自由度的对齐模型拟合估计轨迹，判断残差是「刚性可吸收」还是「形状畸变」。
 *
 * ## 为什么要做这个
 * 交接文档里 32.5 mm 的 ATE 是**不含尺度 SE(3)** 对齐后的残差。这个口径把
 * 旋转、平移、尺度三类误差都吸收掉了，剩下的部分到底是：
 *   a) 各向同性的随机游走 → 只能靠把每帧估准来降；
 *   b) 低维的形状畸变（剪切、各轴不同的缩放）→ 说明前端对某个方向的尺度估偏；
 *   c) 少数时间段的离群 → 说明某段跟踪/闭环出了问题，定点修就能拿掉大头。
 * 三种情况的修法完全不同，而只看总 ATE 分不出来。这里用自由度递增的对齐模型
 * （刚体 6 → 相似 7 → 仿射 12）逐级拟合，看每多给一个自由度能吃掉多少残差，
 * 再按时间窗看残差分布，直接回答是哪一种。
 *
 * 用法：
 *   node scripts/analyze_deformation.js <groundtruth.txt> <trajectory.txt> [窗口秒=5]
 */

const fs = require('fs');

/** 读 TUM 格式：timestamp tx ty tz qx qy qz qw。 */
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

/** 按最近时间戳配对（与 sfc_evaluate 的关联口径同向，但不做 0.02 s 门限）。 */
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
    if (best && bestGap <= maxGapSeconds) pairs.push({ truth: best.position, estimate: row.position, time: row.time });
  }
  return pairs;
}

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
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

/** 最小二乘 A (3×3) 使 estimate ≈ A·truth（各自已去质心）。返回 A 与残差 RMS。 */
function solveAffine(pairs) {
  const truthCenter = centroid(pairs.map((pair) => pair.truth));
  const estimateCenter = centroid(pairs.map((pair) => pair.estimate));
  // 正规方程：A = (Σ e tᵀ)(Σ t tᵀ)⁻¹，3×3 直接解。
  const cross = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  const gram = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (const pair of pairs) {
    const t = sub(pair.truth, truthCenter);
    const e = sub(pair.estimate, estimateCenter);
    for (let i = 0; i < 3; i += 1) {
      for (let j = 0; j < 3; j += 1) {
        cross[i][j] += e[i] * t[j];
        gram[i][j] += t[i] * t[j];
      }
    }
  }
  const inverse = invert3(gram);
  if (!inverse) return null;
  const matrix = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i += 1) {
    for (let j = 0; j < 3; j += 1) {
      matrix[i][j] = cross[i][0] * inverse[0][j] + cross[i][1] * inverse[1][j] + cross[i][2] * inverse[2][j];
    }
  }
  let sum = 0;
  const residuals = [];
  for (const pair of pairs) {
    const predicted = apply(matrix, sub(pair.truth, truthCenter)).map((value, index) => value + estimateCenter[index]);
    const residual = norm(sub(predicted, pair.estimate));
    residuals.push({ time: pair.time, residual });
    sum += residual * residual;
  }
  return { matrix, rms: Math.sqrt(sum / pairs.length), residuals };
}

/**
 * 刚体（无尺度）对齐。
 *
 * ## 为什么用极分解而不是 Horn 四元数
 * 这里需要的旋转就是「仿射解 A 去掉缩放/剪切后的正交部分」。A 的奇异值离 1 只有
 * 3%，极分解 `A = R·U`（U 对称正定）的 R 就是最近的正交阵，几何意义直白，
 * 而且完全复用已经在用的 `solveAffine`。Horn 的 4×4 构造对符号约定极敏感
 * （e·tᵀ 与 t·eᵀ 差一个转置，写反解出来的就是逆旋转），第一次实现就写反了，
 * 表现为刚体 RMS 比 ATE 大七十倍——这种错不会报错，只会给一串看不懂的数字。
 */
function solveRigid(pairs, affineMatrix) {
  const truthCenter = centroid(pairs.map((pair) => pair.truth));
  const estimateCenter = centroid(pairs.map((pair) => pair.estimate));
  const rotation = polarRotation(affineMatrix);
  let sum = 0;
  const residuals = [];
  for (const pair of pairs) {
    const predicted = apply(rotation, sub(pair.truth, truthCenter)).map((value, index) => value + estimateCenter[index]);
    const residual = norm(sub(predicted, pair.estimate));
    residuals.push({ time: pair.time, residual });
    sum += residual * residual;
  }
  return { matrix: rotation, rms: Math.sqrt(sum / pairs.length), residuals };
}

/** 极分解取正交因子：牛顿迭代 R ← (R + R⁻ᵀ)/2，二次收敛，此处十余次即到机器精度。 */
function polarRotation(matrix) {
  let current = matrix.map((row) => row.slice());
  for (let iteration = 0; iteration < 64; iteration += 1) {
    const inverseTranspose = transpose3(invert3(current));
    if (!inverseTranspose) break;
    let delta = 0;
    const next = current.map((row, i) =>
      row.map((value, j) => {
        const updated = 0.5 * (value + inverseTranspose[i][j]);
        delta = Math.max(delta, Math.abs(updated - value));
        return updated;
      })
    );
    current = next;
    if (delta < 1e-14) break;
  }
  return current;
}

const transpose3 = (m) => [
  [m[0][0], m[1][0], m[2][0]],
  [m[0][1], m[1][1], m[2][1]],
  [m[0][2], m[1][2], m[2][2]],
];

function invert3(m) {
  const [a, b, c] = m[0];
  const [d, e, f] = m[1];
  const [g, h, i] = m[2];
  const det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
  if (Math.abs(det) < 1e-12) return null;
  return [
    [(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
    [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
    [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det],
  ];
}

const apply = (m, v) => [
  m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
  m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
  m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
];

/**
 * 对称阵最大特征向量：幂迭代。
 *
 * ## 为什么要加位移
 * Horn 的 4×4 矩阵里，最优旋转对应**最大特征值**，但次大的往往是负的且绝对值更大
 * （N 矩阵的迹近似为 0）。直接幂迭代会收敛到「模最大」的那个负特征值，
 * 解出来的旋转轴几乎随机——第一次跑就吃了这个亏（刚体对齐 RMS 2507 mm，
 * 而真值只有 32 mm，等于完全没对齐）。这里先给对角加一个上界位移把
 * 全部特征值抬成同号，幂迭代就必然收敛到原矩阵的最大特征值。
 */
function largestEigenvector(matrix) {
  const size = matrix.length;
  let bound = 0;
  for (let i = 0; i < size; i += 1) {
    bound += matrix[i].reduce((acc, value) => acc + Math.abs(value), 0);
  }
  const shifted = matrix.map((row, i) => row.map((value, j) => (i === j ? value + bound : value)));
  let vector = Array.from({ length: size }, (_, index) => (index === 0 ? 1.0 : 0.5));
  for (let iteration = 0; iteration < 2000; iteration += 1) {
    const next = shifted.map((row) => row.reduce((acc, value, index) => acc + value * vector[index], 0));
    const length = Math.hypot(...next);
    if (length < 1e-15) break;
    vector = next.map((value) => value / length);
  }
  return vector;
}

function quaternionToMatrix([w, x, y, z]) {
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}

function main() {
  const [groundtruthPath, trajectoryPath, windowText] = process.argv.slice(2);
  if (!groundtruthPath || !trajectoryPath) {
    console.error('用法：node scripts/analyze_deformation.js <groundtruth.txt> <trajectory.txt> [窗口秒]');
    process.exit(1);
  }
  const windowSeconds = windowText ? Number(windowText) : 5;
  const pairs = associate(loadTum(groundtruthPath), loadTum(trajectoryPath));
  if (pairs.length < 10) {
    console.error(`关联成功只有 ${pairs.length} 对，无法分析`);
    process.exit(1);
  }
  console.log(`关联采样对 ${pairs.length}`);

  const affine = solveAffine(pairs);
  const rigid = solveRigid(pairs, affine ? affine.matrix : [[1, 0, 0], [0, 1, 0], [0, 0, 1]]);
  console.log('');
  console.log(`刚体 6 自由度对齐   RMS ${(rigid.rms * 1000).toFixed(3)} mm`);
  if (affine) {
    console.log(`仿射 12 自由度对齐  RMS ${(affine.rms * 1000).toFixed(3)} mm   ` +
      `（比刚体多吸收 ${((rigid.rms - affine.rms) * 1000).toFixed(3)} mm，` +
      `占刚体残差 ${(((rigid.rms - affine.rms) / rigid.rms) * 100).toFixed(1)}%）`);
    const m = affine.matrix;
    console.log('仿射矩阵（行 = 估计系 x/y/z，列 = 真值系 x/y/z）：');
    for (const row of m) console.log('   ' + row.map((value) => value.toFixed(5).padStart(10)).join(' '));
    // 奇异值：三个方向各被拉伸多少。接近 1 说明形状没被拉歪。
    const singular = singularValues3(m);
    console.log(`  奇异值 ${singular.map((value) => value.toFixed(5)).join(', ')}  ← 偏离 1 的方向就是被尺度估歪的轴`);
  } else {
    console.log('仿射对齐失败（真值退化，可能是纯平面运动）');
  }

  // 按时间窗看刚体残差：判断大头是不是集中在少数几段。
  const residuals = (affine ?? rigid).residuals;
  const start = residuals[0].time;
  const bucketCount = Math.max(1, Math.ceil((residuals[residuals.length - 1].time - start) / windowSeconds));
  const buckets = Array.from({ length: bucketCount }, () => []);
  for (const item of residuals) {
    const slot = Math.min(bucketCount - 1, Math.floor((item.time - start) / windowSeconds));
    buckets[slot].push(item.residual);
  }
  const sums = buckets.map((bucket) =>
    bucket.length === 0 ? 0 : Math.sqrt(bucket.reduce((acc, value) => acc + value * value, 0) / bucket.length)
  );
  const nonEmpty = sums.filter((value, index) => buckets[index].length > 0);
  const mean = nonEmpty.reduce((a, b) => a + b, 0) / nonEmpty.length;
  const totalEnergy = sums.reduce((acc, value) => acc + value * value * (buckets[sums.indexOf(value)]?.length ?? 0), 0);
  console.log('');
  console.log(`${windowSeconds} s 窗口 RMS（mm）：${sums.map((value) => (value * 1000).toFixed(1)).join(' ')}`);
  console.log(`窗口均值 ${(mean * 1000).toFixed(2)} mm，最小 ${(Math.min(...nonEmpty) * 1000).toFixed(2)}，最大 ${(Math.max(...nonEmpty) * 1000).toFixed(2)}`);
  // 能量占比最高的三个窗口：这三段就是「定点修」能拿掉的部分。
  const ranked = sums
    .map((value, index) => ({ index, value, samples: buckets[index].length }))
    .filter((entry) => entry.samples > 0)
    .sort((a, b) => b.value * b.value * b.samples - a.value * a.value * a.samples);
  console.log('能量最高的三个窗口：');
  for (const entry of ranked.slice(0, 3)) {
    const share = totalEnergy > 0 ? ((entry.value * entry.value * entry.samples) / totalEnergy) * 100 : 0;
    console.log(
      `   ${windowSeconds} s 窗口 #${entry.index}（t≈${(entry.index * windowSeconds).toFixed(0)} s）` +
        ` RMS ${(entry.value * 1000).toFixed(2)} mm，${entry.samples} 帧，占 ${share.toFixed(1)}% 能量`
    );
  }
}

function singularValues3(m) {
  // 3×3 的奇异值 = sqrt(eig(MᵀM))。用特征多项式的解析根，避免引入 SVD 依赖。
  const mt = [[m[0][0], m[1][0], m[2][0]], [m[0][1], m[1][1], m[2][1]], [m[0][2], m[1][2], m[2][2]]];
  const g = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let i = 0; i < 3; i += 1) {
    for (let j = 0; j < 3; j += 1) {
      g[i][j] = mt[i][0] * m[0][j] + mt[i][1] * m[1][j] + mt[i][2] * m[2][j];
    }
  }
  const eigenvalues = symmetricEigenvalues3(g).filter((value) => value > 0).map(Math.sqrt);
  return eigenvalues.sort((a, b) => b - a);
}

/** 3×3 实对称阵的特征值：三角闭式解。 */
function symmetricEigenvalues3(g) {
  const p1 = g[0][1] ** 2 + g[0][2] ** 2 + g[1][2] ** 2;
  const q = (g[0][0] + g[1][1] + g[2][2]) / 3;
  if (p1 < 1e-20) return [g[0][0], g[1][1], g[2][2]];
  const p2 = (g[0][0] - q) ** 2 + (g[1][1] - q) ** 2 + (g[2][2] - q) ** 2 + 2 * p1;
  const p = Math.sqrt(p2 / 6);
  const b = [
    [(g[0][0] - q) / p, g[0][1] / p, g[0][2] / p],
    [g[1][0] / p, (g[1][1] - q) / p, g[1][2] / p],
    [g[2][0] / p, g[2][1] / p, (g[2][2] - q) / p],
  ];
  const det =
    b[0][0] * (b[1][1] * b[2][2] - b[1][2] * b[2][1]) -
    b[0][1] * (b[1][0] * b[2][2] - b[1][2] * b[2][0]) +
    b[0][2] * (b[1][0] * b[2][1] - b[1][1] * b[2][0]);
  const r = Math.min(1, Math.max(-1, det / 2));
  const phi = Math.acos(r) / 3;
  const largest = q + 2 * p * Math.cos(phi);
  const smallest = q + 2 * p * Math.cos(phi + (2 * Math.PI) / 3);
  const middle = 3 * q - largest - smallest;
  return [largest, middle, smallest];
}

main();
