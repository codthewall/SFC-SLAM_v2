/**
 * oracle 诊断的参照物：把真值轨迹换算到「首帧相机 = 单位阵」的坐标系。
 *
 * oracle 注入时，系统把每帧真值位姿左乘首帧真值的逆才喂进跟踪器，所以写出的轨迹
 * 与原始真值之间恒差一个刚体变换（T0 = 首帧真值位姿）。用 sfc_evaluate 直接比会
 * 把这个常量当成误差，于是需要一个「已经换算过」的真值文件：换算后与估计轨迹逐帧
 * 直接相减即可，配合 `--no-align` 得到的是纯粹的逐帧位姿误差，不含对齐自由度。
 *
 * 用法: node scripts/oracle_reference.js <gt.txt> <est.txt> <out.txt> [关联秒=0.02]
 *
 * 输出: 换算后的 TUM 八列写到 out.txt；同时把逐帧误差统计打到 stdout。
 */

const fs = require('fs');

const [, , gtPath, estPath, outPath, toleranceArg] = process.argv;
if (!gtPath || !estPath || !outPath) {
  console.error('用法: node scripts/oracle_reference.js <gt.txt> <est.txt> <out.txt> [关联秒]');
  process.exit(2);
}
const tolerance = toleranceArg ? Number(toleranceArg) : 0.02;

function readTum(path) {
  const rows = [];
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const trimmed = line.trim();
    if (!trimmed || trimmed.startsWith('#')) continue;
    const parts = trimmed.split(/\s+/).map(Number);
    if (parts.length < 8 || parts.some((value) => !Number.isFinite(value))) continue;
    rows.push({ t: parts[0], p: [parts[1], parts[2], parts[3]], q: [parts[4], parts[5], parts[6], parts[7]] });
  }
  return rows.sort((a, b) => a.t - b.t);
}

const normalize = (q) => {
  const norm = Math.hypot(...q) || 1;
  return q.map((value) => value / norm);
};

function quatToMatrix(q) {
  const [x, y, z, w] = normalize(q);
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}

const multiplyQ = (a, b) => {
  const [ax, ay, az, aw] = a;
  const [bx, by, bz, bw] = b;
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ];
};

/// 最短弧球面插值：与 C++ 侧 Eigen 的 slerp 同口径。
function slerp(a, b, alpha) {
  let dot = a.reduce((sum, value, index) => sum + value * b[index], 0);
  let target = b;
  if (dot < 0) {
    dot = -dot;
    target = b.map((value) => -value);
  }
  if (dot > 0.9995) {
    return normalize(a.map((value, index) => value + alpha * (target[index] - value)));
  }
  const theta = Math.acos(Math.min(1, dot));
  const sinTheta = Math.sin(theta);
  const weightA = Math.sin((1 - alpha) * theta) / sinTheta;
  const weightB = Math.sin(alpha * theta) / sinTheta;
  return a.map((value, index) => weightA * value + weightB * target[index]);
}

/// 在真值上按时间戳取位姿（与 src/io/pose_oracle.cpp 同一套算法）。
function poseAt(rows, timestamp) {
  if (rows.length === 0 || timestamp < rows[0].t || timestamp > rows[rows.length - 1].t) return null;
  let low = 0;
  let high = rows.length - 1;
  while (low + 1 < high) {
    const middle = (low + high) >> 1;
    if (rows[middle].t <= timestamp) low = middle;
    else high = middle;
  }
  const before = rows[low];
  const after = rows[high];
  const span = after.t - before.t;
  const alpha = span > 0 ? (timestamp - before.t) / span : 1;
  return {
    t: timestamp,
    p: [0, 1, 2].map((index) => (1 - alpha) * before.p[index] + alpha * after.p[index]),
    q: normalize(slerp(normalize(before.q), normalize(after.q), alpha)),
  };
}

const gt = readTum(gtPath);
const est = readTum(estPath);
if (gt.length === 0 || est.length === 0) {
  console.error('输入为空');
  process.exit(1);
}

// 基准 = 估计轨迹第一帧（也就是初始化帧）的真值位姿。
const origin = poseAt(gt, est[0].t);
if (!origin) {
  console.error(`真值覆盖不到估计轨迹的起点 ${est[0].t}`);
  process.exit(1);
}
const rotationOrigin = quatToMatrix(origin.q);
const transpose = (m) => [0, 1, 2].map((i) => [0, 1, 2].map((j) => m[j][i]));
const rotationInverse = transpose(rotationOrigin);
const applyInverse = (p) => {
  const d = [p[0] - origin.p[0], p[1] - origin.p[1], p[2] - origin.p[2]];
  return [0, 1, 2].map((i) => rotationInverse[i][0] * d[0] + rotationInverse[i][1] * d[1] + rotationInverse[i][2] * d[2]);
};
const quaternionFromMatrix = (m) => {
  const trace = m[0][0] + m[1][1] + m[2][2];
  if (trace > 0) {
    const s = Math.sqrt(trace + 1) * 2;
    return [(m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s];
  }
  if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
    const s = Math.sqrt(1 + m[0][0] - m[1][1] - m[2][2]) * 2;
    return [0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s];
  }
  if (m[1][1] > m[2][2]) {
    const s = Math.sqrt(1 + m[1][1] - m[0][0] - m[2][2]) * 2;
    return [(m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s];
  }
  const s = Math.sqrt(1 + m[2][2] - m[0][0] - m[1][1]) * 2;
  return [(m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s, (m[1][0] - m[0][1]) / s];
};

// 换算后真值的姿态：R0ᵀ · R_gt，四元数= q0⁻¹ ⊗ q_gt。
const lines = ['# oracle 参照：真值已换算到首帧相机坐标系（est 第一帧的时刻为原点）'];
const errors = [];
const rotations = [];
for (const sample of est) {
  const pose = poseAt(gt, sample.t);
  if (!pose || Math.abs(pose.t - sample.t) > tolerance) continue;
  const position = applyInverse(pose.p);
  const quaternion = normalize(multiplyQ([-origin.q[0], -origin.q[1], -origin.q[2], origin.q[3]], normalize(pose.q)));
  lines.push(
    `${pose.t.toFixed(6)} ${position.map((value) => value.toFixed(6)).join(' ')} ${quaternion
      .map((value) => value.toFixed(9))
      .join(' ')}`,
  );
  errors.push([0, 1, 2].map((index) => (sample.p[index] - position[index]) * 1000));
  const rotationError = multiplyQ(
    [-normalize(sample.q)[0], -normalize(sample.q)[1], -normalize(sample.q)[2], normalize(sample.q)[3]],
    quaternion,
  );
  const w = Math.min(1, Math.abs(normalize(rotationError)[3]));
  rotations.push((2 * Math.acos(w) * 180) / Math.PI);
}

fs.writeFileSync(outPath, `${lines.join('\n')}\n`);

const distance = errors.map((row) => Math.hypot(row[0], row[1], row[2]));
const rms = (values) => Math.sqrt(values.reduce((sum, value) => sum + value * value, 0) / values.length);
const mean = (values) => values.reduce((sum, value) => sum + value, 0) / values.length;
const median = (values) => [...values].sort((a, b) => a - b)[Math.floor(values.length / 2)];
const max = (values) => Math.max(...values);
const sorted = (values) => [...values].sort((a, b) => a - b);

console.log(`关联 ${distance.length} 帧（真值已换算到首帧相机系）`);
console.log(`逐帧位置误差 mm: RMS ${rms(distance).toFixed(3)} / 均值 ${mean(distance).toFixed(3)} / 中位 ${median(
  distance,
).toFixed(3)} / p95 ${sorted(distance)[Math.floor(distance.length * 0.95)].toFixed(3)} / 最大 ${max(distance).toFixed(3)}`);
console.log(`逐帧旋转误差 度: RMS ${rms(rotations).toFixed(4)} / 中位 ${median(rotations).toFixed(4)} / 最大 ${max(
  rotations,
).toFixed(4)}`);
console.log(`  分轴 RMS mm: x ${rms(errors.map((row) => row[0])).toFixed(3)} / y ${rms(errors.map((row) => row[1])).toFixed(
  3,
)} / z ${rms(errors.map((row) => row[2])).toFixed(3)}`);

// 分段：下界如果逐段变大，说明地图本身在变差，而不是单帧解算变差。
const buckets = Math.min(4, distance.length);
console.log(`  分段 RMS mm（${buckets} 段）:`);
for (let index = 0; index < buckets; ++index) {
  const start = Math.floor((index * distance.length) / buckets);
  const end = Math.floor(((index + 1) * distance.length) / buckets);
  const slice = distance.slice(start, end);
  const rotationSlice = rotations.slice(start, end);
  console.log(
    `    第 ${index + 1} 段（帧 ${start}–${end - 1}）位置 ${rms(slice).toFixed(3)} / 旋转 ${rms(rotationSlice).toFixed(4)}°`,
  );
}
