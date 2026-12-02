// 轨迹图数据准备：读 GT 与估计轨迹，做 SE(3) 刚性对齐（Horn 四元数法），
// 输出三个 CSV 交给 render_traj.ps1 用 System.Drawing 画 PNG（本机无 matplotlib）。
// 用法：node build/plot_png_data.js <gt.txt> <est.txt> <outPrefix>
'use strict';
const fs = require('fs');

const [gtPath, estPath, outPrefix] = process.argv.slice(2);
if (!gtPath || !estPath || !outPrefix) {
  throw new Error('用法: node plot_png_data.js <gt.txt> <est.txt> <outPrefix>');
}

function rows(path) {
  return fs
    .readFileSync(path, 'utf8')
    .split(/\r?\n/)
    .filter((l) => l && !l.startsWith('#'))
    .map((l) => l.trim().split(/\s+/).map(Number))
    .filter((v) => v.length >= 8 && Number.isFinite(v[0]))
    .sort((a, b) => a[0] - b[0]);
}

function quatToMat(q) {
  const [x, y, z, w] = q;
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ];
}
const matVec = (m, v) => [0, 1, 2].map((i) => m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2]);

function quatNormalize(q) {
  const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return q.map((v) => v / n);
}
function quatSlerp(a, b, t) {
  let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  let bb = b.slice();
  if (d < 0) { bb = bb.map((v) => -v); d = -d; }
  if (d > 0.9995) return quatNormalize(a.map((v, i) => v + t * (bb[i] - v)));
  const th = Math.acos(d);
  const s = Math.sin(th);
  const w1 = Math.sin((1 - t) * th) / s;
  const w2 = Math.sin(t * th) / s;
  return quatNormalize(a.map((v, i) => v * w1 + bb[i] * w2));
}

// 时间戳上做线性位置插值 + 四元数 slerp，与评测器的关联语义一致（|dt| <= tol）。
//
// ## tol 是「秒」，不是插值参数
// 原实现把 tol 当成插值参数 t 的边界（`t < -tol || t > 1 + tol`），而 t 按构造
// 恒在 [0,1]，这个判断永远不成立 ⇒ 每个估计帧都被硬配上真值。fr2 的真值有
// 24% 的空洞（2940 帧里 696 帧最近邻超过 20 ms，最大间隔 11.99 s），硬配的
// 结果是把空洞两侧的点插到中间，ATE 从 32.463 mm 虚高到 117.12 mm。
// 这里改成先算时间戳到两端采样点的最近距离，超过 tol 直接判为「没有真值」。
function sampleAt(gtRows, ts, tol = 0.02) {
  if (ts < gtRows[0][0] - tol || ts > gtRows[gtRows.length - 1][0] + tol) return null;
  let lo = 0;
  let hi = gtRows.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (gtRows[mid][0] <= ts) lo = mid; else hi = mid;
  }
  const a = gtRows[lo];
  const b = gtRows[hi];
  if (Math.min(Math.abs(ts - a[0]), Math.abs(ts - b[0])) > tol) return null;
  const span = b[0] - a[0];
  const t = span > 1e-9 ? (ts - a[0]) / span : 0;
  const p = [0, 1, 2].map((k) => a[1 + k] + t * (b[1 + k] - a[1 + k]));
  const q = quatSlerp([a[4], a[5], a[6], a[7]], [b[4], b[5], b[6], b[7]], Math.min(1, Math.max(0, t)));
  return { ts, p, q };
}

// 极分解：把 3x3 矩阵 M 拆成 R·P（R 正交、P 对称半正定），R 即最近正交阵。
// Newton 迭代 R ← (R + R⁻ᵀ)/2 从 M/‖M‖ 出发，正定条件下二次收敛。
// ## 为什么不用 Horn 四元数法
// 原实现的 4x4 对称阵 N 的迹 Sxx+Syy+Szz 在「估计与真值只差几十毫米、
// 但世界系朝向差几十度」时接近 0，N 的最大模特征值是负的。幂迭代只保证收敛到
// 模最大的那个，于是拿到的是负特征值对应的向量，解出的 R 是任意旋转——
// fr2 上直接量出 3648.84 mm 的假 ATE（真值 32.463 mm），而同一份数据用
// sfc_evaluate 算就是 32 mm。改成极分解后与 sfc_evaluate 同量级。
function polarRotation(m) {
  // 先归一化：S 的量级是「点数 × 米²」，不归一化会让迭代步长失真。
  const norm =
    Math.hypot(m[0][0], m[0][1], m[0][2]) +
    Math.hypot(m[1][0], m[1][1], m[1][2]) +
    Math.hypot(m[2][0], m[2][1], m[2][2]);
  if (!Number.isFinite(norm) || norm < 1e-18) {
    return [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ];
  }
  let R = m.map((row) => row.map((v) => v / norm));
  for (let it = 0; it < 40; it += 1) {
    const inv = invert3(R);
    if (!inv) break;
    const next = [
      [0, 0, 0],
      [0, 0, 0],
      [0, 0, 0],
    ];
    for (let i = 0; i < 3; i += 1) {
      for (let j = 0; j < 3; j += 1) {
        next[i][j] = 0.5 * (R[i][j] + inv[j][i]);
      }
    }
    let delta = 0;
    for (let i = 0; i < 3; i += 1) {
      for (let j = 0; j < 3; j += 1) delta += Math.abs(next[i][j] - R[i][j]);
    }
    R = next;
    if (delta < 1e-14) break;
  }
  return R;
}

function invert3(m) {
  const a = m[0][0];
  const b = m[0][1];
  const c = m[0][2];
  const d = m[1][0];
  const e = m[1][1];
  const f = m[1][2];
  const g = m[2][0];
  const h = m[2][1];
  const i = m[2][2];
  const det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
  if (!Number.isFinite(det) || Math.abs(det) < 1e-18) return null;
  const inv = 1 / det;
  return [
    [(e * i - f * h) * inv, (c * h - b * i) * inv, (b * f - c * e) * inv],
    [(f * g - d * i) * inv, (a * i - c * g) * inv, (c * d - a * f) * inv],
    [(d * h - e * g) * inv, (b * g - a * h) * inv, (a * e - b * d) * inv],
  ];
}

function hornRotation(pairs) {
  const n = pairs.length;
  const ce = [0, 1, 2].map((k) => pairs.reduce((s, p) => s + p[0][k], 0) / n);
  const cg = [0, 1, 2].map((k) => pairs.reduce((s, p) => s + p[1][k], 0) / n);
  const S = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (const [pe, pg] of pairs) {
    const a = [0, 1, 2].map((k) => pe[k] - ce[k]);
    const b = [0, 1, 2].map((k) => pg[k] - cg[k]);
    for (let i = 0; i < 3; i += 1) for (let j = 0; j < 3; j += 1) S[i][j] += a[i] * b[j];
  }
  // S = Σ 估计·真值ᵀ ⇒ polar(S) 满足 polar(S)·真值 ≈ 估计，
  // 要「估计 → 真值」必须转置（Kabsch：R = V·Uᵀ = polar(H)ᵀ）。
  const P = polarRotation(S);
  const R = [
    [P[0][0], P[1][0], P[2][0]],
    [P[0][1], P[1][1], P[2][1]],
    [P[0][2], P[1][2], P[2][2]],
  ];
  return { R, ce, cg };
}

const gtRows = rows(gtPath);
const estRows = rows(estPath);
if (!gtRows.length || !estRows.length) throw new Error('输入轨迹为空');

// 对齐只用关联成功的采样；估计轨迹里对不上的行不参与对齐也不画。
const paired = [];
for (const e of estRows) {
  const g = sampleAt(gtRows, e[0]);
  if (g) paired.push({ e, g });
}
if (paired.length < 3) throw new Error('关联采样不足，无法对齐');

const { R, ce, cg } = hornRotation(paired.map((p) => [[p.e[1], p.e[2], p.e[3]], p.g.p]));
const t = [0, 1, 2].map((k) => cg[k] - matVec(R, ce)[k]);
const aligned = paired.map((p) => {
  const v = matVec(R, [p.e[1], p.e[2], p.e[3]]);
  return { ts: p.e[0], p: [v[0] + t[0], v[1] + t[1], v[2] + t[2]], g: p.g.p };
});

const ateMm = aligned.map((a) => 1000 * Math.hypot(a.p[0] - a.g[0], a.p[1] - a.g[1], a.p[2] - a.g[2]));
const stepMm = [0];
for (let i = 1; i < aligned.length; i += 1) {
  const dp = [0, 1, 2].map((k) => (aligned[i].p[k] - aligned[i - 1].p[k]) - (aligned[i].g[k] - aligned[i - 1].g[k]));
  stepMm.push(1000 * Math.hypot(dp[0], dp[1], dp[2]));
}

// GT 全序列（画完整参考轨迹，不只画关联到的区间）
const gtLine = gtRows.map((r) => `${r[1].toFixed(4)} ${r[3].toFixed(4)}`);
const estLine = aligned.map((a) => `${a.p[0].toFixed(4)} ${a.p[2].toFixed(4)}`);
const errLine = aligned.map((a, i) => `${i} ${ateMm[i].toFixed(2)} ${stepMm[i].toFixed(2)}`);

fs.writeFileSync(`${outPrefix}_gt.csv`, `${gtLine.join('\n')}\n`);
fs.writeFileSync(`${outPrefix}_est.csv`, `${estLine.join('\n')}\n`);
fs.writeFileSync(`${outPrefix}_err.csv`, `${errLine.join('\n')}\n`);

const sorted = [...ateMm].sort((a, b) => a - b);
const median = sorted[Math.floor(sorted.length / 2)];
const rms = Math.sqrt(ateMm.reduce((s, v) => s + v * v, 0) / ateMm.length);
const steps = stepMm.slice(1).sort((a, b) => a - b);
const summary = {
  associated: aligned.length,
  estRows: estRows.length,
  gtRows: gtRows.length,
  ateRmseMm: +rms.toFixed(2),
  ateMedianMm: +median.toFixed(2),
  ateMaxMm: +Math.max(...ateMm).toFixed(2),
  stepMedianMm: +steps[Math.floor(steps.length / 2)].toFixed(2),
  pathEstM: +(aligned.reduce((s, a, i) => (i ? s + Math.hypot(a.p[0] - aligned[i - 1].p[0], a.p[1] - aligned[i - 1].p[1], a.p[2] - aligned[i - 1].p[2]) : 0), 0)).toFixed(4),
  pathGtM: +(aligned.reduce((s, a, i) => (i ? s + Math.hypot(a.g[0] - aligned[i - 1].g[0], a.g[1] - aligned[i - 1].g[1], a.g[2] - aligned[i - 1].g[2]) : 0), 0)).toFixed(4),
};
fs.writeFileSync(`${outPrefix}_summary.json`, `${JSON.stringify(summary, null, 2)}\n`);
console.log(JSON.stringify(summary));
