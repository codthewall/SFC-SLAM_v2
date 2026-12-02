// 对比图数据准备：在 plot_png_data.js 的 SE(3) 对齐结果上再算三组派生量。
// 输出（前缀 <out>）：
//   <out>_cum.csv    序号 累积GT路径mm 累积估计路径mm 累积差mm 逐帧误差mm
//   <out>_hist.csv   误差直方图：区间上限mm 计数
//   <out>_views.csv  俯视(x,z) 侧视(x,y) 时间占比 —— 用于按时间着色的结果图
// 用法：node build/plot_compare_data.js <gt.txt> <est.txt> <outPrefix>
'use strict';
const fs = require('fs');

const [gtPath, estPath, outPrefix] = process.argv.slice(2);
if (!gtPath || !estPath || !outPrefix) {
  throw new Error('用法: node plot_compare_data.js <gt.txt> <est.txt> <outPrefix>');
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

// 与评测器同语义：时间戳 ±tol 内线性插值位置 + 四元数 slerp。
//
// ## tol 是「秒」，不是插值参数
// 原实现把 tol 当成插值参数 t 的边界（`t < -tol || t > 1 + tol`），而 t 按构造
// 恒在 [0,1]，这个判断永远不成立 ⇒ 每个估计帧都被硬配上真值。fr2 的真值有
// 24% 的空洞（2940 帧里 696 帧最近邻超过 20 ms，最大间隔 11.99 s），硬配的
// 结果是把空洞两侧的点插到中间，ATE 从 32.230 mm 虚高到 3648.84 mm。
// 改成先算时间戳到两端采样点的最近距离，超过 tol 直接判为「没有真值」。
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
  return [0, 1, 2].map((k) => a[1 + k] + t * (b[1 + k] - a[1 + k]));
}

// 极分解求最近正交阵（与 plot_traj_data.js 同一实现，理由见那里的注释）：
// Horn 四元数法的 4x4 阵 N 在「只差几十毫米但世界系朝向差几十度」时最大模
// 特征值为负，幂迭代解出任意旋转，量出 3648 mm 的假 ATE。
function polarRotation(m) {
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
  // S = Σ 估计·真值ᵀ ⇒ polar(S)·真值 ≈ 估计，要「估计 → 真值」得转置。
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

const paired = [];
for (const e of estRows) {
  const g = sampleAt(gtRows, e[0]);
  if (g) paired.push({ t: e[0], p: [e[1], e[2], e[3]], g });
}
if (paired.length < 3) throw new Error('关联采样不足，无法对齐');

const { R, ce, cg } = hornRotation(paired.map((p) => [p.p, p.g]));
const shift = [0, 1, 2].map((k) => cg[k] - matVec(R, ce)[k]);
const aligned = paired.map((p) => {
  const v = matVec(R, p.p);
  return { t: p.t, p: [v[0] + shift[0], v[1] + shift[1], v[2] + shift[2]], g: p.g };
});

// 累积路径长度：估计与真值各自累加，差值为里程计尺度漂移。
const cum = [];
let cumGt = 0;
let cumEst = 0;
for (let i = 0; i < aligned.length; i += 1) {
  if (i > 0) {
    const a = aligned[i - 1];
    const b = aligned[i];
    cumGt += Math.hypot(b.g[0] - a.g[0], b.g[1] - a.g[1], b.g[2] - a.g[2]);
    cumEst += Math.hypot(b.p[0] - a.p[0], b.p[1] - a.p[1], b.p[2] - a.p[2]);
  }
  const e = aligned[i];
  const ate = 1000 * Math.hypot(e.p[0] - e.g[0], e.p[1] - e.g[1], e.p[2] - e.g[2]);
  cum.push({
    i,
    cumGtMm: 1000 * cumGt,
    cumEstMm: 1000 * cumEst,
    driftMm: 1000 * (cumEst - cumGt),
    ateMm: ate,
    ratio: cumGt > 1e-6 ? cumEst / cumGt : 1,
  });
}

// 直方图：0–10 mm 步长到 160 mm，之后一个溢出桶。
const binWidth = 10;
const binCount = 16;
const hist = new Array(binCount + 1).fill(0);
for (const r of cum) {
  const idx = Math.min(binCount, Math.floor(r.ateMm / binWidth));
  hist[idx] += 1;
}

const views = aligned.map((a, i) => [
  i,
  a.p[0].toFixed(4),
  a.p[2].toFixed(4),
  a.p[1].toFixed(4),
  a.g[0].toFixed(4),
  a.g[2].toFixed(4),
  a.g[1].toFixed(4),
].join(' '));

fs.writeFileSync(
  `${outPrefix}_cum.csv`,
  `${cum.map((r) => `${r.i} ${r.cumGtMm.toFixed(2)} ${r.cumEstMm.toFixed(2)} ${r.driftMm.toFixed(2)} ${r.ateMm.toFixed(2)}`).join('\n')}\n`,
);
fs.writeFileSync(
  `${outPrefix}_hist.csv`,
  `${hist.map((c, i) => `${i === binCount ? 160 : (i + 1) * binWidth} ${c}`).join('\n')}\n`,
);
fs.writeFileSync(`${outPrefix}_views.csv`, `${views.join('\n')}\n`);

const sortedAte = cum.map((r) => r.ateMm).sort((a, b) => a - b);
const summary = {
  associated: cum.length,
  // 轨迹文件的总行数：图注里的分母。原先把分母写死成 633（fr1 的帧数），
  // fr2 画出来就成了「associated 2244 / 633 frames」，比总量还大。
  totalFrames: estRows.length,
  ateRmseMm: +Math.sqrt(cum.reduce((s, r) => s + r.ateMm * r.ateMm, 0) / cum.length).toFixed(2),
  ateMedianMm: +sortedAte[Math.floor(sortedAte.length / 2)].toFixed(2),
  ateP95Mm: +sortedAte[Math.floor(sortedAte.length * 0.95)].toFixed(2),
  ateMaxMm: +Math.max(...sortedAte).toFixed(2),
  pathEstM: +(cumEst).toFixed(4),
  pathGtM: +(cumGt).toFixed(4),
  scaleRatio: +(cumEst / cumGt).toFixed(4),
};
fs.writeFileSync(`${outPrefix}_cmp.json`, `${JSON.stringify(summary, null, 2)}\n`);
console.log(JSON.stringify(summary));
