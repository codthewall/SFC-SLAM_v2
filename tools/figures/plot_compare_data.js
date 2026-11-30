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
  const span = b[0] - a[0];
  const t = span > 1e-9 ? (ts - a[0]) / span : 0;
  if (t < -tol || t > 1 + tol) return null;
  return [0, 1, 2].map((k) => a[1 + k] + t * (b[1 + k] - a[1 + k]));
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
  const [Sxx, Sxy, Sxz] = S[0];
  const [Syx, Syy, Syz] = S[1];
  const [Szx, Szy, Szz] = S[2];
  const N = [
    [Sxx + Syy + Szz, Syz - Szy, Szx - Sxz, Sxy - Syx],
    [Syz - Szy, Sxx - Syy - Szz, Sxy + Syx, Szx + Sxz],
    [Szx - Sxz, Sxy + Syx, -Sxx + Syy - Szz, Syz + Szy],
    [Sxy - Syx, Szx + Sxz, Syz + Szy, -Sxx - Syy + Szz],
  ];
  let v = [0.5, 0.5, 0.5, 0.5];
  for (let it = 0; it < 200; it += 1) {
    const w = [0, 1, 2, 3].map((i) => N[i].reduce((s, val, j) => s + val * v[j], 0));
    const norm = Math.hypot(w[0], w[1], w[2], w[3]) || 1;
    v = w.map((val) => val / norm);
  }
  if (v[0] < 0) v = v.map((val) => -val);
  return { R: quatToMat([v[1], v[2], v[3], v[0]]), ce, cg };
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
