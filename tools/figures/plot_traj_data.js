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
  const p = [0, 1, 2].map((k) => a[1 + k] + t * (b[1 + k] - a[1 + k]));
  const q = quatSlerp([a[4], a[5], a[6], a[7]], [b[4], b[5], b[6], b[7]], Math.min(1, Math.max(0, t)));
  return { ts, p, q };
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
