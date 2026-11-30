// Build a self-contained HTML point-cloud viewer from the CSV written by sfc_dense_map.
// Usage: node tools/figures/make_pointcloud_viewer.js <points.csv> <out.html> ["title"] [stride]
// No dependencies: coordinates go in as base64 Float32, colours as base64 Uint8,
// and the page renders with a plain 2D canvas (rotate = drag, zoom = wheel).
'use strict';

const fs = require('fs');

function parseCsv(path, stride) {
  const lines = fs.readFileSync(path, 'utf8').split(/\r?\n/);
  const xs = [];
  const ys = [];
  const zs = [];
  const rgb = [];
  for (let index = 1; index < lines.length; index += stride) {
    const line = lines[index];
    if (!line) continue;
    const parts = line.split(',');
    if (parts.length < 6) continue;
    xs.push(Number(parts[0]));
    ys.push(Number(parts[1]));
    zs.push(Number(parts[2]));
    rgb.push(Number(parts[3]), Number(parts[4]), Number(parts[5]));
  }
  return { xs, ys, zs, rgb };
}

const [, , csvPath, outPath, titleRaw, strideRaw] = process.argv;
const stride = Math.max(1, Number(strideRaw) || 1);
if (!csvPath || !outPath) {
  console.error('用法：node tools/figures/make_pointcloud_viewer.js <points.csv> <out.html> ["标题"]');
  process.exit(1);
}
const title = titleRaw || 'SFC-SLAM_v2 稠密点云';

const { xs, ys, zs, rgb } = parseCsv(csvPath, stride);
if (xs.length === 0) {
  console.error('CSV 里没有点');
  process.exit(1);
}
const positions = new Float32Array(xs.length * 3);
for (let index = 0; index < xs.length; index++) {
  positions[index * 3] = xs[index];
  positions[index * 3 + 1] = ys[index];
  positions[index * 3 + 2] = zs[index];
}
const colors = new Uint8Array(xs.length * 3);
colors.set(rgb);

const bounds = { min: [Infinity, Infinity, Infinity], max: [-Infinity, -Infinity, -Infinity] };
for (let index = 0; index < xs.length; index++) {
  bounds.min[0] = Math.min(bounds.min[0], xs[index]);
  bounds.min[1] = Math.min(bounds.min[1], ys[index]);
  bounds.min[2] = Math.min(bounds.min[2], zs[index]);
  bounds.max[0] = Math.max(bounds.max[0], xs[index]);
  bounds.max[1] = Math.max(bounds.max[1], ys[index]);
  bounds.max[2] = Math.max(bounds.max[2], zs[index]);
}
const center = [
  (bounds.min[0] + bounds.max[0]) / 2,
  (bounds.min[1] + bounds.max[1]) / 2,
  (bounds.min[2] + bounds.max[2]) / 2,
];

const html = `<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>${title}</title>
<style>
  :root { color-scheme: dark; }
  html, body { margin: 0; height: 100%; background: #0d1017; color: #e6e9ef;
    font-family: -apple-system, "Segoe UI", "Microsoft YaHei", sans-serif; }
  #hud { position: fixed; left: 16px; top: 14px; font-size: 13px; line-height: 1.6;
    background: rgba(13,16,23,.72); padding: 10px 14px; border: 1px solid #232a36;
    border-radius: 10px; pointer-events: none; }
  #hud b { font-size: 15px; }
  #hud span { color: #8f9bb0; }
  #bar { position: fixed; left: 16px; bottom: 16px; display: flex; gap: 8px; }
  button { background: #1a2130; color: #cfd7e6; border: 1px solid #2b3648; border-radius: 8px;
    padding: 7px 12px; font-size: 12px; cursor: pointer; }
  button:hover { background: #222c3f; }
  canvas { display: block; }
</style>
</head>
<body>
<canvas id="view"></canvas>
<div id="hud">
  <b>${title}</b><br>
  <span id="stat"></span><br>
  <span>拖动旋转 · 滚轮缩放 · 双击复位</span>
</div>
<div id="bar">
  <button data-mode="color">原始颜色</button>
  <button data-mode="height">按高度着色</button>
  <button data-mode="depth">按景深着色</button>
</div>
<script>
const POS = (() => {
  const raw = atob("${Buffer.from(positions.buffer).toString('base64')}");
  const bytes = new Uint8Array(raw.length);
  for (let i = 0; i < raw.length; i++) bytes[i] = raw.charCodeAt(i);
  return new Float32Array(bytes.buffer);
})();
const COL = (() => {
  const raw = atob("${Buffer.from(colors.buffer).toString('base64')}");
  const bytes = new Uint8Array(raw.length);
  for (let i = 0; i < raw.length; i++) bytes[i] = raw.charCodeAt(i);
  return bytes;
})();
const COUNT = POS.length / 3;
const CENTER = [${center.map((v) => v.toFixed(4)).join(', ')}];
const MIN = [${bounds.min.map((v) => v.toFixed(4)).join(', ')}];
const MAX = [${bounds.max.map((v) => v.toFixed(4)).join(', ')}];

const canvas = document.getElementById('view');
const ctx = canvas.getContext('2d');
let yaw = -0.6, pitch = 0.9, zoom = 1, mode = 'color';

function resize() {
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.floor(window.innerWidth * dpr);
  canvas.height = Math.floor(window.innerHeight * dpr);
  canvas.style.width = window.innerWidth + 'px';
  canvas.style.height = window.innerHeight + 'px';
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  draw();
}

function ramp(t) {
  // 蓝 -> 青 -> 绿 -> 黄 -> 红
  const stops = [[48,86,170],[46,170,190],[86,196,110],[232,196,72],[214,86,72]];
  const x = Math.min(Math.max(t, 0), 1) * (stops.length - 1);
  const i = Math.min(Math.floor(x), stops.length - 2);
  const f = x - i;
  return [
    Math.round(stops[i][0] + (stops[i+1][0] - stops[i][0]) * f),
    Math.round(stops[i][1] + (stops[i+1][1] - stops[i][1]) * f),
    Math.round(stops[i][2] + (stops[i+1][2] - stops[i][2]) * f),
  ];
}

function draw() {
  const w = window.innerWidth, h = window.innerHeight;
  ctx.fillStyle = '#0d1017';
  ctx.fillRect(0, 0, w, h);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const extent = Math.max(MAX[0] - MIN[0], MAX[1] - MIN[1], MAX[2] - MIN[2]);
  const scale = (Math.min(w, h) / (extent || 1)) * 0.62 * zoom;
  const buckets = new Map();
  const heightSpan = Math.max(MAX[1] - MIN[1], 1e-6);
  for (let i = 0; i < COUNT; i++) {
    const x = POS[i*3] - CENTER[0], y = POS[i*3+1] - CENTER[1], z = POS[i*3+2] - CENTER[2];
    const x1 = x * cy + z * sy;
    const z1 = -x * sy + z * cy;
    const y2 = y * cp - z1 * sp;
    const z2 = y * sp + z1 * cp;
    const px = Math.round(w / 2 + x1 * scale);
    const py = Math.round(h / 2 - y2 * scale);
    if (px < 0 || px >= w || py < 0 || py >= h) continue;
    let color;
    if (mode === 'color') color = (COL[i*3] << 16) | (COL[i*3+1] << 8) | COL[i*3+2];
    else if (mode === 'height') { const c = ramp((y + heightSpan/2) / heightSpan); color = (c[0]<<16)|(c[1]<<8)|c[2]; }
    else { const c = ramp((z2 + extent/2) / extent); color = (c[0]<<16)|(c[1]<<8)|c[2]; }
    const key = (color << 8) | 1;
    const list = buckets.get(px + py * w);
    if (list) list.push(color); else buckets.set(px + py * w, [color]);
  }
  const img = ctx.createImageData(w, h);
  const data = img.data;
  for (const [index, list] of buckets) {
    const px = index % w, py = (index - px) / w;
    const offset = (py * w + px) * 4;
    if (list.length === 1) {
      const c = list[0];
      data[offset] = (c >> 16) & 255; data[offset+1] = (c >> 8) & 255; data[offset+2] = c & 255;
    } else {
      let r = 0, g = 0, b = 0;
      for (const c of list) { r += (c >> 16) & 255; g += (c >> 8) & 255; b += c & 255; }
      data[offset] = r / list.length; data[offset+1] = g / list.length; data[offset+2] = b / list.length;
    }
    data[offset+3] = 255;
  }
  ctx.putImageData(img, 0, 0);
  document.getElementById('stat').textContent =
    COUNT.toLocaleString() + ' 点 · 视野 ' + (MAX[0]-MIN[0]).toFixed(2) + ' × ' +
    (MAX[1]-MIN[1]).toFixed(2) + ' × ' + (MAX[2]-MIN[2]).toFixed(2) + ' m · 缩放 ' + zoom.toFixed(2) + '×';
}

let dragging = false, lastX = 0, lastY = 0;
canvas.addEventListener('pointerdown', (event) => { dragging = true; lastX = event.clientX; lastY = event.clientY; });
window.addEventListener('pointerup', () => { dragging = false; });
window.addEventListener('pointermove', (event) => {
  if (!dragging) return;
  yaw += (event.clientX - lastX) * 0.008;
  pitch = Math.max(-1.45, Math.min(1.45, pitch + (event.clientY - lastY) * 0.008));
  lastX = event.clientX; lastY = event.clientY;
  draw();
});
canvas.addEventListener('wheel', (event) => {
  event.preventDefault();
  zoom = Math.max(0.2, Math.min(8, zoom * (event.deltaY > 0 ? 0.9 : 1.1)));
  draw();
}, { passive: false });
canvas.addEventListener('dblclick', () => { yaw = -0.6; pitch = 0.9; zoom = 1; draw(); });
for (const button of document.querySelectorAll('button[data-mode]')) {
  button.addEventListener('click', () => { mode = button.dataset.mode; draw(); });
}
window.addEventListener('resize', resize);
resize();
</script>
</body>
</html>
`;

fs.writeFileSync(outPath, html);
console.log(`viewer written: ${outPath} (${(html.length / 1048576).toFixed(2)} MB, ${xs.length} points)`);
