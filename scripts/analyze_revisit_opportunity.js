#!/usr/bin/env node
// 回访机会统计：真值轨迹里到底有多少次「回到之前来过的地方」。
//
// ## 为什么需要这个数
// 闭环是打断随机游走的唯一手段。但如果数据集本身不闭合（相机一路扫过去不回头），
// 那么无论召回做得多好都不会有闭环 —— 这时继续调闭环参数是白费力气，
// 应该换路（压低单步误差）。所以先数清楚「物理上可用的闭环」有多少个。
//
// ## 判定口径
// 对每个关键帧时刻的真值位置，往后找编号差 >= minGap 且空间距离 <= radius 的帧。
// 满足即算一次「回访机会」。同时报告：
//   - 机会总数，以及它们分散在多少个不重复的时间里
//   - 相邻两次机会的间隔（判断是「一次回访」还是「反复来回」）
//   - 每次机会的距离分布（距离越近，闭环越容易成功）
//
// ## 注意
// 这是真值侧的上界。实际上限还要再打折：外观得足够不同、视角得够近才行。
// 但真值侧没有机会，实现侧就一定没有。
//
// 用法：node scripts/analyze_revisit_opportunity.js <groundtruth.txt> <run.log> [半径m=0.8] [最小间隔帧=15]

const fs = require('fs');

function loadTum(path) {
  const rows = [];
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const text = line.trim();
    if (!text || text.startsWith('#')) continue;
    const fields = text.split(/\s+/);
    if (fields.length < 4) continue;
    const values = fields.map(Number);
    if (!values.every(Number.isFinite)) continue;
    rows.push({ time: values[0], p: [values[1], values[2], values[3]] });
  }
  rows.sort((a, b) => a.time - b.time);
  return rows;
}

function loadKeyFrameTimes(logPath) {
  const text = fs.readFileSync(logPath, 'utf8');
  const pattern = /新增关键帧 (\d+) @ ([\d.]+) 秒/g;
  const times = [];
  let match;
  while ((match = pattern.exec(text)) !== null) times.push(Number(match[2]));
  times.sort((a, b) => a - b);
  return times;
}

function nearestPosition(gt, time) {
  let best = null;
  let bestGap = Infinity;
  for (const sample of gt) {
    const gap = Math.abs(sample.time - time);
    if (gap < bestGap) {
      bestGap = gap;
      best = sample;
    }
  }
  return bestGap <= 0.02 ? best : null;
}

function main() {
  const [, , gtPath, logPath, radiusArg, gapArg] = process.argv;
  if (!gtPath || !logPath) {
    console.error(
      '用法: node scripts/analyze_revisit_opportunity.js <groundtruth.txt> <run.log> [半径m=0.8] [最小间隔帧=15]'
    );
    process.exit(1);
  }
  const radius = Number(radiusArg ?? 0.8);
  const minGap = Number(gapArg ?? 15);

  const keyFrameTimes = loadKeyFrameTimes(logPath);
  if (keyFrameTimes.length < 2) {
    console.error('日志里没有关键帧记录。');
    process.exit(1);
  }

  const gt = loadTum(gtPath);
  const frames = [];
  for (const time of keyFrameTimes) {
    const sample = nearestPosition(gt, time);
    if (sample) frames.push({ time, p: sample.p });
  }
  if (frames.length < 2) {
    console.error('关键帧时间与真值对不上。');
    process.exit(1);
  }

  const events = [];
  for (let i = 0; i < frames.length; i += 1) {
    let bestDistance = Infinity;
    let bestIndex = -1;
    for (let j = 0; j < i; j += 1) {
      if (i - j < minGap) continue;
      const dx = frames[i].p[0] - frames[j].p[0];
      const dy = frames[i].p[1] - frames[j].p[1];
      const dz = frames[i].p[2] - frames[j].p[2];
      const distance = Math.hypot(dx, dy, dz);
      if (distance <= radius && distance < bestDistance) {
        bestDistance = distance;
        bestIndex = j;
      }
    }
    if (bestIndex >= 0) {
      events.push({
        time: frames[i].time,
        targetTime: frames[bestIndex].time,
        index: i,
        targetIndex: bestIndex,
        distance: bestDistance,
        gap: i - bestIndex,
      });
    }
  }

  const duration = frames[frames.length - 1].time - frames[0].time;
  console.log(`关键帧 ${frames.length} 个（真值可用），时间跨度 ${duration.toFixed(2)} s`);
  console.log(`判定：编号差 >= ${minGap} 且真值距离 <= ${radius} m 算一次回访机会\n`);

  if (events.length === 0) {
    console.log('回访机会：0 —— 这条轨迹在真值上就不闭合。');
    console.log('⇒ 闭环召回做得再好也不会有闭环。要压精度只能压低单步误差。');
    return;
  }

  // 把时间上连成片的回访机会合并成「一次回访事件」。
  const clusters = [];
  let current = [events[0]];
  for (let i = 1; i < events.length; i += 1) {
    if (events[i].time - events[i - 1].time <= 2.0) {
      current.push(events[i]);
    } else {
      clusters.push(current);
      current = [events[i]];
    }
  }
  clusters.push(current);

  const distances = events.map((e) => e.distance).sort((a, b) => a - b);
  const gaps = events.map((e) => e.gap).sort((a, b) => a - b);
  const percentiles = (sorted) =>
    [0, 0.25, 0.5, 0.75, 1].map((q) => sorted[Math.min(sorted.length - 1, Math.floor(q * sorted.length))]);

  console.log(`回访机会（关键帧级）：${events.length} 次，占全部关键帧 ${((events.length / frames.length) * 100).toFixed(1)}%`);
  console.log(`合并成回访事件（相邻机会间隔 <= 2 s 视为同一次）：${clusters.length} 次`);
  console.log(
    `距离分位 min/25%/50%/75%/max：${percentiles(distances)
      .map((v) => `${(v * 1000).toFixed(0)}mm`)
      .join(' / ')}`
  );
  console.log(
    `编号差 分位 min/25%/50%/75%/max：${percentiles(gaps).map((v) => v).join(' / ')} 帧`
  );

  console.log('\n每次回访事件的起止与规模：');
  let serial = 0;
  for (const cluster of clusters) {
    serial += 1;
    const start = cluster[0];
    const end = cluster[cluster.length - 1];
    const minDistance = Math.min(...cluster.map((e) => e.distance));
    console.log(
      `  #${String(serial).padStart(2)} t=${start.time.toFixed(1)}-${end.time.toFixed(1)}s ` +
        `关键帧 ${start.index}-${end.index}（${cluster.length} 个） ` +
        `回到 ${start.targetIndex}-${end.targetIndex} ` +
        `最近 ${(minDistance * 1000).toFixed(0)} mm`
    );
  }
}

main();
