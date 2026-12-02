#!/usr/bin/env node
/**
 * @file stability_probe.js
 * @brief 参数扰动稳定性探针：判断某个配置点的 ATE 是「可复现的最优」还是
 *        「确定性混沌下的一次运气」。
 *
 * ## 为什么需要这个脚本
 *
 * 2026-12-02 发现：fr2_desk 的 ATE 对 `Camera.depthScaleCorrection` 极度敏感。
 * 在 ±0.1% 的宽度内扫 10 个点，结果从 32.46 mm 一路跳到 52.73 mm，10 个点里
 * 只有 1 个低于 40 mm。分叉的形态是关键：
 *
 *   - `0.9615` 得 48.39 mm，`0.9625` 得 32.46 mm，`0.9635` 得 47.26 mm
 *     —— 不是 U 形谷底，是被噪声包围的一根**针尖**
 *   - 分叉发生在 **KF19**：同一帧在两个系数下差 0.036 s 才被判为关键帧，
 *     之后再没合流，236 个关键帧的时序整体错开
 *   - `nFeatures` 995/1000/1005 分别得 61.87 / 32.46 / 36.84 mm
 *     —— 特征数扰动 0.5% 同样翻转整条轨迹
 *
 * 而同一配置连跑两次是**逐字节相同**的（`results/probe_fr2_repro_a.txt`、
 * `probe_fr2_repro_b.txt`、`probe_fr2_conn_base.txt` 三份 cmp 全等），单次耗时
 * 从 251 s 摆到 290 s 也不影响。所以这不是「随机性没控制住」，而是**确定性混沌**：
 * 没有随机数，但离散分支（关键帧判定、匹配的 argmin、BA 迭代路径）把浮点扰动
 * 放大到了全局。
 *
 * 后果：任何「改一个参数、跑一次、看 ATE 涨没涨」的 A/B 都可能只是在给混沌
 * 采样，而不是在测那个参数的效应。本脚本把这种采样摊开。
 *
 * ## 用法
 *
 * ```bash
 * # 1) 生成扰动计划（只是打印命令，不执行、不改原配置）
 * node scripts/stability_probe.js plan fr2 depthScaleCorrection 0.9625 0.0005 4
 *
 * # 2) 逐个跑（串行！并行会因 CPU 争用改变调度）
 * bash build/probe_conn.sh kn0.9625 's#^  depthScaleCorrection: 0.9625#  depthScaleCorrection: 0.9625#'
 *
 * # 3) 汇总：第三个参数是探针名的前缀，数值取标签末尾那一段
 * node scripts/stability_probe.js report fr2 kn
 * ```
 *
 * ## 判据
 *
 * 一个配置点算「稳」需同时满足：
 *   - 邻域 ATE **中位数**不超过最小值的 1.25 倍（看中位数，不看最小值）
 *   - 邻域关键帧数跨度 ≤ 2（时序没有整体错开）
 *
 * 不满足的点只能记为「采样值」，不能写进任何 A/B 结论。
 */

'use strict';

const fs = require('fs');
const path = require('path');

const RESULT_DIR = 'results';

/** 从评测输出里读指标。
 *
 * \`sfc_evaluate --out\` 落盘的并不是 JSON，而是它自己的报表文本
 * （\`== 轨迹评测：xxx ==\` 开头那一份，逐行「键  : 值 单位」）。
 * 早期版本的脚本按 JSON.parse 读，会整批抛 SyntaxError 并把样本静默丢光——
 * 这里按行解析，键名保持中文原样，找不到的行留 NaN 而不是当成 0。
 */
function readEvalReport(evalPath) {
  const text = fs.readFileSync(evalPath, 'utf8');
  const pick = (label) => {
    const m = text.match(new RegExp(label + '\\s*:\\s*(-?[0-9.]+)'));
    return m ? parseFloat(m[1]) : NaN;
  };
  return {
    associated: pick('关联采样对'),
    ateMm: pick('ATE  RMSE') * 1000,
    ateMeanMm: pick('ATE  均值') * 1000,
    ateMedianMm: pick('ATE  中位数') * 1000,
    ateMaxMm: pick('ATE  最大') * 1000,
    rpeTranslationMm: pick('RPE 平移 RMSE') * 1000,
    rpeRotationDeg: pick('RPE 旋转 RMSE'),
  };
}

/** 从运行日志里读地图规模与单观测点比例（评测 JSON 里没有这两项）。 */
function readRunLog(logPath) {
  const text = fs.readFileSync(logPath, 'utf8');
  const kf = text.match(/地图\s+(\d+)\s+关键帧\s+(\d+)\s+点/);
  const single = text.match(/单观测点\s+(\d+)（([0-9.]+)%）/);
  return {
    keyFrames: kf ? parseInt(kf[1], 10) : 0,
    mapPoints: kf ? parseInt(kf[2], 10) : 0,
    singleObservationRatio: single ? parseFloat(single[2]) / 100 : NaN,
  };
}

/** 生成「围绕 center 的 ±steps 档 × delta」的采样计划。 */
function plan(dataset, key, center, delta, steps, prefix) {
  const script = dataset === 'fr2' ? 'build/probe_conn.sh' : 'build/probe633_probe.sh';
  const items = [];
  for (let i = -steps; i <= steps; i += 1) {
    const value = center + i * delta;
    // 系数保留 6 位小数，整数型参数（如 nFeatures）直接取整。
    const text = Number.isInteger(center)
      ? String(Math.round(value))
      : value.toFixed(6).replace(/0+$/, '').replace(/\.$/, '');
    items.push({ value: text, name: `${prefix}${text}`, sed: `s#^  ${key}: ${center}#  ${key}: ${text}#` });
  }
  return { items, script };
}

/** 汇总某个前缀下所有已跑过的探针。 */
function collect(dataset, prefix) {
  const dirPrefix = dataset === 'fr2' ? 'probe_fr2_' : 'probe633_';
  const entries = [];
  for (const file of fs.readdirSync(RESULT_DIR)) {
    if (!file.startsWith(dirPrefix) || !file.endsWith('.log')) continue;
    const tag = file.slice(dirPrefix.length, -'.log'.length);
    if (!tag.startsWith(prefix)) continue;
    // 数值一律取标签末尾那段浮点数。不能按 key 长度切：探针名常用缩写
    // （kn0.9625 而不是 depthScaleCorrection_0.9625），按长度切会得到 NaN
    // 并把样本静默丢光。
    const match = tag.match(/(-?[0-9]+(?:\.[0-9]+)?)$/);
    if (!match) continue;
    const value = parseFloat(match[1]);
    const evalPath = path.join(RESULT_DIR, `eval_${dataset}_${tag}.json`);
    const logPath = path.join(RESULT_DIR, file);
    if (!fs.existsSync(evalPath)) continue;
    try {
      entries.push({ tag, value, ...readEvalReport(evalPath), ...readRunLog(logPath) });
    } catch (error) {
      console.warn(`skip ${file}: ${error.message}`);
    }
  }
  entries.sort((a, b) => a.value - b.value);
  return entries;
}

function summarize(entries) {
  const ates = entries.map((e) => e.ateMm).filter(Number.isFinite).sort((a, b) => a - b);
  if (ates.length === 0) return null;
  const mid = Math.floor(ates.length / 2);
  const median = ates.length % 2 === 1 ? ates[mid] : (ates[mid - 1] + ates[mid]) / 2;
  const mean = ates.reduce((a, b) => a + b, 0) / ates.length;
  const variance = ates.length > 1
    ? ates.reduce((a, b) => a + (b - mean) ** 2, 0) / (ates.length - 1)
    : 0;
  const sigma = Math.sqrt(variance);
  const kfCounts = entries.map((e) => e.keyFrames).filter((n) => n > 0);
  return {
    count: entries.length,
    minMm: ates[0],
    maxMm: ates[ates.length - 1],
    meanMm: mean,
    medianMm: median,
    sigmaMm: sigma,
    spreadMm: ates[ates.length - 1] - ates[0],
    // 最优值离均值多少个标准差。这是「那个最小值能不能被邻域复现」的直接度量：
    // 若 |z| 超过 2，说明它是一条孤立分支，不是参数选对了的产物。
    bestZ: sigma > 0 ? (ates[0] - mean) / sigma : 0,
    keyFrameSpread: kfCounts.length > 0 ? Math.max(...kfCounts) - Math.min(...kfCounts) : 0,
  };
}

function printReport(entries, dataset, prefix, referenceMm) {
  if (entries.length === 0) {
    console.log(`${dataset} / ${prefix}*：没有找到带评测 JSON 的探针结果。`);
    console.log('先按 plan 给出的命令跑，或用 build/probe_conn.sh 逐个跑（必须串行）。');
    return;
  }
  console.log(`${dataset} / ${prefix}*：${entries.length} 个采样点（按参数值升序）\n`);
  console.log('value        ATE(mm)   ATE_med   ATE_max   RPE_t(mm)  KF    points   single-obs');
  for (const e of entries) {
    console.log(
      String(e.value).padEnd(12),
      (Number.isFinite(e.ateMm) ? e.ateMm.toFixed(2) : '-').padStart(8),
      (Number.isFinite(e.ateMedianMm) ? e.ateMedianMm.toFixed(2) : '-').padStart(9),
      (Number.isFinite(e.ateMaxMm) ? e.ateMaxMm.toFixed(1) : '-').padStart(9),
      (Number.isFinite(e.rpeTranslationMm) ? e.rpeTranslationMm.toFixed(1) : '-').padStart(10),
      String(e.keyFrames || '-').padStart(5),
      String(e.mapPoints || '-').padStart(8),
      (Number.isFinite(e.singleObservationRatio) ? `${(e.singleObservationRatio * 100).toFixed(1)}%` : '-').padStart(11),
    );
  }
  // 基线自己不在扰动组里（它的探针名是 conn_base 之类，末尾没有数值标签），
  // 所以显式传进来参与 z 分数计算：要看的就是「基线离这团散点有多远」。
  const pool = Number.isFinite(referenceMm)
    ? entries.concat([{ value: NaN, ateMm: referenceMm, keyFrames: entries[0].keyFrames }])
    : entries;
  const s = summarize(pool);
  console.log('\n--- 判据 ---');
  console.log(`样本数          ${s.count}`);
  console.log(`ATE 范围        ${s.minMm.toFixed(2)} ~ ${s.maxMm.toFixed(2)} mm（跨度 ${s.spreadMm.toFixed(2)} mm）`);
  console.log(`ATE 均值 ± σ    ${s.meanMm.toFixed(2)} ± ${s.sigmaMm.toFixed(2)} mm`);
  console.log(`ATE 中位数      ${s.medianMm.toFixed(2)} mm`);
  console.log(`最优值 z 分数   ${s.bestZ.toFixed(2)}σ`);
  console.log(`关键帧数跨度    ${s.keyFrameSpread}`);
  // 两条判据都指向同一件事：这个邻域是「一个可复现的谷底」还是「一团散点」。
  // 用 z 分数而不是「中位数/最优」——后者在 13 个点、σ=4.3 mm 的散布下
  // 仍会通过 1.25 的门（那次的比值恰好是 1.13），没有区分力。
  if (Number.isFinite(referenceMm)) {
    const z = (referenceMm - s.meanMm) / s.sigmaMm;
    console.log(`基线参考值      ${referenceMm.toFixed(2)} mm（${z.toFixed(2)}σ）`);
  }
  const stable = Math.abs(s.bestZ) <= 2 && s.keyFrameSpread <= 2;
  console.log(`\n结论：这个邻域${stable ? '可作为一个可复现的基准点。' : '**是一团散点，不是谷底**。'}`);
  if (!stable) {
    console.log('      最优值离均值 ' + s.bestZ.toFixed(2) + 'σ，邻域里复现不出来。');
    console.log('      任何「改一个参数、跑一次、看 ATE」的对比都量到的是混沌采样，');
    console.log('      不是那个参数的效应。效应量必须超过 ' + (2 * s.sigmaMm).toFixed(1) + ' mm 才有意义。');
  }
}

function main() {
  const [mode, dataset, a, b, c, d] = process.argv.slice(2);
  if (!mode || !dataset || !a) {
    console.log('用法：');
    console.log('  node scripts/stability_probe.js plan   <fr1|fr2> <KEY> <center> <delta> <steps> [prefix]');
    console.log('  node scripts/stability_probe.js report <fr1|fr2> <探针名前缀> [基线ATE(mm)]');
    process.exit(1);
  }
  if (mode === 'plan') {
    const key = a, centerText = b, deltaText = c, stepsText = d, prefix = process.argv[8];
    const center = parseFloat(centerText);
    const delta = parseFloat(deltaText);
    const steps = parseInt(stepsText || '3', 10);
    const { items, script } = plan(dataset, key, center, delta, steps, prefix || 'sp_');
    console.log(`# ${dataset} / ${key}：围绕 ${center} 做 ±${steps} × ${delta}\n`);
    for (const item of items) {
      console.log(`bash ${script} ${item.name} '${item.sed}'`);
    }
    console.log('\n# 跑完汇总（第三个参数是探针名前缀）：');
    console.log(`node scripts/stability_probe.js report ${dataset} ${prefix || 'sp_'}`);
    return;
  }
  if (mode === 'report') {
    printReport(collect(dataset, a), dataset, a, process.argv[5] ? parseFloat(process.argv[5]) : NaN);
    return;
  }
  console.log(`未知模式：${mode}`);
  process.exit(1);
}

main();
