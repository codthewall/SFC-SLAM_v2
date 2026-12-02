#!/usr/bin/env node
/**
 * @file analyze_gravity_truth.js
 * @brief 用真值位姿算出「SLAM 世界系下的真实竖直方向」，再与 SLAM 自估的重力方向比对。
 *
 * ## 为什么不能直接拿 GT 的姿态向量去比
 * TUM 真值给的是 `T_vicon_camera`，Vicon 世界系是固定的（相机怎么动都不变）。
 * 而本项目的世界系是**首帧相机坐标系**，首帧相机又是手持朝桌面俯视的，两者
 * 差着一个几十度的固定旋转。直接把 `R·(0,-1,0)` 拿去和日志里的方向比，会得到
 * 一个「108° 偏置」这种看起来像灾难、实际上只是坐标系没对齐的数字。
 *
 * 正确做法：先用 SLAM 轨迹的首帧时间戳找出它初始化的那一帧真值位姿，把真值
 * 变换到 SLAM 世界系（`R_slam_camera = R_ref^T · R_vicon_camera`），此时
 * `R_slam_camera · (0,-1,0)` 在所有帧上应当指向同一个方向——那个方向的平均值
 * 就是 SLAM 世界系里的真实竖直向上。它和自估方向的夹角，才是估计器的系统偏置。
 *
 * ## 为什么必须先做这一步
 * T3（逐段重力常驻）的全部前提是「自估方向是对的，只是被位姿漂移带跑了」。
 * 若自估方向自带 2° 级系统偏置，把它锁死只会把错方向固化；收紧 σ 还会强迫
 * 位姿去迁就它——这正是交接文档里重力 σ 从 2° 收到 0.5°、1.0° 两次都大幅
 * 负收益（113.376 / 87.876 mm）的最可能解释。
 *
 * 用法：
 *   node scripts/analyze_gravity_truth.js <groundtruth.txt> <slam_trajectory.txt> ["gx,gy,gz"]
 */

const fs = require('fs');

/** TUM 真值：timestamp tx ty tz qx qy qz qw，空格分隔，可含注释行。 */
function loadPoses(path) {
  const poses = [];
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const trimmed = line.trim();
    if (trimmed === '' || trimmed.startsWith('#')) continue;
    const parts = trimmed.split(/\s+/).map(Number);
    if (parts.length < 8 || parts.some((value) => !Number.isFinite(value))) continue;
    poses.push({
      time: parts[0],
      translation: [parts[1], parts[2], parts[3]],
      quaternion: [parts[4], parts[5], parts[6], parts[7]], // x, y, z, w
    });
  }
  return poses;
}

/** SLAM 轨迹（TUM 格式），只需要首帧时间戳。 */
function loadFirstStamp(path) {
  for (const line of fs.readFileSync(path, 'utf8').split(/\r?\n/)) {
    const trimmed = line.trim();
    if (trimmed === '' || trimmed.startsWith('#')) continue;
    const parts = trimmed.split(/\s+/).map(Number);
    if (parts.length >= 8 && parts.every((value) => Number.isFinite(value))) return parts[0];
  }
  return null;
}

/** 四元数（x,y,z,w）转 3×3 旋转矩阵。 */
function rotationOf([x, y, z, w]) {
  const norm = Math.hypot(x, y, z, w);
  const [qx, qy, qz, qw] = [x / norm, y / norm, z / norm, w / norm];
  return [
    [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
    [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
    [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
  ];
}

const transpose = (m) => [
  [m[0][0], m[1][0], m[2][0]],
  [m[0][1], m[1][1], m[2][1]],
  [m[0][2], m[1][2], m[2][2]],
];

function multiply(a, b) {
  const out = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  for (let row = 0; row < 3; row += 1) {
    for (let col = 0; col < 3; col += 1) {
      out[row][col] = a[row][0] * b[0][col] + a[row][1] * b[1][col] + a[row][2] * b[2][col];
    }
  }
  return out;
}

function apply(matrix, vector) {
  return [
    matrix[0][0] * vector[0] + matrix[0][1] * vector[1] + matrix[0][2] * vector[2],
    matrix[1][0] * vector[0] + matrix[1][1] * vector[1] + matrix[1][2] * vector[2],
    matrix[2][0] * vector[0] + matrix[2][1] * vector[1] + matrix[2][2] * vector[2],
  ];
}

const normalize = (v) => {
  const norm = Math.hypot(v[0], v[1], v[2]);
  return norm > 0 ? [v[0] / norm, v[1] / norm, v[2] / norm] : [0, 0, 0];
};
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const degrees = (radians) => (radians * 180) / Math.PI;
const angleBetween = (a, b) =>
  degrees(Math.acos(Math.min(1, Math.max(-1, dot(normalize(a), normalize(b))))));

function rms(values) {
  if (values.length === 0) return 0;
  return Math.sqrt(values.reduce((acc, value) => acc + value * value, 0) / values.length);
}

function median(values) {
  if (values.length === 0) return 0;
  const sorted = [...values].sort((a, b) => a - b);
  const middle = Math.floor(sorted.length / 2);
  return sorted.length % 2 === 0 ? (sorted[middle - 1] + sorted[middle]) / 2 : sorted[middle];
}

/** 最近时间戳的那一帧（真值按时间升序）。 */
function nearestPose(poses, stamp) {
  let best = poses[0];
  let bestGap = Math.abs(poses[0].time - stamp);
  for (const pose of poses) {
    const gap = Math.abs(pose.time - stamp);
    if (gap < bestGap) {
      best = pose;
      bestGap = gap;
    }
  }
  return { pose: best, gap: bestGap };
}

function averageDirection(vectors) {
  let sum = [0, 0, 0];
  for (const vector of vectors) {
    sum = [sum[0] + vector[0], sum[1] + vector[1], sum[2] + vector[2]];
  }
  const length = Math.hypot(sum[0], sum[1], sum[2]);
  return { direction: normalize(sum), agreement: length / vectors.length };
}

function main() {
  const [groundtruthPath, trajectoryPath, estimateText] = process.argv.slice(2);
  if (!groundtruthPath || !trajectoryPath) {
    console.error(
      'usage: node scripts/analyze_gravity_truth.js <groundtruth.txt> <slam_trajectory.txt> ["gx,gy,gz"]'
    );
    process.exit(1);
  }
  const poses = loadPoses(groundtruthPath);
  if (poses.length === 0) {
    console.error('no usable pose in groundtruth');
    process.exit(1);
  }
  const firstStamp = loadFirstStamp(trajectoryPath);
  if (firstStamp === null) {
    console.error('no usable pose in slam trajectory');
    process.exit(1);
  }

  const { pose: reference, gap } = nearestPose(poses, firstStamp);
  const referenceRotation = rotationOf(reference.quaternion);
  const referenceInverse = transpose(referenceRotation);

  // 相机系「上」是 -y（相机 x 右、y 下、z 前）。
  const upCamera = [0, -1, 0];
  const upsInVicon = [];
  const upsInSlam = [];
  for (const pose of poses) {
    const rotation = rotationOf(pose.quaternion);
    upsInVicon.push(normalize(apply(rotation, upCamera)));
    upsInSlam.push(normalize(apply(multiply(referenceInverse, rotation), upCamera)));
  }

  const vicon = averageDirection(upsInVicon);
  const slam = averageDirection(upsInSlam);
  const spread = upsInSlam.map((up) => angleBetween(up, slam.direction));

  console.log(`groundtruth poses ${poses.length}`);
  console.log(`slam first stamp ${firstStamp.toFixed(6)}, reference gt gap ${(gap * 1000).toFixed(1)} ms`);
  console.log(
    `up in vicon frame (${vicon.direction.map((v) => v.toFixed(4)).join(', ')}) ` +
      `agreement ${vicon.agreement.toFixed(4)}  <- 应当很差：Vicon 系固定而相机在动`
  );
  console.log(
    `up in slam world (${slam.direction.map((v) => v.toFixed(4)).join(', ')}) ` +
      `agreement ${slam.agreement.toFixed(4)}  <- 应当接近 1`
  );
  console.log(
    `per-frame spread in slam world: RMS ${rms(spread).toFixed(4)} deg, ` +
      `median ${median(spread).toFixed(4)} deg, max ${Math.max(...spread).toFixed(4)} deg`
  );
  const tilt = angleBetween(slam.direction, [0, -1, 0]);
  console.log(
    `tilt of true vertical from slam world -y axis: ${tilt.toFixed(3)} deg  ` +
      `<- 首帧相机相对真实水平的俯仰，不是误差`
  );

  if (estimateText) {
    const estimate = estimateText.split(',').map((value) => Number(value.trim()));
    if (estimate.length === 3 && estimate.every(Number.isFinite)) {
      const error = angleBetween(slam.direction, estimate);
      console.log('');
      console.log(`slam estimated gravity (${normalize(estimate).map((v) => v.toFixed(4)).join(', ')})`);
      console.log(`bias against truth: ${error.toFixed(4)} deg  <- 估计器的系统偏置`);
      console.log(
        `    (gravity sigma is 2.0 deg now; a ${error.toFixed(2)} deg bias means tightening sigma ` +
          `forces poses to match this bias)`
      );
    }
  }
}

main();
