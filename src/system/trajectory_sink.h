#pragma once

/**
 * @file trajectory_sink.h
 * @brief 轨迹条目类型的兼容层。
 *
 * P8.1 时这里自己实现了一遍「格式化 + 落盘」。P8.2 把轨迹文件的读写挪到了
 * `io/trajectory_writer.h`：评测模块必须能读回系统写出的东西，写和读放在两个
 * 模块里各写一次，迟早会在四元数顺序或小数位数这种细节上分叉，而那种分叉在
 * 数字上完全看不出来（模仍接近 1，位姿也「像那么回事」）。
 *
 * 这里只留类型别名：`TrajectoryEntry` 就是 `io::TrajectorySample`，两者不会漂移。
 *
 * ## 为什么不在这里转发 formatTrajectoryLine / writeTrajectoryFile
 * 试过 `using io::writeTrajectoryFile;` 与 inline 包装两种写法，都会让
 * `System::shutdown()` 那行调用变成重载歧义（C2668）：参数里的
 * `std::vector<io::TrajectorySample>` 会把 `io` 命名空间拉进 ADL 候选集，于是
 * 「system 里的同名函数」和「io 里的原函数」签名完全相同、无法择一。
 * 结论是不要在 system 命名空间里复制这两个名字，调用点直接写 `io::` 前缀。
 *
 * 保留这个头而不让调用方直接 include io 的原因：`system` 的公开接口不该因为
 * 「轨迹格式定义搬了家」而改变类型名，否则每个调用点都要跟着改。
 */

#include <cstddef>
#include <string>
#include <vector>

#include "io/trajectory_writer.h"
#include "utils/se3.h"

namespace sfc_slam::system {

/// 轨迹中的一行：时间戳 + 该帧位姿（与 io 层同一类型，见文件头说明）。
using TrajectoryEntry = io::TrajectorySample;

}  // namespace sfc_slam::system
