#pragma once

/**
 * @file log_sink.h
 * @brief 把 `spdlog` 的输出接到 `LogStore` 上的 sink，以及安装/卸载它的两个函数。
 *
 * ## 挂在哪
 * 交接 §14 明确过注入点：`spdlog::default_logger()->sinks().push_back(...)`。
 * `System` 只调 `set_level` 不换 logger，所以挂默认 logger 就能收到
 * `src/system`、`src/mapping` 等所有模块的日志，不需要在各处插桩。
 *
 * ## 生命周期
 * sink 会一直被日志线程持有，**必须**在本进程所有 SLAM 线程退出之后才卸载。
 * `MainWindow` 的顺序是：先 `shutdown()` 让 worker 线程跑完 `System` 析构，
 * 再在析构函数里 `detachLogSink()`。反过来会在关窗时踩到已销毁的 `LogStore`。
 */

#include <memory>

#include "viewer/log_store.h"

namespace spdlog::sinks {
class sink;
}

namespace sfc_slam::viewer {

/// 把 `store` 挂到默认 logger 上，返回 sink 以便卸载。重复调用会返回同一个 sink。
std::shared_ptr<spdlog::sinks::sink> attachLogSink(LogStore* store);

/// 从默认 logger 上摘掉先前挂的那个 sink；未挂过时什么都不做。
void detachLogSink();

}  // namespace sfc_slam::viewer
