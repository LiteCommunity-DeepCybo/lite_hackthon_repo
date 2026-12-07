// Copyright (c) 2026
// lite_bridge 节点入口

#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "lite_bridge/bridge_node.hpp"

// ===========================================================================
// ⚠️ 为什么必须用 MultiThreadedExecutor（而不是 rclcpp::spin）
// ===========================================================================
//
// 症状（实测）：`ros2 service call /lite_bridge/set_operating_mode {mode: 1}`
// 要等很久才返回，且消息里是 "部分失败 0/2：(enable 超时)" 之类。
//
// 根因**不是**驱动慢，而是执行器自阻塞：
//
//   本节点的 service 回调（set_operating_mode / set_control_mode / get_status）
//   用 **同步** 方式调用驱动的服务：
//       auto fut = client->async_send_request(req);
//       fut.wait_for(15s);            // ← 占着回调所在的那个线程
//
//   而"驱动应答送达"这件事，需要 executor **再去 spin 一次 client 的
//   响应回调**才能把 future 置为 ready。
//
//   单线程 executor 下，唯一的工作线程正卡在 wait_for() 里 → 响应回调
//   永远排不上队 → future 永不 ready → **必然走满超时**。
//   两臂 × 15 s = 30 s 的确定性延迟，与驱动快慢完全无关。
//
//   （这也是为什么代码里把超时写到 15 s 这么"宽容" —— 那是在掩盖本 bug，
//     而不是解决它。超时值调多大，延迟就有多长。）
//
// 修法：多线程执行器 + Reentrant 回调组（见 bridge_node.cpp 的
//       makeReentrantGroup）。这样等待的那条线程被阻塞时，另一条线程
//       仍能 spin 到 service 响应，wait_for 立刻返回。
//
// ⚠️ 与 bridge_node.cpp 里那条"CSP 订阅在 Reentrant 组下回调从不执行"
//    的历史实测记录的关系：那条记录产生时执行器仍是**单线程**。
//    单线程 + Reentrant 确实会出现回调饥饿（Reentrant 组允许多个回调
//    并发，但单线程下调度器可能长期停在某个就绪回调上）。
//    现在换成多线程，前提已变，故该现象不再适用 —— 但仍需实测确认
//    （见 REENTRANT_VERIFY.md 的验证步骤），不可仅凭推理断定。
// ===========================================================================

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<lite_bridge::BridgeNode>();

    // 线程数：至少要 > 1 才有意义。给 4 条留出余量 ——
    //   · 1 条可能正阻塞在等待驱动应答
    //   · 1 条跑 100 Hz 仲裁 tick
    //   · 1 条收 motion_command / csp_command
    //   · 1 条余量（safety_status、timer 回调等）
    // 不用 0（= 硬件并发数）：本节点回调是 IO 等待型而非计算型，
    // 线程数超过"同时在飞的请求数"没有收益，只是徒增切换开销。
    rclcpp::executors::MultiThreadedExecutor executor(
      rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("lite_bridge"), "启动失败：%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
