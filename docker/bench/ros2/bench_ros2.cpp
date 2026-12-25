// ROS 2 side of the benchmark: two nodes in one process, with or without
// use_intra_process_comms, or two processes over the default RMW.
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include "bench_common.hpp"

using Msg = std_msgs::msg::UInt8MultiArray;
constexpr const char* kTopic = "bench_channel";

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const bench::Options o = bench::Parse(argc, argv);
  bench::Recorder recorder(o);
  const auto node_options =
      rclcpp::NodeOptions().use_intra_process_comms(o.ros2_ipc);
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(10));  // reliable, volatile

  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Node::SharedPtr sub_node;
  rclcpp::Node::SharedPtr pub_node;
  rclcpp::Subscription<Msg>::SharedPtr sub;
  if (o.mode != "pub") {
    sub_node = std::make_shared<rclcpp::Node>("bench_sub", node_options);
    sub = sub_node->create_subscription<Msg>(
        kTopic, qos, [&recorder](Msg::ConstSharedPtr msg) {
          const int64_t now = bench::NowNs();
          recorder.Record(msg->data.data(), msg->data.size(), now);
        });
    executor.add_node(sub_node);
  }
  std::thread spin;
  if (sub_node) spin = std::thread([&executor] { executor.spin(); });

  if (o.mode != "sub") {
    pub_node = std::make_shared<rclcpp::Node>("bench_pub", node_options);
    auto pub = pub_node->create_publisher<Msg>(kTopic, qos);
    while (rclcpp::ok() && pub->get_subscription_count() == 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));
    const bool by_reference = o.variant == "ref";
    bench::PublishAll(o, [&](uint64_t size, uint64_t seq) {
      const int64_t t_alloc = bench::NowNs();
      auto msg = std::make_unique<Msg>();
      msg->data.resize(size);
      bench::Fill(msg->data.data(), size, seq, t_alloc);
      bench::StampPublish(msg->data.data());
      if (by_reference) {
        pub->publish(*msg);
      } else {
        pub->publish(std::move(msg));
      }
    });
    if (o.mode == "pub") {
      std::this_thread::sleep_for(std::chrono::seconds(o.idle_timeout_s));
    }
  }
  if (o.mode != "pub") {
    recorder.Wait();
    recorder.Save();
  }
  executor.cancel();
  if (spin.joinable()) spin.join();
  rclcpp::shutdown();
  return 0;
}
