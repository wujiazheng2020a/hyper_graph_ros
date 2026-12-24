// ROS 1 side of the benchmark: two nodelets in one manager (intra-process), or
// two nodes over TCPROS (inter-process / cross-device).
#include <nodelet/loader.h>
#include <nodelet/nodelet.h>
#include <ros/ros.h>
#include <std_msgs/UInt8MultiArray.h>

#include <memory>

#include "bench_common.hpp"

using Msg = std_msgs::UInt8MultiArray;
constexpr const char* kTopic = "/bench_channel";
constexpr uint32_t kQueue = 10;

static bench::Options g_options;
static std::unique_ptr<bench::Recorder> g_recorder;

static void Callback(const Msg::ConstPtr& msg) {
  const int64_t now = bench::NowNs();
  g_recorder->Record(msg->data.data(), msg->data.size(), now);
}

static void PublishMessages(const ros::Publisher& pub) {
  while (ros::ok() && pub.getNumSubscribers() == 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::this_thread::sleep_for(std::chrono::seconds(1));
  const bool by_reference = g_options.variant == "ref";
  bench::PublishAll(g_options, [&](uint64_t size, uint64_t seq) {
    const int64_t t_alloc = bench::NowNs();
    auto msg = boost::make_shared<Msg>();
    msg->data.resize(size);
    bench::Fill(msg->data.data(), size, seq, t_alloc);
    bench::StampPublish(msg->data.data());
    if (by_reference) {
      pub.publish(*msg);
    } else {
      pub.publish(msg);
    }
  });
}

class SubscriberNodelet : public nodelet::Nodelet {
  void onInit() override {
    sub_ = getNodeHandle().subscribe<Msg>(kTopic, kQueue, Callback);
  }
  ros::Subscriber sub_;
};

class PublisherNodelet : public nodelet::Nodelet {
 public:
  ~PublisherNodelet() override {
    if (thread_.joinable()) thread_.join();
  }

 private:
  void onInit() override {
    pub_ = getNodeHandle().advertise<Msg>(kTopic, kQueue);
    thread_ = std::thread([this] { PublishMessages(pub_); });
  }
  ros::Publisher pub_;
  std::thread thread_;
};

static boost::shared_ptr<nodelet::Nodelet> Create(const std::string& type) {
  if (type == "bench/Subscriber") return boost::make_shared<SubscriberNodelet>();
  return boost::make_shared<PublisherNodelet>();
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "bench_ros1", ros::init_options::AnonymousName);
  g_options = bench::Parse(argc, argv);
  g_recorder = std::make_unique<bench::Recorder>(g_options);
  ros::NodeHandle nh;
  ros::AsyncSpinner spinner(1);
  spinner.start();

  if (g_options.mode == "intra") {
    // Create() replaces only the plugin lookup; loading, callback queues and
    // worker threads are those of a normal nodelet manager.
    // (explicit type: a plain function would select the Loader(bool) overload)
    const boost::function<boost::shared_ptr<nodelet::Nodelet>(
        const std::string&)>
        create = Create;
    nodelet::Loader loader(create);
    const nodelet::M_string remappings;
    const nodelet::V_string args;
    if (!loader.load("/bench_sub", "bench/Subscriber", remappings, args) ||
        !loader.load("/bench_pub", "bench/Publisher", remappings, args)) {
      return 1;
    }
    g_recorder->Wait();
    g_recorder->Save();
  } else if (g_options.mode == "sub") {
    // tcpNoDelay as latency-sensitive ROS 1 users set it
    ros::Subscriber sub = nh.subscribe<Msg>(kTopic, kQueue, Callback,
                                            ros::TransportHints().tcpNoDelay());
    g_recorder->Wait();
    g_recorder->Save();
  } else {
    ros::Publisher pub = nh.advertise<Msg>(kTopic, kQueue);
    PublishMessages(pub);
    std::this_thread::sleep_for(std::chrono::seconds(g_options.idle_timeout_s));
  }
  return 0;
}
