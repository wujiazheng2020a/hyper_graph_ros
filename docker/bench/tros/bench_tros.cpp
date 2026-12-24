// HyperGraph ROS side of the benchmark. Uses only the public API (TROSInit,
// ToAny, FromAny) and the repository's own NavigationMsg protobuf message.
#include "bench_common.hpp"
#include "tros_base/tros_base.h"

namespace tb = tros::tros_base;
using Msg = tb::navigation::NavigationMsg;
constexpr const char* kChannel = "bench_channel";

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  const bench::Options o = bench::Parse(argc, argv);
  tb::TROSInit("", "", o.network_yaml, 0);
  bench::Recorder recorder(o);

  if (o.mode != "pub") {
    tb::FromAny<Msg>(kChannel, tb::kParallelInvoke,
                     [&recorder](const std::shared_ptr<Msg>& msg) {
                       const int64_t now = bench::NowNs();
                       const std::string& d = msg->occupancy_grid().data();
                       recorder.Record(d.data(), d.size(), now);
                     });
  }
  if (o.mode != "sub") {
    // ZeroMQ PUB sockets do not report subscribers: give them time to connect.
    std::this_thread::sleep_for(std::chrono::seconds(o.mode == "pub" ? 3 : 1));
    bench::PublishAll(o, [](uint64_t size, uint64_t seq) {
      const int64_t t_alloc = bench::NowNs();
      auto msg = std::make_shared<Msg>();
      std::string* data = msg->mutable_occupancy_grid()->mutable_data();
      data->resize(size);
      bench::Fill(&(*data)[0], size, seq, t_alloc);
      bench::StampPublish(&(*data)[0]);
      tb::ToAny(kChannel, msg);
    });
  }
  if (o.mode == "pub") {
    std::this_thread::sleep_for(std::chrono::seconds(o.idle_timeout_s));
  } else {
    recorder.Wait();
    recorder.Save();
  }
  std::cout.flush();
  // NetworkBridge::Stop() closes the sockets while its thread still polls them;
  // leave without running the static destructors.
  std::quick_exit(0);
}
