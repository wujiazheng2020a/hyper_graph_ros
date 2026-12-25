// Shared helpers of the latency benchmark: the same payload layout, stamps,
// checks and CSV output for HyperGraph ROS, ROS 1 and ROS 2.
#pragma once

#include <time.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace bench {

// First bytes of every payload. CLOCK_MONOTONIC is common to all processes and
// containers of one host, so inter-process latencies need no clock sync.
struct Stamp {
  uint64_t size;
  uint64_t seq;
  int64_t t_alloc_ns;    // before the message object is created and filled
  int64_t t_publish_ns;  // right before the publish call
  uint64_t address;      // address of the payload at the publisher
};

inline int64_t NowNs() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

struct Options {
  std::string mode = "intra";     // intra | pub | sub
  std::string variant = "ptr";    // ptr | ref (how the message is published)
  bool ros2_ipc = false;          // use_intra_process_comms
  std::string network_yaml;       // HyperGraph ROS network configuration
  std::vector<uint64_t> sizes{1024};
  uint64_t count = 100;
  uint64_t period_ms = 100;
  uint64_t idle_timeout_s = 15;
  std::string label = "method";
  std::string csv = "latency.csv";
};

inline Options Parse(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    if (key == "--ipc") {
      o.ros2_ipc = true;
      continue;
    }
    if (i + 1 >= argc) throw std::runtime_error("missing value for " + key);
    const std::string value = argv[++i];
    if (key == "--mode") {
      o.mode = value;
    } else if (key == "--variant") {
      o.variant = value;
    } else if (key == "--network") {
      o.network_yaml = value;
    } else if (key == "--count") {
      o.count = std::stoull(value);
    } else if (key == "--period-ms") {
      o.period_ms = std::stoull(value);
    } else if (key == "--idle-timeout") {
      o.idle_timeout_s = std::stoull(value);
    } else if (key == "--label") {
      o.label = value;
    } else if (key == "--csv") {
      o.csv = value;
    } else if (key == "--sizes") {
      o.sizes.clear();
      std::stringstream list(value);
      for (std::string item; std::getline(list, item, ',');) {
        o.sizes.push_back(std::stoull(item));
      }
    } else {
      throw std::runtime_error("unknown option " + key);
    }
  }
  return o;
}

inline char FillByte(uint64_t seq) { return static_cast<char>(seq % 251 + 1); }

inline void Fill(void* data, uint64_t size, uint64_t seq, int64_t t_alloc) {
  std::memset(data, FillByte(seq), size);
  Stamp s{size, seq, t_alloc, 0, reinterpret_cast<uint64_t>(data)};
  std::memcpy(data, &s, sizeof(s));
}

inline void StampPublish(void* data) {
  const int64_t now = NowNs();
  std::memcpy(static_cast<char*>(data) + offsetof(Stamp, t_publish_ns), &now,
              sizeof(now));
}

// Collects the received messages; Record() is called with the time taken as the
// first statement of the subscriber callback.
class Recorder {
 public:
  explicit Recorder(const Options& o) : options_(o), last_ns_(NowNs()) {}

  void Record(const void* data, uint64_t size, int64_t now) {
    Stamp s{};
    std::memcpy(&s, data, sizeof(s));
    const char* bytes = static_cast<const char*>(data);
    const char expected = FillByte(s.seq);
    const bool ok =
        s.size == size &&
        std::all_of(bytes + sizeof(s), bytes + size,
                    [expected](char c) { return c == expected; });
    std::lock_guard<std::mutex> lock(mutex_);
    rows_.push_back({s, now, ok, reinterpret_cast<uint64_t>(data) == s.address});
    last_ns_ = NowNs();
  }

  uint64_t Expected() const { return options_.count * options_.sizes.size(); }

  // Waits for all messages, or until nothing has arrived for the idle timeout.
  void Wait() {
    for (;;) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      std::lock_guard<std::mutex> lock(mutex_);
      if (rows_.size() >= Expected()) return;
      if (NowNs() - last_ns_ >
          static_cast<int64_t>(options_.idle_timeout_s) * 1000000000LL) {
        return;
      }
    }
  }

  void Save() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ofstream out(options_.csv);
    out << "method,size,seq,publish_to_callback_us,create_to_callback_us,"
           "payload_ok,same_address\n";
    for (const auto& r : rows_) {
      out << options_.label << ',' << r.stamp.size << ',' << r.stamp.seq << ','
          << (r.now - r.stamp.t_publish_ns) / 1e3 << ','
          << (r.now - r.stamp.t_alloc_ns) / 1e3 << ',' << r.ok << ','
          << r.same_address << '\n';
    }
    std::cout << "[bench] " << options_.label << ' ' << options_.mode
              << ": received " << rows_.size() << " of " << Expected()
              << std::endl;
  }

 private:
  struct Row {
    Stamp stamp;
    int64_t now;
    bool ok;
    bool same_address;
  };
  Options options_;
  std::mutex mutex_;
  std::vector<Row> rows_;
  int64_t last_ns_;
};

// Calls send(size, seq) `count` times per size at a fixed rate.
template <typename Send>
void PublishAll(const Options& o, Send send) {
  auto next = std::chrono::steady_clock::now();
  for (const uint64_t size : o.sizes) {
    for (uint64_t seq = 0; seq < o.count; ++seq) {
      send(size, seq);
      next += std::chrono::milliseconds(o.period_ms);
      std::this_thread::sleep_until(next);
    }
  }
}

}  // namespace bench
