---
venue: IROS
year: 2025
repo: wujiazheng2020a__hyper_graph_ros
url: https://github.com/wujiazheng2020a/hyper_graph_ros
commit: 9bd97c1
paper: "HyperGraph ROS: An Open-Source Robot Operating System for Hybrid Parallel Computing based on Computational HyperGraph"
languages: C++
ros: "ROS 1 Noetic and ROS 2 Foxy, only as the systems to compare with"
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/run_tests.sh, docker/run_bench.sh, docker/run_cross_device.sh, docker/compare.py, docker/bench/
base_image: ros:foxy-ros1-bridge-focal
gpu_required: "no"
data: synthetic (messages of 1 KB to 10 MB, as in the paper)
demo: "the repository's tests, then our latency benchmark of HyperGraph ROS against ROS 1 and ROS 2 (Figs. 8, 9 and 11), scored against the paper's claims"
run_command: docker build -t hypergraph-ros:demo . && docker run --rm --shm-size=1g hypergraph-ros:demo
result: partial
result_detail: "11 of 13 upstream tests pass and 2 abort in the shutdown code; all messages arrive correct inside a process, between processes and over an emulated link; on an idle machine its latency inside a process is flat (0.10-0.12 ms) and 38 to 48 % below ROS 1 nodelets, but equal to ROS 2 with intra-process communication (0.08-0.11 ms), against the paper (2.5 to 31 times faster); between processes it is 1.4 to 9.6 times slower than ROS (paper at most 3.05); own criterion FAILS"
fixes: "oneTBB pinned to 2021.13.0 (2022.0 does not compile); glog 0.6.0 and zmqpp built from source, zmqpp is missing from the README; benchmark written by us, the authors' is not released"
image_size: 3.3 GB
build_minutes: 8
work_minutes: 55
date: "2026-12-24"
---

## Summary

HyperGraph ROS is a small C++ library for robot messages. Inside a process it passes pointers through an Intel oneTBB flow graph; between processes and machines it uses protobuf and ZeroMQ. The paper compares its latency and throughput with ROS 1 and ROS 2.

The library builds and does what it says: every message arrived, with the correct content, in the three kinds of communication. Two of the 13 upstream tests abort when the library closes its sockets (two causes, see the reviewer note). This alone fails the criterion fixed at the start, so the result is `partial` whatever the latencies are.

**The comparison confirms part of the paper** (three repeats on an idle machine, with our own benchmark, because the authors' is not released):

- Inside a process the latency does not grow with the message size, and it is about half that of ROS 1 nodelets. ROS 2 is slower when its intra-process communication is off.
- **With intra-process communication on, and pointers published, ROS 2 is as fast as HyperGraph ROS.** The paper shows it 2.5 to 31 times slower.
- Between processes HyperGraph ROS is slower than ROS 1 and ROS 2, as the paper admits, but the gap is larger here: up to 9.6 times (paper: 3.05).

## Repository

- `include/tros_base/data_graph/`: the flow graph. `include/tros_base/network_bridge/`: ZeroMQ. Also a parameter server, a transformation tree and a time system.
- `tests/`: 13 gtest cases. `mock/`: three processes that send messages to each other.
- **Not in the repository:** the benchmark of the paper, its raw numbers, and the visualiser of Figs. 12 and 13. The paper calls the visualiser a standalone project; the author's GitHub account does not have it. Those two figures cannot be replicated.
- No Docker files upstream.

## Steps

1. **Target:** Figs. 8 (latency inside a process), 9 (between processes) and 11 (throughput); Fig. 10 (between two machines) only as an extra, over an emulated link. The paper has plots and no tables, so I read the values from the plot images. Two numbers in the text agree with my reading: ROS 2 at 4 MB "approximately 970 ms" (972), and HyperGraph ROS "less than 80 ms" (64). I used the arXiv version (2503.05117v1), not the IEEE one.
2. **Pass criterion, written before the first build.**
   - F: all upstream tests pass, the mock processes receive each other's messages, and no message is lost or wrong.
   - C1: lower latency inside a process than ROS 1 nodelets and than ROS 2 with and without `use_intra_process_comms`, at all seven sizes.
   - C2: flat latency, 4 MB at most twice 1 KB (paper 1.3).
   - C3: between processes, slower than ROS 1 and ROS 2, as the paper admits, but at most 4 times. I first wrote 3 and corrected it before the first build, because the paper's own curve reaches 3.05.
   - C4: highest throughput at 100 KB, 1 MB and 10 MB, growing with the size.
   - C5, not scored: over the emulated link at 4 MB, ROS 2 at least 3 times slower, and ROS 1 within a factor of 2.
3. **Build.** Three things had to be solved:
   - The README says to clone oneTBB, without a version. With 2022.0.0 the build fails: `error: 'concurrency' is not a member of 'tbb::detail::d1'`. The library uses an internal name that moved. 2021.13.0 works.
   - `CMakeLists.txt` links `/usr/local/lib/libzmqpp.so`, but the README does not mention zmqpp.
   - Ubuntu 20.04, the system of the paper, has glog 0.4.0; the build asks for 0.6.0.
4. **Upstream tests.** 11 of 13 pass. `NetworkBridgeTest.LocalPublishTest` and `REST_TEST.MAIN` abort:

   ```
   terminate called after throwing an instance of 'zmqpp::zmq_internal_exception'
     what():  Socket operation on non-socket
   ```

   - **Cause:** `NetworkBridge::Stop()` and the destructor close the subscriber sockets first and stop the threads that poll them afterwards (`src/network_bridge/network_bridge.cc:22-31` and `:159-165`). A second cause was found later: after `Stop()`, the destructor closes the same sockets again, and this always throws (see the reviewer note).
   - **Rate:** 20 of 20 runs for the first test and 10 of 20 for the second.
   - **Check:** in a throwaway copy I stopped the threads before closing the sockets. Both tests then ended normally in 20 of 20 runs. The image keeps the original code.
   - `REST_TEST.MAIN` also needs the address 192.168.10.4, so it runs only on a docker network with that address.
5. **Mock processes.** The subscriber received 100 + 100 of the 200 messages of the two publishers. The publishers received 98 and 100 of 100; ZeroMQ drops what is sent before the other side has connected.
6. **Benchmark.** Written by us, the same for the three systems: 100 messages per size, 10 Hz, latency from just before the publish call to the first line of the callback.
   - The paper does not say how it took its times, which ROS distributions it used, or the rate of the latency test. The 10 Hz come from its throughput test. Noetic and Foxy are my choice, as the releases for Ubuntu 20.04.
   - ROS 1 and ROS 2 publish a pointer, which is the zero-copy way that the paper describes. The version that publishes by reference, which copies, is measured too but not scored.
   - The first ROS 1 test failed because the nodelet loader took my function for a boolean; fixed in our code.
7. **Tests of the benchmark under load.** One complete repeat of the demo and shorter runs of the rest, to check that everything works. Every message arrived with the correct content, except in ROS 2 over the emulated link, which lost 18 of 20 at 4 MB in one short run. The latencies are not used.

## Result

Run of 2026-12-24, 10:34 to 11:23, nothing else on the machine (load at most 0.6). Each value is the median of three repeats of the mean of 100 messages.

**Inside a process** (Fig. 8), latency in ms, ours / paper:

| system | 1 KB | 64 KB | 1 MB | 4 MB |
|---|---|---|---|---|
| HyperGraph ROS | 0.118 / 0.031 | 0.108 / 0.032 | 0.099 / 0.034 | 0.103 / 0.040 |
| ROS 1 nodelets, pointer | 0.189 / 0.047 | 0.190 / 0.053 | 0.190 / 0.283 | 0.193 / 0.927 |
| ROS 1 nodelets, by reference (copies, not scored) | 0.304 | 0.328 | 0.969 | 2.880 |
| ROS 2, intra-process on, pointer | 0.106 / 0.083 | 0.107 / 0.189 | 0.085 / 0.520 | 0.110 / 1.252 |
| ROS 2, intra-process on, by reference (copies, not scored) | 0.110 | 0.122 | 0.339 | 0.943 |
| ROS 2, intra-process off | 0.234 / 0.262 | 0.262 / 0.315 | 0.882 / 1.083 | 2.712 / 2.087 |

**Between processes** (Fig. 9), latency in ms, ours / paper:

| system | 1 KB | 64 KB | 1 MB | 4 MB |
|---|---|---|---|---|
| HyperGraph ROS | 1.045 / 0.594 | 1.388 / 1.150 | 16.38 / 4.03 | 42.81 / 12.12 |
| ROS 1 | 0.372 / 0.216 | 0.467 / 0.460 | 3.85 / 3.48 | 14.14 / 5.62 |
| ROS 2 | 0.354 / 0.397 | 0.442 / 0.546 | 1.71 / 1.72 | 5.78 / 3.98 |

| criterion | result |
|---|---|
| F: all upstream tests pass | **FAIL** (2 of 13 abort) |
| C1: lowest latency inside a process | **FAIL**: lower than ROS 1 and than ROS 2 without intra-process at 7 of 7 sizes, but than ROS 2 with it only at 2 of 7 |
| C2: flat latency, 4 MB / 1 KB at most 2 | PASS (0.88, paper 1.3) |
| C3: between processes slower than ROS, at most 4 times | **FAIL**: 1.4 to 4.3 times ROS 1, 1.5 to 9.6 times ROS 2 |
| C4: highest throughput, growing with the size | **FAIL**: it grows (917 MB/s, 11.2 and 92.4 GB/s at 100 KB, 1 MB and 10 MB) and is the highest at 1 and 10 MB, but not at 100 KB (ROS 2: 1061 MB/s) |

- **HyperGraph ROS and ROS 2 with intra-process communication cannot be told apart here.** The three repeats of one size differ by up to 0.04 ms, more than the difference between the two (at most 0.014 ms).
- **When ROS publishes by reference, the latency grows with the size, as in the paper's curves for ROS 1 and optimised ROS 2.** This suggests that the paper compared with the copying way; it does not say. Our values by reference do not equal the paper's, so this is not proof.
- **Our times inside a process are about 3 times the paper's for HyperGraph ROS.** At 10 messages per second the threads sleep between messages, so the wake-up time of this computer probably dominates (tested later on another computer, see the reviewer note).
- Throughput is size divided by latency, as in the paper. For HyperGraph ROS we get 3 to 4 % of the paper's values.

**Between two containers, over the emulated link** (Fig. 10, not scored, two repeats): at 4 MB HyperGraph ROS needs 123 ms, ROS 1 77 ms and ROS 2 490 ms (paper 64, 55 and 972 ms). The two
informal checks of C5 pass, but **ROS 2 delivered only 3 of 100 messages of 4 MB in each repeat**, so its value rests on six messages. All other messages of the three systems arrived.
At 1 KB to 1 MB HyperGraph ROS is the slowest of the three (paper: the fastest).

Messages and copies:

| check | observed |
|---|---|
| messages inside a process | 1000 of 1000 correct, all at the same address (no copy) |
| messages between processes (ZeroMQ `ipc://`) | 700 of 700 correct |
| messages over the emulated link (`tcp://`) | 700 of 700 correct in each of two repeats |
| ROS 1 nodelets and ROS 2 with `use_intra_process_comms`, publishing pointers | also no copy, 1000 of 1000 each |

**Two more remarks on the paper:**

- **ROS 1 and ROS 2 do not copy either** when they publish pointers. In the paper their latency grows with the size (ROS 1 from 0.05 to 0.93 ms). Did the authors publish by reference, or include the time to fill the message? The paper does not say.
- **Figs. 8 and 11 do not agree with each other.** The paper computes throughput as size divided by latency. For 1 MB, its throughput means 0.003 ms for HyperGraph ROS, where Fig. 8 shows 0.034 ms; and 26 ms for optimised ROS 2, where Fig. 8 shows 0.52 ms.

## How to reproduce

```bash
git clone -b osrr-docker https://github.com/OpenSourceRoboticsRepos/wujiazheng2020a__hyper_graph_ros.git
cd wujiazheng2020a__hyper_graph_ros
docker build -t hypergraph-ros:demo .

# upstream tests and one repeat of the benchmark (16 minutes; use an idle machine)
docker run --rm --shm-size=1g hypergraph-ros:demo
# shorter: 20 messages per size instead of 100 (about 5 minutes)
docker run --rm --shm-size=1g -e COUNT=20 hypergraph-ros:demo

# three repeats, keeping the CSV files (<out> must be writable for the user of the container)
mkdir -p <out> && chmod 777 <out>
docker run --rm --shm-size=1g -e REPEATS=3 -v <out>:/out \
  hypergraph-ros:demo docker/run_bench.sh /out

# between two containers, over an emulated link (host script)
docker/run_cross_device.sh <out> 2
python3 docker/compare.py <out>

# all 13 upstream tests, with the address that one of them needs
docker network create --internal --subnet 192.168.10.0/24 tros_net
docker run --rm --network tros_net --ip 192.168.10.4 \
  hypergraph-ros:demo docker/run_tests.sh
docker network rm tros_net
```

The first version of the demo ended with `[demo] RESULT: FAIL` and returned 1, because of the test that aborts and of the criteria C1, C3 and C4. The demo now prints the result of each criterion, with the same limits, and its exit code tells only if the working parts work: the tests that do not abort, the mock processes, and all HyperGraph ROS messages correct. `-e STRICT=1` asks for all criteria. The recorded result does not change.

## Limitations / notes

- The benchmark is ours, so differences from the paper may come from the way of measuring.
- The emulated link (8 ms delay, 600 Mbit/s, one direction) is not the authors' pair of machines. I chose it from their HyperGraph ROS curve and fixed it before the runs.
- The first message on a network channel waits 50 ms on purpose (`network_bridge.cc:61-64`). In a mean of 100 messages this adds 0.5 ms, so the tables also give the mean without it.
- The upstream build has coverage counters on (`-fprofile-arcs -ftest-coverage`), also with `-O3`. I kept them in the library; the benchmark program is compiled without them.
- The benchmark leaves HyperGraph ROS with `quick_exit`, to avoid the abort at shutdown.

## Reviewer note (2026-12-24)

Second check on another computer (i7-11700KF, 16 threads), which was busy with other work (load 3 to 21). So only comparisons with alternated runs count here, and **the results above, from an idle machine, are not replaced**. The container had two CPU cores.

**1. The aborts have two causes.** Each test was run 20 times, with three versions of `network_bridge.cc`:

| version | `LocalPublishTest`, aborts | `REST_TEST.MAIN`, aborts |
|---|---|---|
| original | 20 of 20 | 14 of 20 |
| threads stopped before the sockets are closed | 20 of 20 | 0 of 20 |
| the same, and the list of sockets emptied by `Stop()` | 0 of 20 | 0 of 20 |

- First cause, as described in step 4: a thread polls a socket that is already closed. It depends on the timing.
- Second cause: `Stop()` closes the sockets and the destructor closes them again. In zmqpp a second `close()` always throws. This hits every program that has a subscriber and calls `Stop()` at the end, as the documentation recommends: the three mock processes also abort when they run to their end (60 s). It happens at exit, after all messages.
- With the last version all 13 tests pass and the mock processes end normally (198 of 200, 100 of 100 and 100 of 100 messages received):

```diff
 NetworkBridge::~NetworkBridge() {
-  for (auto& subscriber_socket : subscribers_) {
-    subscriber_socket->close();
-  }
-
-  subscriber_running_.store(false);
-  for (auto& sub_thread : sub_threads_) {
-    if (sub_thread.joinable()) {
-      sub_thread.join();
-    }
-  }
+  Stop();
 }
@@
 void NetworkBridge::Stop() {
-  for (auto& subscriber_socket : subscribers_) {
-    subscriber_socket->close();
-  }
-
   subscriber_running_.store(false);
+  for (auto& sub_thread : sub_threads_) {
+    if (sub_thread.joinable()) {
+      sub_thread.join();
+    }
+  }
+  subscribers_.clear();  // closes the sockets
 }
```

- `REST_TEST.MAIN` fails without the address 192.168.10.4. With 127.0.0.1 in `tests/data/network_config_test.yaml` and the change above, it passes in 20 of 20 runs.

**2. The coverage counters do not explain the latency.** Nine alternated rounds, library with and without the two flags: the ratio of the medians (without / with) is 0.93 to 1.11 for the four combinations of size and rate, and it varies between rounds from 0.40 to 1.59. Six rounds between processes: 0.95 and 0.97 (0.54 to 1.32). The benchmark program itself was always compiled without the counters. The flags have another effect: a program that uses the installed library writes `.gcda` files into the build folder when it ends, or prints "Cannot open" errors if it has no permission.

**3. The wake-up of sleeping threads explains most of the latency.** Alternated rounds inside a process, median latency in ms at 1 KB / 1 MB (11 rounds; all 68,640 messages correct):

| | 10 messages/s | 1000 messages/s |
|---|---|---|
| HyperGraph ROS | 0.042 / 0.051 | 0.003 / 0.002 |
| ROS 1 nodelets, pointer | 0.066 / 0.072 | 0.023 / 0.029 |
| ROS 2, intra-process on, pointer | 0.056 / 0.063 | 0.014 / 0.018 |

- At 1000 messages/s HyperGraph ROS had the lowest median in every round: 2.7 to 13.6 times below ROS 2 with pointers. **So there is a setting in which the claim of the paper holds also against ROS 2 with pointers.**
- At 10 messages/s the ratio of ROS 2 to HyperGraph ROS goes from 0.77 to 2.28 between rounds, so the two are close, as in the results above.
- This speed costs processor time. At 1000 messages/s the threads of HyperGraph ROS stay awake and use up the two cores of the container, which then stops them for 60 to 80 ms. These pauses make its *mean* the worst of the three (1.2 / 0.3 ms). Only HyperGraph ROS hit this limit. In five more rounds with all programs on two fixed cores there were no such pauses, and it had the lowest mean too: 0.017 / 0.025 ms, against 0.052 / 0.141 (ROS 2) and 0.056 / 0.138 (ROS 1).

**4. The demo on this computer** (one repeat, 16 minutes, load 4 to 21): HyperGraph ROS needs 0.031 to 0.051 ms inside a process, as in Fig. 8 (0.031 to 0.040), and was the lowest at all seven sizes. C1, C2 and C4 pass, F fails because of the test that aborts, and C3 fails (0.8 to 2.7 times ROS 1, 0.8 to 5.7 times ROS 2). One repeat under a changing load is not enough to compare the systems. The short version (`COUNT=20`) took 5 minutes. With it, the pause of 50 ms before the first message weighs more in the mean at 1 KB between processes. Over the emulated link, a short run (20 messages per size) lost no message of HyperGraph ROS or ROS 1, and 18 of 20 of ROS 2 at 4 MB.

**5. Build.** `libgoogle-glog-dev` of Ubuntu 20.04 is 0.4.0 (24.04 has 0.6.0). oneTBB 2022.0.0 and 2023.3.0 both stop at `data_graph.h:128`. With `auto is_concurrency` instead of `tbb::detail::d1::concurrency is_concurrency` the library builds with 2023.3.0, and the same 11 tests pass.

**6. Figures of the paper.** Read again from the images: at 1 MB, Fig. 11 gives about 3·10⁵ MB/s for HyperGraph ROS and 38 MB/s for optimised ROS 2, that is 0.003 and 26 ms per message; Fig. 8 shows 0.034 and 0.52 ms. For HyperGraph ROS a higher message rate would explain the difference (point 3), but the paper says 10 Hz. For ROS 2 it would not.
