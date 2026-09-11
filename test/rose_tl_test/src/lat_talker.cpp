// SPDX-License-Identifier: Apache-2.0
//
// Latency talker: publishes 3 MB PointCloud2 messages at a fixed rate and
// records, per message, how long filling the payload took (first-touch page
// faults live here) and how long publish() took. The steady-clock time taken
// just before publish() is written into header.stamp, so lat_listener can
// compute publish-to-callback latency without a shared clock service (same
// host). Volatile, KEEP_LAST(depth), so retention plays no part.
//
//   lat_talker [--count=N] [--hz=H] [--depth=D] [--tl]   (--tl: TRANSIENT_LOCAL)
// Prints one line per message and a summary with p50/p99 (first 5 skipped).

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace
{
constexpr uint32_t kPointStep = 16;
constexpr uint32_t kWidth = 196608;   // 3 MiB
constexpr uint32_t kHeight = 1;

int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

void fill(sensor_msgs::msg::PointCloud2 & msg, uint32_t seq)
{
  msg.header.frame_id = "lat";
  msg.height = kHeight;
  msg.width = kWidth;
  msg.fields.clear();
  sensor_msgs::msg::PointField f;
  f.name = "x"; f.offset = 0; f.datatype = sensor_msgs::msg::PointField::FLOAT32; f.count = 1;
  msg.fields.push_back(f);
  msg.is_bigendian = false;
  msg.point_step = kPointStep;
  msg.row_step = kPointStep * kWidth;
  msg.is_dense = true;
  const size_t nbytes = (size_t)msg.row_step * kHeight;
  msg.data.resize(nbytes);
  // one write per 64-byte line: the cost we want is the page walk, not memset
  for (size_t i = 0; i < nbytes; i += 64) {
    msg.data[i] = (uint8_t)(i + seq);
  }
}

double pct(std::vector<double> v, double p)
{
  if (v.empty()) {return 0;}
  std::sort(v.begin(), v.end());
  size_t k = (size_t)(p / 100.0 * (v.size() - 1) + 0.5);
  return v[std::min(k, v.size() - 1)];
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  uint32_t count = 60, hz = 20;
  size_t depth = 5;
  bool tl = false;
  for (int i = 1; i < argc; ++i) {
    if (strncmp(argv[i], "--count=", 8) == 0) {count = (uint32_t)atoi(argv[i] + 8);}
    else if (strncmp(argv[i], "--hz=", 5) == 0) {hz = (uint32_t)atoi(argv[i] + 5);}
    else if (strncmp(argv[i], "--depth=", 8) == 0) {depth = (size_t)atoi(argv[i] + 8);}
    else if (strcmp(argv[i], "--tl") == 0) {tl = true;}
  }
  auto node = rclcpp::Node::make_shared("lat_talker");
  rclcpp::QoS qos(depth);
  qos.best_effort();
  if (tl) {qos.transient_local();}
  auto pub = node->create_publisher<sensor_msgs::msg::PointCloud2>("/lat_test", qos);

  std::vector<double> fill_us, pub_us;
  uint32_t seq = 0;
  rclcpp::TimerBase::SharedPtr timer;
  timer = node->create_wall_timer(std::chrono::microseconds(1000000 / hz), [&]() {
      if (seq >= count) {
        timer->cancel();
        std::vector<double> f(fill_us.begin() + std::min<size_t>(5, fill_us.size()), fill_us.end());
        std::vector<double> p(pub_us.begin() + std::min<size_t>(5, pub_us.size()), pub_us.end());
        printf("[lat_talker] summary n=%zu fill_us p50=%.0f p99=%.0f | publish_us p50=%.0f p99=%.0f\n",
          f.size(), pct(f, 50), pct(f, 99), pct(p, 50), pct(p, 99));
        fflush(stdout);
        rclcpp::shutdown();
        return;
      }
      auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
      const int64_t t0 = now_ns();
      fill(*msg, seq);
      const int64_t t1 = now_ns();
      msg->header.stamp.sec = (int32_t)(t1 / 1000000000LL);
      msg->header.stamp.nanosec = (uint32_t)(t1 % 1000000000LL);
      pub->publish(std::move(msg));
      const int64_t t2 = now_ns();
      fill_us.push_back((t1 - t0) / 1000.0);
      pub_us.push_back((t2 - t1) / 1000.0);
      printf("[lat_talker] seq=%u fill_us=%.0f publish_us=%.0f\n", seq, (t1 - t0) / 1000.0, (t2 - t1) / 1000.0);
      seq++;
    });
  rclcpp::spin(node);
  return 0;
}
