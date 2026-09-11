// SPDX-License-Identifier: Apache-2.0
//
// Latency listener for lat_talker: at callback entry computes now - stamp
// (publish-to-callback, same host, steady clock), then reads the whole payload
// and times that read (the reader's page-walk cost). Works with the owned take
// (a copy into this process) and, with ROS_DISABLE_LOANED_MESSAGES=0, the
// loaned take (reading the publisher's pages in place).
//
//   lat_listener [--secs=S] [--depth=D] [--tl]
// Prints a summary with p50/p99 (first 5 messages skipped).

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace
{
int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::vector<double> g_e2e_us, g_read_us;
uint64_t g_sum;   // defeats dead-store elimination of the read

double pct(std::vector<double> v, double p)
{
  if (v.empty()) {return 0;}
  std::sort(v.begin(), v.end());
  size_t k = (size_t)(p / 100.0 * (v.size() - 1) + 0.5);
  return v[std::min(k, v.size() - 1)];
}

void on_msg(const sensor_msgs::msg::PointCloud2 & m)
{
  const int64_t t_rx = now_ns();
  const int64_t stamp = (int64_t)m.header.stamp.sec * 1000000000LL + m.header.stamp.nanosec;
  uint64_t s = 0;
  const uint8_t * d = m.data.data();
  const size_t n = m.data.size();
  for (size_t i = 0; i < n; i += 64) {
    s += d[i];
  }
  const int64_t t_read = now_ns();
  g_sum += s;
  g_e2e_us.push_back((t_rx - stamp) / 1000.0);
  g_read_us.push_back((t_read - t_rx) / 1000.0);
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  double secs = 6.0;
  size_t depth = 5;
  bool tl = false;
  for (int i = 1; i < argc; ++i) {
    if (strncmp(argv[i], "--secs=", 7) == 0) {secs = atof(argv[i] + 7);}
    else if (strncmp(argv[i], "--depth=", 8) == 0) {depth = (size_t)atoi(argv[i] + 8);}
    else if (strcmp(argv[i], "--tl") == 0) {tl = true;}
  }
  auto node = rclcpp::Node::make_shared("lat_listener");
  rclcpp::QoS qos(depth);
  qos.best_effort();
  if (tl) {qos.transient_local();}
  auto sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/lat_test", qos, [](const sensor_msgs::msg::PointCloud2 & m) {on_msg(m);});
  const bool loaned = sub->can_loan_messages();

  const auto deadline = node->now() + rclcpp::Duration::from_seconds(secs);
  while (rclcpp::ok() && node->now() < deadline) {
    rclcpp::spin_some(node);
    rclcpp::sleep_for(std::chrono::microseconds(200));
  }
  const size_t skip = std::min<size_t>(5, g_e2e_us.size());
  std::vector<double> e(g_e2e_us.begin() + skip, g_e2e_us.end());
  std::vector<double> r(g_read_us.begin() + skip, g_read_us.end());
  printf("[lat_listener] summary take=%s n=%zu e2e_us p50=%.0f p99=%.0f max=%.0f | read_us p50=%.0f p99=%.0f (sum=%llu)\n",
    loaned ? "loaned" : "owned", e.size(), pct(e, 50), pct(e, 99), e.empty() ? 0.0 : *std::max_element(e.begin(), e.end()),
    pct(r, 50), pct(r, 99), (unsigned long long)g_sum);
  fflush(stdout);
  rclcpp::shutdown();
  return 0;
}
