// SPDX-License-Identifier: Apache-2.0
//
// Late-joining TRANSIENT_LOCAL subscriber for the kernel's retention path.
//
// Started only after tl_talker has finished publishing, so every message it
// receives is by definition retained history: with VOLATILE durability it would
// receive nothing at all. Each message is verified byte-exactly against the
// pattern the talker derived from its sequence number, which is what
// distinguishes "the retained snapshot survived" from "some bytes arrived".

#include <atomic>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <set>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace
{

constexpr uint32_t kPointStep = 16;
constexpr uint32_t kWidth = 196608;
constexpr uint32_t kHeight = 1;

std::atomic<uint64_t> g_pass{0};
std::atomic<uint64_t> g_fail{0};
std::set<uint32_t> g_seqs;

bool check(bool ok, const char * what, uint32_t seq)
{
  if (!ok) {
    printf("[tl_listener] FAIL seq=%u: %s\n", seq, what);
    fflush(stdout);
  }
  return ok;
}

void verify(const sensor_msgs::msg::PointCloud2 & m)
{
  const uint32_t seq = (uint32_t)(m.header.stamp.sec - 1000000);

  bool ok = true;
  ok &= check(m.header.stamp.nanosec == seq * 7u, "header.stamp.nanosec", seq);
  ok &= check(
    m.header.frame_id == "rose_test_frame_" + std::to_string(seq),
    "header.frame_id", seq);
  ok &= check(m.height == kHeight, "height", seq);
  ok &= check(m.width == kWidth, "width", seq);
  ok &= check(m.point_step == kPointStep, "point_step", seq);
  ok &= check(m.row_step == kPointStep * kWidth, "row_step", seq);

  ok &= check(m.fields.size() == 4, "fields.size", seq);
  if (m.fields.size() == 4) {
    const char * names[4] = {"x", "y", "z", "intensity"};
    for (size_t i = 0; i < 4; ++i) {
      ok &= check(m.fields[i].name == names[i], "fields[i].name", seq);
    }
  }

  const size_t expect_bytes = (size_t)kPointStep * kWidth * kHeight;
  ok &= check(m.data.size() == expect_bytes, "data.size", seq);
  if (m.data.size() == expect_bytes) {
    size_t bad = SIZE_MAX;
    for (size_t i = 0; i < expect_bytes; ++i) {
      if (m.data[i] != (uint8_t)((i + seq) & 0xFF)) {
        bad = i;
        break;
      }
    }
    if (bad != SIZE_MAX) {
      char buf[96];
      snprintf(buf, sizeof(buf), "data[%zu] pattern mismatch (got 0x%02X)",
        bad, m.data[bad]);
      ok &= check(false, buf, seq);
    }
  }

  if (ok) {
    g_pass++;
    g_seqs.insert(seq);
    printf("[tl_listener] RETAINED seq=%u verified (pass=%" PRIu64 ")\n",
      seq, g_pass.load());
  } else {
    g_fail++;
  }
  fflush(stdout);
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  size_t depth = 10;
  double secs = 5.0;
  for (int i = 1; i < argc; ++i) {
    if (strncmp(argv[i], "--depth=", 8) == 0) {
      depth = (size_t)atoi(argv[i] + 8);
    } else if (strncmp(argv[i], "--secs=", 7) == 0) {
      secs = atof(argv[i] + 7);
    }
  }

  auto node = rclcpp::Node::make_shared("tl_listener");
  rclcpp::QoS qos(depth);
  qos.transient_local();
  auto sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/tl_test", qos,
    [](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {verify(*msg);});

  printf("[tl_listener] late joiner up, TRANSIENT_LOCAL depth=%zu\n", depth);
  fflush(stdout);

  const auto deadline =
    node->now() + rclcpp::Duration::from_seconds(secs);
  while (rclcpp::ok() && node->now() < deadline) {
    rclcpp::spin_some(node);
    rclcpp::sleep_for(std::chrono::milliseconds(20));
  }

  std::string seqs;
  for (uint32_t s : g_seqs) {
    seqs += (seqs.empty() ? "" : ",") + std::to_string(s);
  }
  printf("[tl_listener] summary: retained_received=%" PRIu64
    " fail=%" PRIu64 " seqs=[%s]\n",
    g_pass.load(), g_fail.load(), seqs.c_str());
  fflush(stdout);

  rclcpp::shutdown();
  return g_fail.load() ? 1 : 0;
}
