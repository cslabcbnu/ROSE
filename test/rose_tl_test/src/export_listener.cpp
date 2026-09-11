// SPDX-License-Identifier: Apache-2.0
//
// A subscriber that hands each received message to a "device": it takes the
// message as a loan, exports the payload with rose_export_taken_dmabuf(), maps
// the dma-buf as the device would and verifies the bytes there - the message is
// read where it lies, with no copy into a device input buffer. Works the same
// whether tl_talker (arena pages) or adopt_talker (an adopted dma-buf) published.
//
// Needs ROS_DISABLE_LOANED_MESSAGES=0, so the callback sees the arena object.

#include <dlfcn.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <set>
#include <string>

#include "rcl/subscription.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace
{

constexpr uint32_t kPointStep = 16;
constexpr uint32_t kWidth = 196608;
constexpr uint32_t kHeight = 1;

typedef int (* export_fn)(const rmw_subscription_t *, const void *);

export_fn g_export = nullptr;
rmw_subscription_t * g_rmw_sub = nullptr;
std::atomic<uint64_t> g_pass{0};
std::atomic<uint64_t> g_fail{0};
std::set<uint32_t> g_seqs;

void fail(uint32_t seq, const char * what)
{
  printf("[export_listener] FAIL seq=%u: %s (%s)\n", seq, what, strerror(errno));
  fflush(stdout);
  g_fail++;
}

// The "device" side: read the payload through the dma-buf and check it.
void consume(const sensor_msgs::msg::PointCloud2 & m)
{
  const uint32_t seq = (uint32_t)(m.header.stamp.sec - 1000000);
  const size_t expect = (size_t)kPointStep * kWidth * kHeight;
  if (m.data.size() != expect) { fail(seq, "data.size"); return; }

  const int fd = g_export(g_rmw_sub, &m);
  if (fd < 0) { fail(seq, "rose_export_taken_dmabuf"); return; }
  const off_t buf_size = lseek(fd, 0, SEEK_END);
  if (buf_size < (off_t)expect) { fail(seq, "dma-buf smaller than the payload"); close(fd); return; }
  auto * view = static_cast<uint8_t *>(mmap(nullptr, expect, PROT_READ, MAP_SHARED, fd, 0));
  if (view == MAP_FAILED) { fail(seq, "mmap dma-buf"); close(fd); return; }

  size_t bad = SIZE_MAX;
  for (size_t i = 0; i < expect; ++i) {
    if (view[i] != (uint8_t)((i + seq) & 0xFF)) { bad = i; break; }
  }
  munmap(view, expect);
  close(fd);
  if (bad != SIZE_MAX) {
    char buf[96];
    snprintf(buf, sizeof(buf), "device view: data[%zu] pattern mismatch", bad);
    fail(seq, buf);
    return;
  }
  g_pass++;
  g_seqs.insert(seq);
  printf("[export_listener] seq=%u read by the device through its dma-buf (%zu bytes, pass=%" PRIu64 ")\n",
    seq, expect, g_pass.load());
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

  void * rmw_lib = dlopen("librmw_rose_cpp.so", RTLD_NOW | RTLD_NOLOAD);
  g_export = rmw_lib ?
    reinterpret_cast<export_fn>(dlsym(rmw_lib, "rose_export_taken_dmabuf")) : nullptr;
  if (!g_export) {
    printf("[export_listener] rose_export_taken_dmabuf not available: not running on rmw_rose_cpp\n");
    return 2;
  }

  auto node = rclcpp::Node::make_shared("export_listener");
  rclcpp::QoS qos(depth);
  qos.transient_local();
  // A const-reference callback is the signature rclcpp hands a loaned message
  // to in place; anything else would be handed a copy.
  auto sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/tl_test", qos,
    [](const sensor_msgs::msg::PointCloud2 & m) {consume(m);});
  if (!sub->can_loan_messages()) {
    printf("[export_listener] subscription cannot loan: set ROS_DISABLE_LOANED_MESSAGES=0\n");
    return 2;
  }
  g_rmw_sub = rcl_subscription_get_rmw_handle(sub->get_subscription_handle().get());

  printf("[export_listener] up, TRANSIENT_LOCAL depth=%zu, exporting each message to a device\n", depth);
  fflush(stdout);

  const auto deadline = node->now() + rclcpp::Duration::from_seconds(secs);
  while (rclcpp::ok() && node->now() < deadline) {
    rclcpp::spin_some(node);
    rclcpp::sleep_for(std::chrono::milliseconds(20));
  }

  std::string seqs;
  for (uint32_t s : g_seqs) {
    seqs += (seqs.empty() ? "" : ",") + std::to_string(s);
  }
  printf("[export_listener] summary: device_verified=%" PRIu64 " fail=%" PRIu64 " seqs=[%s]\n",
    g_pass.load(), g_fail.load(), seqs.c_str());
  fflush(stdout);

  rclcpp::shutdown();
  return g_fail.load() ? 1 : 0;
}
