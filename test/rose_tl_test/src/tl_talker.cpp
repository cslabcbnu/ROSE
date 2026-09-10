// SPDX-License-Identifier: Apache-2.0
//
// TRANSIENT_LOCAL publisher for the kernel's retention path (a pin, not a copy).
//
// Publishes a fixed number of 3 MB PointCloud2 messages and then stops, so the
// retained set is stable by the time the late joiner starts. The payload
// pattern is the same as rose_pc_test's, so tl_listener can verify byte-exactly
// that what a late joiner receives is the message that was actually published
// and not whatever occupies those arena pages later.
//
// Two modes:
//   (default)   publish and let go — the normal path, where retention is a pure
//               pin and costs no copy at all.
//   --rewrite   keep the published message alive and overwrite its data buffer
//               in place afterwards. That is the case a pin cannot defend
//               against (see the retention section in rose_core.c): the kernel
//               is expected to detect it via .pfn_mkwrite, drop the retention,
//               and count it in retain_broken_total. tl_listener should then
//               receive FEWER messages, never corrupt ones.

#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

using namespace std::chrono_literals;

namespace
{

constexpr uint32_t kPointStep = 16;
constexpr uint32_t kWidth = 196608;                 // 196608 * 16 = 3 MiB
constexpr uint32_t kHeight = 1;

sensor_msgs::msg::PointField make_field(const std::string & name, uint32_t offset)
{
  sensor_msgs::msg::PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = sensor_msgs::msg::PointField::FLOAT32;
  f.count = 1;
  return f;
}

void fill(sensor_msgs::msg::PointCloud2 & msg, uint32_t seq)
{
  msg.header.stamp.sec = (int32_t)(1000000 + seq);
  msg.header.stamp.nanosec = seq * 7u;
  msg.header.frame_id = "rose_test_frame_" + std::to_string(seq);

  msg.height = kHeight;
  msg.width = kWidth;
  msg.fields.clear();
  msg.fields.push_back(make_field("x", 0));
  msg.fields.push_back(make_field("y", 4));
  msg.fields.push_back(make_field("z", 8));
  msg.fields.push_back(make_field("intensity", 12));
  msg.is_bigendian = false;
  msg.point_step = kPointStep;
  msg.row_step = kPointStep * kWidth;
  msg.is_dense = true;

  const size_t nbytes = (size_t)msg.row_step * kHeight;
  msg.data.resize(nbytes);
  for (size_t i = 0; i < nbytes; ++i) {
    msg.data[i] = (uint8_t)((i + seq) & 0xFF);
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  bool rewrite = false;
  uint32_t count = 8;
  size_t depth = 5;
  for (int i = 1; i < argc; ++i) {
    if (strcmp(argv[i], "--rewrite") == 0) {
      rewrite = true;
    } else if (strncmp(argv[i], "--count=", 8) == 0) {
      count = (uint32_t)atoi(argv[i] + 8);
    } else if (strncmp(argv[i], "--depth=", 8) == 0) {
      depth = (size_t)atoi(argv[i] + 8);
    }
  }

  auto node = rclcpp::Node::make_shared("tl_talker");
  rclcpp::QoS qos(depth);
  qos.transient_local();
  auto pub = node->create_publisher<sensor_msgs::msg::PointCloud2>("/tl_test", qos);

  printf("[tl_talker] TRANSIENT_LOCAL depth=%zu count=%u rewrite=%d\n",
    depth, count, (int)rewrite);
  fflush(stdout);

  // Messages published by reference in --rewrite mode are kept alive here, so
  // their arena buffers stay allocated and can be scribbled on afterwards.
  std::vector<std::shared_ptr<sensor_msgs::msg::PointCloud2>> kept;

  uint32_t seq = 0;
  rclcpp::TimerBase::SharedPtr timer;
  timer = node->create_wall_timer(100ms, [&]() {
      if (seq >= count) {
        if (rewrite && !kept.empty()) {
          // Overwrite every retained payload in place. The bytes are the
          // publisher's to write — the arena buffer is still its allocation —
          // but they are also bytes a late joiner has been promised.
          for (auto & m : kept) {
            memset(m->data.data(), 0xEE, m->data.size());
          }
          printf("[tl_talker] rewrote %zu retained payloads in place\n",
            kept.size());
          fflush(stdout);
          kept.clear();
        }
        timer->cancel();
        printf("[tl_talker] done publishing, holding topic open\n");
        fflush(stdout);
        return;
      }

      if (rewrite) {
        auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
        fill(*msg, seq);
        pub->publish(*msg);      // by reference: msg keeps owning the arena buffer
        kept.push_back(msg);
      } else {
        auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
        fill(*msg, seq);
        pub->publish(std::move(msg));
      }
      printf("[tl_talker] published seq=%u\n", seq);
      fflush(stdout);
      seq++;
    });

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
