// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
// np_sub <count> <reliable 0|1> <out.csv>
#include <time.h>
#include <cstdio>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
static inline uint64_t mono_ns() {
  timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ull + ts.tv_nsec;
}
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  if (argc < 4) { fprintf(stderr, "usage\n"); return 2; }
  int count = atoi(argv[1]); bool reliable = atoi(argv[2]); const char * out = argv[3];
  rclcpp::NodeOptions nopt;
  if (getenv("NP_MINIMAL_NODE")) {   // rmw implementations without services / rosout
    nopt.start_parameter_services(false); nopt.start_parameter_event_publisher(false); nopt.enable_rosout(false);
  }
  auto node = std::make_shared<rclcpp::Node>("np_sub", nopt);
  rclcpp::QoS qos(rclcpp::KeepLast(1));
  if (reliable) qos.reliable(); else qos.best_effort();
  struct Rec { int seq; uint64_t lat; };
  std::vector<Rec> recs; recs.reserve(count);
  uint64_t last = 0; volatile uint64_t sink = 0;
  auto sub = node->create_subscription<sensor_msgs::msg::Image>(
    "/np/image", qos, [&](sensor_msgs::msg::Image::ConstSharedPtr m) {
      uint64_t t = mono_ns();
      uint64_t t0 = (uint64_t)m->header.stamp.sec * 1000000000ull + m->header.stamp.nanosec;
      recs.push_back({atoi(m->header.frame_id.c_str()), t - t0});
      sink += m->data.empty() ? 0 : m->data[0];
      last = t;
    });
  rclcpp::executors::SingleThreadedExecutor ex; ex.add_node(node);
  uint64_t start = mono_ns();
  while (rclcpp::ok()) {
    ex.spin_once(std::chrono::milliseconds(200));
    uint64_t now = mono_ns();
    if ((int)recs.size() >= count) break;
    if (last && now - last > 4000000000ull) break;
    if (!last && now - start > 60000000000ull) break;
  }
  FILE * f = fopen(out, "w"); fprintf(f, "seq,lat_ns\n");
  for (auto & r : recs) fprintf(f, "%d,%lu\n", r.seq, r.lat);
  fclose(f);
  rclcpp::shutdown();
  return 0;
}
