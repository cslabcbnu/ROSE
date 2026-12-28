// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
// np_pub <size> <hz> <count> <reliable 0|1> <out.csv>
#include <time.h>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <thread>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
static inline uint64_t mono_ns() {
  timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ull + ts.tv_nsec;
}
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  if (argc < 6) { fprintf(stderr, "usage\n"); return 2; }
  size_t size = strtoull(argv[1], 0, 10); double hz = atof(argv[2]);
  int count = atoi(argv[3]); bool reliable = atoi(argv[4]); const char * out = argv[5];
  rclcpp::NodeOptions nopt;
  if (getenv("NP_MINIMAL_NODE")) {   // rmw implementations without services / rosout
    nopt.start_parameter_services(false); nopt.start_parameter_event_publisher(false); nopt.enable_rosout(false);
  }
  auto node = std::make_shared<rclcpp::Node>("np_pub", nopt);
  rclcpp::QoS qos(rclcpp::KeepLast(1));
  if (reliable) qos.reliable(); else qos.best_effort();
  auto pub = node->create_publisher<sensor_msgs::msg::Image>("/np/image", qos);
  sensor_msgs::msg::Image msg;
  msg.height = 1; msg.width = size; msg.step = size; msg.encoding = "mono8";
  msg.data.resize(size); memset(msg.data.data(), 0x5a, size);
  if (const char * w = getenv("NP_FIXED_WAIT_S")) {
    // some rmw implementations do not report remote subscriptions; just wait
    std::this_thread::sleep_for(std::chrono::seconds(atoi(w)));
  } else {
    for (int i = 0; i < 300 && pub->get_subscription_count() == 0; ++i)
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (pub->get_subscription_count() == 0) { fprintf(stderr, "np_pub: no subscriber\n"); return 3; }
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
  std::vector<uint64_t> t0s(count), durs(count);
  const uint64_t period = (uint64_t)(1e9 / hz);
  uint64_t next = mono_ns();
  for (int i = 0; i < count && rclcpp::ok(); ++i) {
    uint64_t t0 = mono_ns();
    msg.header.stamp.sec = (int32_t)(t0 / 1000000000ull);
    msg.header.stamp.nanosec = (uint32_t)(t0 % 1000000000ull);
    msg.header.frame_id = std::to_string(i);
    pub->publish(msg);
    uint64_t t1 = mono_ns();
    t0s[i] = t0; durs[i] = t1 - t0;
    next += period;
    uint64_t now = mono_ns();
    if (next > now) std::this_thread::sleep_for(std::chrono::nanoseconds(next - now));
    else next = now;
  }
  std::this_thread::sleep_for(std::chrono::seconds(1));
  FILE * f = fopen(out, "w"); fprintf(f, "seq,t0_ns,pub_ns\n");
  for (int i = 0; i < count; ++i) fprintf(f, "%d,%lu,%lu\n", i, t0s[i], durs[i]);
  fclose(f);
  rclcpp::shutdown();
  return 0;
}
