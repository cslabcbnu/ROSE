// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 Heeseung Jo, AngryOvO
// Dump the in-memory layout of ROS 2 message types as the introspection typesupport reports it.
#include <cstdio>
#include <cstdint>
#include <string>
#include <vector>
#include <cstddef>
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/string.hpp"
using namespace rosidl_typesupport_introspection_cpp;
static uint64_t h = 1469598103934665603ull;
static void mix(uint64_t v){ for(int i=0;i<8;i++){ h^=(v>>(i*8))&0xff; h*=1099511628211ull; } }
static void dump(const MessageMembers* m, int depth, bool print){
  if(print) printf("%*s%s::%s size=%zu members=%u\n", depth*2, "", m->message_namespace_, m->message_name_, m->size_of_, m->member_count_);
  mix(m->size_of_); mix(m->member_count_);
  for(uint32_t i=0;i<m->member_count_;i++){ const MessageMember& f=m->members_[i];
    if(print) printf("%*s  %-22s off=%-4u type=%-2u array=%d size=%zu ub=%d\n", depth*2, "", f.name_, f.offset_, f.type_id_, f.is_array_, f.array_size_, f.is_upper_bound_);
    mix(f.offset_); mix(f.type_id_); mix(f.is_array_); mix(f.array_size_);
    if(f.type_id_==ROS_TYPE_MESSAGE && f.members_) dump(static_cast<const MessageMembers*>(f.members_->data), depth+1, print);
  }
}
template<class T> static void one(const char* name, bool print){
  h = 1469598103934665603ull;
  auto ts = rosidl_typesupport_introspection_cpp::get_message_type_support_handle<T>();
  auto m = static_cast<const MessageMembers*>(ts->data);
  dump(m, 0, print);
  printf("TYPE %-34s sizeof=%-4zu align=%-2zu layout=%016llx\n", name, sizeof(T), alignof(T), (unsigned long long)h);
}
int main(int argc, char**){
  bool p = argc > 1;
  uint32_t e = 1;
  printf("ABI endian=%s ptr=%zu long=%zu double_align=%zu int64_align=%zu max_align=%zu bool=%zu wchar=%zu\n", *(char*)&e ? "little":"big", sizeof(void*), sizeof(long), alignof(double), alignof(int64_t), alignof(std::max_align_t), sizeof(bool), sizeof(wchar_t));
  printf("ABI std::string size=%zu align=%zu  vector<uint8> size=%zu align=%zu  u16string size=%zu  gcc=%s glibcxx=%d\n", sizeof(std::string), alignof(std::string), sizeof(std::vector<uint8_t>), alignof(std::vector<uint8_t>), sizeof(std::u16string), __VERSION__, __GLIBCXX__);
  std::string s("abc"); std::vector<uint8_t> v(4);
  printf("ABI string: data ptr offset within object=%td (SSO buffer inside object: %s)  vector: begin ptr at offset 0=%s\n", (char*)&s==(char*)&s ? (ptrdiff_t)0 : 0, ((const char*)s.data() >= (const char*)&s && (const char*)s.data() < (const char*)&s + sizeof s) ? "yes":"no", (*(uint8_t**)&v == v.data()) ? "yes":"no");
  one<std_msgs::msg::Header>("std_msgs/Header", p); one<std_msgs::msg::String>("std_msgs/String", p);
  one<sensor_msgs::msg::Image>("sensor_msgs/Image", p); one<sensor_msgs::msg::CompressedImage>("sensor_msgs/CompressedImage", p);
  one<sensor_msgs::msg::PointCloud2>("sensor_msgs/PointCloud2", p); one<sensor_msgs::msg::LaserScan>("sensor_msgs/LaserScan", p);
  one<sensor_msgs::msg::Imu>("sensor_msgs/Imu", p); one<sensor_msgs::msg::CameraInfo>("sensor_msgs/CameraInfo", p);
  one<sensor_msgs::msg::JointState>("sensor_msgs/JointState", p); one<sensor_msgs::msg::NavSatFix>("sensor_msgs/NavSatFix", p);
  one<nav_msgs::msg::Odometry>("nav_msgs/Odometry", p); one<nav_msgs::msg::OccupancyGrid>("nav_msgs/OccupancyGrid", p); one<nav_msgs::msg::Path>("nav_msgs/Path", p);
  one<geometry_msgs::msg::PoseStamped>("geometry_msgs/PoseStamped", p); one<geometry_msgs::msg::TwistStamped>("geometry_msgs/TwistStamped", p); one<geometry_msgs::msg::TransformStamped>("geometry_msgs/TransformStamped", p);
  return 0;
}
