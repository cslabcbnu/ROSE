// SPDX-License-Identifier: Apache-2.0
//
// The import path end to end: tl_talker's messages, but with the payload
// adopted from a dma-buf the "device" filled before ROSE ever saw it. A udmabuf
// over a memfd stands in for the device. The message is borrowed as a loan,
// rose_adopt_dmabuf() imports the buffer into the publisher's band and points
// msg.data at it, and the ordinary publish(std::move(loaned)) references those
// pages - no copy anywhere. tl_listener verifies the bytes.
//
// With --pool=N the device has a ring of N buffers it reuses, the way a V4L2
// driver or a decoder does. A buffer is written into again only after the
// release eventfd rose_adopt_dmabuf armed for it has fired, i.e. after the
// kernel reclaimed the slot: the last subscriber returned it, retention let go
// of it, no device fd holds it. That is the deterministic requeue rule; with a
// TRANSIENT_LOCAL depth of D, buffer i comes back once message i is evicted, so
// the pool must hold more than D buffers or the talker waits.
//
// Needs ROS_DISABLE_LOANED_MESSAGES=0 (rclcpp refuses to loan otherwise) and
// /dev/udmabuf.

#include <dlfcn.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <linux/memfd.h>
#include <linux/udmabuf.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "rcl/publisher.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

using namespace std::chrono_literals;

namespace
{

constexpr uint32_t kPointStep = 16;
constexpr uint32_t kWidth = 196608;                 // 196608 * 16 = 3 MiB
constexpr uint32_t kHeight = 1;

typedef int (* adopt_fn)(const rmw_publisher_t *, void *, void *, int, size_t, int);

sensor_msgs::msg::PointField make_field(const std::string & name, uint32_t offset)
{
  sensor_msgs::msg::PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = sensor_msgs::msg::PointField::FLOAT32;
  f.count = 1;
  return f;
}

// Everything tl_talker sets except data, which the device buffer supplies.
void fill_header(sensor_msgs::msg::PointCloud2 & msg, uint32_t seq)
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
}

// One device-owned buffer: a udmabuf over a memfd, kept mapped so the "device"
// can write the next frame into it, plus the eventfd that says when it may.
struct DeviceBuffer
{
  int dmabuf = -1;
  int release_efd = -1;
  uint8_t * map = nullptr;
  size_t size = 0;
  bool in_flight = false;
};

bool make_device_buffer(DeviceBuffer & b, size_t nbytes)
{
  int ufd = open("/dev/udmabuf", O_RDWR);
  if (ufd < 0) { perror("open /dev/udmabuf"); return false; }
  int mfd = memfd_create("rose_adopt_dev_buf", MFD_ALLOW_SEALING);
  if (mfd < 0) { perror("memfd_create"); return false; }
  if (ftruncate(mfd, (off_t)nbytes) != 0) { perror("ftruncate"); return false; }
  if (fcntl(mfd, F_ADD_SEALS, F_SEAL_SHRINK) != 0) { perror("F_ADD_SEALS"); return false; }
  struct udmabuf_create uc;
  memset(&uc, 0, sizeof(uc));
  uc.memfd = (uint32_t)mfd;
  uc.size = nbytes;
  b.dmabuf = ioctl(ufd, UDMABUF_CREATE, &uc);
  if (b.dmabuf < 0) { perror("UDMABUF_CREATE"); return false; }
  close(ufd);
  close(mfd);   // the dma-buf holds the pages now
  b.map = static_cast<uint8_t *>(
    mmap(nullptr, nbytes, PROT_READ | PROT_WRITE, MAP_SHARED, b.dmabuf, 0));
  if (b.map == MAP_FAILED) { perror("mmap dma-buf"); return false; }
  b.size = nbytes;
  b.release_efd = eventfd(0, EFD_NONBLOCK);
  return b.release_efd >= 0;
}

// The device writes frame `seq` into its buffer.
void device_fill(DeviceBuffer & b, uint32_t seq)
{
  for (size_t i = 0; i < b.size; ++i) {
    b.map[i] = (uint8_t)((i + seq) & 0xFF);
  }
}

// Wait for the kernel to say the buffer is nobody's again.
bool wait_released(DeviceBuffer & b, int ms)
{
  struct pollfd p = { b.release_efd, POLLIN, 0 };
  uint64_t v;
  if (poll(&p, 1, ms) <= 0) { return false; }
  (void)!read(b.release_efd, &v, sizeof(v));
  return true;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  uint32_t count = 8;
  size_t depth = 5;
  size_t pool = 0;      // 0: a fresh buffer per message, never reused
  for (int i = 1; i < argc; ++i) {
    if (strncmp(argv[i], "--count=", 8) == 0) {
      count = (uint32_t)atoi(argv[i] + 8);
    } else if (strncmp(argv[i], "--depth=", 8) == 0) {
      depth = (size_t)atoi(argv[i] + 8);
    } else if (strncmp(argv[i], "--pool=", 7) == 0) {
      pool = (size_t)atoi(argv[i] + 7);
    }
  }

  // rmw_implementation loads the rmw with RTLD_LOCAL, so its symbols are not
  // in the global namespace: take a handle on the already-loaded library
  // (RTLD_NOLOAD: never load a second copy) and look the entry point up there.
  void * rmw_lib = dlopen("librmw_rose_cpp.so", RTLD_NOW | RTLD_NOLOAD);
  auto adopt = rmw_lib ?
    reinterpret_cast<adopt_fn>(dlsym(rmw_lib, "rose_adopt_dmabuf")) : nullptr;
  if (!adopt) {
    printf("[adopt_talker] rose_adopt_dmabuf not available: not running on rmw_rose_cpp\n");
    return 2;
  }

  auto node = rclcpp::Node::make_shared("adopt_talker");
  rclcpp::QoS qos(depth);
  qos.transient_local();
  auto pub = node->create_publisher<sensor_msgs::msg::PointCloud2>("/tl_test", qos);
  if (!pub->can_loan_messages()) {
    printf("[adopt_talker] publisher cannot loan: set ROS_DISABLE_LOANED_MESSAGES=0\n");
    return 2;
  }
  rmw_publisher_t * rmw_pub = rcl_publisher_get_rmw_handle(pub->get_publisher_handle().get());

  const size_t nbytes = (size_t)kPointStep * kWidth * kHeight;
  std::vector<DeviceBuffer> ring(pool);
  for (auto & b : ring) {
    if (!make_device_buffer(b, nbytes)) { return 1; }
  }
  printf("[adopt_talker] TRANSIENT_LOCAL depth=%zu count=%u, payload adopted from a dma-buf%s\n",
    depth, count, pool ? (", device ring of " + std::to_string(pool) + " buffers").c_str() : "");
  fflush(stdout);

  uint32_t seq = 0;
  int failures = 0, reuses = 0;
  rclcpp::TimerBase::SharedPtr timer;
  timer = node->create_wall_timer(100ms, [&]() {
      if (seq >= count) {
        timer->cancel();
        printf("[adopt_talker] done publishing (%d failures, %d buffer reuses after release), holding topic open\n",
          failures, reuses);
        fflush(stdout);
        return;
      }

      DeviceBuffer fresh;
      DeviceBuffer * b = nullptr;
      if (pool) {
        b = &ring[seq % pool];
        if (b->in_flight) {
          // The driver may write here again only once the kernel says the
          // message that used it is gone.
          if (!wait_released(*b, 3000)) {
            printf("[adopt_talker] seq=%u: buffer %zu not released within 3 s\n", seq, seq % pool);
            fflush(stdout);
            failures++;
            seq++;
            return;
          }
          b->in_flight = false;
          reuses++;
        }
      } else {
        if (!make_device_buffer(fresh, nbytes)) { failures++; seq++; return; }
        b = &fresh;
      }
      device_fill(*b, seq);

      auto loaned = pub->borrow_loaned_message();
      auto & msg = loaned.get();
      fill_header(msg, seq);
      if (adopt(rmw_pub, &msg, &msg.data, b->dmabuf, nbytes, b->release_efd) != 0) {
        printf("[adopt_talker] rose_adopt_dmabuf failed: %s\n", strerror(errno));
        fflush(stdout);
        failures++;
        seq++;
        return;           // the loan is returned by its destructor
      }
      b->in_flight = true;
      pub->publish(std::move(loaned));
      printf("[adopt_talker] published seq=%u (data adopted, %zu bytes%s)\n", seq, nbytes,
        pool ? (", buffer " + std::to_string(seq % pool)).c_str() : "");
      fflush(stdout);
      seq++;
      if (!pool) {
        munmap(fresh.map, fresh.size);
        close(fresh.dmabuf);
        close(fresh.release_efd);   // the kernel holds its own references
      }
    });

  rclcpp::spin(node);
  rclcpp::shutdown();
  return failures ? 1 : 0;
}
