#include "parser.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <thread>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Scan = sensor_msgs::msg::LaserScan;

static int connect_lds(const std::string &port) {
  int fd = open(port.c_str(), O_NONBLOCK | O_NOCTTY | O_CLOEXEC | O_RDWR);
  if (fd < 0) return -1;
  termios config{};
  if (flock(fd, LOCK_EX | LOCK_NB) == 0 && tcgetattr(fd, &config) == 0) {
    cfmakeraw(&config);
    config.c_cflag &= ~(CSTOPB | CRTSCTS);
    config.c_cflag |= CLOCAL | CREAD;
    if (cfsetspeed(&config, B230400) == 0 && tcsetattr(fd, TCSANOW, &config) == 0 &&
        tcflush(fd, TCIFLUSH) == 0 && write(fd, "b", 1) == 1) return fd;
  }
  int error = errno;
  close(fd);
  errno = error;
  return -1;
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("hlds_laser_publisher");
  auto log = node->get_logger();
  auto port = node->declare_parameter<std::string>("port", "/dev/ttyUSB0");
  if (const char *pinned = std::getenv("TB3_LDS01_DEVICE")) port = pinned;
  auto pub = node->create_publisher<Scan>("scan", rclcpp::SensorDataQoS());
  Scan scan;
  scan.header.frame_id = node->declare_parameter<std::string>("frame_id", "laser");
  scan.angle_increment = 2.0 * M_PI / 360.0;
  scan.angle_max = 2.0 * M_PI - scan.angle_increment;
  scan.range_min = 0.12f;
  scan.range_max = 3.5f;
  scan.ranges.resize(360);
  scan.intensities.resize(360);
  Parser parser;
  unsigned frames = 0;
  auto report = Clock::now() + 30s;
  while (rclcpp::ok()) {
    int fd = connect_lds(port);
    if (fd < 0) {
      RCLCPP_WARN_THROTTLE(log, *node->get_clock(), 10000,
                           "LDS-01 %s unavailable: %s", port.c_str(), strerror(errno));
      for (int i=0; i<15 && rclcpp::ok(); ++i) std::this_thread::sleep_for(100ms);
      continue;
    }
    RCLCPP_INFO(log, "LDS-01 %s frame=%s", port.c_str(), scan.header.frame_id.c_str());
    parser.reset();
    auto last = Clock::now();
    auto retry = last + 6s;  // Allow motor spin-up on first open.
    auto backoff = 5s;
    RetryBudget retries;
    bool waiting = true, first = true;
    pollfd event{fd, POLLIN, 0};
    while (rclcpp::ok()) {
      const int ready = poll(&event, 1, 50);
      if (ready < 0 && errno == EINTR) continue;
      if (ready < 0 || (event.revents & (POLLERR | POLLHUP | POLLNVAL))) break;
      const auto now = Clock::now();
      if (now >= report) {
        RCLCPP_INFO(log, "totals scans=%u invalid_packets=%u discarded_sweeps=%u",
                    frames, parser.bad, parser.dropped);
        report = now + 30s;
      }
      if (!waiting && now - last > 80ms) {
        parser.reset();
        waiting = true;
        RCLCPP_WARN(log, "LDS-01 serial gap, dropping partial sweep");
      }
      if (!ready) {
        if (now >= retry) {
          if (!retries.take()) {
            RCLCPP_ERROR(log, "LDS-01 silent after three retries, waiting for data or reconnect");
            retry = Clock::time_point::max();
            continue;
          }
          RCLCPP_WARN(log, "No LDS-01 bytes for %.3fs, retry start",
                      std::chrono::duration<double>(now-last).count());
          if (write(fd, "b", 1) != 1) break;
          retry = now + backoff;
          backoff = std::min(20s, backoff*2);
        }
        continue;
      }
      uint8_t bytes[4096];
      const ssize_t size = read(fd, bytes, sizeof(bytes));
      if (size < 0 && (errno == EINTR || errno == EAGAIN)) continue;
      if (size <= 0) break;
      if (waiting) {
        RCLCPP_INFO(log, "LDS-01 bytes after %.3fs, waiting for a full sweep",
                    std::chrono::duration<double>(now-last).count());
        first = true;
      }
      waiting = false;
      last = now;
      retry = last + 2s;
      backoff = 5s;
      for (ssize_t i = 0; i < size; ++i) {
        if (!parser.push(bytes[i])) continue;
        retries.recovered();
        for (unsigned j = 0; j < 360; ++j) {
          scan.ranges[j] = parser.range_mm[j] / 1000.f;
          scan.intensities[j] = parser.intensity[j];
        }
        scan.scan_time = 60.f / parser.rpm();
        scan.time_increment = scan.scan_time / 360.f;
        scan.header.stamp = node->now();
        if (!rclcpp::ok()) break;
        pub->publish(scan);
        ++frames;
        if (first) RCLCPP_INFO(log, "Complete sweep at %.1f RPM", parser.rpm());
        first = false;
      }
    }
    if (!rclcpp::ok()) {
      if (write(fd, "e", 1) != 1) RCLCPP_WARN(log, "LDS-01 stop write failed");
    }
    else RCLCPP_WARN(log, "LDS-01 disconnected, reopening pinned port");
    close(fd);
  }
  rclcpp::shutdown();
}
