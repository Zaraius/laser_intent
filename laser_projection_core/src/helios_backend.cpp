#include "laser_projection_core/backends.hpp"
#include <algorithm>
#include <dlfcn.h>
#include <cstdint>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

namespace laser_projection {

HeliosBackend::HeliosBackend(std::string library_path, bool single_mode)
    : library_path_(std::move(library_path)), flags_(single_mode ? 1u << 1 : 0u) {}

HeliosBackend::~HeliosBackend() {
  if (initialized_) {
    blackout();  // explicit safe state; don't rely on SDK teardown order
    if (close_devices_) close_devices_();
  }
  if (library_) dlclose(library_);
}

template <typename Function>
static Function load_symbol(void* library, const char* name) {
  return reinterpret_cast<Function>(dlsym(library, name));
}

bool HeliosBackend::initialize() {
  if (initialized_) return true;
  if (!library_) library_ = dlopen(library_path_.c_str(), RTLD_NOW);
  if (!library_) {
    std::fprintf(stderr, "[HeliosBackend] dlopen failed: %s\n", dlerror());
    return false;
  }
  // Prefer the USB-only scan: plain OpenDevices also probes the network for DACs.
  open_devices_ = load_symbol<OpenDevices>(library_, "OpenDevicesOnlyUsb");
  if (!open_devices_) open_devices_ = load_symbol<OpenDevices>(library_, "OpenDevices");
  get_status_ = load_symbol<GetStatus>(library_, "GetStatus");
  write_frame_high_resolution_ =
      load_symbol<WriteFrameHighResolution>(library_, "WriteFrameHighResolution");
  close_devices_ = load_symbol<CloseDevices>(library_, "CloseDevices");
  stop_ = load_symbol<DeviceCommand>(library_, "Stop");
  set_shutter_ = load_symbol<SetShutter>(library_, "SetShutter");
  if (!open_devices_ || !get_status_ || !write_frame_high_resolution_) {
    std::fprintf(stderr,
                 "[HeliosBackend] API library must export OpenDevices, GetStatus, "
                 "and WriteFrameHighResolution\n");
    return false;
  }
  if (!stop_ || !set_shutter_)
    std::fprintf(stderr,
                 "[HeliosBackend] Library lacks Stop/SetShutter; blackout falls back "
                 "to sending a black frame\n");
  initialized_ = open_devices_() > 0;
  return initialized_;
}

bool HeliosBackend::send_frame(const std::vector<LaserPoint>& points, double scan_rate) {
  if (!initialized_ || !write_frame_high_resolution_ || points.empty()) {
    std::fprintf(stderr, "[HeliosBackend] Cannot send frame: backend is uninitialized or frame is empty\n");
    return false;
  }
  // Outside these limits the SDK silently resamples the frame instead of failing.
  constexpr double min_pps = 7.0, max_pps = 65535.0;
  constexpr std::size_t max_points = 4095;
  if (!std::isfinite(scan_rate) || scan_rate < min_pps || scan_rate > max_pps) {
    std::fprintf(stderr, "[HeliosBackend] Cannot send frame: scan rate %.3f outside [7, 65535]\n",
                 scan_rate);
    return false;
  }
  if (points.size() > max_points) {
    std::fprintf(stderr,
                 "[HeliosBackend] Cannot send frame: %zu points exceeds the DAC limit of %zu; "
                 "increase point spacing\n", points.size(), max_points);
    return false;
  }
  std::vector<detail::HeliosHighResolutionPoint> frame;
  frame.reserve(points.size());
  for (const auto& point : points) {
    const auto convert = [](double value) {
      return static_cast<std::uint16_t>(std::lround(
          std::clamp((value + 1.0) * 32767.5, 0.0, 65535.0)));
    };
    const auto channel = [blank = point.blank](std::uint8_t value) {
      return static_cast<std::uint16_t>(blank ? 0 : value * 257u);
    };
    frame.push_back({convert(point.x), convert(point.y), channel(point.color.r),
                     channel(point.color.g), channel(point.color.b)});
  }
  if (get_status_) {
    // The DAC only accepts a new frame once the one playing now ends, so wait for
    // the previous frame's duration plus USB slack.
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(100) +
                          std::chrono::duration_cast<std::chrono::milliseconds>(
                              std::chrono::duration<double>(previous_frame_seconds_));
    int status = get_status_(static_cast<unsigned int>(device_));
    int status_errors = 0;
    while (status != 1) {
      if (status < 0 && ++status_errors >= 3) {
        std::fprintf(stderr,
                     "[HeliosBackend] GetStatus failed repeatedly (status %d)\n",
                     status);
        return false;
      }
      if (status >= 0) status_errors = 0;
      if (std::chrono::steady_clock::now() >= deadline) {
        std::fprintf(stderr, "[HeliosBackend] Timed out waiting for device readiness (status %d)\n",
                     status);
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      status = get_status_(static_cast<unsigned int>(device_));
    }
  }
  const int result = write_frame_high_resolution_(
      static_cast<unsigned int>(device_), static_cast<int>(scan_rate), flags_,
      frame.data(), static_cast<int>(frame.size()));
  if (result != 1) {
    std::fprintf(stderr,
                 "[HeliosBackend] WriteFrameHighResolution failed "
                 "(result %d, points %zu, scan rate %.3f)\n",
                 result, frame.size(), scan_rate);
    return false;
  }
  previous_frame_seconds_ = static_cast<double>(frame.size()) / scan_rate;
  return true;
}

bool HeliosBackend::blackout() {
  if (!initialized_) return false;
  if (stop_ && set_shutter_) {
    // Firmware Stop: blanks colours, stops playback, centres XY; it then ignores
    // frames for ~100 ms. The SDK reopens the shutter on the next WriteFrame.
    const int stopped = stop_(static_cast<unsigned int>(device_));
    const int shutter = set_shutter_(static_cast<unsigned int>(device_), false);
    if (stopped == 1 && shutter == 1) return true;
    std::fprintf(stderr, "[HeliosBackend] Stop/SetShutter failed (%d, %d); sending black frame\n",
                 stopped, shutter);
  }
  const std::vector<LaserPoint> black_frame{{0.0, 0.0, {}, true}};
  return send_frame(black_frame, 30000.0);
}

}  // namespace laser_projection
