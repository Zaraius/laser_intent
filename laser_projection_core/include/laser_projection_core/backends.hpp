#pragma once

#include "laser_projection_core/projector.hpp"
#include <chrono>
#include <cstdint>
#include <string>

namespace laser_projection {

namespace detail {
struct HeliosHighResolutionPoint {
  std::uint16_t x, y, r, g, b;
};
}

class UdpBackend final : public LaserBackend {
public:
  UdpBackend(std::string host, unsigned short port);
  ~UdpBackend() override;
  UdpBackend(const UdpBackend&) = delete;
  UdpBackend& operator=(const UdpBackend&) = delete;
  bool initialize() override;
  bool send_frame(const std::vector<LaserPoint>& points, double scan_rate) override;
  bool blackout() override;
private:
  std::string host_;
  unsigned short port_;
  int socket_{-1};
};

class HeliosBackend final : public LaserBackend {
public:
  // single_mode: the DAC plays each frame once and blanks if no next frame arrives
  // (HELIOS_FLAGS_SINGLE_MODE). Only use with a caller that streams continuously
  // (StreamingBackend); otherwise each frame flashes once and goes dark.
  explicit HeliosBackend(std::string library_path, bool single_mode = false);
  ~HeliosBackend() override;  // blacks out, then closes the DAC
  HeliosBackend(const HeliosBackend&) = delete;
  HeliosBackend& operator=(const HeliosBackend&) = delete;
  bool initialize() override;
  bool send_frame(const std::vector<LaserPoint>& points, double scan_rate) override;
  bool blackout() override;
  // Minimum time between USB re-scans while the DAC is missing (default 1 s).
  void set_reconnect_interval(std::chrono::milliseconds interval) { reconnect_interval_ = interval; }
  bool connected() const { return connected_; }
private:
  bool ensure_connected();
  void check_connection(int error_code);
  std::string library_path_;
  std::uint8_t flags_{0};
  void* library_{nullptr};
  int device_{0};
  using OpenDevices = int (*)();
  using GetStatus = int (*)(unsigned int);
  using WriteFrameHighResolution = int (*)(
      unsigned int, int, std::uint8_t, detail::HeliosHighResolutionPoint*, int);
  using CloseDevices = int (*)();
  using DeviceCommand = int (*)(unsigned int);
  using SetShutter = int (*)(unsigned int, bool);
  OpenDevices open_devices_{nullptr};
  GetStatus get_status_{nullptr};
  bool loaded_{false};     // library loaded and symbols resolved
  bool connected_{false};  // a DAC is open as device 0
  std::chrono::milliseconds reconnect_interval_{1000};
  std::chrono::steady_clock::time_point next_reconnect_{};
  double previous_frame_seconds_{0.0};
  WriteFrameHighResolution write_frame_high_resolution_{nullptr};
  CloseDevices close_devices_{nullptr};
  DeviceCommand stop_{nullptr};
  SetShutter set_shutter_{nullptr};
  DeviceCommand get_is_closed_{nullptr};
};

}  // namespace laser_projection
