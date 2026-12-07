#pragma once

#include <memory>
#include <optional>
#include <array>
#include <utility>
#include <vector>

namespace laser_projection {

struct Point2D { double x{}; double y{}; };
struct Point3D { double x{}; double y{}; double z{}; };
struct Color { unsigned char r{}; unsigned char g{}; unsigned char b{}; };
struct LaserPoint {
  double x{}; double y{}; Color color{}; bool blank{};
};
class LaserBackend {
public:
  virtual ~LaserBackend() = default;
  virtual bool initialize() = 0;
  virtual bool send_frame(const std::vector<LaserPoint>& points, double scan_rate) = 0;
  virtual bool blackout() = 0;
};

struct CalibrationPoint2D {
  Point2D surface;
  Point2D mirror;
};

class Calibration2D {
public:
  void fit(const std::vector<CalibrationPoint2D>& correspondences);
  std::optional<Point2D> map(Point2D surface) const;
  bool contains(Point2D mirror) const;
  std::optional<std::pair<Point3D, Point3D>> clip_surface_segment(
      Point3D start, Point3D end) const;
  std::optional<std::pair<Point3D, Point3D>> clip_segment(
      Point3D start, Point3D end) const;
  bool fitted() const { return fitted_; }
private:
  std::array<double, 9> homography_{};
  std::array<Point2D, 4> surface_corners_{};
  Point2D mirror_min_{};
  Point2D mirror_max_{};
  double surface_winding_{};
  bool fitted_{false};
};

// How colour/brightness reaches the laser.
//   Analog: channel values are scaled by brightness and sent as-is
//           (for analog-modulated drivers).
//   Pwm:    every lit point is sent fully on (255) or off (0) per channel; the share of
//           points that are on equals channel/255 * brightness. For TTL (on/off) drivers,
//           which ignore intermediate levels.
enum class ColorModulation { Analog, Pwm };

struct Modulation {
  ColorModulation mode{ColorModulation::Analog};
  double brightness{1.0};  // 0.0 .. 1.0
  int pwm_run_length{1};   // >1 switches in runs of N points, for drivers too slow for 1-point pulses
};

// Applies `modulation` to a frame in place; blank points are left untouched.
// Pwm uses per-channel error diffusion so on-points are spread as evenly as possible
// (0.5 -> on, off, on, off). It restarts every frame, so a repeated frame shows a
// stable pattern.
void modulate_frame(std::vector<LaserPoint>& frame, const Modulation& modulation);

struct PathOptions {
  Color color{0, 255, 0};
  double point_spacing{0.05};
  bool arrows{false};
  double robot_width{0.0};
};

class Projector {
public:
  // Path drawing needs a fitted surface calibration; raw frames do not.
  explicit Projector(std::shared_ptr<LaserBackend> backend,
                     Calibration2D surface_calibration = {});
  bool initialize();
  bool blackout();
  bool has_surface_calibration() const { return surface_calibration_.fitted(); }
  // Path points are floor coordinates (metres) in the calibration's frame; z is ignored.
  bool show_path(const std::vector<Point3D>& path, PathOptions options = {},
                 double scan_rate = 30000.0);
  bool show_paths(const std::vector<std::vector<Point3D>>& paths,
                  PathOptions options = {}, double scan_rate = 30000.0);
  // Bypasses surface projection and calibration; x/y must be in [-1, 1].
  bool show_raw_frame(const std::vector<LaserPoint>& points, Color color, double scan_rate = 15000.0);
  // Sends raw points with their individual colors; x/y must be in [-1, 1].
  bool show_raw_frame(const std::vector<LaserPoint>& points, double scan_rate = 15000.0);
  // Brightness/PWM applied to every frame sent from now on (paths, SVG, raw frames).
  void set_modulation(Modulation modulation) { modulation_ = modulation; }
  const Modulation& modulation() const { return modulation_; }
  // Re-sends the current frame with the current modulation (e.g. after a brightness
  // change). Returns false if nothing is being shown.
  bool resend(double scan_rate);
  // The frame as drawn, before brightness/PWM modulation.
  const std::vector<LaserPoint>& last_frame() const { return last_frame_; }
private:
  bool send_or_blackout(double scan_rate);
  std::shared_ptr<LaserBackend> backend_;
  Calibration2D surface_calibration_;
  std::vector<LaserPoint> last_frame_;
  Modulation modulation_;
};

}  // namespace laser_projection
