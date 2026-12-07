#include "laser_projection_core/backends.hpp"
#include "laser_projection_core/indicators.hpp"
#include "laser_projection_core/projector.hpp"
#include "laser_projection_core/streaming_backend.hpp"
#include "laser_projection_core/svg.hpp"
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cmath>
#include <cstdio>
#include <exception>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <string>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <stdexcept>
#include <utility>
#include <vector>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>

class LaserProjectionNode final : public rclcpp::Node {
public:
  LaserProjectionNode() : Node("laser_projection_node"), tf_buffer_(get_clock()),
                          tf_listener_(tf_buffer_) {
    path_topic_ = declare_parameter("path_topic", std::string("/plan"));
    projection_frame_ = declare_parameter("projection_frame", std::string("base_link"));
    const auto color_channel = [this](const char* name, int default_value) {
      const auto value = declare_parameter(name, default_value);
      if (value < 0 || value > 255)
        throw std::invalid_argument(std::string(name) + " must be in [0, 255]");
      return static_cast<int>(value);
    };
    color_r_ = color_channel("color_r", 0);
    color_g_ = color_channel("color_g", 255);
    color_b_ = color_channel("color_b", 0);
    color_topic_ = declare_parameter("color_topic", std::string("/laser_color"));
    // Brightness for TTL (on/off) laser drivers: pwm sends each lit point fully on or
    // off and sets brightness by the share of on-points; analog scales the colour values.
    const auto modulation_mode = declare_parameter("color_modulation", std::string("pwm"));
    if (modulation_mode != "pwm" && modulation_mode != "analog")
      throw std::invalid_argument("color_modulation must be pwm or analog");
    modulation_.mode = modulation_mode == "pwm" ? laser_projection::ColorModulation::Pwm
                                                : laser_projection::ColorModulation::Analog;
    modulation_.brightness = declare_number("brightness", 1.0);
    if (!(modulation_.brightness >= 0.0 && modulation_.brightness <= 1.0))
      throw std::invalid_argument("brightness must be in [0, 1]");
    const auto run_length = declare_parameter("pwm_run_length", 1);
    if (run_length < 1 || run_length > 1000)
      throw std::invalid_argument("pwm_run_length must be in [1, 1000]");
    modulation_.pwm_run_length = static_cast<int>(run_length);
    brightness_topic_ = declare_parameter("brightness_topic", std::string("/laser_brightness"));
    point_spacing_ = declare_number("point_spacing", 0.05);
    if (!std::isfinite(point_spacing_) || point_spacing_ <= 0.0)
      throw std::invalid_argument("point_spacing must be finite and positive");
    robot_width_ = declare_number("robot_width", 0.0);
    if (!std::isfinite(robot_width_) || robot_width_ < 0.0)
      throw std::invalid_argument("robot_width must be finite and non-negative");
    declare_parameter("svg_bottom_left_x", -1.0);
    declare_parameter("svg_bottom_left_y", -1.0);
    declare_parameter("svg_top_right_x", 1.0);
    declare_parameter("svg_top_right_y", 1.0);
    declare_parameter("svg_scale_x", 1.0);
    declare_parameter("svg_scale_y", 1.0);
    declare_parameter("svg_rotation_degrees", 0.0);
    declare_parameter("svg_hatch_spacing", 0.1);
    declare_parameter("svg_point_spacing", 0.05);
    declare_parameter("svg_max_points", 500000);
    arrows_ = declare_parameter("arrows", false);
    // Experimental intent indicators (shapes in base_link metres; see indicators.hpp).
    path_style_ = declare_parameter("path_style", std::string("rails"));
    if (path_style_ != "rails" && path_style_ != "chevrons" && path_style_ != "none")
      throw std::invalid_argument("path_style must be rails, chevrons or none");
    turn_arrow_ = declare_parameter("turn_arrow", false);
    turn_lookahead_ = declare_number("turn_lookahead", 1.0);
    turn_threshold_ = declare_number("turn_threshold_deg", 30.0) * M_PI / 180.0;
    turn_style_.start_x = declare_number("turn_arrow_x", turn_style_.start_x);
    turn_style_.radius = declare_number("turn_arrow_radius", turn_style_.radius);
    stop_line_ = declare_parameter("stop_line", false);
    stop_line_range_ = declare_number("stop_line_range", 2.5);
    chevron_spacing_ = declare_number("chevron_spacing", 0.35);
    chevron_size_ = declare_number("chevron_size", 0.18);
    chevron_speed_ = declare_number("chevron_speed", 0.4);
    if (!(turn_lookahead_ > 0.0) || !(turn_threshold_ > 0.0) || !(turn_style_.radius > 0.0) ||
        !(chevron_spacing_ > 0.0) || !(chevron_size_ > 0.0))
      throw std::invalid_argument("indicator sizes, turn_lookahead and turn_threshold_deg must be positive");
    scan_rate_ = declare_number("scan_rate", 20000.0);
    // Upper bound for your galvo; the Wonsong 20k is rated ~20 kpps at the ILDA 8 deg test.
    const double max_scan_rate = declare_number("max_scan_rate", 30000.0);
    if (!std::isfinite(scan_rate_) || scan_rate_ <= 0.0 || scan_rate_ > max_scan_rate)
      throw std::invalid_argument("scan_rate must be positive and <= max_scan_rate");
    backend_name_ = declare_parameter("backend", std::string("udp"));
    // 0 = draw each /plan once, transformed at its own stamp (original behaviour).
    // >0 = re-draw the latest path at this rate with the latest TF, so the drawing
    // stays put on the floor while the robot moves.
    render_rate_hz_ = declare_number("render_rate_hz", 0.0);
    if (!std::isfinite(render_rate_hz_) || render_rate_hz_ < 0.0 || render_rate_hz_ > 100.0)
      throw std::invalid_argument("render_rate_hz must be in [0, 100]");
    path_timeout_ = declare_number("path_timeout", 3.0);
    tf_max_age_ = declare_number("tf_max_age", 0.5);
    if (!(path_timeout_ > 0.0) || !(tf_max_age_ > 0.0))
      throw std::invalid_argument("path_timeout and tf_max_age must be positive");
    const auto corner_values = declare_parameter<std::vector<double>>(
        "calibration_surface_corners", std::vector<double>{});
    const auto mirror_bounds = declare_parameter<std::vector<double>>(
        "calibration_mirror_bounds", std::vector<double>{-1.0, -1.0, 1.0, 1.0});
    if (mirror_bounds.size() != 4 ||
        !std::all_of(mirror_bounds.begin(), mirror_bounds.end(), [](double value) {
          return std::isfinite(value) && value >= -1.0 && value <= 1.0;
        }) || mirror_bounds[0] >= mirror_bounds[2] ||
        mirror_bounds[1] >= mirror_bounds[3])
      throw std::invalid_argument(
          "calibration_mirror_bounds must be [min_x,min_y,max_x,max_y] "
          "with finite, increasing coordinates in [-1,1]");
    laser_projection::Calibration2D surface_calibration;
    if (!corner_values.empty()) {
      if (corner_values.size() != 8)
        throw std::invalid_argument(
            "calibration_surface_corners must contain four ordered x,y pairs");
      const std::vector<laser_projection::Point2D> mirror_corners{
          {mirror_bounds[0], mirror_bounds[1]},
          {mirror_bounds[2], mirror_bounds[1]},
          {mirror_bounds[2], mirror_bounds[3]},
          {mirror_bounds[0], mirror_bounds[3]}};
      std::vector<laser_projection::CalibrationPoint2D> correspondences;
      correspondences.reserve(4);
      for (std::size_t i = 0; i < 4; ++i)
        correspondences.push_back({{corner_values[2 * i], corner_values[2 * i + 1]},
                                   mirror_corners[i]});
      surface_calibration.fit(correspondences);
      RCLCPP_INFO(get_logger(),
                  "Using four-corner calibration in projection frame '%s'",
                  projection_frame_.c_str());
    } else {
      RCLCPP_WARN(get_logger(),
                  "No calibration_surface_corners set: path projection is disabled; "
                  "only 'raw', 'svg' and 'clear' commands will draw. Load "
                  "calibration.yaml with --params-file.");
    }
    // stream_frames: a background thread re-sends the current frame and blanks if it
    // is not refreshed; Helios then plays each frame once, so the DAC also goes dark
    // by itself if this process dies. Needs render_rate_hz > 0 to refresh frames.
    const bool stream_frames = declare_parameter("stream_frames", false);
    if (stream_frames && !continuous())
      throw std::invalid_argument("stream_frames:=true requires render_rate_hz > 0");
    std::shared_ptr<laser_projection::LaserBackend> backend;
    if (backend_name_ == "helios")
      backend = std::make_shared<laser_projection::HeliosBackend>(
          declare_parameter("helios_library", std::string("libHeliosDacAPI.so")),
          stream_frames);
    else
      backend = std::make_shared<laser_projection::UdpBackend>(
          declare_parameter("udp_host", std::string("127.0.0.1")),
          declare_parameter("udp_port", 2345));
    if (stream_frames) {
      // A frame stays valid for 3 render periods (min 100 ms) without a refresh.
      const auto hold = std::chrono::milliseconds(
          std::max(100, static_cast<int>(3000.0 / render_rate_hz_)));
      streaming_ = std::make_shared<laser_projection::StreamingBackend>(backend, hold);
      backend = streaming_;
      RCLCPP_INFO(get_logger(), "Streaming frames (hold %ld ms)%s",
                  static_cast<long>(hold.count()),
                  backend_name_ == "helios" ? " with Helios single-play mode" : "");
    }
    projector_ = std::make_unique<laser_projection::Projector>(
        backend, std::move(surface_calibration));
    projector_->set_modulation(modulation_);
    RCLCPP_INFO(get_logger(), "Color modulation %s, brightness %.2f, pwm_run_length %d",
                modulation_mode.c_str(), modulation_.brightness, modulation_.pwm_run_length);
    if (!projector_->initialize()) {
      RCLCPP_ERROR(get_logger(), "Laser backend failed to initialize");
    } else {
      RCLCPP_INFO(get_logger(), "Laser backend initialized (%s)", backend_name_.c_str());
    }
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
        path_topic_, rclcpp::QoS(1),
        [this](const nav_msgs::msg::Path::SharedPtr message) {
          last_path_received_ = std::chrono::steady_clock::now();
          last_path_ = message;
          raw_active_ = false;
          render_path(*message, continuous());
        });
    color_sub_ = create_subscription<std_msgs::msg::ColorRGBA>(
        color_topic_, rclcpp::QoS(10),
        [this](const std_msgs::msg::ColorRGBA::SharedPtr message) {
          if (!std::isfinite(message->r) || !std::isfinite(message->g) ||
              !std::isfinite(message->b)) {
            RCLCPP_WARN(get_logger(), "Ignoring non-finite laser color");
            return;
          }
          color_r_ = static_cast<int>(std::clamp(message->r, 0.0f, 1.0f) * 255.0f);
          color_g_ = static_cast<int>(std::clamp(message->g, 0.0f, 1.0f) * 255.0f);
          color_b_ = static_cast<int>(std::clamp(message->b, 0.0f, 1.0f) * 255.0f);
          if (last_path_ && !continuous()) render_path(*last_path_, false);
        });
    brightness_sub_ = create_subscription<std_msgs::msg::Float32>(
        brightness_topic_, rclcpp::QoS(10),
        [this](const std_msgs::msg::Float32::SharedPtr message) {
          if (!std::isfinite(message->data)) {
            RCLCPP_WARN(get_logger(), "Ignoring non-finite laser brightness");
            return;
          }
          modulation_.brightness = std::clamp(static_cast<double>(message->data), 0.0, 1.0);
          projector_->set_modulation(modulation_);
          // Re-send whatever is showing (path, SVG or raw frame) at the new brightness.
          projector_->resend(scan_rate_);
        });
    // The velocity actually sent to the base: its yaw rate tells which way the robot
    // will rotate when the path alone cannot (turning on the spot, goal behind).
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        declare_parameter("cmd_vel_topic", std::string("/cmd_vel")), rclcpp::QoS(1),
        [this](const geometry_msgs::msg::Twist::SharedPtr message) {
          last_command_ = laser_projection::VelocityCommand{message->linear.x, message->angular.z};
          last_command_received_ = std::chrono::steady_clock::now();
        });
    command_sub_ = create_subscription<std_msgs::msg::String>(
        "/laser_command", rclcpp::QoS(10),
        std::bind(&LaserProjectionNode::command_callback, this, std::placeholders::_1));
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("~/debug_path", 10);
    if (continuous())
      render_timer_ = create_wall_timer(
          std::chrono::duration<double>(1.0 / render_rate_hz_), [this]() {
            if (last_path_ && path_is_fresh())
              render_path(*last_path_, true);
            else if (raw_active_ && streaming_)
              streaming_->keep_alive();  // raw/svg drawings stay up until the clear command
          });
    path_timeout_timer_ = create_wall_timer(std::chrono::milliseconds(250), [this]() {
      if (!last_path_ || path_is_fresh()) return;
      if (!projector_->blackout()) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                              "Failed to send stale-path blackout; will retry");
        return;
      }
      last_path_.reset();
      RCLCPP_INFO(get_logger(), "No path received for %.1f s; laser blacked out", path_timeout_);
    });
  }

private:
  // Accepts both `-p name:=30` (integer) and `-p name:=30.0` (double); plain
  // declare_parameter<double> rejects the integer form.
  double declare_number(const std::string& name, double default_value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    const auto value =
        declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor);
    if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
      return static_cast<double>(value.get<std::int64_t>());
    if (value.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE)
      throw std::invalid_argument("parameter '" + name + "' must be a number");
    return value.get<double>();
  }

  // ponytail: accept a tiny literal command grammar until Nav2 paths drive shapes.
  void command_callback(const std_msgs::msg::String::SharedPtr message) {
    std::istringstream command(message->data);
    std::string action;
    command >> action;
    if (action == "svg") {
      std::string svg_path;
      std::getline(command >> std::ws, svg_path);
      if (svg_path.size() >= 2 &&
          ((svg_path.front() == '"' && svg_path.back() == '"') ||
           (svg_path.front() == '\'' && svg_path.back() == '\'')))
        svg_path = svg_path.substr(1, svg_path.size() - 2);
      if (svg_path.empty()) {
        RCLCPP_WARN(get_logger(), "Usage: svg <path-to-file.svg>");
        return;
      }

      laser_projection::SvgRenderOptions options;
      options.bottom_left = {
          get_parameter("svg_bottom_left_x").as_double(),
          get_parameter("svg_bottom_left_y").as_double()};
      options.top_right = {
          get_parameter("svg_top_right_x").as_double(),
          get_parameter("svg_top_right_y").as_double()};
      options.scale_x = get_parameter("svg_scale_x").as_double();
      options.scale_y = get_parameter("svg_scale_y").as_double();
      options.rotation_degrees =
          get_parameter("svg_rotation_degrees").as_double();
      options.hatch_spacing =
          get_parameter("svg_hatch_spacing").as_double();
      options.point_spacing =
          get_parameter("svg_point_spacing").as_double();
      const auto max_points = get_parameter("svg_max_points").as_int();
      if (max_points < 2) {
        RCLCPP_ERROR(get_logger(), "svg_max_points must be at least 2");
        return;
      }
      options.max_points = static_cast<std::size_t>(max_points);

      try {
        auto rendered = laser_projection::render_svg_file(svg_path, options);
        for (const auto& warning : rendered.warnings)
          RCLCPP_WARN(get_logger(), "SVG %s: %s", svg_path.c_str(), warning.c_str());
        last_path_.reset();
        raw_active_ = false;
        if (!projector_->show_raw_frame(rendered.points, scan_rate_)) {
          RCLCPP_ERROR(get_logger(),
                       "Failed to send SVG '%s'; check backend initialization, frame size, and device readiness",
                       svg_path.c_str());
          return;
        }
        raw_active_ = true;
        RCLCPP_INFO(get_logger(), "Displayed SVG '%s' (%zu laser points)",
                    svg_path.c_str(), rendered.points.size());
      } catch (const std::exception& error) {
        RCLCPP_ERROR(get_logger(), "Could not render SVG '%s': %s",
                     svg_path.c_str(), error.what());
      }
      return;
    }
    if (action == "clear") {
      std::string extra;
      if (command >> extra) {
        RCLCPP_WARN(get_logger(), "Usage: clear");
        return;
      }
      last_path_.reset();
      raw_active_ = false;
      if (!projector_->blackout())
        RCLCPP_ERROR(get_logger(), "Backend failed to black out");
      return;
    }
    if (action == "raw") {
      double x, y;
      std::string extra;
      if (!(command >> x >> y) || (command >> extra)) {
        RCLCPP_WARN(get_logger(), "Usage: raw <x> <y>, with each coordinate in [-1, 1]");
        return;
      }
      if (!std::isfinite(x) || !std::isfinite(y) ||
          x < -1.0 || x > 1.0 || y < -1.0 || y > 1.0) {
        RCLCPP_WARN(get_logger(), "Raw mirror coordinates must be finite and in [-1, 1]");
        return;
      }
      last_path_.reset();
      std::vector<laser_projection::LaserPoint> points(9, {x, y, {}, false});
      points.front().blank = true;
      points.back().blank = true;
      const laser_projection::Color color{static_cast<unsigned char>(color_r_),
                                           static_cast<unsigned char>(color_g_),
                                           static_cast<unsigned char>(color_b_)};
      raw_active_ = projector_->show_raw_frame(points, color, scan_rate_);
      if (!raw_active_) {
        RCLCPP_ERROR(get_logger(),
                     "Backend failed to send raw mirror frame; check backend initialization and device readiness");
      }
      return;
    }
    RCLCPP_WARN(get_logger(), "Use 'raw <x> <y>', 'svg <path>', or 'clear'");
  }

  bool continuous() const { return render_rate_hz_ > 0.0; }

  bool path_is_fresh() const {
    return std::chrono::steady_clock::now() - last_path_received_ <
           std::chrono::duration<double>(path_timeout_);
  }

  void blackout_with_warning(const std::string& reason) {
    projector_->blackout();
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Laser blacked out: %s",
                         reason.c_str());
  }

  // Transforms the path into projection_frame with ONE transform and draws it.
  // use_latest_tf: latest robot pose (continuous mode) vs. the path's own stamp.
  // Every failure ends in blackout so an outdated frame is never left playing.
  void render_path(const nav_msgs::msg::Path& message, bool use_latest_tf) {
    if (!projector_->has_surface_calibration())
      return blackout_with_warning("path ignored, no calibration_surface_corners loaded");
    const auto& frame = message.header.frame_id;
    const bool mixed_frames = std::any_of(
        message.poses.begin(), message.poses.end(), [&frame](const auto& pose) {
          return !pose.header.frame_id.empty() && pose.header.frame_id != frame;
        });
    if (frame.empty() || mixed_frames)
      return blackout_with_warning("path has empty or mixed frame_ids");
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = use_latest_tf
          ? tf_buffer_.lookupTransform(projection_frame_, frame, tf2::TimePointZero)
          : tf_buffer_.lookupTransform(projection_frame_, frame,
                                       tf2_ros::fromMsg(message.header.stamp),
                                       tf2::durationFromSec(0.05));
    } catch (const tf2::TransformException& error) {
      return blackout_with_warning(std::string("TF lookup failed: ") + error.what());
    }
    // A stamp of 0 means a purely static chain (e.g. path already in base_link).
    const rclcpp::Time tf_stamp(transform.header.stamp, get_clock()->get_clock_type());
    if (use_latest_tf && tf_stamp.nanoseconds() != 0 &&
        (now() - tf_stamp).seconds() > tf_max_age_)
      return blackout_with_warning("latest TF " + projection_frame_ + "<-" + frame +
                                   " is older than tf_max_age");

    std::vector<laser_projection::Point3D> path;
    path.reserve(message.poses.size());
    for (const auto& pose : message.poses) {
      geometry_msgs::msg::Point point;
      tf2::doTransform(pose.pose.position, point, transform);
      path.push_back({point.x, point.y, point.z});
    }
    const auto shapes = build_indicators(laser_projection::trim_to_closest(path));
    laser_projection::PathOptions options;
    options.color = {static_cast<unsigned char>(color_r_),
                     static_cast<unsigned char>(color_g_),
                     static_cast<unsigned char>(color_b_)};
    options.point_spacing = point_spacing_;
    options.arrows = arrows_;
    options.robot_width = 0.0;  // rails are already part of `shapes`
    if (!projector_->show_paths(shapes, options, scan_rate_))
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Path of %zu poses not drawn (outside calibrated area, or "
                           "backend error); laser blacked out", path.size());

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = projection_frame_;
    marker.header.stamp = now();
    marker.ns = "laser_projection";
    // What the laser is asked to draw, before clipping to the calibrated area.
    marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.02;
    marker.color.g = 1.0;
    marker.color.a = 1.0;
    for (const auto& shape : shapes)
      for (std::size_t i = 1; i < shape.size(); ++i)
        for (const auto& point : {shape[i - 1], shape[i]})
          marker.points.push_back(geometry_msgs::msg::Point().set__x(point.x).set__y(point.y));
    marker_pub_->publish(marker);
  }

  // Path (already trimmed to start at the robot) -> shapes in base_link metres.
  std::vector<laser_projection::Polyline> build_indicators(
      const laser_projection::Polyline& path) {
    std::vector<laser_projection::Polyline> shapes;
    if (path_style_ == "rails") {
      shapes = laser_projection::rails(path, robot_width_);
    } else if (path_style_ == "chevrons") {
      const double t = std::chrono::duration<double>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
      shapes = laser_projection::chevrons(path, chevron_spacing_, chevron_size_,
                                          std::fmod(t * chevron_speed_, chevron_spacing_), 3.0);
    }
    if (turn_arrow_) {
      // Hysteresis: appear above the threshold, disappear below 60% of it (no flicker).
      std::optional<laser_projection::VelocityCommand> command;
      if (std::chrono::steady_clock::now() - last_command_received_ < std::chrono::milliseconds(500))
        command = last_command_;
      const double turn = laser_projection::resolve_turn(
          laser_projection::heading_ahead(path, turn_lookahead_), command, last_turn_);
      if (turn != 0.0) last_turn_ = turn;
      // Once cmd_vel is known to exist, the arrow only shows while the robot is being
      // driven, so it disappears when the robot stops (not at path_timeout). Without
      // any cmd_vel (bench test with a hand-published /plan) the path alone decides.
      const bool moving = command && (std::abs(command->linear) > 0.01 ||
                                      std::abs(command->angular) > 0.05);
      const bool have_cmd_vel = last_command_received_ != std::chrono::steady_clock::time_point{};
      turn_shown_ = (moving || !have_cmd_vel) &&
                    std::abs(turn) > (turn_shown_ ? 0.6 : 1.0) * turn_threshold_;
      if (turn_shown_)
        for (auto& shape : laser_projection::turn_arrow(turn, turn_style_))
          shapes.push_back(std::move(shape));
    }
    if (stop_line_ && path.size() > 1 && laser_projection::path_length(path) <= stop_line_range_)
      shapes.push_back(laser_projection::stop_line(path, std::max(robot_width_, 0.3)));
    return shapes;
  }

  std::string path_topic_;
  std::string projection_frame_;
  std::string color_topic_;
  std::string brightness_topic_;
  laser_projection::Modulation modulation_;
  std::string backend_name_;
  int color_r_{};
  int color_g_{};
  int color_b_{};
  double scan_rate_{20000.0};
  double point_spacing_{0.05};
  double robot_width_{};
  bool arrows_{false};
  std::string path_style_{"rails"};
  bool turn_arrow_{false};
  bool turn_shown_{false};
  double last_turn_{0.0};
  laser_projection::VelocityCommand last_command_;
  std::chrono::steady_clock::time_point last_command_received_{};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  double turn_lookahead_{1.0};
  double turn_threshold_{0.5};
  laser_projection::TurnArrowStyle turn_style_;
  bool stop_line_{false};
  double stop_line_range_{2.5};
  double chevron_spacing_{0.35};
  double chevron_size_{0.15};
  double chevron_speed_{0.4};
  double render_rate_hz_{};
  double path_timeout_{3.0};
  double tf_max_age_{0.5};
  bool raw_active_{false};
  std::shared_ptr<laser_projection::StreamingBackend> streaming_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<laser_projection::Projector> projector_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<std_msgs::msg::ColorRGBA>::SharedPtr color_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr brightness_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::TimerBase::SharedPtr path_timeout_timer_;
  rclcpp::TimerBase::SharedPtr render_timer_;
  nav_msgs::msg::Path::SharedPtr last_path_;
  std::chrono::steady_clock::time_point last_path_received_{};
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    // The node (and its laser backend) is destroyed before shutdown, also when an
    // exception escapes, so the backend destructor always blacks out the DAC.
    rclcpp::spin(std::make_shared<LaserProjectionNode>());
  } catch (const std::exception& error) {
    std::fprintf(stderr, "laser_projection_node: %s\n", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
