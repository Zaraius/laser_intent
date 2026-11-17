#pragma once

// Intent indicators: pure functions that turn a path (floor metres, robot frame
// base_link: x forward, y left) into shapes to draw. No ROS, no laser hardware;
// Projector maps the shapes through the calibration and renders them.

#include "laser_projection_core/projector.hpp"
#include <optional>
#include <vector>

namespace laser_projection {

using Polyline = std::vector<Point3D>;

double path_length(const Polyline& path);

// Position and unit direction `distance` metres along the path (clamped to its ends).
struct PathSample { Point2D position; Point2D tangent; };
std::optional<PathSample> sample_at(const Polyline& path, double distance);

// Drops the part of the path behind the robot: starts at the vertex closest to `robot`.
// A stored path keeps its old start as the robot drives along it.
Polyline trim_to_closest(const Polyline& path, Point2D robot = {0.0, 0.0});

// Shifts the path sideways by `offset` (+ = left of travel), mitred at corners.
Polyline offset_polyline(const Polyline& path, double offset);

// Two lines at +-width/2 either side of the path (the robot's swept width);
// width 0 returns the centreline.
std::vector<Polyline> rails(const Polyline& path, double width);

// Signed heading of the path `lookahead` metres ahead, relative to the robot's
// +x axis (radians, + = left, in (-pi, pi]). Empty if the path is shorter than 5 cm.
std::optional<double> heading_ahead(const Polyline& path, double lookahead);

struct TurnArrowStyle {
  double start_x{1.3};   // where the arc starts, straight ahead of the robot (m)
  double radius{0.25};   // arc radius (m)
  double head{0.08};     // arrowhead arm length (m)
};
// Curved arrow starting straight ahead and bending by `turn` radians (+ = left).
// The sweep is |turn| clamped to [45, 180] degrees, so a U-turn looks different
// from a 90 degree turn.
std::vector<Polyline> turn_arrow(double turn, const TurnArrowStyle& style = {});

// A bar across the end of the path ("I will stop here"), `width` metres long.
Polyline stop_line(const Polyline& path, double width);

// Chevrons (">") pointing along the path every `spacing` metres, offset by `phase`
// metres; advancing the phase over time makes them flow in the direction of travel.
std::vector<Polyline> chevrons(const Polyline& path, double spacing, double size,
                               double phase, double max_distance);

}  // namespace laser_projection
