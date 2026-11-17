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
  double start_x{1.0};   // where the arc starts, ahead of the robot (m)
  double radius{0.375};  // arc radius (m)
  double head{0.12};     // arrowhead arm length (m)
};
// Curved arrow bending by `turn` radians: + = left / counter-clockwise (curls left),
// - = right / clockwise (curls right). The sweep is |turn| clamped to [45, 180]
// degrees, so a U-turn looks different from a 90 degree turn. The arrow is centred
// sideways on the robot's centreline so even a U-turn fits the narrow near field.
std::vector<Polyline> turn_arrow(double turn, const TurnArrowStyle& style = {});

// Robot velocity command (base_link): forward m/s and yaw rate rad/s (+ = left / CCW).
struct VelocityCommand { double linear{}; double angular{}; };

// The turn to show (radians, + = left/CCW). Normally the path heading ahead, but the
// path cannot tell the direction when the robot rotates in place or the path points
// behind it (near +-180 deg its sign flips arbitrarily), so then the sign of the
// commanded yaw rate is used; with no command, `previous_turn`'s sign is kept.
double resolve_turn(std::optional<double> path_turn, std::optional<VelocityCommand> command,
                    double previous_turn);

// A bar across the end of the path ("I will stop here"), `width` metres long.
Polyline stop_line(const Polyline& path, double width);

// Chevrons (">") pointing along the path every `spacing` metres, offset by `phase`
// metres; advancing the phase over time makes them flow in the direction of travel.
std::vector<Polyline> chevrons(const Polyline& path, double spacing, double size,
                               double phase, double max_distance);

}  // namespace laser_projection
