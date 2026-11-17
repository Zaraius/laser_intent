#include "laser_projection_core/indicators.hpp"
#include <algorithm>
#include <cmath>

namespace laser_projection {
namespace {

constexpr double kPi = 3.14159265358979323846;

Point2D direction(const Point3D& a, const Point3D& b) {
  const double length = std::hypot(b.x - a.x, b.y - a.y);
  if (length < 1e-12) return {0.0, 0.0};
  return {(b.x - a.x) / length, (b.y - a.y) / length};
}

// Arrowhead: two short arms ending at `tip`, opening backwards from `heading`.
std::vector<Polyline> arrow_head(Point2D tip, Point2D heading, double size) {
  const Point2D normal{-heading.y, heading.x};
  const double back = size * std::cos(kPi / 6), side = size * std::sin(kPi / 6);
  const Point3D left{tip.x - back * heading.x + side * normal.x,
                     tip.y - back * heading.y + side * normal.y, 0.0};
  const Point3D right{tip.x - back * heading.x - side * normal.x,
                      tip.y - back * heading.y - side * normal.y, 0.0};
  return {{left, {tip.x, tip.y, 0.0}, right}};
}

}  // namespace

double path_length(const Polyline& path) {
  double length = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i)
    length += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
  return length;
}

std::optional<PathSample> sample_at(const Polyline& path, double distance) {
  if (path.size() < 2) return std::nullopt;
  double travelled = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double segment = std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
    if (segment < 1e-12) continue;
    if (travelled + segment >= distance || i + 1 == path.size()) {
      const double t = std::clamp((distance - travelled) / segment, 0.0, 1.0);
      return PathSample{{path[i - 1].x + t * (path[i].x - path[i - 1].x),
                         path[i - 1].y + t * (path[i].y - path[i - 1].y)},
                        direction(path[i - 1], path[i])};
    }
    travelled += segment;
  }
  return std::nullopt;  // all points identical
}

Polyline trim_to_closest(const Polyline& path, Point2D robot) {
  if (path.empty()) return path;
  const auto closest = std::min_element(path.begin(), path.end(), [&](const auto& a, const auto& b) {
    return std::hypot(a.x - robot.x, a.y - robot.y) < std::hypot(b.x - robot.x, b.y - robot.y);
  });
  return Polyline(closest, path.end());
}

Polyline offset_polyline(const Polyline& path, double offset) {
  if (path.size() < 2 || offset == 0.0) return path;
  Polyline result;
  result.reserve(path.size());
  const double max_miter = std::abs(offset) * 4.0;
  for (std::size_t i = 0; i < path.size(); ++i) {
    // Nearest non-degenerate segment directions before and after vertex i.
    std::optional<Point2D> previous, next;
    for (std::size_t j = i; j > 0 && !previous; --j) {
      const auto d = direction(path[j - 1], path[j]);
      if (d.x != 0.0 || d.y != 0.0) previous = d;
    }
    for (std::size_t j = i; j + 1 < path.size() && !next; ++j) {
      const auto d = direction(path[j], path[j + 1]);
      if (d.x != 0.0 || d.y != 0.0) next = d;
    }
    if (!previous && !next) {
      result.push_back(path[i]);
      continue;
    }
    const Point2D sum = previous && next ? Point2D{previous->x + next->x, previous->y + next->y}
                                         : (previous ? *previous : *next);
    const double sum_length = std::hypot(sum.x, sum.y);
    if (sum_length <= 1e-12) {  // U-turn at this vertex: offset along the next segment
      const auto& d = next ? *next : *previous;
      result.push_back({path[i].x - offset * d.y, path[i].y + offset * d.x, path[i].z});
      continue;
    }
    const Point2D normal{-sum.y / sum_length, sum.x / sum_length};
    double scale = offset;
    if (previous && next) {  // mitre: keep the offset distance to both segments
      const double cosine = normal.x * -next->y + normal.y * next->x;
      if (std::abs(cosine) > 1e-6) scale = std::clamp(offset / cosine, -max_miter, max_miter);
    }
    result.push_back({path[i].x + normal.x * scale, path[i].y + normal.y * scale, path[i].z});
  }
  return result;
}

std::vector<Polyline> rails(const Polyline& path, double width) {
  if (width <= 0.0 || path.size() < 2) return {path};
  return {offset_polyline(path, width * 0.5), offset_polyline(path, -width * 0.5)};
}

std::optional<double> heading_ahead(const Polyline& path, double lookahead) {
  if (path_length(path) < 0.05) return std::nullopt;
  const auto sample = sample_at(path, lookahead);
  if (!sample) return std::nullopt;
  return std::atan2(sample->tangent.y, sample->tangent.x);
}

std::vector<Polyline> turn_arrow(double turn, const TurnArrowStyle& style) {
  const double side = turn >= 0.0 ? 1.0 : -1.0;
  const double sweep = std::clamp(std::abs(turn), kPi / 4, kPi);
  const int steps = std::max(4, static_cast<int>(std::ceil(sweep / (kPi / 18))));  // 10 deg
  // Lateral extent is r(1 - cos sweep); shift by half of it to centre the arrow.
  const double shift = -side * 0.5 * style.radius * (1.0 - std::cos(sweep));
  Polyline arc;
  for (int i = 0; i <= steps; ++i) {
    const double a = sweep * i / steps;
    arc.push_back({style.start_x + style.radius * std::sin(a),
                   shift + side * style.radius * (1.0 - std::cos(a)), 0.0});
  }
  const Point2D tip{arc.back().x, arc.back().y};
  const Point2D heading{std::cos(sweep), side * std::sin(sweep)};
  auto shapes = arrow_head(tip, heading, style.head);
  shapes.insert(shapes.begin(), std::move(arc));
  return shapes;
}

double resolve_turn(std::optional<double> path_turn, std::optional<VelocityCommand> command,
                    double previous_turn) {
  constexpr double kSpinYawRate = 0.1;     // rad/s: robot is clearly rotating
  constexpr double kSpinMaxSpeed = 0.05;   // m/s: ...without really driving forward
  constexpr double kBehind = 5 * kPi / 6;  // 150 deg: path points (nearly) behind
  const double turn = path_turn.value_or(0.0);
  const bool rotating = command && std::abs(command->angular) > kSpinYawRate;
  if (rotating && std::abs(command->linear) < kSpinMaxSpeed)  // turning on the spot
    return std::copysign(std::max(std::abs(turn), kPi / 2), command->angular);
  if (std::abs(turn) > kBehind) {
    if (rotating) return std::copysign(std::abs(turn), command->angular);
    if (previous_turn != 0.0) return std::copysign(std::abs(turn), previous_turn);
  }
  return turn;
}

Polyline stop_line(const Polyline& path, double width) {
  const auto end = sample_at(path, path_length(path));
  if (!end) return {};
  const Point2D normal{-end->tangent.y, end->tangent.x};
  const double half = width * 0.5;
  return {{end->position.x + half * normal.x, end->position.y + half * normal.y, 0.0},
          {end->position.x - half * normal.x, end->position.y - half * normal.y, 0.0}};
}

std::vector<Polyline> chevrons(const Polyline& path, double spacing, double size,
                               double phase, double max_distance) {
  std::vector<Polyline> shapes;
  if (spacing <= 0.0 || size <= 0.0) return shapes;
  const double length = std::min(path_length(path), max_distance);
  for (double s = std::fmod(std::fmod(phase, spacing) + spacing, spacing); s <= length;
       s += spacing) {
    const auto sample = sample_at(path, s);
    if (!sample) break;
    const auto& p = sample->position;
    const auto& t = sample->tangent;
    const Point2D n{-t.y, t.x};
    const double h = size * 0.5;
    shapes.push_back({{p.x - h * t.x + h * n.x, p.y - h * t.y + h * n.y, 0.0},
                      {p.x + h * t.x, p.y + h * t.y, 0.0},
                      {p.x - h * t.x - h * n.x, p.y - h * t.y - h * n.y, 0.0}});
  }
  return shapes;
}

}  // namespace laser_projection
