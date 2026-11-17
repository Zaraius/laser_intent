#include "laser_projection_core/indicators.hpp"
#include <cmath>
#include <gtest/gtest.h>

using namespace laser_projection;

namespace {
constexpr double kPi = 3.14159265358979323846;

// Straight 1 m, then a 90 degree left turn going 1 m along +y.
const Polyline kLeftL{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}};

// The hand-measured robot calibration (laser_projection_ros/calibration/calibration.yaml).
Calibration2D robot_calibration() {
  Calibration2D calibration;
  calibration.fit({{{0.5715, 0.2794}, {-1.0, -1.0}},
                   {{0.5715, -0.2794}, {1.0, -1.0}},
                   {{3.2004, -1.3843}, {1.0, -0.2}},
                   {{3.2004, 1.3843}, {-1.0, -0.2}}});
  return calibration;
}

bool all_projectable(const std::vector<Polyline>& shapes) {
  const auto calibration = robot_calibration();
  for (const auto& shape : shapes)
    for (const auto& p : shape) {
      const auto mirror = calibration.map({p.x, p.y});
      if (!mirror || !calibration.contains(*mirror) ||
          !calibration.clip_surface_segment(p, p))
        return false;
    }
  return true;
}
}  // namespace

TEST(Indicators, SampleAlongPathAndLength) {
  EXPECT_DOUBLE_EQ(path_length(kLeftL), 2.0);
  const auto mid = sample_at(kLeftL, 1.5);
  ASSERT_TRUE(mid);
  EXPECT_NEAR(mid->position.x, 1.0, 1e-9);
  EXPECT_NEAR(mid->position.y, 0.5, 1e-9);
  EXPECT_NEAR(mid->tangent.y, 1.0, 1e-9);
  const auto past_end = sample_at(kLeftL, 5.0);
  ASSERT_TRUE(past_end);
  EXPECT_NEAR(past_end->position.y, 1.0, 1e-9);
  EXPECT_FALSE(sample_at({{0, 0, 0}}, 0.0));
}

TEST(Indicators, TrimDropsPathBehindRobot) {
  const Polyline path{{-1, 0, 0}, {-0.5, 0, 0}, {0.05, 0, 0}, {1, 0, 0}};
  const auto trimmed = trim_to_closest(path);
  ASSERT_EQ(trimmed.size(), 2u);
  EXPECT_DOUBLE_EQ(trimmed.front().x, 0.05);
}

TEST(Indicators, HeadingAheadSeesTheTurn) {
  EXPECT_NEAR(*heading_ahead(kLeftL, 0.5), 0.0, 1e-9);
  EXPECT_NEAR(*heading_ahead(kLeftL, 1.5), kPi / 2, 1e-9);
  const Polyline right{{0, 0, 0}, {1, 0, 0}, {1, -1, 0}};
  EXPECT_NEAR(*heading_ahead(right, 1.5), -kPi / 2, 1e-9);
  EXPECT_FALSE(heading_ahead({{0, 0, 0}, {0.01, 0, 0}}, 1.0));
}

TEST(Indicators, RailsAreOffsetEitherSide) {
  const auto r = rails({{0, 0, 0}, {1, 0, 0}}, 0.4);
  ASSERT_EQ(r.size(), 2u);
  EXPECT_NEAR(r[0][0].y, 0.2, 1e-9);
  EXPECT_NEAR(r[1][0].y, -0.2, 1e-9);
  EXPECT_EQ(rails({{0, 0, 0}, {1, 0, 0}}, 0.0).size(), 1u);
}

TEST(Indicators, TurnArrowCurlsTheWayTheRobotTurnsAndIsCentred) {
  TurnArrowStyle style;
  const double r = style.radius;
  const auto left = turn_arrow(kPi / 2, style);  // counter-clockwise
  ASSERT_EQ(left.size(), 2u);                    // arc + head
  const auto& arc = left[0];
  // 90 deg: lateral extent r, centred -> starts r/2 right, ends r/2 left of centre.
  EXPECT_NEAR(arc.front().x, style.start_x, 1e-9);
  EXPECT_NEAR(arc.front().y, -r / 2, 1e-9);
  EXPECT_NEAR(arc.back().x, style.start_x + r, 1e-9);
  EXPECT_NEAR(arc.back().y, r / 2, 1e-9);
  // Head tip is the arc end; arms trail behind it (lower y for a left-pointing tip).
  EXPECT_NEAR(left[1][1].y, arc.back().y, 1e-9);
  EXPECT_LT(left[1][0].y, arc.back().y);

  const auto right = turn_arrow(-kPi / 2, style);  // clockwise: mirror image
  for (std::size_t i = 0; i < arc.size(); ++i) {
    EXPECT_NEAR(right[0][i].x, arc[i].x, 1e-9);
    EXPECT_NEAR(right[0][i].y, -arc[i].y, 1e-9);
  }

  const auto u_turn = turn_arrow(kPi, style);  // ends pointing back towards the robot
  EXPECT_NEAR(u_turn[0].front().y, -r, 1e-9);
  EXPECT_NEAR(u_turn[0].back().x, style.start_x, 1e-9);
  EXPECT_NEAR(u_turn[0].back().y, r, 1e-9);
  EXPECT_NEAR(turn_arrow(0.1)[0].back().y, turn_arrow(kPi / 4)[0].back().y, 1e-9)
      << "small turns are drawn as at least 45 degrees";
}

TEST(Indicators, ResolveTurnUsesYawRateWhenThePathCannotTell) {
  const VelocityCommand spin_ccw{0.0, 0.4}, spin_cw{0.0, -0.4}, drive{0.4, 0.0};
  // Normal driving: the path decides.
  EXPECT_NEAR(resolve_turn(kPi / 3, drive, 0.0), kPi / 3, 1e-9);
  EXPECT_NEAR(resolve_turn(-kPi / 3, std::nullopt, 0.0), -kPi / 3, 1e-9);
  // Rotating on the spot: direction from the command, at least a quarter turn shown.
  EXPECT_NEAR(resolve_turn(0.1, spin_cw, 0.0), -kPi / 2, 1e-9);
  EXPECT_NEAR(resolve_turn(-0.1, spin_ccw, 0.0), kPi / 2, 1e-9);
  EXPECT_NEAR(resolve_turn(std::nullopt, spin_ccw, 0.0), kPi / 2, 1e-9);
  // Path behind the robot (+-180 sign is arbitrary): command, else previous sign.
  const double behind = 0.95 * kPi;
  EXPECT_NEAR(resolve_turn(behind, VelocityCommand{0.1, -0.3}, 0.0), -behind, 1e-9);
  EXPECT_NEAR(resolve_turn(behind, std::nullopt, -1.0), -behind, 1e-9);
  EXPECT_NEAR(resolve_turn(-behind, std::nullopt, 1.0), behind, 1e-9);
  EXPECT_NEAR(resolve_turn(behind, std::nullopt, 0.0), behind, 1e-9);
}

TEST(Indicators, DefaultTurnArrowsFitTheRobotsProjectableArea) {
  for (double turn : {kPi / 2, -kPi / 2, kPi, -kPi, kPi / 4})
    EXPECT_TRUE(all_projectable(turn_arrow(turn))) << "turn " << turn;
}

TEST(Indicators, StopLineCrossesPathEnd) {
  const auto line = stop_line(kLeftL, 0.4);
  ASSERT_EQ(line.size(), 2u);
  EXPECT_NEAR(line[0].y, 1.0, 1e-9);  // perpendicular to the final +y heading
  EXPECT_NEAR(line[1].y, 1.0, 1e-9);
  EXPECT_NEAR(std::abs(line[0].x - line[1].x), 0.4, 1e-9);
}

TEST(Indicators, ChevronsAreSpacedAndPhaseMovesThemForward) {
  const Polyline straight{{0, 0, 0}, {2, 0, 0}};
  const auto c = chevrons(straight, 0.5, 0.2, 0.0, 1.6);
  ASSERT_EQ(c.size(), 4u);  // at 0, 0.5, 1.0, 1.5 m
  EXPECT_NEAR(c[1][1].x, 0.6, 1e-9);  // tip = centre + size/2 forward
  const auto moved = chevrons(straight, 0.5, 0.2, 0.1, 1.6);
  EXPECT_NEAR(moved[1][1].x, 0.7, 1e-9);
  const auto wrapped = chevrons(straight, 0.5, 0.2, 0.6, 1.6);  // phase wraps at spacing
  EXPECT_NEAR(wrapped[0][1].x, 0.2, 1e-9);
}
