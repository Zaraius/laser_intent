#include "laser_projection_core/projector.hpp"
#include "laser_projection_core/backends.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <gtest/gtest.h>
#include <stdexcept>
#include <string>
#include <thread>

using namespace laser_projection;

extern "C" int FakeHeliosFrameSize();
extern "C" std::uint16_t FakeHeliosFrameValue(int index, int channel);
extern "C" int FakeHeliosStopCalls();
extern "C" int FakeHeliosShutterLevel();
extern "C" void FakeHeliosSetPresent(bool value);
extern "C" int FakeHeliosOpenCalls();

class TestBackend final : public LaserBackend {
public:
  bool initialize() override { return true; }
  bool send_frame(const std::vector<LaserPoint>& p, double) override {
    if (fail_send) return false;
    frame = p;
    return true;
  }
  bool blackout() override {
    ++blackout_count;
    return true;
  }
  std::vector<LaserPoint> frame;
  int blackout_count{};
  bool fail_send{false};
};

// Floor square [-1,1]^2 mapped 1:1 onto the full mirror field.
static Calibration2D identity_calibration() {
  Calibration2D calibration;
  calibration.fit({{{-1, -1}, {-1, -1}}, {{1, -1}, {1, -1}},
                   {{1, 1}, {1, 1}}, {{-1, 1}, {-1, 1}}});
  return calibration;
}

TEST(Core, PathDrawingWithoutCalibrationBlacksOut) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend);
  EXPECT_FALSE(projector.show_path({{0, 0, 0}, {0.5, 0, 0}}));
  EXPECT_EQ(backend->blackout_count, 1);
  EXPECT_TRUE(backend->frame.empty());
}

TEST(Core, PathSamplingAndColor) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, identity_calibration());
  ASSERT_TRUE(projector.show_path({{0, 0, 0}, {1, 0, 0}},
                                  {{255, 0, 0}, 0.25}));
  EXPECT_EQ(backend->frame.front().color.r, 255);
  EXPECT_GE(backend->frame.size(), 5u);
  EXPECT_TRUE(backend->frame.front().blank);
}

TEST(Core, RobotWidthDrawsTwoOffsetRailsInsteadOfCenterline) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, identity_calibration());
  PathOptions options;
  options.point_spacing = 0.1;
  options.robot_width = 0.4;
  ASSERT_TRUE(projector.show_path({{0, 0, 0}, {1, 0, 0}}, options));

  bool saw_left_rail = false;
  bool saw_right_rail = false;
  for (const auto& point : backend->frame) {
    if (point.blank) continue;
    EXPECT_NEAR(std::abs(point.y), 0.2, 1e-9);
    saw_left_rail |= point.y > 0.0;
    saw_right_rail |= point.y < 0.0;
  }
  EXPECT_TRUE(saw_left_rail);
  EXPECT_TRUE(saw_right_rail);
}

TEST(Core, RobotWidthOffsetsAroundPathTurns) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, identity_calibration());
  PathOptions options;
  options.point_spacing = 0.05;
  options.robot_width = 0.4;
  // Path kept inside the calibrated [-1,1] square so the outer corner is not clipped.
  ASSERT_TRUE(projector.show_path({{0, 0, 0}, {0.5, 0, 0}, {0.5, 0.5, 0}}, options));

  EXPECT_TRUE(std::any_of(backend->frame.begin(), backend->frame.end(),
                          [](const LaserPoint& point) {
                            return !point.blank && std::abs(point.x - 0.3) < 1e-9 &&
                                   std::abs(point.y - 0.2) < 1e-9;
                          }));
  EXPECT_TRUE(std::any_of(backend->frame.begin(), backend->frame.end(),
                          [](const LaserPoint& point) {
                            return !point.blank && std::abs(point.x - 0.7) < 1e-9 &&
                                   std::abs(point.y + 0.2) < 1e-9;
                          }));
}

TEST(Core, BlackoutClearsLastFrameAndCallsBackend) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, identity_calibration());
  ASSERT_TRUE(projector.show_path({{0, 0, 0}, {1, 0, 0}}));
  ASSERT_FALSE(projector.last_frame().empty());

  ASSERT_TRUE(projector.blackout());

  EXPECT_TRUE(projector.last_frame().empty());
  EXPECT_EQ(backend->blackout_count, 1);
}

TEST(Core, OptionalArrowAddsBlankedTravel) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, identity_calibration());
  ASSERT_TRUE(projector.show_path({{0, 0, 0}, {1, 0, 0}},
                                  {{255, 0, 0}, 0.25, true}));

  // Initial blank and lit shaft.
  ASSERT_GE(backend->frame.size(), 14u);
  EXPECT_TRUE(backend->frame[0].blank);
  for (size_t i = 1; i <= 5; ++i) EXPECT_FALSE(backend->frame[i].blank);

  // The shaft-to-left-arm travel is blank at both ends.
  EXPECT_TRUE(backend->frame[6].blank);
  EXPECT_TRUE(backend->frame[7].blank);
  EXPECT_FALSE(backend->frame[8].blank);

  // Find the blank transition between the two lit arm strokes.
  size_t second_transition = 8;
  while (second_transition < backend->frame.size() &&
         !backend->frame[second_transition].blank) {
    ++second_transition;
  }
  ASSERT_LT(second_transition + 2, backend->frame.size());
  EXPECT_TRUE(backend->frame[second_transition].blank);
  EXPECT_TRUE(backend->frame[second_transition + 1].blank);
  EXPECT_FALSE(backend->frame[second_transition + 2].blank);

  // The repeated frame returns to its first point with the laser blanked.
  EXPECT_GE(std::count_if(backend->frame.begin(), backend->frame.end(),
                          [](const LaserPoint& point) { return point.blank; }),
            10);
  EXPECT_TRUE(backend->frame.back().blank);
}

TEST(Core, MultiplePathsKeepBlankedTravelBetweenArrows) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, identity_calibration());
  ASSERT_TRUE(projector.show_paths(
      {{{0, 0, 0}, {1, 0, 0}}, {{0, 1, 0}, {1, 1, 0}}}, {{255, 0, 0}, 0.25, true}));

  EXPECT_GT(std::count_if(backend->frame.begin(), backend->frame.end(),
                          [](const LaserPoint& point) { return point.blank; }),
            10);
  EXPECT_GT(backend->frame.size(), 32u);
  EXPECT_TRUE(backend->frame[0].blank);
  EXPECT_TRUE(backend->frame.back().blank);
}

TEST(Core, FrameReturnToFirstPointIsBlanked) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, identity_calibration());
  ASSERT_TRUE(projector.show_path({{0, 0, 0}, {1, 0, 0}}, {{255, 0, 0}, 0.25}));

  ASSERT_GE(backend->frame.size(), 11u);
  EXPECT_TRUE(backend->frame.front().blank);
  EXPECT_FALSE(backend->frame[5].blank);
  for (size_t i = 6; i < backend->frame.size(); ++i)
    EXPECT_TRUE(backend->frame[i].blank);
  EXPECT_NEAR(backend->frame.back().x, backend->frame.front().x, 1e-9);
  EXPECT_NEAR(backend->frame.back().y, backend->frame.front().y, 1e-9);
}

TEST(Core, SinglePointProducesLitSamples) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, identity_calibration());
  ASSERT_TRUE(projector.show_path({{0, 0, 0}}));
  EXPECT_EQ(backend->frame.size(), 9u);
  EXPECT_FALSE(backend->frame.back().blank);
}

TEST(Core, RawFrameBypassesProjectionAndCalibration) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, identity_calibration());
  const std::vector<LaserPoint> points{
      {-0.75, 0.5, {255, 0, 0}, true},
      {0.25, -0.5, {0, 255, 0}, false},
      {0.9, 0.8, {0, 0, 255}, true}};

  const Color color{12, 34, 56};
  ASSERT_TRUE(projector.show_raw_frame(points, color));
  ASSERT_EQ(backend->frame.size(), points.size());
  EXPECT_DOUBLE_EQ(backend->frame[1].x, 0.25);
  EXPECT_DOUBLE_EQ(backend->frame[1].y, -0.5);
  EXPECT_FALSE(backend->frame[1].blank);
  EXPECT_EQ(backend->frame[1].color.r, color.r);
  EXPECT_EQ(backend->frame[1].color.g, color.g);
  EXPECT_EQ(backend->frame[1].color.b, color.b);
  EXPECT_TRUE(backend->frame.front().blank);
  EXPECT_TRUE(backend->frame.back().blank);
  EXPECT_EQ(backend->frame.front().color.r, 0);
  EXPECT_EQ(backend->frame.front().color.g, 0);
  EXPECT_EQ(backend->frame.front().color.b, 0);
}

TEST(Core, RawFrameRejectsOutOfRangeCoordinates) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, identity_calibration());
  const std::vector<LaserPoint> points{
      {0.0, 0.0, {0, 0, 0}, true},
      {1.01, 0.0, {255, 255, 255}, false},
      {0.0, 0.0, {0, 0, 0}, true}};

  EXPECT_FALSE(projector.show_raw_frame(points, {255, 255, 255}));
  EXPECT_EQ(backend->blackout_count, 1);
  EXPECT_TRUE(backend->frame.empty());
}

TEST(Core, FourCornerCalibrationMapsMeasuredCornersToMirrorField) {
  Calibration2D calibration;
  calibration.fit({{{0.2, 0.3}, {-1.0, -1.0}},
                   {{2.4, 0.1}, {1.0, -1.0}},
                   {{2.1, 1.8}, {1.0, 1.0}},
                   {{-0.1, 1.7}, {-1.0, 1.0}}});
  const std::vector<Point2D> expected{{-1.0, -1.0}, {1.0, -1.0},
                                      {1.0, 1.0}, {-1.0, 1.0}};
  const std::vector<Point2D> measured{{0.2, 0.3}, {2.4, 0.1},
                                      {2.1, 1.8}, {-0.1, 1.7}};
  for (std::size_t i = 0; i < measured.size(); ++i) {
    const auto mapped = calibration.map(measured[i]);
    ASSERT_TRUE(mapped);
    EXPECT_NEAR(mapped->x, expected[i].x, 1e-9);
    EXPECT_NEAR(mapped->y, expected[i].y, 1e-9);
  }
}

TEST(Core, FourCornerCalibrationClipsAgainstSkewedSurfacePolygon) {
  Calibration2D calibration;
  calibration.fit({{{0, 0}, {-1, -1}}, {{2, -0.5}, {1, -1}},
                   {{2, 1.5}, {1, 1}}, {{0, 1}, {-1, 1}}});

  const auto clipped =
      calibration.clip_surface_segment({-1, 0.5, 0}, {3, 0.5, 0});
  ASSERT_TRUE(clipped);
  EXPECT_NEAR(clipped->first.x, 0.0, 1e-9);
  EXPECT_NEAR(clipped->second.x, 2.0, 1e-9);
  EXPECT_NEAR(clipped->first.y, 0.5, 1e-9);
  EXPECT_NEAR(clipped->second.y, 0.5, 1e-9);

  const auto reversed =
      calibration.clip_surface_segment({3, 0.5, 0}, {-1, 0.5, 0});
  ASSERT_TRUE(reversed);
  EXPECT_NEAR(reversed->first.x, 2.0, 1e-9);
  EXPECT_NEAR(reversed->second.x, 0.0, 1e-9);
  EXPECT_FALSE(calibration.clip_surface_segment({-1, 2, 0}, {3, 2, 0}));
}

TEST(Core, FourCornerCalibrationSupportsInsetMirrorRange) {
  Calibration2D calibration;
  calibration.fit({{{0, 0}, {-0.7, -0.6}}, {{2, 0}, {0.7, -0.6}},
                   {{2, 1}, {0.7, 0.6}}, {{0, 1}, {-0.7, 0.6}}});
  const auto mapped = calibration.map({1, 0.5});
  ASSERT_TRUE(mapped);
  EXPECT_NEAR(mapped->x, 0.0, 1e-9);
  EXPECT_NEAR(mapped->y, 0.0, 1e-9);
  EXPECT_TRUE(calibration.contains({0.7, 0.6}));
  EXPECT_FALSE(calibration.contains({0.8, 0.0}));

  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, calibration);
  ASSERT_TRUE(projector.show_path({{0, 0.5, 0}, {2.1, 0.5, 0}}, {}));
  ASSERT_FALSE(backend->frame.empty());
  EXPECT_TRUE(std::all_of(backend->frame.begin(), backend->frame.end(),
                          [](const LaserPoint& point) {
                            return point.x >= -0.7 && point.x <= 0.7 &&
                                   point.y >= -0.6 && point.y <= 0.6;
                          }));
  EXPECT_DOUBLE_EQ(backend->frame.back().x, -0.7);
}

TEST(Core, ProjectorUsesFourCornerCalibrationWithoutProjectorPose) {
  auto backend = std::make_shared<TestBackend>();
  Calibration2D calibration;
  calibration.fit({{{0, 0}, {-1, -1}}, {{2, 0}, {1, -1}},
                   {{2, 1}, {1, 1}}, {{0, 1}, {-1, 1}}});
  Projector projector(backend, calibration);
  ASSERT_TRUE(projector.show_path({{0, 0, 0}, {2, 0, 0}}, {}));
  ASSERT_FALSE(backend->frame.empty());
  EXPECT_NEAR(backend->frame.front().x, -1.0, 1e-9);
  EXPECT_NEAR(backend->frame.front().y, -1.0, 1e-9);
  EXPECT_NEAR(backend->frame[1].x, -1.0, 1e-9);
  EXPECT_NEAR(backend->frame.back().x, -1.0, 1e-9);
}

TEST(Core, FourCornerCalibrationClipsCrossingPathToMirrorField) {
  auto backend = std::make_shared<TestBackend>();
  Calibration2D calibration;
  calibration.fit({{{0, 0}, {-1, -1}}, {{2, 0}, {1, -1}},
                   {{2, 1}, {1, 1}}, {{0, 1}, {-1, 1}}});
  Projector projector(backend, calibration);
  ASSERT_TRUE(projector.show_path({{-1, 0.5, 0}, {3, 0.5, 0}}, {}));
  ASSERT_FALSE(backend->frame.empty());
  EXPECT_TRUE(std::all_of(backend->frame.begin(), backend->frame.end(),
                          [](const LaserPoint& point) {
                            return point.x >= -1.0 && point.x <= 1.0 &&
                                   point.y >= -1.0 && point.y <= 1.0;
                          }));
  EXPECT_DOUBLE_EQ(backend->frame.back().x, -1.0);
}

TEST(Core, FourCornerCalibrationBlanksPathWhollyOutsideMirrorField) {
  auto backend = std::make_shared<TestBackend>();
  Calibration2D calibration;
  calibration.fit({{{0, 0}, {-1, -1}}, {{2, 0}, {1, -1}},
                   {{2, 1}, {1, 1}}, {{0, 1}, {-1, 1}}});
  Projector projector(backend, calibration);
  EXPECT_FALSE(projector.show_path({{2.1, 0.5, 0}, {2.2, 0.5, 0}}, {}));
  EXPECT_TRUE(backend->frame.empty());
  EXPECT_EQ(backend->blackout_count, 1);
}

TEST(Core, FourCornerCalibrationKeepsTravelBetweenClippedSegmentsBlank) {
  auto backend = std::make_shared<TestBackend>();
  Calibration2D calibration;
  calibration.fit({{{0, 0}, {-1, -1}}, {{2, 0}, {1, -1}},
                   {{2, 2}, {1, 1}}, {{0, 2}, {-1, 1}}});
  Projector projector(backend, calibration);
  ASSERT_TRUE(projector.show_path(
      {{0.5, 1, 0}, {2.5, 1, 0}, {2.5, 3, 0}, {1.5, 1, 0}}, {}));

  const auto blank_travel = std::find_if(
      backend->frame.begin(), backend->frame.end(), [](const LaserPoint& point) {
        return std::abs(point.x - 1.0) < 1e-9 &&
               std::abs(point.y - 0.5) < 1e-9;
      });
  ASSERT_NE(blank_travel, backend->frame.end());
  EXPECT_TRUE(blank_travel->blank);
  EXPECT_TRUE(std::all_of(backend->frame.begin(), backend->frame.end(),
                          [](const LaserPoint& point) {
                            return point.x >= -1.0 && point.x <= 1.0 &&
                                   point.y >= -1.0 && point.y <= 1.0;
                          }));
}

TEST(Core, FourCornerCalibrationRejectsDegenerateCorners) {
  Calibration2D calibration;
  EXPECT_THROW(calibration.fit({{{0, 0}, {-1, -1}}, {{1, 0}, {1, -1}},
                                {{2, 0}, {1, 1}}, {{3, 0}, {-1, 1}}}),
               std::invalid_argument);
}

TEST(Helios, RawCoordinatesUseHighResolutionFieldWithoutWrapping) {
  HeliosBackend backend(FAKE_HELIOS_LIBRARY);
  ASSERT_TRUE(backend.initialize());
  const std::vector<LaserPoint> points{
      {-1.0, -1.0, {}, true},
      {0.0, 0.0, {255, 128, 64}, false},
      {0.0, 0.5, {255, 128, 64}, false},
      {0.0, -0.3, {255, 128, 64}, false},
      {0.3, 0.2, {255, 128, 64}, false},
      {0.4, 0.2, {255, 128, 64}, false},
      {0.49, 0.2, {255, 128, 64}, false},
      {0.0, 0.0, {99, 99, 99}, false},
      {0.0, 0.0, {100, 100, 100}, false},
      {1.0, 1.0, {}, true}};

  ASSERT_TRUE(backend.send_frame(points, 15000.0));
  ASSERT_EQ(FakeHeliosFrameSize(), static_cast<int>(points.size()));
  EXPECT_EQ(FakeHeliosFrameValue(0, 0), 0);
  EXPECT_EQ(FakeHeliosFrameValue(0, 1), 0);
  EXPECT_EQ(FakeHeliosFrameValue(1, 0), 32768);
  EXPECT_EQ(FakeHeliosFrameValue(1, 1), 32768);
  EXPECT_EQ(FakeHeliosFrameValue(2, 1), 49151);
  EXPECT_EQ(FakeHeliosFrameValue(3, 1), 22937);
  EXPECT_LT(FakeHeliosFrameValue(3, 1), FakeHeliosFrameValue(2, 1));
  EXPECT_NE(FakeHeliosFrameValue(3, 1), FakeHeliosFrameValue(4, 1));
  EXPECT_LT(FakeHeliosFrameValue(4, 0), FakeHeliosFrameValue(5, 0));
  EXPECT_LT(FakeHeliosFrameValue(5, 0), FakeHeliosFrameValue(6, 0));
  EXPECT_EQ(FakeHeliosFrameValue(1, 2), 65535);
  EXPECT_EQ(FakeHeliosFrameValue(1, 3), 32896);
  EXPECT_EQ(FakeHeliosFrameValue(1, 4), 16448);
  EXPECT_EQ(FakeHeliosFrameValue(7, 2), 25443);
  EXPECT_EQ(FakeHeliosFrameValue(8, 2), 25700);
  EXPECT_LT(FakeHeliosFrameValue(7, 2), FakeHeliosFrameValue(8, 2));
  EXPECT_EQ(FakeHeliosFrameValue(9, 0), 65535);
  EXPECT_EQ(FakeHeliosFrameValue(9, 1), 65535);
  EXPECT_EQ(FakeHeliosFrameValue(9, 2), 0);
}

TEST(Core, FailedSendBlacksOutInsteadOfLeavingOldFrame) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, identity_calibration());
  backend->fail_send = true;
  EXPECT_FALSE(projector.show_path({{0, 0, 0}, {1, 0, 0}}));
  EXPECT_EQ(backend->blackout_count, 1);
  EXPECT_TRUE(projector.last_frame().empty());
}

TEST(Helios, RejectsFramesTheSdkWouldSilentlyResample) {
  HeliosBackend backend(FAKE_HELIOS_LIBRARY);
  ASSERT_TRUE(backend.initialize());
  std::vector<LaserPoint> points(4095, {0.0, 0.0, {}, true});
  EXPECT_TRUE(backend.send_frame(points, 20000.0));
  points.push_back(points.back());
  EXPECT_FALSE(backend.send_frame(points, 20000.0));
  points.resize(10);
  EXPECT_FALSE(backend.send_frame(points, 70000.0));
  EXPECT_FALSE(backend.send_frame(points, 5.0));
}

TEST(Helios, BlackoutStopsDacAndClosesShutterAlsoOnDestruction) {
  const int stops_before = FakeHeliosStopCalls();
  {
    HeliosBackend backend(FAKE_HELIOS_LIBRARY);
    ASSERT_TRUE(backend.initialize());
    ASSERT_TRUE(backend.blackout());
    EXPECT_EQ(FakeHeliosStopCalls(), stops_before + 1);
    EXPECT_EQ(FakeHeliosShutterLevel(), 0);
  }
  EXPECT_EQ(FakeHeliosStopCalls(), stops_before + 2);
}

TEST(Helios, ReconnectsAfterUsbUnplugAndReplug) {
  HeliosBackend backend(FAKE_HELIOS_LIBRARY);
  backend.set_reconnect_interval(std::chrono::milliseconds(0));
  ASSERT_TRUE(backend.initialize());
  const std::vector<LaserPoint> frame(4, {0.0, 0.0, {}, true});
  ASSERT_TRUE(backend.send_frame(frame, 20000.0));

  FakeHeliosSetPresent(false);  // unplug
  EXPECT_FALSE(backend.send_frame(frame, 20000.0));
  EXPECT_FALSE(backend.connected());
  EXPECT_FALSE(backend.blackout());
  EXPECT_FALSE(backend.send_frame(frame, 20000.0));  // rescans, still absent

  FakeHeliosSetPresent(true);  // replug
  const int opens_before = FakeHeliosOpenCalls();
  EXPECT_TRUE(backend.send_frame(frame, 20000.0));
  EXPECT_TRUE(backend.connected());
  EXPECT_EQ(FakeHeliosOpenCalls(), opens_before + 1);
}

TEST(Helios, MissingAtStartupConnectsLaterAndRateLimitsScans) {
  FakeHeliosSetPresent(false);
  HeliosBackend backend(FAKE_HELIOS_LIBRARY);
  backend.set_reconnect_interval(std::chrono::milliseconds(50));
  EXPECT_FALSE(backend.initialize());
  const std::vector<LaserPoint> frame(4, {0.0, 0.0, {}, true});
  const int opens = FakeHeliosOpenCalls();
  for (int i = 0; i < 20; ++i) EXPECT_FALSE(backend.send_frame(frame, 20000.0));
  EXPECT_EQ(FakeHeliosOpenCalls(), opens) << "no USB re-scan inside the interval";
  FakeHeliosSetPresent(true);
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  EXPECT_TRUE(backend.send_frame(frame, 20000.0));
}

// ---- Brightness / PWM modulation ----

static std::vector<LaserPoint> green_points(std::size_t n) {
  return std::vector<LaserPoint>(n, LaserPoint{0, 0, {0, 255, 0}, false});
}
static std::string green_pattern(const std::vector<LaserPoint>& frame) {
  std::string s;
  for (const auto& p : frame)
    s += p.blank ? 'b' : (p.color.g == 255 ? '#' : (p.color.g == 0 ? '.' : '?'));
  return s;
}
static Modulation pwm(double brightness, int run_length = 1) {
  return {ColorModulation::Pwm, brightness, run_length};
}

TEST(Modulation, PwmHalfAlternatesAndIsBinary) {
  auto f = green_points(8);
  modulate_frame(f, pwm(0.5));
  EXPECT_EQ(green_pattern(f), "#.#.#.#.");
}

TEST(Modulation, PwmDutyMatchesBrightnessAndSpreadsEvenly) {
  auto f = green_points(240);
  modulate_frame(f, pwm(0.1));
  const auto p = green_pattern(f);
  EXPECT_EQ(std::count(p.begin(), p.end(), '#'), 24);
  EXPECT_EQ(p.substr(0, 20), "....#.........#.....");
  auto g = green_points(240);
  modulate_frame(g, pwm(0.75));
  const auto q = green_pattern(g);
  EXPECT_EQ(std::count(q.begin(), q.end(), '#'), 180);
}

TEST(Modulation, PwmTreatsEachChannelValueAsDuty) {
  std::vector<LaserPoint> f(100, LaserPoint{0, 0, {255, 51, 0}, false});
  modulate_frame(f, pwm(1.0));
  int r = 0, g = 0, b = 0;
  for (const auto& p : f) {
    r += p.color.r == 255; g += p.color.g == 255; b += p.color.b == 255;
    EXPECT_TRUE(p.color.g == 0 || p.color.g == 255);
  }
  EXPECT_EQ(r, 100);
  EXPECT_EQ(g, 20);
  EXPECT_EQ(b, 0);
}

TEST(Modulation, PwmRunLengthGroupsPoints) {
  auto f = green_points(20);
  modulate_frame(f, pwm(0.5, 5));
  EXPECT_EQ(green_pattern(f), "#####.....#####.....");
}

TEST(Modulation, BlankPointsAreSkippedAndUnchanged) {
  auto f = green_points(6);
  f[1].blank = true;
  f[1].color = {1, 2, 3};
  modulate_frame(f, pwm(0.5));
  EXPECT_EQ(green_pattern(f), "#b.#.#");
  EXPECT_EQ(f[1].color.b, 3);
}

TEST(Modulation, AnalogScalesAndOutOfRangeIsClamped) {
  auto f = green_points(3);
  modulate_frame(f, {ColorModulation::Analog, 1.0, 1});
  EXPECT_EQ(f[0].color.g, 255);
  modulate_frame(f, {ColorModulation::Analog, 0.5, 1});
  EXPECT_EQ(f[0].color.g, 128);
  modulate_frame(f, pwm(std::nan("")));
  EXPECT_EQ(green_pattern(f), "...");
}

static std::vector<LaserPoint> raw_line(std::size_t lit) {
  std::vector<LaserPoint> points{{-0.5, 0, {}, true}};
  for (std::size_t i = 0; i < lit; ++i)
    points.push_back({-0.5 + static_cast<double>(i) / lit, 0, {0, 255, 0}, false});
  points.push_back({0.5, 0, {}, true});
  return points;
}

TEST(Modulation, ProjectorDefaultLeavesColorsUnchanged) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend);
  std::vector<LaserPoint> points{{-0.5, 0, {}, true}, {0, 0, {0, 128, 0}, false},
                                 {0.5, 0, {}, true}};
  ASSERT_TRUE(projector.show_raw_frame(points));
  EXPECT_EQ(backend->frame[1].color.g, 128);
}

TEST(Modulation, ProjectorAppliesPwmToSentFrameAndResends) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend);
  projector.set_modulation(pwm(0.25));
  ASSERT_TRUE(projector.show_raw_frame(raw_line(100)));
  auto lit = [&] {
    int on = 0;
    for (const auto& p : backend->frame) {
      EXPECT_TRUE(p.color.g == 0 || p.color.g == 255);
      on += !p.blank && p.color.g == 255;
    }
    return on;
  };
  EXPECT_EQ(lit(), 25);
  EXPECT_EQ(projector.last_frame()[1].color.g, 255);  // stored un-modulated
  projector.set_modulation(pwm(0.1));
  ASSERT_TRUE(projector.resend(20000.0));
  EXPECT_EQ(lit(), 10);
  projector.blackout();
  EXPECT_FALSE(projector.resend(20000.0));
}

TEST(Modulation, ProjectorAppliesPwmToPaths) {
  auto backend = std::make_shared<TestBackend>();
  Projector projector(backend, identity_calibration());
  projector.set_modulation(pwm(0.5));
  PathOptions options;
  options.point_spacing = 0.01;
  ASSERT_TRUE(projector.show_path({{-0.5, 0, 0}, {0.5, 0, 0}}, options));
  int lit = 0, unblanked = 0;
  for (const auto& p : backend->frame) {
    if (p.blank) continue;
    ++unblanked;
    lit += p.color.g == 255;
    EXPECT_TRUE(p.color.g == 0 || p.color.g == 255);
  }
  ASSERT_GT(unblanked, 50);
  EXPECT_NEAR(static_cast<double>(lit) / unblanked, 0.5, 0.02);
}
