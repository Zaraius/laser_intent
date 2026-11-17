#include "laser_projection_core/backends.hpp"
#include "laser_projection_core/streaming_backend.hpp"
#include <atomic>
#include <gtest/gtest.h>
#include <thread>

using namespace laser_projection;
using namespace std::chrono_literals;

extern "C" int FakeHeliosLastFlags();

namespace {
// Thread-safe recorder: the streaming thread calls it concurrently with the test.
class CountingBackend final : public LaserBackend {
public:
  bool initialize() override { return true; }
  bool send_frame(const std::vector<LaserPoint>&, double) override {
    ++writes;
    return !fail;
  }
  bool blackout() override {
    ++blackouts;
    return true;
  }
  std::atomic<int> writes{0};
  std::atomic<int> blackouts{0};
  std::atomic<bool> fail{false};
};

// 10 points at 1000 pps = 10 ms frames, so the thread re-sends about every 5 ms.
const std::vector<LaserPoint> kFrame(10, LaserPoint{0.0, 0.0, {0, 255, 0}, false});
}  // namespace

TEST(Streaming, ResendsFrameUntilItExpiresThenBlacksOut) {
  auto inner = std::make_shared<CountingBackend>();
  StreamingBackend streaming(inner, 60ms);
  ASSERT_TRUE(streaming.initialize());
  std::this_thread::sleep_for(20ms);
  const int initial_blackouts = inner->blackouts;  // the thread starts dark
  EXPECT_GE(initial_blackouts, 1);

  ASSERT_TRUE(streaming.send_frame(kFrame, 1000.0));
  std::this_thread::sleep_for(40ms);
  EXPECT_GE(inner->writes, 3) << "frame should be re-sent while valid";
  EXPECT_EQ(inner->blackouts, initial_blackouts);

  std::this_thread::sleep_for(80ms);  // no refresh: past the 60 ms hold
  EXPECT_EQ(inner->blackouts, initial_blackouts + 1);
  const int writes_after_expiry = inner->writes;
  std::this_thread::sleep_for(30ms);
  EXPECT_EQ(inner->writes, writes_after_expiry) << "no writes after expiry";
}

TEST(Streaming, KeepAliveExtendsFrame) {
  auto inner = std::make_shared<CountingBackend>();
  StreamingBackend streaming(inner, 40ms);
  ASSERT_TRUE(streaming.initialize());
  std::this_thread::sleep_for(10ms);
  const int initial_blackouts = inner->blackouts;
  ASSERT_TRUE(streaming.send_frame(kFrame, 1000.0));
  for (int i = 0; i < 6; ++i) {  // 120 ms total, refreshed every 20 ms
    std::this_thread::sleep_for(20ms);
    streaming.keep_alive();
  }
  EXPECT_EQ(inner->blackouts, initial_blackouts);
}

TEST(Streaming, BlackoutIsImmediateAndDestructorBlacksOut) {
  auto inner = std::make_shared<CountingBackend>();
  {
    StreamingBackend streaming(inner, 1000ms);
    ASSERT_TRUE(streaming.initialize());
    std::this_thread::sleep_for(10ms);
    const int initial_blackouts = inner->blackouts;
    ASSERT_TRUE(streaming.send_frame(kFrame, 1000.0));
    std::this_thread::sleep_for(20ms);
    ASSERT_TRUE(streaming.blackout());
    std::this_thread::sleep_for(20ms);
    EXPECT_EQ(inner->blackouts, initial_blackouts + 1);
    const int writes = inner->writes;
    std::this_thread::sleep_for(20ms);
    EXPECT_EQ(inner->writes, writes);
  }
  const int after_destruction = inner->blackouts;
  EXPECT_GE(after_destruction, 2);
}

TEST(Streaming, FailedWriteBlacksOutAndIsReported) {
  auto inner = std::make_shared<CountingBackend>();
  StreamingBackend streaming(inner, 1000ms);
  ASSERT_TRUE(streaming.initialize());
  std::this_thread::sleep_for(10ms);
  const int initial_blackouts = inner->blackouts;
  inner->fail = true;
  streaming.send_frame(kFrame, 1000.0);
  std::this_thread::sleep_for(30ms);
  EXPECT_GT(inner->blackouts, initial_blackouts);
  EXPECT_FALSE(streaming.send_frame(kFrame, 1000.0));
}

TEST(Helios, SingleModeSetsSdkFlag) {
  std::vector<LaserPoint> frame(4, {0.0, 0.0, {}, true});
  {
    HeliosBackend looping(FAKE_HELIOS_LIBRARY);
    ASSERT_TRUE(looping.initialize());
    ASSERT_TRUE(looping.send_frame(frame, 20000.0));
    EXPECT_EQ(FakeHeliosLastFlags(), 0);
  }
  HeliosBackend single(FAKE_HELIOS_LIBRARY, true);
  ASSERT_TRUE(single.initialize());
  ASSERT_TRUE(single.send_frame(frame, 20000.0));
  EXPECT_EQ(FakeHeliosLastFlags(), 2);  // HELIOS_FLAGS_SINGLE_MODE
}
