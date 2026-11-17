#include <cstdint>
#include <vector>

namespace {
struct FakeHeliosPoint {
  std::uint16_t x, y, r, g, b;
};

std::vector<FakeHeliosPoint> last_frame;
int stop_calls = 0;
int shutter_level = -1;
int last_flags = -1;
}

extern "C" int OpenDevices() { return 1; }
extern "C" int GetStatus(unsigned int) { return 1; }
extern "C" int CloseDevices() { return 1; }
extern "C" int Stop(unsigned int) { ++stop_calls; return 1; }
extern "C" int SetShutter(unsigned int, bool level) { shutter_level = level; return 1; }
extern "C" int FakeHeliosStopCalls() { return stop_calls; }
extern "C" int FakeHeliosShutterLevel() { return shutter_level; }

extern "C" int FakeHeliosLastFlags() { return last_flags; }

extern "C" int WriteFrameHighResolution(unsigned int, int, std::uint8_t flags,
                                        FakeHeliosPoint* points, int count) {
  last_flags = flags;
  last_frame.assign(points, points + count);
  return 1;
}

extern "C" int FakeHeliosFrameSize() {
  return static_cast<int>(last_frame.size());
}

extern "C" std::uint16_t FakeHeliosFrameValue(int index, int channel) {
  const auto& point = last_frame.at(static_cast<std::size_t>(index));
  switch (channel) {
    case 0: return point.x;
    case 1: return point.y;
    case 2: return point.r;
    case 3: return point.g;
    case 4: return point.b;
    default: return 0;
  }
}
