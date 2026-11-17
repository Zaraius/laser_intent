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
bool present = true;   // DAC physically plugged in
bool opened = false;   // SDK has it open (reset by CloseDevices, lost on unplug)
int open_calls = 0;
bool usable() { return present && opened; }
}

extern "C" int OpenDevices() {
  ++open_calls;
  opened = present;
  return opened ? 1 : 0;
}
extern "C" int GetStatus(unsigned int) { return usable() ? 1 : -1000; }
extern "C" int GetIsClosed(unsigned int) { return usable() ? 0 : 1; }
extern "C" int CloseDevices() { opened = false; return 1; }
extern "C" int Stop(unsigned int) {
  if (!usable()) return -1000;
  ++stop_calls;
  return 1;
}
extern "C" int SetShutter(unsigned int, bool level) {
  if (!usable()) return -1000;
  shutter_level = level;
  return 1;
}
extern "C" void FakeHeliosSetPresent(bool value) { present = value; }
extern "C" int FakeHeliosOpenCalls() { return open_calls; }
extern "C" int FakeHeliosStopCalls() { return stop_calls; }
extern "C" int FakeHeliosShutterLevel() { return shutter_level; }

extern "C" int FakeHeliosLastFlags() { return last_flags; }

extern "C" int WriteFrameHighResolution(unsigned int, int, std::uint8_t flags,
                                        FakeHeliosPoint* points, int count) {
  if (!usable()) return -1000;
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
