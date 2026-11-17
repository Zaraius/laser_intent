#pragma once

#include "laser_projection_core/projector.hpp"
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace laser_projection {

// Wraps a backend with an output thread that keeps re-sending the latest frame.
//
// Safety model ("dead man's switch"):
//  - Every frame expires `hold` after it was last submitted (send_frame/keep_alive).
//    If the caller stops refreshing it (node hung, TF loop stuck), the thread blacks out.
//  - Paired with a DAC that plays each frame only once (Helios single mode), the DAC
//    also goes dark by itself if this whole process dies, after at most ~2 frames.
//
// After initialize(), only the output thread talks to the inner backend.
class StreamingBackend final : public LaserBackend {
public:
  StreamingBackend(std::shared_ptr<LaserBackend> inner, std::chrono::milliseconds hold);
  ~StreamingBackend() override;  // stops the thread, then blacks out the inner backend
  StreamingBackend(const StreamingBackend&) = delete;
  StreamingBackend& operator=(const StreamingBackend&) = delete;

  bool initialize() override;
  // Queues the frame for repeated output. Returns false if the most recent real
  // write failed (the thread has blacked out in that case).
  bool send_frame(const std::vector<LaserPoint>& points, double scan_rate) override;
  bool blackout() override;  // asynchronous; the thread blanks the DAC within ms
  void keep_alive();         // re-arms the current frame's expiry without changing it

private:
  using Clock = std::chrono::steady_clock;
  void run();

  std::shared_ptr<LaserBackend> inner_;
  const std::chrono::milliseconds hold_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::shared_ptr<const std::vector<LaserPoint>> frame_;  // guarded by mutex_
  double scan_rate_{};                                    // guarded by mutex_
  Clock::time_point valid_until_{};                       // guarded by mutex_
  bool blackout_requested_{false};                        // guarded by mutex_
  bool stopping_{false};                                  // guarded by mutex_
  bool last_write_ok_{true};                              // guarded by mutex_
  std::thread thread_;
};

}  // namespace laser_projection
