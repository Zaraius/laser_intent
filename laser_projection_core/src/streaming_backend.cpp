#include "laser_projection_core/streaming_backend.hpp"
#include <algorithm>

namespace laser_projection {

StreamingBackend::StreamingBackend(std::shared_ptr<LaserBackend> inner,
                                   std::chrono::milliseconds hold)
    : inner_(std::move(inner)), hold_(hold) {}

StreamingBackend::~StreamingBackend() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  wake_.notify_all();
  if (thread_.joinable()) thread_.join();
  inner_->blackout();
}

bool StreamingBackend::initialize() {
  if (thread_.joinable()) return true;
  // Start the output thread even if no DAC is present yet: a backend that can
  // reconnect (Helios) will pick it up when it is plugged in.
  const bool ok = inner_->initialize();
  thread_ = std::thread(&StreamingBackend::run, this);
  return ok;
}

bool StreamingBackend::send_frame(const std::vector<LaserPoint>& points, double scan_rate) {
  std::lock_guard<std::mutex> lock(mutex_);
  frame_ = std::make_shared<const std::vector<LaserPoint>>(points);
  scan_rate_ = scan_rate;
  valid_until_ = Clock::now() + hold_;
  blackout_requested_ = false;
  wake_.notify_all();
  return last_write_ok_;
}

bool StreamingBackend::blackout() {
  std::lock_guard<std::mutex> lock(mutex_);
  frame_.reset();
  blackout_requested_ = true;
  wake_.notify_all();
  return true;
}

void StreamingBackend::keep_alive() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (frame_) valid_until_ = Clock::now() + hold_;
}

void StreamingBackend::run() {
  std::unique_lock<std::mutex> lock(mutex_);
  bool dark = false;  // unknown at start; the first idle pass blacks out once
  while (!stopping_) {
    const bool have_frame = frame_ && Clock::now() < valid_until_;
    if (!have_frame) {
      if (!dark || blackout_requested_) {
        blackout_requested_ = false;
        lock.unlock();
        inner_->blackout();
        lock.lock();
        dark = true;
      }
      wake_.wait_for(lock, std::chrono::milliseconds(5));
      continue;
    }
    const auto frame = frame_;
    const double scan_rate = scan_rate_;
    lock.unlock();
    // Helios blocks here until the DAC has room, which paces the loop.
    const bool ok = inner_->send_frame(*frame, scan_rate);
    if (!ok) inner_->blackout();
    lock.lock();
    last_write_ok_ = ok;
    dark = !ok;
    // Keep at most ~one frame queued ahead; also paces backends that never block (UDP).
    const double frame_seconds =
        scan_rate > 0.0 ? static_cast<double>(frame->size()) / scan_rate : 0.1;
    const auto half_frame = std::chrono::duration<double>(
        ok ? std::clamp(0.5 * frame_seconds, 0.001, 0.25) : 0.05);
    wake_.wait_for(lock, std::chrono::duration_cast<std::chrono::microseconds>(half_frame),
                   [this, &frame] { return stopping_ || frame_ != frame; });
  }
}

}  // namespace laser_projection
