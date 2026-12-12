/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __CWB_NOTIFIER_H__
#define __CWB_NOTIFIER_H__

#include <stdint.h>

#include <condition_variable>
#include <mutex>
#include <thread>

namespace sdm {

/*
 * Tells citsensorservice when to capture the screen content above the under-display light
 * sensor through CWB, as the stock clientRGBNotifier (libclient2slpi.notifier.so) does:
 *
 *  - on the first frame after ro.vendor.cwb.timeout ms (300 by default) without a capture, and
 *  - after 150 ms idle for longer bursts. Short bursts keep their last pending update
 *    until the normal capture interval expires.
 *
 * Captures are requested from a worker thread, so NotifyFrameUpdate() never blocks on binder.
 */
class CwbNotifier {
 public:
  CwbNotifier();
  ~CwbNotifier();

  // Call for every frame that has updating app layers.
  void NotifyFrameUpdate();
  void Reset();

 private:
  void WorkerLoop();
  bool RequestCapture();

  std::mutex mutex_;
  std::condition_variable cv_;
  std::thread worker_;
  bool exit_ = false;
  bool capture_pending_ = false;
  uint32_t burst_frames_ = 0;
  uint64_t generation_ = 0;
  int64_t retry_at_ns_ = 0;
  uint32_t retries_ = 0;
  int64_t last_frame_ns_ = 0;
  int64_t last_capture_ns_ = 0;
  int64_t capture_interval_ns_ = 0;
};

}  // namespace sdm

#endif  // __CWB_NOTIFIER_H__
