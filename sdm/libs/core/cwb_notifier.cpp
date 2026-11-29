/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "cwb_notifier.h"

#include <cutils/properties.h>
#include <pthread.h>
#include <stdlib.h>
#include <utils/SystemClock.h>
#include <utils/debug.h>
#include <vendor/xiaomi/sensor/citsensorservice/2.0/ICitSensorService.h>

#include <chrono>

#define __CLASS__ "CwbNotifier"

namespace sdm {

using ::android::sp;
using ::android::wp;
using ::android::hardware::hidl_death_recipient;
using ::android::hidl::base::V1_0::IBase;
using ::vendor::xiaomi::sensor::citsensorservice::V2_0::ICitSensorService;
using ::vendor::xiaomi::sensor::citsensorservice::V2_0::oem_msg;

namespace {

constexpr char kCaptureIntervalProp[] = "ro.vendor.cwb.timeout";
constexpr int kDefaultCaptureIntervalMs = 300;

constexpr std::chrono::milliseconds kScreenIdleTimeout(150);
constexpr uint32_t kMinBurstFrames = 5;

// citsensorservice only looks at data[1], the request.
constexpr int32_t kOemMsgSensorType = 0x1fa26a7;
constexpr float kOemMsgArg = 1.0f;
constexpr float kOemMsgRequestFramebuffer = -9.0f;

class CitSensorServiceClient : public hidl_death_recipient {
 public:
  sp<ICitSensorService> GetService() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (service_ != nullptr) {
      return service_;
    }

    // It starts in late_start, after the first frames, so only log once.
    service_ = ICitSensorService::tryGetService("default");
    if (service_ == nullptr) {
      if (!missing_logged_) {
        DLOGW("citsensorservice is not available");
        missing_logged_ = true;
      }
      return nullptr;
    }

    DLOGI("Got citsensorservice");
    missing_logged_ = false;
    auto ret = service_->linkToDeath(this, 0 /* cookie */);
    if (!ret.isOk() || !ret) {
      DLOGW("Failed to link to citsensorservice death");
    }

    return service_;
  }

  void serviceDied(uint64_t /* cookie */, const wp<IBase> & /* who */) override {
    std::lock_guard<std::mutex> lock(mutex_);

    DLOGW("citsensorservice died, dropping handle");
    service_ = nullptr;
  }

 private:
  std::mutex mutex_;
  sp<ICitSensorService> service_ = nullptr;
  bool missing_logged_ = false;
};

}  // namespace

CwbNotifier::CwbNotifier() {
  char value[PROPERTY_VALUE_MAX] = {};
  int interval_ms = kDefaultCaptureIntervalMs;
  if (property_get(kCaptureIntervalProp, value, nullptr) > 0) {
    interval_ms = atoi(value);
    if (interval_ms < 0) {
      interval_ms = kDefaultCaptureIntervalMs;
    }
  }
  capture_interval_ns_ = static_cast<int64_t>(interval_ms) * 1000000;

  worker_ = std::thread(&CwbNotifier::WorkerLoop, this);
  pthread_setname_np(worker_.native_handle(), "cwb_notifier");
}

CwbNotifier::~CwbNotifier() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    exit_ = true;
  }
  cv_.notify_one();
  worker_.join();
}

void CwbNotifier::NotifyFrameUpdate() {
  int64_t now = android::elapsedRealtimeNano();

  {
    std::lock_guard<std::mutex> lock(mutex_);
    burst_frames_++;
    if (now - last_capture_ns_ > capture_interval_ns_) {
      last_capture_ns_ = now;
      capture_pending_ = true;
    }
  }
  cv_.notify_one();
}

void CwbNotifier::WorkerLoop() {
  std::unique_lock<std::mutex> lock(mutex_);

  while (!exit_) {
    if (capture_pending_) {
      capture_pending_ = false;
      lock.unlock();
      RequestCapture();
      lock.lock();
      continue;
    }

    if (burst_frames_ == 0) {
      cv_.wait(lock);
      continue;
    }

    uint32_t frames = burst_frames_;
    if (cv_.wait_for(lock, kScreenIdleTimeout,
                     [&] { return exit_ || capture_pending_ || burst_frames_ != frames; })) {
      continue;
    }

    // The screen went idle.
    if (burst_frames_ > kMinBurstFrames) {
      capture_pending_ = true;
    }
    burst_frames_ = 0;
  }
}

void CwbNotifier::RequestCapture() {
  static sp<CitSensorServiceClient> client = new CitSensorServiceClient();

  sp<ICitSensorService> service = client->GetService();
  if (service == nullptr) {
    return;
  }

  oem_msg msg = {};
  msg.sensorType = kOemMsgSensorType;
  msg.data[0] = kOemMsgArg;
  msg.data[1] = kOemMsgRequestFramebuffer;

  DLOGV("Requesting CWB capture");
  auto ret = service->msg_transfer(msg, [](const oem_msg & /* result */) {});
  if (!ret.isOk()) {
    DLOGW("Failed to request CWB capture from citsensorservice: %s", ret.description().c_str());
  }
}

}  // namespace sdm
