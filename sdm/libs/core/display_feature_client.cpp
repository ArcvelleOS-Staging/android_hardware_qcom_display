/*
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Reimplements the stock Xiaomi CoreInterface::HandleDisplayRequest(), which forwards display
 * events to the displayfeature HAL.
 */

#include <cutils/properties.h>
#include <string.h>
#include <core/core_interface.h>
#include <utils/debug.h>
#include <vendor/xiaomi/hardware/displayfeature/1.0/IDisplayFeature.h>

#include <mutex>

#define __CLASS__ "CoreInterface"

namespace sdm {

using ::android::sp;
using ::android::wp;
using ::android::hardware::hidl_death_recipient;
using ::android::hidl::base::V1_0::IBase;
using ::vendor::xiaomi::hardware::displayfeature::V1_0::IDisplayFeature;

namespace {

constexpr char kDisplayFeatureServiceStateProp[] = "init.svc.vendor.displayfeature-hal-1-0";

class DisplayFeatureClient : public hidl_death_recipient {
 public:
  sp<IDisplayFeature> GetService() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (service_ != nullptr) {
      return service_;
    }

    // Don't wait on servicemanager from the composition path for a HAL that isn't up yet.
    char state[PROPERTY_VALUE_MAX] = {};
    if (property_get(kDisplayFeatureServiceStateProp, state, "") <= 0 ||
        strcmp(state, "running") != 0) {
      return nullptr;
    }

    DLOGI("get displayfeature service!");
    service_ = IDisplayFeature::tryGetService("default");
    if (service_ == nullptr) {
      DLOGW("Query DisplayFeature service returned null!");
      return nullptr;
    }

    auto ret = service_->linkToDeath(this, 1 /* cookie */);
    if (!ret.isOk() || !ret) {
      DLOGW("Failed to link to displayfeature death");
    }

    return service_;
  }

  void serviceDied(uint64_t /* cookie */, const wp<IBase> & /* who */) override {
    std::lock_guard<std::mutex> lock(mutex_);

    DLOGW("displayfeature HAL died, dropping handle");
    service_ = nullptr;
  }

 private:
  std::mutex mutex_;
  sp<IDisplayFeature> service_ = nullptr;
};

}  // namespace

void CoreInterface::HandleDisplayRequest(int32_t display_index, int32_t message, int32_t value) {
  static sp<DisplayFeatureClient> client = new DisplayFeatureClient();

  sp<IDisplayFeature> service = client->GetService();
  if (service == nullptr) {
    return;
  }

  uint32_t index = (static_cast<uint32_t>(display_index) << 16) | static_cast<uint32_t>(message);
  DLOGI("HandleDisplayRequest sendmessage: %d, %d, value %d", display_index, message, value);

  auto ret = service->sendMessage(index, static_cast<uint32_t>(value), "");
  if (!ret.isOk()) {
    DLOGE("Failed to sendMessage to DisplayFeature: %s", ret.description().c_str());
  }
}

}  // namespace sdm
