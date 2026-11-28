/*
 * Copyright (C) 2021-2024 The LineageOS Project
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "AreaCapture.h"

#include <android-base/properties.h>
#include <gui/AidlUtil.h>
#include <gui/SurfaceComposerClient.h>
#include <gui/SyncScreenCaptureListener.h>
#include <ui/DisplayState.h>
#include <ui/PixelFormat.h>

using android::DisplayCaptureArgs;
using android::GraphicBuffer;
using android::IBinder;
using android::Rect;
using android::ScreenshotClient;
using android::sp;
using android::SurfaceComposerClient;
using android::SyncScreenCaptureListener;
using android::base::GetProperty;
using android::gui::ScreenCaptureResults;
using android::gui::aidl_utils::toARect;
using android::ui::PixelFormat;

namespace aidl {
namespace vendor {
namespace lineage {
namespace oplus_als {

AreaCapture::AreaCapture() {
    const auto grabrect = GetProperty("vendor.sensors.als_correction.grabrect", "");
    std::istringstream is(grabrect);
    int left = 0, top = 0, right = 0, bottom = 0;

    if (!(is >> left >> top >> right >> bottom) || left < 0 || top < 0 ||
        right <= left || bottom <= top) {
        ALOGE("Invalid or missing screenshot grab area config: '%s'; disabling display compensation",
              grabrect.c_str());
        return;
    }

    ALOGI("Screenshot grab area: %d %d %d %d", left, top, right, bottom);
    m_screenshot_rect = Rect(left, top, right, bottom);
    m_has_screenshot_rect = true;
}

// See frameworks/base/services/core/jni/com_android_server_display_DisplayControl.cpp and
// frameworks/base/core/java/android/view/SurfaceControl.java
sp<IBinder> AreaCapture::getInternalDisplayToken() {
    const auto displayIds = SurfaceComposerClient::getPhysicalDisplayIds();
    if (displayIds.empty()) {
        ALOGE("No physical display IDs available");
        return nullptr;
    }
    return SurfaceComposerClient::getPhysicalDisplayToken(displayIds[0]);
}

ndk::ScopedAStatus AreaCapture::getAreaBrightness(AreaRgbCaptureResult* _aidl_return) {
    if (!m_has_screenshot_rect || _aidl_return == nullptr) {
        return ndk::ScopedAStatus::fromServiceSpecificError(-1);
    }

    sp<IBinder> displayToken = getInternalDisplayToken();
    if (displayToken == nullptr) {
        return ndk::ScopedAStatus::fromServiceSpecificError(-1);
    }

    DisplayCaptureArgs displayCaptureArgs;
    displayCaptureArgs.displayToken = displayToken;
    displayCaptureArgs.captureArgs.pixelFormat = ::android::PIXEL_FORMAT_RGBA_8888;
    displayCaptureArgs.captureArgs.sourceCrop = toARect(m_screenshot_rect);
    displayCaptureArgs.width = m_screenshot_rect.getWidth();
    displayCaptureArgs.height = m_screenshot_rect.getHeight();
    displayCaptureArgs.captureArgs.secureLayerMode = ::android::gui::SecureLayerMode::Capture;

    sp<SyncScreenCaptureListener> captureListener = new SyncScreenCaptureListener();
    if (ScreenshotClient::captureDisplay(displayCaptureArgs, captureListener) !=
        ::android::NO_ERROR) {
        ALOGE("Capture failed");
        return ndk::ScopedAStatus::fromServiceSpecificError(-1);
    }

    auto captureResults = captureListener->waitForResults();
    if (!captureResults.fenceResult.ok() || captureResults.buffer == nullptr) {
        ALOGE("Fence result or buffer error");
        return ndk::ScopedAStatus::fromServiceSpecificError(-1);
    }

    uint8_t* out = nullptr;
    if (captureResults.buffer->lock(GraphicBuffer::USAGE_SW_READ_OFTEN,
                                    reinterpret_cast<void**>(&out)) != ::android::OK ||
        out == nullptr) {
        ALOGE("Failed to lock capture buffer");
        return ndk::ScopedAStatus::fromServiceSpecificError(-1);
    }

    auto resultWidth = captureResults.buffer->getWidth();
    auto resultHeight = captureResults.buffer->getHeight();
    auto stride = captureResults.buffer->getStride();
    if (resultWidth == 0 || resultHeight == 0) {
        captureResults.buffer->unlock();
        ALOGE("Empty capture buffer");
        return ndk::ScopedAStatus::fromServiceSpecificError(-1);
    }

    // we can sum this directly on linear light
    uint32_t rsum = 0, gsum = 0, bsum = 0;
    for (int y = 0; y < resultHeight; y++) {
        for (int x = 0; x < resultWidth; x++) {
            rsum += out[y * (stride * 4) + x * 4];
            gsum += out[y * (stride * 4) + x * 4 + 1];
            bsum += out[y * (stride * 4) + x * 4 + 2];
        }
    }

    float max = resultWidth * resultHeight;
    _aidl_return->r = rsum / max;
    _aidl_return->g = gsum / max;
    _aidl_return->b = bsum / max;

    captureResults.buffer->unlock();

    return ndk::ScopedAStatus::ok();
}

}  // namespace oplus_als
}  // namespace lineage
}  // namespace vendor
}  // namespace aidl
