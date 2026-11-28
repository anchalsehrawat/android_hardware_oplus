/*
 * Copyright (C) 2026 The LineageOS Project
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "libshims_camera.oplus"

#include <aidl/android/hardware/graphics/common/PlaneLayout.h>
#include <aidl/android/hardware/graphics/common/PlaneLayoutComponentType.h>
#include <android/hardware/graphics/mapper/4.0/IMapper.h>
#include <android/hardware_buffer.h>
#include <gralloctypes/Gralloc4.h>
#include <log/log.h>
#include <utils/Errors.h>
#include <vndk/hardware_buffer.h>

#include <cstdint>
#include <cstring>
#include <vector>

namespace {

using aidl::android::hardware::graphics::common::PlaneLayout;
using aidl::android::hardware::graphics::common::PlaneLayoutComponentType;
using android::hardware::hidl_vec;
using android::hardware::graphics::mapper::V4_0::Error;
using android::hardware::graphics::mapper::V4_0::IMapper;

constexpr uint32_t HAL_PIXEL_FORMAT_YCbCr_420_P010_VENUS = 0x7FA30C0A;

android::sp<IMapper> getMapper() {
    static android::sp<IMapper> sMapper = IMapper::getService();
    return sMapper;
}

bool getPlaneLayouts(const native_handle_t* handle, std::vector<PlaneLayout>* outLayouts) {
    auto mapper = getMapper();
    if (mapper == nullptr || handle == nullptr) {
        return false;
    }

    Error err = Error::NO_RESOURCES;
    hidl_vec<uint8_t> encoded;
    auto ret = mapper->get(const_cast<native_handle_t*>(handle),
                           android::gralloc4::MetadataType_PlaneLayouts,
                           [&](const auto& tmpError, const auto& tmpMetadata) {
                               err = tmpError;
                               if (err == Error::NONE) {
                                   encoded = tmpMetadata;
                               }
                           });
    if (!ret.isOk() || err != Error::NONE) {
        ALOGE("IMapper::get(PLANE_LAYOUTS) failed: ok=%d err=%d", ret.isOk(),
              static_cast<int>(err));
        return false;
    }

    android::status_t status = android::gralloc4::decodePlaneLayouts(encoded, outLayouts);
    if (status != android::OK) {
        ALOGE("decodePlaneLayouts failed: %d", status);
        return false;
    }
    return true;
}

}  // namespace

extern "C" int OHardwareBuffer_lockPlanes(AHardwareBuffer* buffer, uint64_t usage, int32_t fence,
                                          const ARect* rect, AHardwareBuffer_Planes* outPlanes) {
    if (!buffer || !outPlanes) {
        return android::BAD_VALUE;
    }

    AHardwareBuffer_Desc desc{};
    AHardwareBuffer_describe(buffer, &desc);
    if (desc.format != HAL_PIXEL_FORMAT_YCbCr_420_P010_VENUS) {
        return AHardwareBuffer_lockPlanes(buffer, usage, fence, rect, outPlanes);
    }

    // AOSP's AHardwareBuffer_formatIsYuv() does not recognize QTI's vendor format
    // HAL_PIXEL_FORMAT_YCbCr_420_P010_VENUS (0x7FA30C0A), causing AHardwareBuffer_lockPlanes()
    // to fall back to single-plane lockAsync() with planes[1..2] zeroed out.
    // Query Gralloc4 PLANE_LAYOUTS and lock via AHardwareBuffer_lock() to populate Y/Cb/Cr planes.
    const native_handle_t* handle = AHardwareBuffer_getNativeHandle(buffer);
    std::vector<PlaneLayout> planeLayouts;
    if (!getPlaneLayouts(handle, &planeLayouts)) {
        return AHardwareBuffer_lockPlanes(buffer, usage, fence, rect, outPlanes);
    }

    void* base = nullptr;
    int lockErr = AHardwareBuffer_lock(buffer, usage, fence, rect, &base);
    if (lockErr != 0) {
        outPlanes->planeCount = 0;
        std::memset(outPlanes->planes, 0, sizeof(outPlanes->planes));
        return lockErr;
    }

    std::memset(outPlanes->planes, 0, sizeof(outPlanes->planes));

    uint8_t* yData = nullptr;
    uint8_t* cbData = nullptr;
    uint8_t* crData = nullptr;
    uint32_t yStride = 0;
    uint32_t cStride = 0;
    uint32_t cStep = 0;

    for (const auto& layout : planeLayouts) {
        for (const auto& comp : layout.components) {
            if (!android::gralloc4::isStandardPlaneLayoutComponentType(comp.type)) {
                continue;
            }
            if (layout.sampleIncrementInBits % 8 != 0) {
                continue;
            }
            uint8_t* ptr = static_cast<uint8_t*>(base) + layout.offsetInBytes +
                           (comp.offsetInBits / 8);
            auto type = static_cast<PlaneLayoutComponentType>(comp.type.value);
            switch (type) {
                case PlaneLayoutComponentType::Y:
                    yData = ptr;
                    yStride = static_cast<uint32_t>(layout.strideInBytes);
                    break;
                case PlaneLayoutComponentType::CB:
                    cbData = ptr;
                    cStride = static_cast<uint32_t>(layout.strideInBytes);
                    cStep = static_cast<uint32_t>(layout.sampleIncrementInBits / 8);
                    break;
                case PlaneLayoutComponentType::CR:
                    crData = ptr;
                    cStride = static_cast<uint32_t>(layout.strideInBytes);
                    cStep = static_cast<uint32_t>(layout.sampleIncrementInBits / 8);
                    break;
                default:
                    break;
            }
        }
    }

    if (!yData || !cbData || !crData || yStride == 0 || cStride == 0) {
        ALOGE("Incomplete P010_VENUS plane layout: y=%p cb=%p cr=%p yStride=%u cStride=%u",
              yData, cbData, crData, yStride, cStride);
        AHardwareBuffer_unlock(buffer, nullptr);
        outPlanes->planeCount = 0;
        return android::BAD_VALUE;
    }

    outPlanes->planeCount = 3;
    outPlanes->planes[0].data = yData;
    outPlanes->planes[0].pixelStride = 2;
    outPlanes->planes[0].rowStride = yStride;
    outPlanes->planes[1].data = cbData;
    outPlanes->planes[1].pixelStride = cStep;
    outPlanes->planes[1].rowStride = cStride;
    outPlanes->planes[2].data = crData;
    outPlanes->planes[2].pixelStride = cStep;
    outPlanes->planes[2].rowStride = cStride;

    return 0;
}
