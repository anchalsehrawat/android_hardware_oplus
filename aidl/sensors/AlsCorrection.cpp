/*
 * Copyright (C) 2021-2024 The LineageOS Project
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "AlsCorrection"

#include "AlsCorrection.h"

#include <android-base/properties.h>
#include <android/binder_manager.h>
#include <log/log.h>
#include <tinyxml2.h>
#include <utils/Timers.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

using aidl::vendor::lineage::oplus_als::AreaRgbCaptureResult;
using aidl::vendor::lineage::oplus_als::IAreaCapture;
using android::base::GetBoolProperty;
using android::base::GetProperty;
using tinyxml2::XMLDocument;
using tinyxml2::XMLElement;

#define ALS_CALI_DIR "/proc/sensor/als_cali/"
#define BRIGHTNESS_DIR "/sys/class/backlight/panel0-backlight/"

namespace android {
namespace hardware {
namespace sensors {
namespace V2_1 {
namespace implementation {

namespace {

static const char* kRgbwMaxLuxPaths[4] = {
    ALS_CALI_DIR "red_max_lux",
    ALS_CALI_DIR "green_max_lux",
    ALS_CALI_DIR "blue_max_lux",
    ALS_CALI_DIR "white_max_lux",
};

struct AlsConfig {
    bool valid = false;

    float rgbw_max_lux[4] = {};
    float rgbw_max_lux_cal[4] = {};
    float rgbw_ratio[4] = {};
    float rgbw_poly[4][4] = {};  // [channel][Comp1, Comp2, Comp3, CompDel]
    float grayscale_weights[3] = {};

    float raw_rou_coe_level[4] = {0.15f, 0.07f, 0.14f, 0.06f};
    float raw_rou_coe_level_special_1 = -1.0f;
    float cal_coe = 1000.0f;

    // SeperateLux piecewise gain parameters
    int ret_type = 0;
    int paragraph_count = 0;
    int seperate_lux_threshold = 1000;
    float seperate_points[4] = {};
    float sp_val1[5] = {};
    float sp_val2[5] = {};

    // PWM brightness-to-leakage scaling parameters
    int pwm_function_type = 0;
    float pwm_sp[3] = {};
    float pwm_param[9] = {};
    bool pwm_seg2_shifted = false;

    // SpecialCustom
    float max_level = 1023.0f;
    float low_light_accuracy = 3.0f;
    bool brightness_from_event = false;
};

struct AlsState {
    nsecs_t last_screenshot_ns = 0;
    nsecs_t last_connect_try_ns = 0;
    nsecs_t last_warn_ns = 0;
    AreaRgbCaptureResult last_screenshot = {0.0f, 0.0f, 0.0f};
    bool has_screenshot = false;
    int logged_samples = 0;
};

static std::mutex gMutex;
static AlsConfig gConf;
static AlsState gState;
static std::shared_ptr<IAreaCapture> gService;

template <typename T>
T readSysfs(const char* path, const T& def) {
    std::ifstream file(path);
    T result;
    file >> result;
    return file.fail() ? def : result;
}

bool parseFloat(const char* text, float& out) {
    if (text == nullptr) return false;
    char* end = nullptr;
    float val = std::strtof(text, &end);
    if (end == text || !std::isfinite(val)) return false;
    out = val;
    return true;
}

bool parseInt(const char* text, int& out) {
    if (text == nullptr) return false;
    char* end = nullptr;
    long val = std::strtol(text, &end, 10);
    if (end == text) return false;
    out = static_cast<int>(val);
    return true;
}

bool readChildFloat(XMLElement* parent, const char* childName, float& out) {
    if (parent == nullptr) return false;
    XMLElement* child = parent->FirstChildElement(childName);
    if (child == nullptr) return false;
    return parseFloat(child->GetText(), out);
}

bool readChildInt(XMLElement* parent, const char* childName, int& out) {
    if (parent == nullptr) return false;
    XMLElement* child = parent->FirstChildElement(childName);
    if (child == nullptr) return false;
    return parseInt(child->GetText(), out);
}

bool loadXmlConfig(const char* xmlPath, AlsConfig& conf) {
    XMLDocument doc;
    if (doc.LoadFile(xmlPath) != tinyxml2::XML_SUCCESS) {
        return false;
    }

    XMLElement* root = doc.FirstChildElement("Attributes");
    XMLElement* args = root ? root->FirstChildElement("Args") : nullptr;
    if (args == nullptr) {
        ALOGE("Invalid fusionlight XML structure in %s", xmlPath);
        return false;
    }

    static const char* kChanNames[4] = {"R", "G", "B", "W"};
    static const char* kMaxNames[4] = {"RMax", "GMax", "BMax", "WMax"};
    static const char* kMaxCalNames[4] = {"RMaxCal", "GMaxCal", "BMaxCal", "WMaxCal"};
    static const char* kComp1Names[4] = {"RComp1", "GComp1", "BComp1", "WComp1"};
    static const char* kComp2Names[4] = {"RComp2", "GComp2", "BComp2", "WComp2"};
    static const char* kComp3Names[4] = {"RComp3", "GComp3", "BComp3", "WComp3"};
    static const char* kCompDelNames[4] = {"RCompDel", "GCompDel", "BCompDel", "WCompDel"};

    for (int i = 0; i < 4; ++i) {
        XMLElement* elem = args->FirstChildElement(kChanNames[i]);
        if (!readChildFloat(elem, kMaxNames[i], conf.rgbw_max_lux[i]) ||
            !readChildFloat(elem, kMaxCalNames[i], conf.rgbw_max_lux_cal[i]) ||
            !readChildFloat(elem, kComp1Names[i], conf.rgbw_poly[i][0]) ||
            !readChildFloat(elem, kComp2Names[i], conf.rgbw_poly[i][1]) ||
            !readChildFloat(elem, kComp3Names[i], conf.rgbw_poly[i][2]) ||
            !readChildFloat(elem, kCompDelNames[i], conf.rgbw_poly[i][3])) {
            ALOGE("Missing or invalid RGBW channel %s in %s", kChanNames[i], xmlPath);
            return false;
        }
    }

    XMLElement* gray = args->FirstChildElement("Gray");
    if (!readChildFloat(gray, "Grayscale1", conf.grayscale_weights[0]) ||
        !readChildFloat(gray, "Grayscale2", conf.grayscale_weights[1]) ||
        !readChildFloat(gray, "Grayscale3", conf.grayscale_weights[2])) {
        ALOGE("Missing or invalid Gray section in %s", xmlPath);
        return false;
    }

    XMLElement* cal = args->FirstChildElement("Cal");
    if (!readChildFloat(cal, "RawRouCoeLevel1", conf.raw_rou_coe_level[0]) ||
        !readChildFloat(cal, "RawRouCoeLevel2", conf.raw_rou_coe_level[1]) ||
        !readChildFloat(cal, "RawRouCoeLevel3", conf.raw_rou_coe_level[2]) ||
        !readChildFloat(cal, "RawRouCoeLevel4", conf.raw_rou_coe_level[3]) ||
        !readChildFloat(cal, "CalCoe", conf.cal_coe)) {
        ALOGE("Missing or invalid Cal section in %s", xmlPath);
        return false;
    }

    if (XMLElement* sep = args->FirstChildElement("SeperateLux")) {
        readChildInt(sep, "RetType", conf.ret_type);
        readChildInt(sep, "ParagraphCount", conf.paragraph_count);
        readChildInt(sep, "SeperateLuxThreshold", conf.seperate_lux_threshold);
        readChildFloat(sep, "SeperatePoint1", conf.seperate_points[0]);
        readChildFloat(sep, "SeperatePoint2", conf.seperate_points[1]);
        readChildFloat(sep, "SeperatePoint3", conf.seperate_points[2]);
        readChildFloat(sep, "SeperatePoint4", conf.seperate_points[3]);
        readChildFloat(sep, "SP1value1", conf.sp_val1[0]);
        readChildFloat(sep, "SP1value2", conf.sp_val2[0]);
        readChildFloat(sep, "SP2value1", conf.sp_val1[1]);
        readChildFloat(sep, "SP2value2", conf.sp_val2[1]);
        readChildFloat(sep, "SP3value1", conf.sp_val1[2]);
        readChildFloat(sep, "SP3value2", conf.sp_val2[2]);
        readChildFloat(sep, "SP4value1", conf.sp_val1[3]);
        readChildFloat(sep, "SP4value2", conf.sp_val2[3]);
        readChildFloat(sep, "SP5value1", conf.sp_val1[4]);
        readChildFloat(sep, "SP5value2", conf.sp_val2[4]);
    }

    if (XMLElement* pwm = args->FirstChildElement("PWMFunction")) {
        readChildInt(pwm, "PWMFunctionType", conf.pwm_function_type);
        readChildFloat(pwm, "PWMSeperatePoint1", conf.pwm_sp[0]);
        readChildFloat(pwm, "PWMSeperatePoint2", conf.pwm_sp[1]);
        readChildFloat(pwm, "PWMSeperatePoint3", conf.pwm_sp[2]);
        readChildFloat(pwm, "PWMParameter1", conf.pwm_param[0]);
        readChildFloat(pwm, "PWMParameter2", conf.pwm_param[1]);
        readChildFloat(pwm, "PWMParameter3", conf.pwm_param[2]);
        readChildFloat(pwm, "PWMParameter4", conf.pwm_param[3]);
        readChildFloat(pwm, "PWMParameter5", conf.pwm_param[4]);
        readChildFloat(pwm, "PWMParameter6", conf.pwm_param[5]);
        readChildFloat(pwm, "PWMParameter7", conf.pwm_param[6]);
        readChildFloat(pwm, "PWMParameter8", conf.pwm_param[7]);
        readChildFloat(pwm, "PWMParameter9", conf.pwm_param[8]);
    }

    if (XMLElement* custom = args->FirstChildElement("SpecialCustom")) {
        readChildFloat(custom, "MaxLevel", conf.max_level);
        readChildFloat(custom, "LowLightAccuracy", conf.low_light_accuracy);
        readChildFloat(custom, "raw_rou_coe_level_special_1", conf.raw_rou_coe_level_special_1);
        int brFromEvent = 0;
        if (readChildInt(custom, "BrightnessFromEvent", brFromEvent)) {
            conf.brightness_from_event = (brFromEvent != 0);
        }
    }

    return true;
}

double evalPoly3(const float poly[4], double x) {
    return static_cast<double>(poly[0]) * x * x * x +
           static_cast<double>(poly[1]) * x * x +
           static_cast<double>(poly[2]) * x +
           static_cast<double>(poly[3]);
}

float evalPoly2(float a, float b, float c, float x) {
    return (a * x * x) + (b * x) + c;
}

float computeRouCoe(const AlsConfig& conf, float rawAdj, float c, float period) {
    const float baseRou = (conf.raw_rou_coe_level_special_1 > 0.0f)
                              ? conf.raw_rou_coe_level_special_1
                              : conf.raw_rou_coe_level[0];

    if (rawAdj <= static_cast<float>(conf.seperate_lux_threshold) ||
        conf.paragraph_count <= 0) {
        return baseRou;
    }

    float ret = c;
    if (conf.ret_type == 1) {
        if (c > 0.0f) {
            ret = rawAdj / c;
        }
    } else if (conf.ret_type == 2) {
        ret = c / 1000.0f;
    } else if (conf.ret_type == 3) {
        ret = (period >= 0.25f) ? (c * 1000.0f / period) : (c * 4000.0f);
    }

    if (!std::isfinite(ret)) {
        return baseRou;
    }

    float rou = baseRou;
    if (conf.paragraph_count == 5 || (conf.paragraph_count == 6 && rawAdj > 1000.0f)) {
        if (ret <= conf.seperate_points[0]) {
            rou = conf.sp_val1[0] * ret + conf.sp_val2[0];
        } else if (ret <= conf.seperate_points[1]) {
            rou = conf.sp_val1[1] * ret + conf.sp_val2[1];
        } else if (ret <= conf.seperate_points[2]) {
            rou = conf.sp_val1[2] * ret + conf.sp_val2[2];
        } else if (ret <= conf.seperate_points[3]) {
            rou = conf.sp_val1[3] * ret + conf.sp_val2[3];
        } else {
            rou = conf.sp_val1[4] * ret + conf.sp_val2[4];
        }
    } else if (conf.paragraph_count == 4) {
        if (ret <= conf.seperate_points[0]) {
            rou = conf.sp_val1[0] * ret + conf.sp_val2[0];
        } else if (ret <= conf.seperate_points[1]) {
            rou = conf.sp_val1[1] * ret + conf.sp_val2[1];
        } else if (ret <= conf.seperate_points[2]) {
            rou = conf.sp_val1[2] * ret + conf.sp_val2[2];
        } else {
            rou = conf.sp_val1[3] * ret + conf.sp_val2[3];
        }
    } else if (conf.paragraph_count == 8) {
        if (ret < conf.seperate_points[0]) {
            rou = baseRou;
        } else if (ret < conf.seperate_points[1]) {
            rou = conf.raw_rou_coe_level[0];
        } else if (ret < conf.seperate_points[2]) {
            rou = conf.raw_rou_coe_level[1];
        } else if (ret < conf.seperate_points[3]) {
            rou = conf.raw_rou_coe_level[2];
        } else {
            rou = conf.raw_rou_coe_level[3];
        }
    }

    return (std::isfinite(rou) && rou > 0.0f) ? rou : baseRou;
}

float computeCompLux(const AlsConfig& conf, const AreaRgbCaptureResult& rgb, float brightness) {
    if (brightness <= 0.0f || (rgb.r + rgb.g + rgb.b) <= 0.0f) {
        return 0.0f;
    }

    const float clampedBr = std::min(brightness, conf.max_level);
    const double r = std::clamp(static_cast<double>(rgb.r), 0.0, 255.0);
    const double g = std::clamp(static_cast<double>(rgb.g), 0.0, 255.0);
    const double b = std::clamp(static_cast<double>(rgb.b), 0.0, 255.0);

    const float rComp = std::max(
        0.0f, static_cast<float>(evalPoly3(conf.rgbw_poly[0], r) * conf.rgbw_ratio[0]));
    const float gComp = std::max(
        0.0f, static_cast<float>(evalPoly3(conf.rgbw_poly[1], g) * conf.rgbw_ratio[1]));
    const float bComp = std::max(
        0.0f, static_cast<float>(evalPoly3(conf.rgbw_poly[2], b) * conf.rgbw_ratio[2]));

    const double gray = r * conf.grayscale_weights[0] +
                        g * conf.grayscale_weights[1] +
                        b * conf.grayscale_weights[2];
    const float wComp =
        static_cast<float>(evalPoly3(conf.rgbw_poly[3], gray) * conf.rgbw_ratio[3]);

    const float baseComp = rComp + gComp + bComp - wComp;
    if (!std::isfinite(baseComp) || baseComp <= 0.0f) {
        return 0.0f;
    }

    float compLux = baseComp * (clampedBr / conf.max_level);

    if (conf.pwm_function_type == 7) {
        const float sp1 = conf.pwm_sp[0];
        const float sp2 = conf.pwm_sp[1];
        float poly = 0.0f;
        if (clampedBr < sp1) {
            const float bf = static_cast<float>(static_cast<int>(sp1));
            poly = evalPoly2(conf.pwm_param[0], conf.pwm_param[1], conf.pwm_param[2], bf);
        } else if (clampedBr < sp2) {
            poly = evalPoly2(conf.pwm_param[0], conf.pwm_param[1], conf.pwm_param[2], clampedBr);
        } else {
            const float x = conf.pwm_seg2_shifted ? (clampedBr - sp2) : clampedBr;
            poly = evalPoly2(conf.pwm_param[3], conf.pwm_param[4], conf.pwm_param[5], x);
        }
        const float pwmAlpha = std::clamp(poly / 1000.0f, 0.0f, 2.5f);
        compLux = pwmAlpha * baseComp;
    }

    return (std::isfinite(compLux) && compLux > 0.0f) ? compLux : 0.0f;
}

void tryConnectAreaCaptureLocked(nsecs_t now) {
    if (gService != nullptr) return;
    if (gState.last_connect_try_ns != 0 && (now - gState.last_connect_try_ns) < s2ns(2)) {
        return;
    }
    gState.last_connect_try_ns = now;

    const std::string instanceName = std::string(IAreaCapture::descriptor) + "/default";
    ndk::SpAIBinder binder(AServiceManager_checkService(instanceName.c_str()));
    if (binder.get() != nullptr) {
        gService = IAreaCapture::fromBinder(binder);
        ALOGI("Connected to %s", instanceName.c_str());
    }
}

}  // namespace

void AlsCorrection::init(const char* sensorName) {
    std::lock_guard<std::mutex> lock(gMutex);

    AlsConfig conf;
    const bool isStk32600 = (sensorName != nullptr && std::strstr(sensorName, "stk32600") != nullptr);

    std::vector<const char*> candidates;
    if (isStk32600) {
        candidates = {
            "/odm/etc/fusionlight_profile/oplus_fusion_light_args_2.xml",
            "/my_product/etc/fusionlight_profile/oplus_fusion_light_args_2.xml",
            "/odm/etc/fusionlight_profile/oplus_fusion_light_args.xml",
            "/my_product/etc/fusionlight_profile/oplus_fusion_light_args.xml",
        };
    } else {
        candidates = {
            "/odm/etc/fusionlight_profile/oplus_fusion_light_args.xml",
            "/my_product/etc/fusionlight_profile/oplus_fusion_light_args.xml",
            "/odm/etc/fusionlight_profile/oplus_fusion_light_args_2.xml",
            "/my_product/etc/fusionlight_profile/oplus_fusion_light_args_2.xml",
        };
    }

    const char* loadedPath = nullptr;
    for (const char* path : candidates) {
        if (loadXmlConfig(path, conf)) {
            loadedPath = path;
            break;
        }
    }

    if (loadedPath == nullptr) {
        ALOGE("Failed to load fusionlight profile XML for sensor '%s'; passing through raw ALS",
              sensorName ? sensorName : "(null)");
        gConf = AlsConfig{};
        return;
    }

    // Override factory RGBW max lux & gain calibration from live kernel proc nodes
    for (int i = 0; i < 4; ++i) {
        float liveVal = readSysfs<float>(kRgbwMaxLuxPaths[i], 0.0f);
        if (std::isfinite(liveVal) && liveVal > 0.0f) {
            conf.rgbw_max_lux[i] = liveVal;
        }
    }

    float rowCoe = readSysfs<float>(ALS_CALI_DIR "row_coe", 0.0f);
    if (std::isfinite(rowCoe) && rowCoe > 0.0f) {
        conf.raw_rou_coe_level[0] = rowCoe / 1000.0f;
    }

    float caliCoe = readSysfs<float>(ALS_CALI_DIR "cali_coe", 0.0f);
    if (std::isfinite(caliCoe) && caliCoe > 0.0f) {
        conf.cal_coe = caliCoe;
    }

    // Validate all divisors and coefficients before computing ratios
    bool ok = std::isfinite(conf.cal_coe) && conf.cal_coe > 0.0f &&
              std::isfinite(conf.raw_rou_coe_level[0]) && conf.raw_rou_coe_level[0] > 0.0f &&
              std::isfinite(conf.max_level) && conf.max_level > 0.0f;

    float rgbAcc = 0.0f;
    for (int i = 0; i < 4 && ok; ++i) {
        if (!std::isfinite(conf.rgbw_max_lux[i]) ||
            !std::isfinite(conf.rgbw_max_lux_cal[i]) ||
            std::fabs(conf.rgbw_max_lux_cal[i]) <= 1e-6f) {
            ok = false;
            break;
        }
        if (i < 3) {
            rgbAcc += conf.rgbw_max_lux[i];
            conf.rgbw_ratio[i] = conf.rgbw_max_lux[i] / conf.rgbw_max_lux_cal[i];
        } else {
            rgbAcc -= conf.rgbw_max_lux[i];
            conf.rgbw_ratio[i] = rgbAcc / conf.rgbw_max_lux_cal[i];
        }
        if (!std::isfinite(conf.rgbw_ratio[i])) {
            ok = false;
        }
    }

    // Determine whether PWMFunctionType 7 segment 2 is fitted in (b - sp2) or raw b
    if (ok && conf.pwm_function_type == 7 && conf.pwm_sp[2] > conf.pwm_sp[1]) {
        const std::string shiftOverride = GetProperty("vendor.sensors.als_correction.pwm_shift", "");
        if (shiftOverride == "1" || shiftOverride == "true") {
            conf.pwm_seg2_shifted = true;
        } else if (shiftOverride == "0" || shiftOverride == "false") {
            conf.pwm_seg2_shifted = false;
        } else {
            const float sp2 = conf.pwm_sp[1];
            const float sp3 = conf.pwm_sp[2];
            const float p1AtSp2 = evalPoly2(conf.pwm_param[0], conf.pwm_param[1], conf.pwm_param[2], sp2);
            const float p2UnshiftedAtSp2 = evalPoly2(conf.pwm_param[3], conf.pwm_param[4], conf.pwm_param[5], sp2);
            const float p2ShiftedAtSp2 = conf.pwm_param[5];
            const float p2MaxShifted = evalPoly2(conf.pwm_param[3], conf.pwm_param[4], conf.pwm_param[5], sp3 - sp2);
            const float p2MaxUnshifted = evalPoly2(conf.pwm_param[3], conf.pwm_param[4], conf.pwm_param[5], sp3);
            if (std::fabs(p2ShiftedAtSp2 - p1AtSp2) < std::fabs(p2UnshiftedAtSp2 - p1AtSp2) &&
                p2MaxShifted >= 800.0f && p2MaxShifted <= 1200.0f &&
                p2MaxUnshifted > 1300.0f) {
                conf.pwm_seg2_shifted = true;
            }
        }
    }

    conf.valid = ok;
    gConf = conf;
    gState = AlsState{};

    if (!conf.valid) {
        ALOGE("ALS config validation failed for %s; passing through raw ALS", loadedPath);
        return;
    }

    ALOGI("Loaded %s (sensor='%s'): RGBW_max=(%.0f,%.0f,%.0f,%.0f) ratios=(%.3f,%.3f,%.3f,%.3f) "
          "rou0=%.4f cal_coe=%.1f max_level=%.0f pwm_type=%d pwm_seg2_shifted=%d",
          loadedPath, sensorName ? sensorName : "",
          conf.rgbw_max_lux[0], conf.rgbw_max_lux[1], conf.rgbw_max_lux[2], conf.rgbw_max_lux[3],
          conf.rgbw_ratio[0], conf.rgbw_ratio[1], conf.rgbw_ratio[2], conf.rgbw_ratio[3],
          conf.raw_rou_coe_level[0], conf.cal_coe, conf.max_level,
          conf.pwm_function_type, conf.pwm_seg2_shifted ? 1 : 0);

    tryConnectAreaCaptureLocked(systemTime(SYSTEM_TIME_BOOTTIME));
}

void AlsCorrection::process(Event& event) {
    std::lock_guard<std::mutex> lock(gMutex);

    const float rawLux = event.u.scalar;
    if (!std::isfinite(rawLux)) {
        event.u.scalar = 0.0f;
        return;
    }
    if (!gConf.valid) {
        return;
    }

    const float period = std::isfinite(event.u.data[1]) ? event.u.data[1] : 0.0f;
    const float cChan = std::isfinite(event.u.data[2]) ? event.u.data[2] : 0.0f;
    const float evBrightness = std::isfinite(event.u.data[3]) ? event.u.data[3] : -1.0f;
    const float sysBrightness = readSysfs<float>(BRIGHTNESS_DIR "brightness", -1.0f);

    float brightness = 0.0f;
    if (std::isfinite(sysBrightness) && sysBrightness >= 0.0f) {
        brightness = sysBrightness;
    } else if (gConf.brightness_from_event && evBrightness >= 0.0f) {
        brightness = evBrightness;
    }

    const float calScale = gConf.cal_coe / 1000.0f;
    const nsecs_t now = systemTime(SYSTEM_TIME_BOOTTIME);

    float compLux = 0.0f;
    bool usedScreenComp = false;
    AreaRgbCaptureResult rgb = {0.0f, 0.0f, 0.0f};

    if (brightness > 0.0f) {
        tryConnectAreaCaptureLocked(now);

        bool captureOk = false;
        if (gState.has_screenshot && (now - gState.last_screenshot_ns) < ms2ns(100)) {
            rgb = gState.last_screenshot;
            captureOk = true;
        } else if (gService != nullptr) {
            auto status = gService->getAreaBrightness(&rgb);
            if (status.isOk() &&
                std::isfinite(rgb.r) && std::isfinite(rgb.g) && std::isfinite(rgb.b) &&
                rgb.r >= 0.0f && rgb.g >= 0.0f && rgb.b >= 0.0f) {
                gState.last_screenshot = rgb;
                gState.last_screenshot_ns = now;
                gState.has_screenshot = true;
                captureOk = true;
            } else {
                if ((now - gState.last_warn_ns) > s2ns(5)) {
                    ALOGW("AreaCapture failed (%s); falling back to calibrated uncompensated lux",
                          status.getDescription().c_str());
                    gState.last_warn_ns = now;
                }
                if (status.getStatus() == STATUS_DEAD_OBJECT) {
                    gService = nullptr;
                }
            }
        } else if ((now - gState.last_warn_ns) > s2ns(5)) {
            ALOGW("AreaCapture service unavailable; falling back to calibrated uncompensated lux");
            gState.last_warn_ns = now;
        }

        if (captureOk) {
            compLux = computeCompLux(gConf, rgb, brightness);
            usedScreenComp = true;
        }
    }

    const float rawAdj = std::max(0.0f, rawLux - compLux);
    const float rouCoe = (brightness > 0.0f)
                             ? computeRouCoe(gConf, rawAdj, cChan, period)
                             : gConf.raw_rou_coe_level[0];
    float correctedLux = rawAdj * rouCoe * calScale;

    if (!std::isfinite(correctedLux) || correctedLux < 0.0f) {
        ALOGW("Non-finite corrected lux computed; passing through raw ALS reading %.1f", rawLux);
        return;
    }

    if (correctedLux < gConf.low_light_accuracy) {
        correctedLux = 0.0f;
    }

    const bool debugLog = GetBoolProperty("vendor.sensors.als_correction.debug", false);
    if (debugLog || gState.logged_samples < 5) {
        ALOGI("ALS: raw=%.1f c=%.1f ev_br=%.0f sys_br=%.0f rgb=(%.1f,%.1f,%.1f) "
              "comp=%.1f raw_adj=%.1f rou=%.4f lux=%.1f (screen_comp=%d)",
              rawLux, cChan, evBrightness, sysBrightness, rgb.r, rgb.g, rgb.b,
              compLux, rawAdj, rouCoe, correctedLux, usedScreenComp ? 1 : 0);
        if (gState.logged_samples < 5) {
            gState.logged_samples++;
        }
    }

    event.u.scalar = correctedLux;
}

}  // namespace implementation
}  // namespace V2_1
}  // namespace sensors
}  // namespace hardware
}  // namespace android
