#include "camera_driver.h"

#include <algorithm>
#include <cctype>
#include <stdexcept>

namespace {
    constexpr unsigned int kGrabTimeoutMs = 1000;
    constexpr unsigned int kImageNodeNum = 6;
    constexpr int kFindRetryCount = 1;
    constexpr int kFindRetrySleepMs = 300;

    inline void logError(const char* tag, int ret) {
        std::cerr << tag << " failed, ret=0x" << std::hex << ret << std::dec << std::endl;
    }

    inline std::string trimCopy(const std::string& s) {
        const auto begin = s.find_first_not_of(" \t\r\n");
        if (begin == std::string::npos) {
            return "";
        }
        const auto end = s.find_last_not_of(" \t\r\n");
        return s.substr(begin, end - begin + 1);
    }

    inline std::string upperCopy(std::string s) {
        s = trimCopy(s);
        std::transform(s.begin(), s.end(), s.begin(),
                       [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
        return s;
    }

    inline int clampToIntNode(int value, const MVCC_INTVALUE_EX& node) {
        long long v = value;
        const long long min_v = static_cast<long long>(node.nMin);
        const long long max_v = static_cast<long long>(node.nMax);
        const long long inc = static_cast<long long>(node.nInc);

        if (v < min_v) {
            v = min_v;
        }
        if (v > max_v) {
            v = max_v;
        }

        if (inc > 1) {
            v = min_v + ((v - min_v) / inc) * inc;
        }

        return static_cast<int>(v);
    }

    inline bool isHBMode(const std::string& mode) {
        const std::string m = upperCopy(mode);
        return m == "HB" || m == "ON" || m == "TRUE" || m == "1";
    }

    inline bool isOffMode(const std::string& mode) {
        const std::string m = upperCopy(mode);
        return m.empty() || m == "OFF" || m == "NONE" || m == "0" || m == "FALSE";
    }

    inline int64_t alignDownToInc(int64_t value, int64_t minValue, int64_t maxValue, int64_t inc) {
        if (inc <= 0) {
            inc = 1;
        }

        value = std::max(minValue, std::min(value, maxValue));

        const int64_t delta = value - minValue;
        return minValue + (delta / inc) * inc;
    }

    bool getIntNodeRange(void* handle, const char* nodeName, MVCC_INTVALUE_EX& out) {
        std::memset(&out, 0, sizeof(out));
        const int ret = MV_CC_GetIntValueEx(handle, nodeName, &out);
        if (ret != MV_OK) {
            logError(nodeName, ret);
            return false;
        }
        return true;
    }

}

void camCallBack(unsigned char *pData, MV_FRAME_OUT_INFO_EX *pFrameInfo, void *pUser) {
    (void)pData;
    (void)pFrameInfo;
    (void)pUser;
    // 无锁队列版不建议再用 SDK 回调模式做主路径
}

std::string to_string(const unsigned char arr[64]) {
    return std::string(reinterpret_cast<const char*>(arr),
                       strnlen(reinterpret_cast<const char*>(arr), 64));
}

HK_Camera::HK_Camera() = default;

HK_Camera::HK_Camera(CallbackType callback, void* node_this)
        : call_back_ptr_(callback),
          hik_camera_node_(node_this),
          camera_mode_(0) {}

HK_Camera::~HK_Camera() {
    stopCamera();
    releaseHandle();
}

void HK_Camera::releaseHandle() {
    if (handle_ != nullptr) {
        MV_CC_CloseDevice(handle_);
        MV_CC_DestroyHandle(handle_);
        handle_ = nullptr;
    }
    device_info_ = nullptr;
    initialized_.store(false, std::memory_order_release);
}

unsigned int HK_Camera::parseTransportLayer(const std::string& transport_layer) {
    std::string t = trimCopy(transport_layer);
    std::transform(t.begin(), t.end(), t.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });

    if (t == "GIGE" || t == "GEV" || t == "GIGE_VISION") {
        return MV_GIGE_DEVICE;
    }
    return MV_USB_DEVICE;
}

std::string HK_Camera::getDeviceSerialNumber(const MV_CC_DEVICE_INFO* info) {
    if (info == nullptr) {
        return "";
    }

    if (info->nTLayerType == MV_USB_DEVICE) {
        return to_string(info->SpecialInfo.stUsb3VInfo.chSerialNumber);
    }

    if (info->nTLayerType == MV_GIGE_DEVICE) {
        return std::string(reinterpret_cast<const char*>(info->SpecialInfo.stGigEInfo.chSerialNumber),
                           strnlen(reinterpret_cast<const char*>(info->SpecialInfo.stGigEInfo.chSerialNumber), 16));
    }

    return "";
}

void HK_Camera::printDeviceBrief(const MV_CC_DEVICE_INFO* info, unsigned int index) {
    if (info == nullptr) {
        return;
    }

    std::cout << "--------------------------------------------\n";
    std::cout << "第 " << index + 1 << " 个设备:\n";

    if (info->nTLayerType == MV_USB_DEVICE) {
        const auto& usb = info->SpecialInfo.stUsb3VInfo;
        std::cout << "TransportLayer : USB\n";
        std::cout << "ModelName      : " << usb.chModelName << "\n";
        std::cout << "SerialNumber   : " << usb.chSerialNumber << "\n";
        std::cout << "VendorName     : " << usb.chVendorName << "\n";
        std::cout << "DeviceVersion  : " << usb.chDeviceVersion << "\n";
        std::cout << "DeviceAddress  : " << usb.nDeviceAddress << "\n";
    } else if (info->nTLayerType == MV_GIGE_DEVICE) {
        const auto& ge = info->SpecialInfo.stGigEInfo;
        std::cout << "TransportLayer : GIGE\n";
        std::cout << "ModelName      : " << ge.chModelName << "\n";
        std::cout << "SerialNumber   : " << ge.chSerialNumber << "\n";
        std::cout << "Manufacturer   : " << ge.chManufacturerName << "\n";
        std::cout << "DeviceVersion  : " << ge.chDeviceVersion << "\n";
        std::cout << "CurrentIP      : "
                  << ((ge.nCurrentIp >> 24) & 0xFF) << "."
                  << ((ge.nCurrentIp >> 16) & 0xFF) << "."
                  << ((ge.nCurrentIp >> 8) & 0xFF) << "."
                  << (ge.nCurrentIp & 0xFF) << "\n";
    } else {
        std::cout << "TransportLayer : UNKNOWN\n";
    }

    std::cout << "--------------------------------------------" << std::endl;
}

unsigned int HK_Camera::findConnectableDevice(const std::string& serial_number, unsigned int tl_type) {
    device_info_ = nullptr;
    std::memset(&device_list_, 0, sizeof(device_list_));

    auto isGigEFamily = [](unsigned int type) {
        return type == MV_GIGE_DEVICE ||
               type == MV_VIR_GIGE_DEVICE ||
               type == MV_GENTL_GIGE_DEVICE;
    };

    auto isUSBFamily = [](unsigned int type) {
        return type == MV_USB_DEVICE ||
               type == MV_VIR_USB_DEVICE;
    };

    auto matchTransportFamily = [&](unsigned int actualType, unsigned int requestedType) {
        if (requestedType == MV_GIGE_DEVICE) {
            return isGigEFamily(actualType);
        }
        if (requestedType == MV_USB_DEVICE) {
            return isUSBFamily(actualType);
        }
        return actualType == requestedType;
    };

    const std::string expected_sn = trimCopy(serial_number);

    // =========================
    // 第一阶段：按 YAML 指定传输层查找
    // =========================
    const int ret = MV_CC_EnumDevices(tl_type, &device_list_);
    if (ret != MV_OK) {
        logError("[HK_Camera::findConnectableDevice] MV_CC_EnumDevices", ret);
        return 0;
    }

    std::vector<std::pair<unsigned int, MV_CC_DEVICE_INFO*>> candidates;
    candidates.reserve(device_list_.nDeviceNum);

    std::cout << "按指定传输层查找设备, transport_layer="
              << (tl_type == MV_GIGE_DEVICE ? "GIGE" :
                  tl_type == MV_USB_DEVICE ? "USB" : "UNKNOWN")
              << ", 枚举到 " << device_list_.nDeviceNum << " 个设备" << std::endl;

    for (unsigned int i = 0; i < device_list_.nDeviceNum; ++i) {
        MV_CC_DEVICE_INFO* info = device_list_.pDeviceInfo[i];
        if (info == nullptr) {
            continue;
        }
        if (!matchTransportFamily(info->nTLayerType, tl_type)) {
            continue;
        }
        candidates.emplace_back(i, info);
    }

    for (const auto& item : candidates) {
        MV_CC_DEVICE_INFO* info = item.second;
        if (trimCopy(getDeviceSerialNumber(info)) == expected_sn) {
            device_info_ = info;
            break;
        }
    }

    if (device_info_ != nullptr) {
        std::cout << "找到预期设备码: " << expected_sn << std::endl;
        for (unsigned int i = 0; i < device_list_.nDeviceNum; ++i) {
            if (device_list_.pDeviceInfo[i] == device_info_) {
                printDeviceBrief(device_info_, i);
                break;
            }
        }
        return device_list_.nDeviceNum;
    }

    // =========================
    // 第二阶段：失败时列举所有常见设备
    // =========================
    std::cout << "未找到符合 YAML 条件的设备，开始列举当前所有识别到的 USB/GIGE 设备..." << std::endl;
    std::cout << "当前选择条件如下:" << std::endl;
    std::cout << "  transport_layer = "
              << (tl_type == MV_GIGE_DEVICE ? "GIGE" :
                  tl_type == MV_USB_DEVICE ? "USB" : "UNKNOWN")
              << std::endl;
    std::cout << "  serial_number   = " << expected_sn << std::endl;

    MV_CC_DEVICE_INFO_LIST all_list{};
    const unsigned int all_types = MV_GIGE_DEVICE | MV_USB_DEVICE;
    const int ret_all = MV_CC_EnumDevices(all_types, &all_list);
    if (ret_all != MV_OK) {
        logError("[HK_Camera::findConnectableDevice] MV_CC_EnumDevices(all)", ret_all);
        return device_list_.nDeviceNum;
    }

    if (all_list.nDeviceNum == 0) {
        std::cout << "当前没有识别到任何 USB/GIGE 设备" << std::endl;
        return device_list_.nDeviceNum;
    }

    std::cout << "当前识别到的所有设备如下:" << std::endl;
    for (unsigned int i = 0; i < all_list.nDeviceNum; ++i) {
        MV_CC_DEVICE_INFO* info = all_list.pDeviceInfo[i];
        if (info == nullptr) {
            continue;
        }

        if (!(isGigEFamily(info->nTLayerType) || isUSBFamily(info->nTLayerType))) {
            continue;
        }

        printDeviceBrief(info, i);
    }

    return device_list_.nDeviceNum;
}


bool HK_Camera::openDevice() {
    if (device_info_ == nullptr) {
        return false;
    }

    nRet_ = MV_CC_CreateHandle(&handle_, device_info_);
    if (nRet_ != MV_OK) {
        logError("[HK_Camera::openDevice] MV_CC_CreateHandle", nRet_);
        handle_ = nullptr;
        return false;
    }

    nRet_ = MV_CC_OpenDevice(handle_);
    if (nRet_ != MV_OK) {
        logError("[HK_Camera::openDevice] MV_CC_OpenDevice", nRet_);
        releaseHandle();
        return false;
    }

    return true;
}

bool HK_Camera::configureBufferNodes() {
    nRet_ = MV_CC_SetImageNodeNum(handle_, kImageNodeNum);
    if (nRet_ != MV_OK) {
        logError("[HK_Camera::configureBufferNodes] MV_CC_SetImageNodeNum", nRet_);
        return false;
    }
    return true;
}

bool HK_Camera::configureImageCompression(const std::string& compression_mode) {
    image_compression_hb_ = false;

    const bool request_hb = isHBMode(compression_mode);
    const bool request_off = isOffMode(compression_mode);

    if (!request_hb && !request_off) {
        std::cerr << "[HK_Camera::configureImageCompression] Unsupported YAML compression_mode: "
                  << compression_mode << ", use Off/HB only" << std::endl;
        return false;
    }

    MVCC_ENUMVALUE stEnumValue{};
    int ret = MV_CC_GetEnumValue(handle_, "ImageCompressionMode", &stEnumValue);
    if (ret != MV_OK) {
        if (request_off) {
            std::cout << "[HK_Camera::configureImageCompression] Camera has no ImageCompressionMode node, skip Off"
                      << std::endl;
            return true;
        }

        logError("[HK_Camera::configureImageCompression] Get ImageCompressionMode", ret);
        return false;
    }

    const char* target_mode = request_hb ? "HB" : "Off";
    ret = MV_CC_SetEnumValueByString(handle_, "ImageCompressionMode", target_mode);
    if (ret != MV_OK && !request_hb) {
        // 少数型号关闭枚举项可能叫 None，兼容一次。
        ret = MV_CC_SetEnumValueByString(handle_, "ImageCompressionMode", "None");
    }

    if (ret != MV_OK) {
        logError("[HK_Camera::configureImageCompression] Set ImageCompressionMode", ret);
        return false;
    }

    image_compression_hb_ = request_hb;
    std::cout << "[HK_Camera::configureImageCompression] ImageCompressionMode = "
              << target_mode << std::endl;

    return true;
}

bool HK_Camera::configureROI(HIKInitStruct& t) {
    MVCC_INTVALUE_EX widthInfo{};
    MVCC_INTVALUE_EX heightInfo{};
    MVCC_INTVALUE_EX offsetXInfo{};
    MVCC_INTVALUE_EX offsetYInfo{};

    if (!getIntNodeRange(handle_, "Width", widthInfo)) {
        return false;
    }
    if (!getIntNodeRange(handle_, "Height", heightInfo)) {
        return false;
    }

    const bool hasOffsetX = getIntNodeRange(handle_, "OffsetX", offsetXInfo);
    const bool hasOffsetY = getIntNodeRange(handle_, "OffsetY", offsetYInfo);

    // 先把 Offset 归零，避免当前 Offset 限制 Width/Height 的 Max
    if (hasOffsetX) {
        MV_CC_SetIntValueEx(handle_, "OffsetX", offsetXInfo.nMin);
    }
    if (hasOffsetY) {
        MV_CC_SetIntValueEx(handle_, "OffsetY", offsetYInfo.nMin);
    }

    // 归零 Offset 后重新读取 Width / Height 范围
    getIntNodeRange(handle_, "Width", widthInfo);
    getIntNodeRange(handle_, "Height", heightInfo);

    int64_t targetWidth = t.weight <= 0 ? widthInfo.nMax : t.weight;
    int64_t targetHeight = t.height <= 0 ? heightInfo.nMax : t.height;

    targetWidth = alignDownToInc(
            targetWidth,
            widthInfo.nMin,
            widthInfo.nMax,
            widthInfo.nInc
    );

    targetHeight = alignDownToInc(
            targetHeight,
            heightInfo.nMin,
            heightInfo.nMax,
            heightInfo.nInc
    );

    nRet_ = MV_CC_SetIntValueEx(handle_, "Width", targetWidth);
    if (nRet_ != MV_OK) {
        std::cerr << "[HK_Camera::configureROI] Set Width failed, targetWidth="
                  << targetWidth
                  << ", min=" << widthInfo.nMin
                  << ", max=" << widthInfo.nMax
                  << ", inc=" << widthInfo.nInc
                  << std::endl;
        logError("[HK_Camera::configureROI] Set Width", nRet_);
        return false;
    }

    nRet_ = MV_CC_SetIntValueEx(handle_, "Height", targetHeight);
    if (nRet_ != MV_OK) {
        std::cerr << "[HK_Camera::configureROI] Set Height failed, targetHeight="
                  << targetHeight
                  << ", min=" << heightInfo.nMin
                  << ", max=" << heightInfo.nMax
                  << ", inc=" << heightInfo.nInc
                  << std::endl;
        logError("[HK_Camera::configureROI] Set Height", nRet_);
        return false;
    }

    // 设置完宽高后，Offset 的 Max 会变化，所以重新读取 Offset 范围
    if (hasOffsetX) {
        getIntNodeRange(handle_, "OffsetX", offsetXInfo);

        int64_t targetOffsetX = alignDownToInc(
                t.offset_x,
                offsetXInfo.nMin,
                offsetXInfo.nMax,
                offsetXInfo.nInc
        );

        nRet_ = MV_CC_SetIntValueEx(handle_, "OffsetX", targetOffsetX);
        if (nRet_ != MV_OK) {
            std::cerr << "[HK_Camera::configureROI] Set OffsetX failed, targetOffsetX="
                      << targetOffsetX
                      << ", min=" << offsetXInfo.nMin
                      << ", max=" << offsetXInfo.nMax
                      << ", inc=" << offsetXInfo.nInc
                      << std::endl;
            logError("[HK_Camera::configureROI] Set OffsetX", nRet_);
            return false;
        }

        t.offset_x = static_cast<int>(targetOffsetX);
    }

    if (hasOffsetY) {
        getIntNodeRange(handle_, "OffsetY", offsetYInfo);

        int64_t targetOffsetY = alignDownToInc(
                t.offset_y,
                offsetYInfo.nMin,
                offsetYInfo.nMax,
                offsetYInfo.nInc
        );

        nRet_ = MV_CC_SetIntValueEx(handle_, "OffsetY", targetOffsetY);
        if (nRet_ != MV_OK) {
            std::cerr << "[HK_Camera::configureROI] Set OffsetY failed, targetOffsetY="
                      << targetOffsetY
                      << ", min=" << offsetYInfo.nMin
                      << ", max=" << offsetYInfo.nMax
                      << ", inc=" << offsetYInfo.nInc
                      << std::endl;
            logError("[HK_Camera::configureROI] Set OffsetY", nRet_);
            return false;
        }

        t.offset_y = static_cast<int>(targetOffsetY);
    }

    t.weight = static_cast<int>(targetWidth);
    t.height = static_cast<int>(targetHeight);

    frame_width_ = t.weight;
    frame_height_ = t.height;

    std::cout << "[HK_Camera::configureROI] ROI configured: "
              << "Width=" << t.weight
              << ", Height=" << t.height
              << ", OffsetX=" << t.offset_x
              << ", OffsetY=" << t.offset_y
              << std::endl;

    return true;
}

bool HK_Camera::configureCamera(HIKInitStruct& t) {
    // 1. 触发模式先关
    nRet_ = MV_CC_SetEnumValue(handle_, "TriggerMode", false);
    if (nRet_ != MV_OK) {
        logError("[HK_Camera::configureCamera] TriggerMode", nRet_);
    }

    // 2. 像素格式先设置
    nRet_ = MV_CC_SetEnumValue(handle_, "PixelFormat", video_capture_api_);
    if (nRet_ != MV_OK) {
        logError("[HK_Camera::configureCamera] PixelFormat", nRet_);
    }

    // 3. ROI：Width / Height / OffsetX / OffsetY
    if (!configureROI(t)) {
        std::cerr << "[HK_Camera::configureCamera] Failed to configure ROI" << std::endl;
        return false;
    }

    // 4. 帧率
    nRet_ = MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true);
    if (nRet_ != MV_OK) {
        logError("[HK_Camera::configureCamera] Enable FPS", nRet_);
    }

    nRet_ = MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate", static_cast<float>(t.fps));
    if (nRet_ != MV_OK) {
        logError("[HK_Camera::configureCamera] Set FPS", nRet_);
    }

    // 5. 曝光
    if (t.exposure_time > 0) {
        nRet_ = MV_CC_SetEnumValue(handle_, "ExposureMode", 0);
        if (nRet_ != MV_OK) {
            logError("[HK_Camera::configureCamera] ExposureMode", nRet_);
        }

        nRet_ = MV_CC_SetFloatValue(handle_, "ExposureTime", static_cast<float>(t.exposure_time));
        if (nRet_ != MV_OK) {
            logError("[HK_Camera::configureCamera] ExposureTime", nRet_);
        }
    }

    // 6. 增益
    nRet_ = MV_CC_SetEnumValue(handle_, "GainAuto", 0);
    if (nRet_ != MV_OK) {
        logError("[HK_Camera::configureCamera] GainAuto", nRet_);
    }

    nRet_ = MV_CC_SetFloatValue(handle_, "Gain", t.gain);
    if (nRet_ != MV_OK) {
        logError("[HK_Camera::configureCamera] Gain", nRet_);
    }

    bytes_per_frame_ = static_cast<size_t>(frame_width_) * frame_height_ * 3;
    frame_queue_.init(bytes_per_frame_);

    return true;
}

bool HK_Camera::cameraInit(HIKInitStruct &t) {
    camera_mode_ = t.camera_mode;
    video_capture_api_ = t.video_capture_api;
    transport_layer_type_ = parseTransportLayer(t.transport_layer);

    for (int i = 0; i < kFindRetryCount && device_info_ == nullptr; ++i) {
        findConnectableDevice(t.serial_number, transport_layer_type_);
        if (device_info_ == nullptr) {
            std::this_thread::sleep_for(std::chrono::milliseconds(kFindRetrySleepMs));
        }
    }

    if (device_info_ == nullptr) {
        std::cerr << "[HK_Camera::cameraInit] 未找到符合 YAML 条件的相机, "
                  << "transport_layer=" << t.transport_layer
                  << ", serial_number=" << t.serial_number
                  << std::endl;
        return false;
    }

    if (!openDevice()) {
        std::cerr << "[HK_Camera::cameraInit] Failed to open device" << std::endl;
        return false;
    }

    if (!configureGigENetwork()) {
        std::cerr << "[HK_Camera::cameraInit] Failed to configure GigE network" << std::endl;
    }

    if (!configureCamera(t)) {
        std::cerr << "[HK_Camera::cameraInit] Failed to configure camera" << std::endl;
        return false;
    }

    if (!configureBufferNodes()) {
        std::cerr << "[HK_Camera::cameraInit] Failed to configure buffer nodes" << std::endl;
        return false;
    }

    if (!configureImageCompression(t.compression_mode)) {
        std::cerr << "[HK_Camera::cameraInit] Failed to configure compression mode: "
                  << t.compression_mode << std::endl;
        return false;
    }

    initialized_.store(true, std::memory_order_release);
    return true;
}

bool HK_Camera::startCamera() {
    if (!initialized_.load(std::memory_order_acquire) || handle_ == nullptr) {
        return false;
    }
    if (grabbing_.load(std::memory_order_acquire)) {
        return true;
    }

    nRet_ = MV_CC_StartGrabbing(handle_);
    if (nRet_ != MV_OK) {
        logError("[HK_Camera::startCamera] MV_CC_StartGrabbing", nRet_);
        return false;
    }

    grabbing_.store(true, std::memory_order_release);
    return launchGrabThread();
}

bool HK_Camera::launchGrabThread() {
    try {
        grab_thread_ = std::thread(&HK_Camera::grabLoop, this);
        return true;
    } catch (const std::exception& e) {
        std::cerr << "[HK_Camera::launchGrabThread] " << e.what() << std::endl;
        grabbing_.store(false, std::memory_order_release);
        MV_CC_StopGrabbing(handle_);
        return false;
    }
}

void HK_Camera::stopCamera() {
    if (!grabbing_.exchange(false, std::memory_order_acq_rel)) {
        return;
    }

    if (grab_thread_.joinable()) {
        grab_thread_.join();
    }

    if (handle_ != nullptr) {
        nRet_ = MV_CC_StopGrabbing(handle_);
        if (nRet_ != MV_OK) {
            logError("[HK_Camera::stopCamera] MV_CC_StopGrabbing", nRet_);
        }
    }
}

bool HK_Camera::configureGigENetwork() {
    auto isGigEFamily = [](unsigned int type) {
        return type == MV_GIGE_DEVICE ||
               type == MV_VIR_GIGE_DEVICE ||
               type == MV_GENTL_GIGE_DEVICE;
    };

    if (device_info_ == nullptr || !isGigEFamily(device_info_->nTLayerType)) {
        return true; // 不是 GigE，直接跳过
    }

    const int optimal_packet_size = MV_CC_GetOptimalPacketSize(handle_);
    if (optimal_packet_size > 0) {
        nRet_ = MV_CC_SetIntValue(handle_, "GevSCPSPacketSize", optimal_packet_size);
        if (nRet_ != MV_OK) {
            logError("[HK_Camera::configureGigENetwork] Set GevSCPSPacketSize", nRet_);
            return false;
        }
        std::cout << "[HK_Camera::configureGigENetwork] optimal packet size = "
                  << optimal_packet_size << std::endl;
    } else {
        std::cerr << "[HK_Camera::configureGigENetwork] failed to get optimal packet size: "
                  << optimal_packet_size << std::endl;
        return false;
    }

    return true;
}


bool HK_Camera::convertFrameToBGRIntoSlot(const MV_FRAME_OUT& frame, FrameSlot& slot) {
    const int width = static_cast<int>(frame.stFrameInfo.nWidth);
    const int height = static_cast<int>(frame.stFrameInfo.nHeight);

    if (width <= 0 || height <= 0 || frame.pBufAddr == nullptr) {
        return false;
    }

    slot.width = width;
    slot.height = height;
    slot.type = CV_8UC3;
    slot.allocate(static_cast<size_t>(width) * height * 3);

    const unsigned char* src_data = frame.pBufAddr;
    unsigned int src_len = frame.stFrameInfo.nFrameLen;
    MvGvspPixelType src_pixel_type = frame.stFrameInfo.enPixelType;

    if (image_compression_hb_) {
        // HB/无损压缩帧必须先解码成普通 raw 图像，再做 PixelType 转换。
        // 这里按 4 bytes/pixel 预留输出缓存，覆盖 Mono16/Bayer16/RGB/BGRA 等常见输出。
        const size_t decode_buffer_size = static_cast<size_t>(width) * height * 4;
        hb_decode_buffer_.resize(decode_buffer_size);

        MV_CC_HB_DECODE_PARAM decode_param{};
        decode_param.pSrcBuf = frame.pBufAddr;
        decode_param.nSrcLen = frame.stFrameInfo.nFrameLen;
        decode_param.nWidth = frame.stFrameInfo.nWidth;
        decode_param.nHeight = frame.stFrameInfo.nHeight;
        decode_param.pDstBuf = hb_decode_buffer_.data();
        decode_param.nDstBufSize = static_cast<unsigned int>(hb_decode_buffer_.size());

        const int decode_ret = MV_CC_HB_Decode(handle_, &decode_param);
        if (decode_ret != MV_OK) {
            logError("[HK_Camera::convertFrameToBGRIntoSlot] MV_CC_HB_Decode", decode_ret);
            return false;
        }

        src_data = decode_param.pDstBuf;
        src_len = decode_param.nDstBufLen;
        src_pixel_type = decode_param.enDstPixelType;
    }

    if (src_pixel_type == PixelType_Gvsp_BGR8_Packed) {
        const size_t need_size = static_cast<size_t>(width) * height * 3;
        if (src_len < need_size) {
            logError("[HK_Camera::convertFrameToBGRIntoSlot] BGR frame length invalid", MV_E_PARAMETER);
            return false;
        }

        std::memcpy(slot.buffer.data(), src_data, need_size);
        return true;
    }

    if (src_pixel_type == PixelType_Gvsp_RGB8_Packed) {
        const size_t need_size = static_cast<size_t>(width) * height * 3;
        if (src_len < need_size) {
            logError("[HK_Camera::convertFrameToBGRIntoSlot] RGB frame length invalid", MV_E_PARAMETER);
            return false;
        }

        cv::Mat src(height, width, CV_8UC3, const_cast<unsigned char*>(src_data));
        cv::Mat dst(height, width, CV_8UC3, slot.buffer.data());
        cv::cvtColor(src, dst, cv::COLOR_RGB2BGR);
        return true;
    }

    MV_CC_PIXEL_CONVERT_PARAM stConvertParam{};
    stConvertParam.nWidth = frame.stFrameInfo.nWidth;
    stConvertParam.nHeight = frame.stFrameInfo.nHeight;
    stConvertParam.pSrcData = const_cast<unsigned char*>(src_data);
    stConvertParam.nSrcDataLen = src_len;
    stConvertParam.enSrcPixelType = src_pixel_type;
    stConvertParam.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
    stConvertParam.pDstBuffer = slot.buffer.data();
    stConvertParam.nDstBufferSize = static_cast<unsigned int>(slot.buffer.size());

    const int ret = MV_CC_ConvertPixelType(handle_, &stConvertParam);
    if (ret != MV_OK) {
        logError("[HK_Camera::convertFrameToBGRIntoSlot] MV_CC_ConvertPixelType", ret);
        return false;
    }

    return true;
}

void HK_Camera::grabLoop() {
    while (grabbing_.load(std::memory_order_acquire)) {
        MV_FRAME_OUT frame{};
        const int ret = MV_CC_GetImageBuffer(handle_, &frame, kGrabTimeoutMs);
        if (ret != MV_OK) {
            continue;
        }

        FrameSlot* slot = frame_queue_.acquireWriteSlotOverwriteOldest();
        if (slot == nullptr) {
            MV_CC_FreeImageBuffer(handle_, &frame);
            ++dropped_frames_;
            continue;
        }

        const bool ok = convertFrameToBGRIntoSlot(frame, *slot);
        if (ok) {
            slot->frame_id = static_cast<uint64_t>(frame.stFrameInfo.nFrameNum);
            slot->host_timestamp = frame.stFrameInfo.nHostTimeStamp;
            slot->valid = true;
            frame_queue_.publishWrite();
            ++produced_frames_;
        } else {
            ++dropped_frames_;
        }

        const int free_ret = MV_CC_FreeImageBuffer(handle_, &frame);
        if (free_ret != MV_OK) {
            logError("[HK_Camera::grabLoop] MV_CC_FreeImageBuffer", free_ret);
        }
    }
}

bool HK_Camera::getFrame(cv::Mat &img) {
    uint64_t frame_id = 0;
    const bool ok = frame_queue_.pop(img, &frame_id);
    if (ok) {
        ++consumed_frames_;
    }
    return ok;
}

// =====================
// Camera 封装
// =====================

Camera::Camera(const std::string initFilePath) : init_file_path_(initFilePath) {
    cv::FileStorage fs(init_file_path_, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        throw std::invalid_argument("[Camera::Camera] Failed to open init file");
    }

    fs["camera_type"] >> camera_type_;

    if (camera_type_ == USB) {
        fs["base_info"]["weight"] >> usb_init_.weight;
        fs["base_info"]["height"] >> usb_init_.height;
        fs["base_info"]["fps"] >> usb_init_.fps;

        cv::FileNode usb_offset_x_node = fs["base_info"]["offset_x"];
        if (!usb_offset_x_node.empty()) {
            usb_offset_x_node >> usb_init_.offset_x;
        }

        cv::FileNode usb_offset_y_node = fs["base_info"]["offset_y"];
        if (!usb_offset_y_node.empty()) {
            usb_offset_y_node >> usb_init_.offset_y;
        }

        fs["pixel_format"] >> usb_init_.video_capture_api;
        fs["index"] >> usb_init_.index;
        usb_init_.fourcc.clear();
        for (const auto &node: fs["fourcc"]) {
            std::string ch = node;
            usb_init_.fourcc += ch;
        }
    } else if (camera_type_ == HIK) {
        fs["base_info"]["weight"] >> hik_init_.weight;
        fs["base_info"]["height"] >> hik_init_.height;
        fs["base_info"]["fps"] >> hik_init_.fps;

        cv::FileNode hik_offset_x_node = fs["base_info"]["offset_x"];
        if (!hik_offset_x_node.empty()) {
            hik_offset_x_node >> hik_init_.offset_x;
        }

        cv::FileNode hik_offset_y_node = fs["base_info"]["offset_y"];
        if (!hik_offset_y_node.empty()) {
            hik_offset_y_node >> hik_init_.offset_y;
        }

        fs["hik_info"]["camera_mode"] >> hik_init_.camera_mode;
        fs["hik_info"]["exposure_time"] >> hik_init_.exposure_time;
        fs["hik_info"]["gain"] >> hik_init_.gain;

        cv::FileNode serial_node = fs["hik_info"]["serial_number"];
        if (!serial_node.empty()) {
            serial_node >> hik_init_.serial_number;
        } else {
            hik_init_.serial_number = "-1";
        }

        cv::FileNode tl_node = fs["hik_info"]["transport_layer"];
        if (!tl_node.empty()) {
            tl_node >> hik_init_.transport_layer;
        } else {
            hik_init_.transport_layer = "USB";
        }

        cv::FileNode compression_node = fs["hik_info"]["compression_mode"];
        if (!compression_node.empty()) {
            compression_node >> hik_init_.compression_mode;
        } else {
            hik_init_.compression_mode = "Off";
        }

        fs["pixel_format"] >> hik_init_.video_capture_api;
    } else {
        throw std::invalid_argument("[Camera::Camera] Unexpected camera type");
    }

    fs["camera_matrix"] >> camera_matrix_;
    fs["dist_coeffs_matrix"] >> dist_coeffs_matrix_;

    cv::FileNode RTNode = fs["RT"];
    if (!RTNode.empty()) {
        for (const auto& node : RTNode) {
            if (node["yaw"].empty()) {
                coordinate_[0] = static_cast<float>((int)node["x"]);
                coordinate_[1] = static_cast<float>((int)node["y"]);
                coordinate_[2] = static_cast<float>((int)node["z"]);
            } else {
                euler_angles_[0] = static_cast<float>((int)node["yaw"]);
                euler_angles_[1] = static_cast<float>((int)node["pitch"]);
                euler_angles_[2] = static_cast<float>((int)node["roll"]);
            }
        }
    }

    fs.release();
    open();
}

Camera::~Camera() {
    stop();
}

bool Camera::isOpened() {
    return camera_is_open_.load();
}

int Camera::getFPS() {
    if (camera_type_ == USB) return usb_init_.fps;
    if (camera_type_ == HIK) return hik_init_.fps;
    return 0;
}

cv::Size Camera::getFrameSize() {
    if (camera_type_ == USB) return {usb_init_.weight, usb_init_.height};
    if (camera_type_ == HIK) return {hik_init_.weight, hik_init_.height};
    return {0, 0};
}

void Camera::open() {
    if (camera_is_open_) {
        return;
    }

    if (camera_type_ == USB) {
        cap_ = std::make_unique<cv::VideoCapture>(usb_init_.index, usb_init_.video_capture_api);
        if (!cap_ || !cap_->isOpened()) {
            throw std::invalid_argument("[Camera::open] Can not open USB camera");
        }

        if (usb_init_.fourcc.size() >= 4) {
            cap_->set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc(
                    usb_init_.fourcc[0], usb_init_.fourcc[1], usb_init_.fourcc[2], usb_init_.fourcc[3]));
        }

        if (usb_init_.weight > 0) cap_->set(cv::CAP_PROP_FRAME_WIDTH, usb_init_.weight);
        if (usb_init_.height > 0) cap_->set(cv::CAP_PROP_FRAME_HEIGHT, usb_init_.height);
        if (usb_init_.fps > 0) cap_->set(cv::CAP_PROP_FPS, usb_init_.fps);

        camera_is_open_ = true;
        return;
    }

    if (camera_type_ == HIK) {
        hik_cam_ = std::make_unique<HK_Camera>();
        if (!hik_cam_->cameraInit(hik_init_)) {
            hik_cam_.reset();
            throw std::invalid_argument("[Camera::open] Can not initialize HIK camera");
        }
        if (!hik_cam_->startCamera()) {
            hik_cam_.reset();
            throw std::invalid_argument("[Camera::open] Can not start HIK camera");
        }
        camera_is_open_ = true;
        return;
    }
}

void Camera::stop() {
    if (!camera_is_open_) {
        return;
    }

    if (camera_type_ == USB) {
        if (cap_) {
            cap_->release();
            cap_.reset();
        }
    } else if (camera_type_ == HIK) {
        if (hik_cam_) {
            hik_cam_->stopCamera();
            hik_cam_.reset();
        }
    }

    camera_is_open_ = false;
}

bool Camera::getFrame(cv::Mat &img) {
    if (!camera_is_open_) {
        return false;
    }

    if (camera_type_ == USB) {
        return cap_ && cap_->read(img) && !img.empty();
    }

    if (camera_type_ == HIK) {
        return hik_cam_ && hik_cam_->getFrame(img);
    }

    return false;
}

double Camera::cameraCalibrate(const std::string imgPath) {
    int board_width = 9;
    int board_height = 6;
    cv::Size board_size(board_width, board_height);

    float square_size = 2.0f;
    std::vector<cv::Point3f> object_points;
    for (int i = 0; i < board_height; ++i) {
        for (int j = 0; j < board_width; ++j) {
            object_points.emplace_back(j * square_size, i * square_size, 0.0f);
        }
    }

    std::vector<std::vector<cv::Point3f>> object_points_all;
    std::vector<std::vector<cv::Point2f>> image_points_all;

    std::vector<cv::String> images;
    cv::glob(imgPath + "*.jpg", images);
    if (images.empty()) {
        std::cerr << "[CameraCalibrate] : no calibration images found" << std::endl;
        return -1.0;
    }

    cv::Size image_size;
    for (const auto& image_path : images) {
        cv::Mat image = cv::imread(image_path);
        if (image.empty()) {
            continue;
        }

        if (image_size.width == 0 || image_size.height == 0) {
            image_size = image.size();
        }

        std::vector<cv::Point2f> corners;
        bool found = cv::findChessboardCorners(image, board_size, corners);
        if (found) {
            image_points_all.push_back(corners);
            object_points_all.push_back(object_points);
        }
    }

    if (object_points_all.empty() || image_points_all.empty()) {
        std::cerr << "[CameraCalibrate] : no valid chessboard corners found" << std::endl;
        return -1.0;
    }

    cv::Mat camera_matrix = cv::Mat::eye(3, 3, CV_64F);
    cv::Mat dist_coeffs;
    std::vector<cv::Mat> rvecs, tvecs;

    const double rms = cv::calibrateCamera(object_points_all, image_points_all, image_size,
                                           camera_matrix, dist_coeffs, rvecs, tvecs);

    std::cout << "Reprojection error: " << rms << std::endl;
    std::cout << "Camera Matrix:\n" << camera_matrix << std::endl;
    std::cout << "Distortion Coefficients:\n" << dist_coeffs << std::endl;

    return rms;
}