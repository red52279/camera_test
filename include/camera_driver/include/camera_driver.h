#ifndef RADAR_STATION_CAMERADRIVE_H
#define RADAR_STATION_CAMERADRIVE_H

#include <opencv2/opencv.hpp>
#include "MvCameraControl.h"

#include <atomic>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

std::string to_string(const unsigned char arr[64]);

struct BaseInitStruct {
    int weight = 0;
    int height = 0;
    int fps = 0;
    int offset_x = 0;
    int offset_y = 0;
    int video_capture_api = 0;
};

struct USBInitSturct : BaseInitStruct {
    int index = 0;
    std::string fourcc;
};

struct HIKInitStruct : BaseInitStruct {
    int camera_mode = 1;      // 0 callback, 1 polling + queue
    int exposure_time = 0;
    float gain = 0.0f;
    std::string serial_number = "-1";
    std::string transport_layer = "USB";   // USB / GIGE
    std::string compression_mode = "Off";   // HB / Off
};

using CallbackType = void (*)(unsigned char*, MV_FRAME_OUT_INFO_EX*, void*);

void camCallBack(unsigned char *pData, MV_FRAME_OUT_INFO_EX *pFrameInfo, void *pUser);

// 相机类型 USB : 0 \ hik : 1
#define USB 0
#define HIK 1

// =========================
// 预分配帧槽
// =========================
struct FrameSlot {
    std::vector<uint8_t> buffer;   // BGR8 数据
    int width = 0;
    int height = 0;
    int type = CV_8UC3;
    uint64_t frame_id = 0;
    int64_t host_timestamp = 0;
    bool valid = false;

    void allocate(size_t bytes) {
        if (buffer.size() != bytes) {
            buffer.resize(bytes);
        }
    }
};

// =========================
// SPSC 无锁环形队列
// 单生产者：采集线程
// 单消费者：业务线程
// =========================
template <size_t Capacity>
class SPSCFrameQueue {
    static_assert(Capacity >= 2, "Capacity must be >= 2");

public:
    SPSCFrameQueue() = default;

    void init(size_t bytes_per_slot) {
        for (auto& slot : slots_) {
            slot.allocate(bytes_per_slot);
            slot.valid = false;
        }
        head_.store(0, std::memory_order_relaxed);
        tail_.store(0, std::memory_order_relaxed);
    }

    FrameSlot* acquireWriteSlotOverwriteOldest() {
        const size_t head = head_.load(std::memory_order_relaxed);
        const size_t next = increment(head);

        const size_t tail = tail_.load(std::memory_order_acquire);
        if (next == tail) {
            // 队列满：覆盖最旧帧
            tail_.store(increment(tail), std::memory_order_release);
        }

        return &slots_[head];
    }

    void publishWrite() {
        const size_t head = head_.load(std::memory_order_relaxed);
        head_.store(increment(head), std::memory_order_release);
    }

    bool pop(cv::Mat& out, uint64_t* frame_id = nullptr) {
        const size_t tail = tail_.load(std::memory_order_relaxed);
        const size_t head = head_.load(std::memory_order_acquire);

        if (tail == head) {
            return false;
        }

        FrameSlot& slot = slots_[tail];
        if (!slot.valid || slot.width <= 0 || slot.height <= 0) {
            tail_.store(increment(tail), std::memory_order_release);
            return false;
        }

        out.create(slot.height, slot.width, slot.type);
        std::memcpy(out.data, slot.buffer.data(),
                    static_cast<size_t>(slot.width) * slot.height * CV_ELEM_SIZE(slot.type));

        if (frame_id != nullptr) {
            *frame_id = slot.frame_id;
        }

        tail_.store(increment(tail), std::memory_order_release);
        return true;
    }

    size_t approximateSize() const {
        const size_t head = head_.load(std::memory_order_acquire);
        const size_t tail = tail_.load(std::memory_order_acquire);
        return (head + Capacity - tail) % Capacity;
    }

private:
    static constexpr size_t increment(size_t idx) {
        return (idx + 1) % Capacity;
    }

private:
    std::array<FrameSlot, Capacity> slots_{};
    alignas(64) std::atomic<size_t> head_{0};
    alignas(64) std::atomic<size_t> tail_{0};
};

class HK_Camera {
public:
    HK_Camera();
    HK_Camera(CallbackType callback, void* node_this);
    ~HK_Camera();

    bool cameraInit(HIKInitStruct &t);
    bool startCamera();
    void stopCamera();
    bool getFrame(cv::Mat &img);

private:
    unsigned int findConnectableDevice(const std::string& serial_number, unsigned int tl_type);
    bool openDevice();
    bool configureCamera(HIKInitStruct& t);
    bool configureBufferNodes();
    bool launchGrabThread();
    bool configureROI(HIKInitStruct& t);
    void grabLoop();
    bool convertFrameToBGRIntoSlot(const MV_FRAME_OUT& frame, FrameSlot& slot);
    void releaseHandle();
    bool configureGigENetwork();
    bool configureImageCompression(const std::string& compression_mode);

    static unsigned int parseTransportLayer(const std::string& transport_layer);
    static void printDeviceBrief(const MV_CC_DEVICE_INFO* info, unsigned int index);
    static std::string getDeviceSerialNumber(const MV_CC_DEVICE_INFO* info);

private:
    static constexpr size_t kQueueCapacity = 8;

    MV_CC_DEVICE_INFO_LIST device_list_{};
    MV_CC_DEVICE_INFO* device_info_ = nullptr;
    CallbackType call_back_ptr_ = nullptr;
    void* handle_ = nullptr;
    void* hik_camera_node_ = nullptr;
    int nRet_ = MV_OK;
    int camera_mode_ = 1;
    int video_capture_api_ = PixelType_Gvsp_BayerRG8;
    unsigned int transport_layer_type_ = MV_USB_DEVICE;

    std::atomic<bool> initialized_{false};
    std::atomic<bool> grabbing_{false};
    std::thread grab_thread_;

    int frame_width_ = 0;
    int frame_height_ = 0;
    size_t bytes_per_frame_ = 0;
    bool image_compression_hb_ = false;
    std::vector<unsigned char> hb_decode_buffer_;

    std::atomic<uint64_t> produced_frames_{0};
    std::atomic<uint64_t> consumed_frames_{0};
    std::atomic<uint64_t> dropped_frames_{0};

    SPSCFrameQueue<kQueueCapacity> frame_queue_;
};

class Camera {
public:
    explicit Camera(std::string initFilePath);
    ~Camera();

    bool getFrame(cv::Mat &img);
    bool isOpened();
    int getFPS();
    cv::Size getFrameSize();
    void open();
    void stop();

    double cameraCalibrate(std::string imgPath);

    cv::Vec3f coordinate_{0.0f, 0.0f, 0.0f};
    cv::Vec3f euler_angles_{0.0f, 0.0f, 0.0f};
    cv::Mat camera_matrix_;
    cv::Mat dist_coeffs_matrix_;

private:
    std::unique_ptr<HK_Camera> hik_cam_;
    int camera_type_ = USB;
    std::unique_ptr<cv::VideoCapture> cap_;
    std::string init_file_path_;
    std::atomic<bool> camera_is_open_{false};
    HIKInitStruct hik_init_;
    USBInitSturct usb_init_;
};

#endif // RADAR_STATION_CAMERADRIVE_H